#include <chrono>
#include <cstring>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <deptrum/aurora900_series.h>
#include <deptrum/stream.h>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

namespace {

constexpr int kWidth = 640;
constexpr int kHeight = 400;
constexpr char kFrameId[] = "aurora_rgb_optical_frame";

void check_sdk(int status, const char * operation)
{
  if (status != 0) {
    std::ostringstream error;
    error << operation << " failed: SDK error 0x" << std::hex << status;
    throw std::runtime_error(error.str());
  }
}

class AuroraNode : public rclcpp::Node
{
public:
  AuroraNode() : Node("aurora_node")
  {
    const auto qos = rclcpp::QoS(10).reliable();
    color_pub_ = create_publisher<sensor_msgs::msg::Image>("/aurora/rgb/image_raw", qos);
    depth_pub_ = create_publisher<sensor_msgs::msg::Image>("/aurora/depth/image_raw", qos);
    info_pub_ = create_publisher<sensor_msgs::msg::CameraInfo>("/aurora/rgb/camera_info", qos);
  }

  ~AuroraNode() override
  {
    if (stream_ != nullptr) {
      if (started_) {
        const auto status = stream_->Stop();
        if (status != 0) {
          RCLCPP_WARN(get_logger(), "Stream::Stop failed: 0x%x", status);
        }
      }
      const auto status = device_->DestroyStream(stream_);
      if (status != 0) {
        RCLCPP_WARN(get_logger(), "DestroyStream failed: 0x%x", status);
      }
    }
    if (opened_) {
      const auto status = device_->Close();
      if (status != 0) {
        RCLCPP_WARN(get_logger(), "Device::Close failed: 0x%x", status);
      }
    }
  }

  void start()
  {
    manager_ = deptrum::stream::DeviceManager::GetInstance();
    manager_->RegisterDeviceConnectedCallback(nullptr, false);
    std::vector<deptrum::DeviceInformation> devices;
    check_sdk(manager_->GetDeviceList(devices), "GetDeviceList");
    if (devices.size() != 1) {
      throw std::runtime_error("Expected exactly one connected Deptrum camera");
    }
    device_ = manager_->CreateDevice(devices.front());
    if (!device_) {
      throw std::runtime_error("CreateDevice failed");
    }
    check_sdk(device_->Open(), "Device::Open");
    opened_ = true;
    check_sdk(device_->SetMode(deptrum::kRes640x400Ir8Bit, deptrum::kRes640x400RgbYuv), "SetMode");

    auto aurora = std::dynamic_pointer_cast<deptrum::stream::Aurora900>(device_);
    if (!aurora) {
      throw std::runtime_error("Connected device is not an Aurora900-series camera");
    }
    check_sdk(aurora->SetIrFps(12), "SetIrFps");
    check_sdk(aurora->EnableDepthIrMirroring(false), "EnableDepthIrMirroring");
    check_sdk(aurora->SwitchAlignedMode(true), "SwitchAlignedMode");
    aurora->DepthCorrection(true);
    check_sdk(aurora->FilterOutRangeDepthMap(150, 4000), "FilterOutRangeDepthMap");
    check_sdk(aurora->SwitchAutoExposure(true), "SwitchAutoExposure");

    deptrum::Intrinsic ir, rgb;
    deptrum::Extrinsic extrinsic;
    check_sdk(device_->GetCameraParameters(ir, rgb, extrinsic), "GetCameraParameters");
    if (rgb.cols != kWidth || rgb.rows != kHeight ||
      rgb.focal_length[0] <= 0 || rgb.focal_length[1] <= 0 ||
      rgb.distortion_coeff_type != deptrum::kDistortionCoeffType5)
    {
      throw std::runtime_error("Unexpected RGB calibration for the selected 640x400 mode");
    }
    camera_info_.width = rgb.cols;
    camera_info_.height = rgb.rows;
    camera_info_.distortion_model = "plumb_bob";
    camera_info_.d.assign(rgb.distortion_coeffs, rgb.distortion_coeffs + 5);
    const double fx = rgb.focal_length[0], fy = rgb.focal_length[1];
    const double cx = rgb.principal_point[0], cy = rgb.principal_point[1];
    camera_info_.k = {fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0};
    camera_info_.r = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    camera_info_.p = {fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0};

    check_sdk(device_->CreateStream(stream_, {deptrum::stream::StreamType::kRgbdIr}), "CreateStream");
    check_sdk(stream_->Start(), "Stream::Start");
    started_ = true;
    RCLCPP_INFO(
      get_logger(), "Aurora RGB-D started: serial=%s SDK=%s 640x400 @ requested 12 fps",
      devices.front().ir_camera.serial_number.c_str(), device_->GetSdkVersion().c_str());
  }

  void capture()
  {
    auto last_pair = std::chrono::steady_clock::now();
    bool first_pair = true;
    while (rclcpp::ok()) {
      deptrum::stream::StreamFrames frames;
      const auto status = stream_->GetFrames(frames, 2000);
      if (!rclcpp::ok()) {
        break;
      }
      check_sdk(status, "GetFrames");
      const deptrum::stream::StreamFrame * color = nullptr;
      const deptrum::stream::StreamFrame * depth = nullptr;
      for (const auto & frame : frames.frame_ptr) {
        if (frame->frame_type == deptrum::kRgbFrame) {
          color = frame.get();
        } else if (frame->frame_type == deptrum::kDepthFrame) {
          depth = frame.get();
        }
      }
      if (color == nullptr || depth == nullptr) {
        if (std::chrono::steady_clock::now() - last_pair > std::chrono::seconds(2)) {
          throw std::runtime_error("No complete RGB-D pair received for two seconds");
        }
        continue;
      }
      if (!color->data || !depth->data ||
        color->cols != kWidth || color->rows != kHeight ||
        depth->cols != kWidth || depth->rows != kHeight ||
        color->size != kWidth * kHeight * 3 / 2 ||
        depth->size != kWidth * kHeight * 2)
      {
        throw std::runtime_error("Unexpected RGB-D payload for the selected 640x400 mode");
      }
      if (color->timestamp == 0 || color->timestamp != depth->timestamp) {
        throw std::runtime_error("RGB-D bundle has missing or unequal hardware timestamps");
      }

      // kRes640x400RgbYuv is NV12. SDK 1.1.19 does not initialize image_format.
      cv::Mat nv12(kHeight * 3 / 2, kWidth, CV_8UC1, color->data.get());
      cv::Mat bgr;
      cv::cvtColor(nv12, bgr, cv::COLOR_YUV2BGR_NV12);
      sensor_msgs::msg::Image color_msg, depth_msg;
      // The SDK timestamps in this mode are epoch milliseconds, verified on IQ8.
      color_msg.header.stamp = rclcpp::Time(static_cast<int64_t>(color->timestamp) * 1000000LL);
      color_msg.header.frame_id = kFrameId;
      color_msg.height = kHeight;
      color_msg.width = kWidth;
      color_msg.encoding = "bgr8";
      color_msg.step = kWidth * 3;
      color_msg.data.assign(bgr.data, bgr.data + kWidth * kHeight * 3);
      depth_msg.header = color_msg.header;
      depth_msg.height = kHeight;
      depth_msg.width = kWidth;
      depth_msg.encoding = "16UC1";
      depth_msg.step = kWidth * 2;
      const auto * depth_bytes = static_cast<const uint8_t *>(depth->data.get());
      depth_msg.data.assign(depth_bytes, depth_bytes + depth->size);
      camera_info_.header = color_msg.header;
      info_pub_->publish(camera_info_);
      color_pub_->publish(color_msg);
      depth_pub_->publish(depth_msg);
      last_pair = std::chrono::steady_clock::now();

      if (first_pair) {
        RCLCPP_INFO(
          get_logger(), "First RGB-D pair: SDK RGB=%llu ms depth=%llu ms",
          static_cast<unsigned long long>(color->timestamp),
          static_cast<unsigned long long>(depth->timestamp));
        first_pair = false;
      }
    }
  }

private:
  std::shared_ptr<deptrum::stream::DeviceManager> manager_;
  std::shared_ptr<deptrum::stream::Device> device_;
  deptrum::stream::Stream * stream_ = nullptr;
  bool opened_ = false;
  bool started_ = false;
  sensor_msgs::msg::CameraInfo camera_info_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr color_pub_, depth_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr info_pub_;
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    auto node = std::make_shared<AuroraNode>();
    node->start();
    node->capture();
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("aurora_node"), "%s", error.what());
    result = 1;
  }
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return result;
}
