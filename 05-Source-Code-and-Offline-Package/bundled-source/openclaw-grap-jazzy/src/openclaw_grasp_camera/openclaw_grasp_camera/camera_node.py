#!/usr/bin/env python3
"""把 Aurora930 厂商话题整理为本项目统一的 RGB-D ROS 2 接口。"""

from copy import deepcopy
from threading import Lock

import rclpy
import message_filters
from rclpy.executors import ExternalShutdownException
from rclpy.impl.implementation_singleton import rclpy_implementation
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from openclaw_grasp_interfaces.srv import CaptureRgbd


class CameraNode(Node):
    """缓存并发布时间匹配的彩色图、深度图和相机内参。"""

    def __init__(self):
        super().__init__("camera_node")
        self.declare_parameter("raw_color_topic", "/aurora/rgb/image_raw")
        self.declare_parameter("raw_depth_topic", "/aurora/depth/image_raw")
        self.declare_parameter("raw_camera_info_topic", "/aurora/rgb/camera_info")
        self.declare_parameter("max_sync_delta_sec", 0.05)
        self.declare_parameter("max_frame_age_sec", 1.0)

        self._lock = Lock()
        self._color = None
        self._depth = None
        self._camera_info = None
        self._color_received_ns = 0
        self._depth_received_ns = 0

        self._color_pub = self.create_publisher(
            Image, "/camera/color/image_raw", 10
        )
        self._depth_pub = self.create_publisher(
            Image, "/camera/aligned_depth/image_raw", 10
        )
        self._info_pub = self.create_publisher(CameraInfo, "/camera/camera_info", 10)
        self._status_pub = self.create_publisher(String, "/camera/status", 10)

        self._color_sub = message_filters.Subscriber(
            self, Image, self.get_parameter("raw_color_topic").value
        )
        self._depth_sub = message_filters.Subscriber(
            self, Image, self.get_parameter("raw_depth_topic").value
        )
        self._sync = message_filters.ApproximateTimeSynchronizer(
            [self._color_sub, self._depth_sub], queue_size=10,
            slop=float(self.get_parameter("max_sync_delta_sec").value),
        )
        self._sync.registerCallback(self._on_rgbd)
        self.create_subscription(
            CameraInfo,
            self.get_parameter("raw_camera_info_topic").value,
            self._on_camera_info,
            10,
        )
        self.create_service(CaptureRgbd, "/camera/capture_rgbd", self._capture)
        self.create_timer(1.0, self._publish_status)
        self.get_logger().info("相机节点已启动，等待 Aurora930 RGB-D 数据")

    @staticmethod
    def _stamp_seconds(msg):
        return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def _on_rgbd(self, color, depth):
        received_ns = self.get_clock().now().nanoseconds
        with self._lock:
            self._color = color
            self._depth = depth
            self._color_received_ns = received_ns
            self._depth_received_ns = received_ns
        self._color_pub.publish(color)
        self._depth_pub.publish(depth)

    def _on_camera_info(self, msg):
        with self._lock:
            self._camera_info = msg
        self._info_pub.publish(msg)

    def _validate_pair(self, color, depth, info, color_received_ns, depth_received_ns):
        if color is None or depth is None:
            return "尚未同时收到彩色图和深度图"
        if info is None:
            return "尚未收到相机真实标定内参"
        delta = abs(self._stamp_seconds(color) - self._stamp_seconds(depth))
        if delta > float(self.get_parameter("max_sync_delta_sec").value):
            return f"RGB-D 时间差过大：{delta * 1000:.1f} ms"
        newest_received = min(color_received_ns, depth_received_ns)
        age = (self.get_clock().now().nanoseconds - newest_received) / 1e9
        if age > float(self.get_parameter("max_frame_age_sec").value):
            return f"RGB-D 已过期：{age:.2f} s"
        if not color.data or not depth.data:
            return "RGB-D 图像数据为空"
        return ""

    def _capture(self, _request, response):
        with self._lock:
            color = deepcopy(self._color)
            depth = deepcopy(self._depth)
            info = deepcopy(self._camera_info)
            color_received_ns = self._color_received_ns
            depth_received_ns = self._depth_received_ns
        error = self._validate_pair(
            color, depth, info, color_received_ns, depth_received_ns
        )
        if error:
            response.success = False
            response.message = error
            return response
        info.header = deepcopy(color.header)
        response.success = True
        response.message = "已获取新鲜同步 RGB-D"
        response.color = color
        response.depth = depth
        response.camera_info = info
        response.captured_at = color.header.stamp
        return response

    def _publish_status(self):
        with self._lock:
            error = self._validate_pair(
                self._color,
                self._depth,
                self._camera_info,
                self._color_received_ns,
                self._depth_received_ns,
            )
        message = String()
        message.data = "READY" if not error else f"WAITING: {error}"
        self._status_pub.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = CameraNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except rclpy_implementation.RCLError:
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
