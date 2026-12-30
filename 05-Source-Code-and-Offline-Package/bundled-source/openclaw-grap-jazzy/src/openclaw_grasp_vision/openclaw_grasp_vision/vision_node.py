#!/usr/bin/env python3
"""视觉节点：只计算并发布抓取目标，不直接控制机械臂。"""

import time
from threading import Event, Lock

import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Pose
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from std_msgs.msg import String

from openclaw_grasp_interfaces.msg import GraspTarget
from openclaw_grasp_interfaces.srv import CaptureRgbd

from .grasp_planner import GraspPlanner
from .point_cloud_utils import OrbbecPointCloud
from .qnn_segmentation import QnnSegmentation


def matrix_to_pose(matrix):
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = map(float, matrix[:3, 3])
    quaternion = Rotation.from_matrix(matrix[:3, :3]).as_quat()
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = map(float, quaternion)
    return pose


class VisionNode(Node):
    """接收目标名称，使用离线模型输出 base_link 下的抓取位姿。"""

    def __init__(self):
        super().__init__("vision_node")
        defaults = {
            "confidence_threshold": 0.50,
            "camera_to_robot": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            "grasp_offset": [0.0, 0.0, 0.0],
            "approach_distance": 0.08,
            "grasp_margin": 0.02,
            "approach_angle_deg": 75.0,
            "camera_service_timeout_sec": 3.0,
            "table_height_robot": float("nan"),
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

        self._bridge = CvBridge()
        self._point_cloud = None
        self._planner = None
        self._camera_to_robot = np.eye(4)
        self._request_lock = Lock()
        started = time.perf_counter()
        self._segmentation = QnnSegmentation()
        elapsed = time.perf_counter() - started

        group = ReentrantCallbackGroup()
        self._capture_client = self.create_client(
            CaptureRgbd, "/camera/capture_rgbd", callback_group=group
        )
        self._target_pub = self.create_publisher(
            GraspTarget, "/vision/grasp_target", 10
        )
        self._status_pub = self.create_publisher(String, "/vision/status", 10)
        self.create_subscription(
            String, "/grasp/request", self._on_request, 10, callback_group=group
        )
        self.get_logger().info(f"视觉节点已启动；三个 IQ8 QIR HTP context 已常驻（加载 {elapsed:.2f} s）")

    def _status(self, text):
        msg = String()
        msg.data = text
        self._status_pub.publish(msg)
        self.get_logger().info(text)

    @staticmethod
    def _build_transform(values):
        x, y, z, roll, pitch, yaw = map(float, values)
        matrix = np.eye(4)
        matrix[:3, :3] = Rotation.from_euler("xyz", [roll, pitch, yaw]).as_matrix()
        matrix[:3, 3] = [x, y, z]
        return matrix

    def _initialize_planner(self):
        calibration = np.asarray(
            self.get_parameter("camera_to_robot").value, dtype=float
        )
        if calibration.shape != (6,) or np.allclose(calibration, 0.0):
            raise RuntimeError(
                "未加载有效 active.yaml：请先完成手眼标定，再启动视觉节点"
            )
        self._planner = GraspPlanner(
            approach_distance=float(self.get_parameter("approach_distance").value),
            grasp_margin=float(self.get_parameter("grasp_margin").value),
            approach_angle_deg=float(self.get_parameter("approach_angle_deg").value),
            table_height_robot=float(self.get_parameter("table_height_robot").value),
        )
        self._camera_to_robot = self._build_transform(calibration)

    def _capture_rgbd(self):
        timeout = float(self.get_parameter("camera_service_timeout_sec").value)
        if not self._capture_client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError("camera_node 未就绪：/camera/capture_rgbd 不可用")
        future = self._capture_client.call_async(CaptureRgbd.Request())
        finished = Event()
        future.add_done_callback(lambda _future: finished.set())
        if not finished.wait(timeout):
            raise TimeoutError("获取新鲜 RGB-D 超时")
        response = future.result()
        if response is None or not response.success:
            reason = "无响应" if response is None else response.message
            raise RuntimeError(f"相机拒绝本次检测：{reason}")
        rgb = self._bridge.imgmsg_to_cv2(response.color, "bgr8")
        depth = self._bridge.imgmsg_to_cv2(response.depth, "passthrough")
        info = response.camera_info
        self._point_cloud = OrbbecPointCloud(info.width, info.height)
        self._point_cloud.set_intrinsics(info.k[0], info.k[4], info.k[2], info.k[5])
        return rgb, depth, response.color.header

    def _on_request(self, request):
        target_name = request.data.strip()
        if not target_name:
            self._status("ERROR: 目标名称不能为空")
            return
        if not self._request_lock.acquire(blocking=False):
            self._status("ERROR: 视觉节点正在处理上一目标")
            return
        started = time.perf_counter()
        try:
            # 这是给命令行调用方的业务确认，表示请求确实进入了视觉处理流程。
            self._status(f"REQUEST_ACCEPTED: {target_name}")
            if self._planner is None:
                self._initialize_planner()
            self._status(f"DETECTING: {target_name}")
            rgb, depth, header = self._capture_rgbd()
            threshold = float(self.get_parameter("confidence_threshold").value)
            mask, confidence, box, dino_image, sam_image = self._segmentation.segment_target(
                rgb, target_name, threshold
            )
            mask_pixels = np.count_nonzero(mask)
            self.get_logger().info(
                f"QNN 检测和分割完成：{target_name} score={confidence:.3f} "
                f"box={box.tolist()} mask={mask_pixels} px；检测图 {dino_image}；分割图 {sam_image}"
            )
            if mask_pixels < 100:
                raise RuntimeError("目标分割区域过小或为空")
            cloud = self._point_cloud.process_frame(rgb, depth, mask)
            if "error" in cloud:
                raise RuntimeError(cloud["error"])
            result = self._planner.plan_grasp_pose(
                cloud["object_points"], mask, self._camera_to_robot, "top"
            )
            if "error" in result:
                raise RuntimeError(result["error"])
            offset = np.asarray(self.get_parameter("grasp_offset").value, dtype=float)
            result["grasp_pose"][:3, 3] += offset
            result["pre_grasp_pose"][:3, 3] += offset

            target = GraspTarget()
            target.header = header
            target.header.frame_id = "base_link"
            target.target_name = target_name
            target.grasp_pose = matrix_to_pose(result["grasp_pose"])
            target.pre_grasp_pose = matrix_to_pose(result["pre_grasp_pose"])
            target.suggested_gripper_position = 0.0
            target.confidence = confidence
            self._target_pub.publish(target)
            elapsed = time.perf_counter() - started
            self._status(f"TARGET_READY: {target_name}，视觉耗时 {elapsed:.2f} s")
        except Exception as exc:
            self._status(f"ERROR: {exc}")
        finally:
            self._request_lock.release()


def main(args=None):
    rclpy.init(args=args)
    node = VisionNode()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
