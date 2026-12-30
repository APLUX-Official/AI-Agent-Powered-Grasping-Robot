#!/usr/bin/env python3
"""汇总相机、视觉和机械臂状态，给学生一个统一观察入口。"""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.impl.implementation_singleton import rclpy_implementation
from rclpy.node import Node
from std_msgs.msg import String


class GraspCoordinatorNode(Node):
    """不转发运动数据；只汇总 topic 状态并提示当前流程阶段。"""

    def __init__(self):
        super().__init__("grasp_coordinator_node")
        self._status_pub = self.create_publisher(String, "/grasp/status", 10)
        self._camera = "WAITING"
        self._vision = "WAITING"
        self._arm = "WAITING"
        self.create_subscription(String, "/camera/status", self._on_camera, 10)
        self.create_subscription(String, "/vision/status", self._on_vision, 10)
        self.create_subscription(String, "/arm/status", self._on_arm, 10)
        self.create_subscription(String, "/grasp/request", self._on_request, 10)
        self.create_timer(2.0, self._publish_summary)

    def _publish(self, text):
        message = String()
        message.data = text
        self._status_pub.publish(message)

    def _on_camera(self, msg):
        self._camera = msg.data

    def _on_vision(self, msg):
        self._vision = msg.data
        self._publish(msg.data)

    def _on_arm(self, msg):
        self._arm = msg.data
        self._publish(msg.data)

    def _on_request(self, msg):
        self.get_logger().info(f"REQUESTED: {msg.data}")
        self._publish(f"REQUESTED: {msg.data}")

    def _publish_summary(self):
        self._publish(
            f"camera=[{self._camera}] vision=[{self._vision}] arm=[{self._arm}]"
        )


def main(args=None):
    rclpy.init(args=args)
    node = GraspCoordinatorNode()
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
