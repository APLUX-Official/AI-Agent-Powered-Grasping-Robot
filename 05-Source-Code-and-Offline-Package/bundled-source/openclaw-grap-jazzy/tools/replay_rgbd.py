#!/usr/bin/env python3
"""将一对已对齐的 RGB-D 图像回放到 Aurora930 输入话题。"""

import argparse

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("color", help="彩色图像路径")
    parser.add_argument("depth", help="深度图像路径，16 位单通道，单位毫米")
    args = parser.parse_args()
    color = cv2.imread(args.color, cv2.IMREAD_COLOR)
    depth = cv2.imread(args.depth, cv2.IMREAD_UNCHANGED)
    if color is None or depth is None:
        parser.error("无法读取彩色图或深度图")
    if depth.dtype != np.uint16 or depth.shape != color.shape[:2]:
        parser.error("深度图必须为 uint16 单通道，并与彩色图尺寸一致")

    bridge = CvBridge()
    color_msg = bridge.cv2_to_imgmsg(color, encoding="bgr8")
    depth_msg = bridge.cv2_to_imgmsg(depth, encoding="mono16")

    rclpy.init(args=[])
    node = Node("rgbd_replay")
    color_pub = node.create_publisher(Image, "/aurora/rgb/image_raw", 10)
    depth_pub = node.create_publisher(Image, "/aurora/depth/image_raw", 10)

    def publish_pair():
        stamp = node.get_clock().now().to_msg()
        color_msg.header.stamp = stamp
        depth_msg.header.stamp = stamp
        color_pub.publish(color_msg)
        depth_pub.publish(depth_msg)

    node.create_timer(0.2, publish_pair)
    node.get_logger().info(f"回放 {args.color} 和 {args.depth}，使用 camera_node 配置内参")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
