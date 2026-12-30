#!/usr/bin/env python3
"""命令行抓取入口：把目标名称发布到 ROS 2 topic。"""

import argparse
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


def build_parser():
    parser = argparse.ArgumentParser(
        description="向 OpenClaw Grasp 视觉节点发送一个抓取目标"
    )
    parser.add_argument("--target", required=True, help="目标英文名称，例如 apple")
    parser.add_argument(
        "--timeout",
        type=float,
        default=5.0,
        help="等待 /grasp/request 订阅者的秒数，默认 5",
    )
    return parser


def publish_request(target, timeout):
    if timeout <= 0:
        raise ValueError("--timeout 必须大于 0")
    target = target.strip()
    if not target:
        raise ValueError("--target 不能为空")

    node = Node("grasp_request_cli")
    publisher = node.create_publisher(String, "/grasp/request", 10)
    result = {"accepted": False, "error": None}

    def on_vision_status(message):
        if message.data == f"REQUEST_ACCEPTED: {target}":
            result["accepted"] = True
        elif message.data.startswith("ERROR:"):
            result["error"] = message.data

    node.create_subscription(String, "/vision/status", on_vision_status, 10)
    try:
        deadline = time.monotonic() + timeout
        while True:
            subscribers = node.get_subscriptions_info_by_topic("/grasp/request")
            status_publishers = node.get_publishers_info_by_topic("/vision/status")
            vision_ready = any(
                info.node_name == "vision_node" for info in subscribers
            ) and any(info.node_name == "vision_node" for info in status_publishers)
            if vision_ready:
                break
            if time.monotonic() >= deadline:
                raise TimeoutError(
                    "等待 vision_node 的请求和状态 topic 超时；请确认视觉节点已正常启动"
                )
            rclpy.spin_once(node, timeout_sec=0.1)

        message = String()
        message.data = target
        publisher.publish(message)

        deadline = time.monotonic() + timeout
        while not result["accepted"]:
            if result["error"]:
                raise RuntimeError(result["error"])
            if time.monotonic() >= deadline:
                raise TimeoutError("vision_node 未返回 REQUEST_ACCEPTED 业务确认")
            rclpy.spin_once(node, timeout_sec=0.1)
        print(f"[完成] vision_node 已接收抓取目标：{target}")
    finally:
        node.destroy_node()


def main(argv=None):
    args = build_parser().parse_args(argv)
    # argparse 已处理业务参数，不再让 rclpy 解析 --target。
    rclpy.init(args=[])
    try:
        publish_request(args.target, args.timeout)
    except (RuntimeError, TimeoutError, ValueError) as exc:
        print(f"[错误] {exc}")
        raise SystemExit(1) from exc
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
