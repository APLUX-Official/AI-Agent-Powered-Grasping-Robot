#!/usr/bin/env python3
"""Measure the Aurora RGB-D stream and save its latest synchronized pair."""

import argparse
import json
import time
from pathlib import Path

import cv2
import message_filters
import numpy as np
import rclpy
from cv_bridge import CvBridge
from sensor_msgs.msg import CameraInfo, Image


def stamp_ns(msg):
    return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--seconds", type=float, default=10.0)
    args = parser.parse_args()
    if args.seconds <= 0:
        parser.error("--seconds must be positive")

    rclpy.init(args=[])
    node = rclpy.create_node("aurora_rgbd_capture")
    bridge = CvBridge()
    stamps = {"color": [], "depth": []}
    pair_times = []
    skews_ms = []
    latest = None
    info = None

    def on_info(msg):
        nonlocal info
        info = msg

    def on_pair(color, depth):
        nonlocal latest
        latest = (color, depth)
        pair_times.append(time.monotonic())
        skews_ms.append(abs(stamp_ns(color) - stamp_ns(depth)) / 1e6)

    color_sub = message_filters.Subscriber(node, Image, "/aurora/rgb/image_raw")
    depth_sub = message_filters.Subscriber(node, Image, "/aurora/depth/image_raw")
    color_sub.registerCallback(lambda msg: stamps["color"].append(stamp_ns(msg)))
    depth_sub.registerCallback(lambda msg: stamps["depth"].append(stamp_ns(msg)))
    sync = message_filters.ApproximateTimeSynchronizer(
        [color_sub, depth_sub], queue_size=10, slop=0.05
    )
    sync.registerCallback(on_pair)
    node.create_subscription(CameraInfo, "/aurora/rgb/camera_info", on_info, 10)

    try:
        deadline = time.monotonic() + args.seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if latest is None or info is None or len(pair_times) < 2:
            raise RuntimeError("No continuous RGB-D stream with camera calibration received")
        if time.monotonic() - pair_times[-1] > 1.0:
            raise RuntimeError("RGB-D stream stopped: the latest pair is over one second old")

        color_msg, depth_msg = latest
        color = bridge.imgmsg_to_cv2(color_msg, desired_encoding="bgr8")
        depth = bridge.imgmsg_to_cv2(depth_msg, desired_encoding="passthrough")
        if depth.dtype != np.uint16 or depth.shape != color.shape[:2]:
            raise RuntimeError("Expected matching color and uint16 depth image dimensions")
        if (info.width, info.height) != (color.shape[1], color.shape[0]):
            raise RuntimeError("Camera calibration does not match the RGB image")
        if info.k[0] <= 0 or info.k[4] <= 0:
            raise RuntimeError("Camera calibration has invalid focal lengths")
        valid = depth[depth > 0]
        if not valid.size:
            raise RuntimeError("Depth image contains no valid measurements")

        report = {
            "ros_domain_id": node.context.get_domain_id(),
            "color_frames": len(stamps["color"]),
            "depth_frames": len(stamps["depth"]),
            "paired_frames": len(pair_times),
            "paired_fps": (len(pair_times) - 1) / (pair_times[-1] - pair_times[0]),
            "max_pair_skew_ms": max(skews_ms),
            "color_encoding": color_msg.encoding,
            "depth_encoding": depth_msg.encoding,
            "width": color.shape[1], "height": color.shape[0],
            "color_stamp_ns": stamp_ns(color_msg),
            "depth_stamp_ns": stamp_ns(depth_msg),
            "color_frame_id": color_msg.header.frame_id,
            "depth_frame_id": depth_msg.header.frame_id,
            "depth_unit": "millimetres (vendor SDK convention)",
            "depth_valid_fraction": float(valid.size / depth.size),
            "depth_min_mm": int(valid.min()),
            "depth_median_mm": float(np.median(valid)),
            "depth_max_mm": int(valid.max()),
            "camera_info": {
                "frame_id": info.header.frame_id,
                "width": info.width, "height": info.height,
                "distortion_model": info.distortion_model,
                "d": list(info.d), "k": list(info.k),
                "r": list(info.r), "p": list(info.p),
            },
        }
        args.output.mkdir(parents=True, exist_ok=True)
        for name, pixels in [("rgb.png", color), ("depth.png", depth)]:
            if not cv2.imwrite(str(args.output / name), pixels):
                raise OSError(f"Failed to write {args.output / name}")
        (args.output / "capture.json").write_text(json.dumps(report, indent=2) + "\n")
        print(json.dumps(report, indent=2))
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
