#!/usr/bin/env python3
"""Publish read-only Panthera-HT feedback from the configured CAN 1 serial port."""

import argparse
import math
import struct
import time
from pathlib import Path

import rclpy
import serial
import yaml
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import JointState

from openclaw_grasp_arm.panthera_config import load_motor_config

HEADER = struct.Struct("<BBHBH")
STATE = struct.Struct("<BBBhhh")
MOTOR_IDS = set(range(1, 8))
QUERY_STATE = 0x0A


def crc(data, polynomial, initial):
    value = initial
    for byte in data:
        value ^= byte
        for _ in range(8):
            value = (value >> 1) ^ (polynomial if value & 1 else 0)
    return value


def query(port, command, payload):
    fields = struct.pack("<BH", command, len(payload))
    header = HEADER.pack(
        0xF7, command, len(payload), crc(fields, 0x8C, 0xFF),
        crc(payload, 0x8408, 0xFFFF),
    )
    port.write(header + payload)

    deadline = time.monotonic() + 0.18
    while time.monotonic() < deadline:
        if port.read(1) != b"\xf7":
            continue
        suffix = port.read(HEADER.size - 1)
        if len(suffix) != HEADER.size - 1:
            continue
        _, reply, size, header_crc, data_crc = HEADER.unpack(b"\xf7" + suffix)
        if size > 256 or header_crc != crc(suffix[:3], 0x8C, 0xFF):
            continue
        data = port.read(size)
        if len(data) == size and data_crc == crc(data, 0x8408, 0xFFFF):
            yield reply, data


def read_motors(port):
    for reply, payload in query(port, QUERY_STATE, b"\x7f"):
        # Communication board v4.8.6 can tag the nine-byte state records as 0x06.
        if reply not in (0x06, QUERY_STATE):
            continue
        if len(payload) != len(MOTOR_IDS) * STATE.size:
            continue
        motors = {
            motor: (position, velocity, fault)
            for motor, _, fault, position, velocity, _ in STATE.iter_unpack(payload)
        }
        if motors.keys() == MOTOR_IDS:
            return [motors[motor] for motor in sorted(MOTOR_IDS)]
    raise RuntimeError("CAN 1 did not return a complete, valid sample for motor IDs 1–7")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("serial_port", nargs="?", help="override the configured CAN 1 USB serial device")
    args = parser.parse_args()
    serial_port = args.serial_port
    if serial_port is None:
        leader_path = Path(__file__).resolve().parents[1] / "config/Leader.yaml"
        leader = yaml.safe_load(leader_path.read_text(encoding="utf-8"))
        _, serial_port = load_motor_config(leader_path, leader)

    rclpy.init()
    node = rclpy.create_node("panthera_state_reader")
    publisher = node.create_publisher(JointState, "/arm/joint_states", 10)
    try:
        with serial.Serial(str(serial_port), 4_000_000, timeout=0.03, write_timeout=0.15, exclusive=True) as port:
            port.reset_input_buffer()
            # Set the communication board's expected motor count and read its firmware.
            board = next(
                (
                    data for reply, data in query(port, 0x05, b"\x07\x00")
                    if reply == 0x05 and len(data) == 5 and data[:2] == b"\x00\x07"
                ),
                None,
            )
            if board is None:
                raise RuntimeError("CAN 1 communication board did not answer its firmware query")
            node.get_logger().info(f"CAN 1 communication board firmware {'.'.join(map(str, board[2:]))}")

            first_sample = True
            while rclpy.ok():
                started = time.monotonic()
                motors = read_motors(port)
                positions = [row[0] * math.tau / 10_000 for row in motors]
                velocities = [row[1] * math.tau / 4_000 for row in motors]
                message = JointState()
                message.header.stamp = node.get_clock().now().to_msg()
                message.name = [f"joint{i}" for i in range(1, 7)]
                message.position = positions[:6]
                message.velocity = velocities[:6]
                publisher.publish(message)
                if first_sample:
                    angles = ", ".join(f"{math.degrees(position):+.3f}" for position in positions)
                    faults = [row[2] for row in motors]
                    node.get_logger().info(f"J1–J6 and gripper motor angles (deg): {angles}. Fault codes: {faults}")
                    first_sample = False
                time.sleep(max(0, started + 0.2 - time.monotonic()))
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
