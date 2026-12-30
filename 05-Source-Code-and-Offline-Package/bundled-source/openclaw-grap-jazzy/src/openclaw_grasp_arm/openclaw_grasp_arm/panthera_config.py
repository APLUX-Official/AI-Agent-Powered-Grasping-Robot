"""Read the Panthera settings shared by the arm node and the feedback tool."""

from pathlib import Path

import yaml


def load_motor_config(leader_path, leader):
    motor_path = leader_path.parent / leader["robot"]["param_file"]
    motor_config = yaml.safe_load(motor_path.read_text(encoding="utf-8"))
    port = motor_config["robot"].get("serial_port")
    if not isinstance(port, str) or not Path(port).is_absolute():
        raise ValueError(f"{motor_path}: robot.serial_port must be a full CAN 1 device path")
    return motor_config, Path(port)
