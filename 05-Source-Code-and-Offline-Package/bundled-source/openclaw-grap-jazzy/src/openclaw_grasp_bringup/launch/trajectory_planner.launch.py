"""Launch the planning-only MoveIt node for the calibrated Panthera arm."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import OpaqueFunction
from launch_ros.actions import Node
import yaml


def _planner(_context):
    description = Path(get_package_share_directory("openclaw_grasp_description"))
    arm_config = Path(get_package_share_directory("openclaw_grasp_bringup")) / "config/arm_params.yaml"
    arm = yaml.safe_load(arm_config.read_text(encoding="utf-8"))["arm_node"]["ros__parameters"]
    sdk = yaml.safe_load(Path(arm["sdk_config_path"]).read_text(encoding="utf-8"))
    active = Path("src/openclaw_grasp_calibration/calibration_data/active.yaml")
    vision = yaml.safe_load(active.read_text(encoding="utf-8"))["vision_node"]["ros__parameters"]
    urdf = Path(arm["urdf_path"]).read_text(encoding="utf-8")
    # The CAD export predates the ROS package name used by this workspace.
    urdf = urdf.replace("package://Panthera-HT_description/", "package://openclaw_grasp_description/")
    return [Node(
        package="openclaw_grasp_motion",
        executable="trajectory_planner",
        output="screen",
        parameters=[{
            "robot_description": urdf,
            "robot_description_semantic": (description / "config/panthera.srdf").read_text(encoding="utf-8"),
            "robot_description_kinematics.panthera_arm.kinematics_solver": "kdl_kinematics_plugin/KDLKinematicsPlugin",
            "robot_description_kinematics.panthera_arm.kinematics_solver_timeout": 0.08,
            "ompl.planning_plugins": ["ompl_interface/OMPLPlanner"],
            "sdk_lower": [float(value) for value in sdk["robot"]["joint_limits"]["lower"]],
            "sdk_upper": [float(value) for value in sdk["robot"]["joint_limits"]["upper"]],
            "table_height_robot": float(vision["table_height_robot"]),
            "home_position": arm["home_position"],
            "motion_max_velocity_rad_s": arm["motion_max_velocity_rad_s"],
            "motion_acceleration_rad_s2": arm["motion_acceleration_rad_s2"],
            "motion_timeout_sec": arm["motion_timeout_sec"],
        }],
    )]


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=_planner)])
