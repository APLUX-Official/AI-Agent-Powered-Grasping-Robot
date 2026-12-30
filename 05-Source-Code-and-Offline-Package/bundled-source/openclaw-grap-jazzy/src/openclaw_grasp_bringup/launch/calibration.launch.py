"""Launch the camera, arm and browser calibration workflow."""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    RegisterEventHandler,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare("openclaw_grasp_bringup")
    calibration_node = Node(
        package="openclaw_grasp_calibration",
        executable="calibration_node",
        parameters=[{
            "camera_only": LaunchConfiguration("camera_only"),
        }],
        output="screen",
    )
    return LaunchDescription([
        DeclareLaunchArgument("start_camera_driver", default_value="true"),
        DeclareLaunchArgument(
            "camera_only", default_value="false", choices=["true", "false"],
            description="Verify live RGB-D, freeze and selection without starting the arm",
        ),
        Node(
            package="openclaw_grasp_camera_driver",
            executable="aurora_node",
            output="screen",
            condition=IfCondition(LaunchConfiguration("start_camera_driver")),
        ),
        Node(
            package="openclaw_grasp_camera",
            executable="camera_node",
            parameters=[PathJoinSubstitution([share, "config", "camera_params.yaml"])],
            output="screen",
        ),
        Node(
            package="openclaw_grasp_arm",
            executable="arm_node",
            parameters=[PathJoinSubstitution([share, "config", "arm_params.yaml"]), {"calibration_mode": True}],
            output="screen",
            condition=UnlessCondition(LaunchConfiguration("camera_only")),
        ),
        RegisterEventHandler(
            OnProcessExit(
                target_action=calibration_node,
                on_exit=[EmitEvent(event=Shutdown(reason="Calibration session ended"))],
            )
        ),
        calibration_node,
    ])
