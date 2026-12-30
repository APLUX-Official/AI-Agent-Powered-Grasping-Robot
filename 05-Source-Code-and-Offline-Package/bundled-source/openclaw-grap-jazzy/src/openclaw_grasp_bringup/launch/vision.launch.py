from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    active_calibration = (
        "src/openclaw_grasp_calibration/"
        "calibration_data/active.yaml"
    )
    return LaunchDescription([Node(
        package="openclaw_grasp_vision", executable="vision_node", output="screen",
        parameters=[
            PathJoinSubstitution([
                FindPackageShare("openclaw_grasp_bringup"),
                "config",
                "vision_params.yaml",
            ]),
            active_calibration,
        ],
    )])
