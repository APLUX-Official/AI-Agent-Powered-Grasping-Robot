from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare("openclaw_grasp_bringup")
    return LaunchDescription([
        DeclareLaunchArgument("start_camera_driver", default_value="true"),
        Node(
            package="openclaw_grasp_camera_driver", executable="aurora_node", output="screen",
            condition=IfCondition(LaunchConfiguration("start_camera_driver")),
        ),
        Node(
            package="openclaw_grasp_camera", executable="camera_node", output="screen",
            parameters=[PathJoinSubstitution([share, "config", "camera_params.yaml"])],
        ),
    ])
