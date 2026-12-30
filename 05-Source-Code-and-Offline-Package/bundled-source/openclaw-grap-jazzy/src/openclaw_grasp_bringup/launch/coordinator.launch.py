from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([Node(
        package="openclaw_grasp_bringup", executable="grasp_coordinator_node", output="screen"
    )])
