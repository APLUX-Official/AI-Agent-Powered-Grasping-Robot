from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare("openclaw_grasp_bringup")
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            PathJoinSubstitution([share, "launch", "trajectory_planner.launch.py"])
        )),
        Node(
            package="openclaw_grasp_arm", executable="arm_node", output="screen",
            parameters=[PathJoinSubstitution([share, "config", "arm_params.yaml"])],
        ),
    ])
