"""统一启动 Aurora930 驱动和全部抓取节点。"""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare("openclaw_grasp_bringup")
    start_driver = LaunchConfiguration("start_camera_driver")
    start_arm = LaunchConfiguration("start_arm")
    vision_parameters = [PathJoinSubstitution([share, "config", "vision_params.yaml"])]
    active_calibration = (
        "src/openclaw_grasp_calibration/"
        "calibration_data/active.yaml"
    )
    vision_parameters.append(active_calibration)
    arm_node = Node(
        package="openclaw_grasp_arm",
        executable="arm_node",
        parameters=[PathJoinSubstitution([share, "config", "arm_params.yaml"])],
        condition=IfCondition(start_arm),
        output="screen",
    )
    return LaunchDescription([
        DeclareLaunchArgument(
            "start_camera_driver",
            default_value="true",
            description="是否由本 launch 启动原生 Jazzy Aurora930 驱动",
        ),
        DeclareLaunchArgument(
            "start_arm",
            default_value="true",
            description="是否启动机械臂节点；回放 RGB-D 时可关闭",
        ),
        Node(
            package="openclaw_grasp_camera_driver",
            executable="aurora_node",
            output="screen",
            condition=IfCondition(start_driver),
        ),
        Node(
            package="openclaw_grasp_camera",
            executable="camera_node",
            parameters=[PathJoinSubstitution([share, "config", "camera_params.yaml"])],
            output="screen",
        ),
        RegisterEventHandler(
            OnProcessExit(
                target_action=arm_node,
                on_exit=[EmitEvent(event=Shutdown(reason="机械臂节点已退出"))],
            )
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([share, "launch", "trajectory_planner.launch.py"])),
            condition=IfCondition(start_arm),
        ),
        arm_node,
        Node(
            package="openclaw_grasp_vision",
            executable="vision_node",
            parameters=vision_parameters,
            output="screen",
        ),
        Node(
            package="openclaw_grasp_bringup",
            executable="grasp_coordinator_node",
            output="screen",
        ),
    ])
