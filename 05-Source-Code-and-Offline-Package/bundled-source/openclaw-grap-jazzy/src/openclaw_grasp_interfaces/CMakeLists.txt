cmake_minimum_required(VERSION 3.8)
project(openclaw_grasp_interfaces)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/GraspTarget.msg"
  "srv/CaptureRgbd.srv"
  "srv/CaptureTcp.srv"
  "srv/FinishCalibration.srv"
  "srv/PlanArmPath.srv"
  "srv/SetGripper.srv"
  "srv/SetTeachMode.srv"
  DEPENDENCIES builtin_interfaces geometry_msgs sensor_msgs std_msgs trajectory_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
