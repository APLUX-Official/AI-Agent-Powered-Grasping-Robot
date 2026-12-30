cmake_minimum_required(VERSION 3.16)
project(openclaw_grasp_motion)

find_package(ament_cmake REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_ros_planning REQUIRED)
find_package(openclaw_grasp_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(trajectory_msgs REQUIRED)

add_executable(trajectory_planner src/trajectory_planner.cpp)
target_compile_features(trajectory_planner PRIVATE cxx_std_17)
ament_target_dependencies(trajectory_planner
  moveit_core moveit_ros_planning
  openclaw_grasp_interfaces rclcpp trajectory_msgs)
install(TARGETS trajectory_planner DESTINATION lib/${PROJECT_NAME})
ament_package()
