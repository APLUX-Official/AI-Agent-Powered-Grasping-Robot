cmake_minimum_required(VERSION 3.8)
project(openclaw_grasp_camera_driver)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)

set(AURORA_SDK_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../third_party/aurora930/sdk-1.1.19")
set(AURORA_SDK_LIBRARY "${AURORA_SDK_ROOT}/lib/libdeptrum_stream_aurora900.so.1.1.19")

add_executable(aurora_node src/aurora_node.cpp)
target_compile_features(aurora_node PRIVATE cxx_std_17)
target_compile_options(aurora_node PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(aurora_node SYSTEM PRIVATE
  "${AURORA_SDK_ROOT}/include"
  ${OpenCV_INCLUDE_DIRS}
)
ament_target_dependencies(aurora_node rclcpp sensor_msgs)
target_link_libraries(aurora_node "${AURORA_SDK_LIBRARY}" ${OpenCV_LIBS})
set_target_properties(aurora_node PROPERTIES INSTALL_RPATH "$ORIGIN/sdk")

install(TARGETS aurora_node DESTINATION lib/${PROJECT_NAME})
install(FILES "${AURORA_SDK_LIBRARY}" DESTINATION lib/${PROJECT_NAME}/sdk)

ament_package()
