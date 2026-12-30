cmake_minimum_required(VERSION 3.16)
project(openclaw_grasp_qnn)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter Development.Module)
find_package(pybind11 REQUIRED CONFIG)
find_package(qrb_inference_manager REQUIRED CONFIG)

pybind11_add_module(_openclaw_qnn src/qnn_binding.cpp)
target_compile_features(_openclaw_qnn PRIVATE cxx_std_17)
ament_target_dependencies(_openclaw_qnn PUBLIC qrb_inference_manager)
ament_get_python_install_dir(PYTHON_INSTALL_DIR)
install(TARGETS _openclaw_qnn LIBRARY DESTINATION "${PYTHON_INSTALL_DIR}")
ament_environment_hooks("${ament_cmake_package_templates_ENVIRONMENT_HOOK_PYTHONPATH}")

ament_package()
