cmake_minimum_required(VERSION 3.22.1)

#
# Project definition
#
project(agimus_demo_07_tiago_pro_deburring_ported LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

#
# Handle dependencies by reading the package.xml
#
find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

#
# Force sensor filter (C++ node).
#
ament_auto_add_executable(force_sensor_filter_node
                          src/force_sensor_filter_node.cpp)
target_link_libraries(force_sensor_filter_node pinocchio::pinocchio)

#
# Build Python package.
#
generate_parameter_module(
  deburring_path_planner_parameters
  agimus_demo_07_tiago_pro_deburring_ported/planner/deburring_path_planner_parameters.yaml
)

ament_python_install_package(${PROJECT_NAME} SCRIPTS_DESTINATION
                             lib/${PROJECT_NAME})

# Rosbag recording helper: `ros2 run <pkg> record_rosbag.sh`
install(PROGRAMS scripts/record_rosbag.sh DESTINATION lib/${PROJECT_NAME})

#
# Unit tests
#
include(CTest)
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_auto_find_test_dependencies()
endif()

#
# Installation
#
ament_auto_package(
  INSTALL_TO_SHARE
  config
  hpp
  launch
  plotjuggler
  precomputed_trajectories
  scripts
  urdf)
