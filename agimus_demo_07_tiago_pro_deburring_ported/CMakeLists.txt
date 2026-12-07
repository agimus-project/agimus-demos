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
# Force sensor filter.
#
generate_parameter_library(force_sensor_filter_parameters
                           src/force_sensor_filter_parameters.yaml)

ament_auto_add_library(force_sensor_filter SHARED src/force_sensor_filter.cpp
                       include/${PROJECT_NAME}/force_sensor_filter.hpp)
target_link_libraries(force_sensor_filter pinocchio::pinocchio
                      force_sensor_filter_parameters)

ament_auto_add_executable(force_sensor_filter_node
                          src/force_sensor_filter_main.cpp)
target_link_libraries(force_sensor_filter_node force_sensor_filter)

#
# MPC command low-pass filter, between agimus_controller_node and the LFC.
#
generate_parameter_library(control_filter_parameters
                           src/control_filter_parameters.yaml)

ament_auto_add_library(control_filter SHARED src/control_filter.cpp
                       include/${PROJECT_NAME}/control_filter.hpp)
target_link_libraries(control_filter control_filter_parameters)

ament_auto_add_executable(control_filter_node src/control_filter_main.cpp)
target_link_libraries(control_filter_node control_filter)

#
# Build Python package.
#
generate_parameter_module(
  deburring_path_planner_parameters
  agimus_demo_07_tiago_pro_deburring_ported/planner/deburring_path_planner_parameters.yaml
)

ament_python_install_package(${PROJECT_NAME} SCRIPTS_DESTINATION
                             lib/${PROJECT_NAME})

install(PROGRAMS scripts/record_rosbag.sh scripts/rqt_deburring_weights
        DESTINATION lib/${PROJECT_NAME})

# rqt plugin editing the planner weights online.
install(FILES plugin.xml DESTINATION share/${PROJECT_NAME})

#
# Unit tests
#
include(CTest)
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_control_filter test/test_control_filter.cpp)
  target_link_libraries(test_control_filter control_filter)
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
  rviz
  precomputed_trajectories
  scripts
  urdf)
