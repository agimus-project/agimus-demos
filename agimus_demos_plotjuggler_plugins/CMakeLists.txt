cmake_minimum_required(VERSION 3.22.1)
project(agimus_demos_plotjuggler_plugins LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

find_package(ament_cmake REQUIRED)
find_package(agimus_msgs REQUIRED)
find_package(pinocchio REQUIRED)
find_package(plotjuggler REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
# Concurrent and Svg are interface dependencies of plotjuggler_base.
find_package(
  Qt5 REQUIRED
  COMPONENTS Concurrent
             Svg
             Widgets
             Xml)

# State layout, reference matching and prediction bookkeeping, without Qt so
# that they can be unit tested.
add_library(${PROJECT_NAME}_core STATIC src/mpc_tails_model.cpp)
set_target_properties(${PROJECT_NAME}_core PROPERTIES POSITION_INDEPENDENT_CODE
                                                      ON)
target_include_directories(
  ${PROJECT_NAME}_core
  PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(
  ${PROJECT_NAME}_core PUBLIC pinocchio::pinocchio ${agimus_msgs_TARGETS}
                              ${std_msgs_TARGETS})

# PlotJuggler streamer plugin. PlotJuggler tries to load every file of its
# plugin folders, hence the dedicated folder.
set(CMAKE_AUTOMOC ON)
add_library(
  ${PROJECT_NAME} SHARED
  src/mpc_tails_streamer.cpp
  include/${PROJECT_NAME}/mpc_tails_streamer.hpp)
target_link_libraries(
  ${PROJECT_NAME}
  ${PROJECT_NAME}_core
  plotjuggler::plotjuggler_base
  rclcpp::rclcpp
  Qt5::Widgets
  Qt5::Xml
  ${agimus_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS})

install(TARGETS ${PROJECT_NAME}
        LIBRARY DESTINATION lib/${PROJECT_NAME}/plotjuggler_plugins)
install(PROGRAMS scripts/plotjuggler DESTINATION lib/${PROJECT_NAME})
install(
  DIRECTORY layouts
  DESTINATION share/${PROJECT_NAME}
  FILES_MATCHING
  PATTERN "*.xml")

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_mpc_tails_model test/test_mpc_tails_model.cpp)
  target_link_libraries(test_mpc_tails_model ${PROJECT_NAME}_core)
endif()

ament_package()
