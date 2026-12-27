cmake_minimum_required(VERSION 3.16)
project(joint_armature CXX)
set(CMAKE_CXX_STANDARD 17)
find_package(ignition-gazebo6 REQUIRED)
find_package(ignition-plugin1 REQUIRED COMPONENTS register)
find_package(DART 6.12 REQUIRED)
add_library(joint_armature SHARED joint_armature.cpp dart_impulses.cpp)
target_link_libraries(
  joint_armature PRIVATE ignition-gazebo6::core ignition-plugin1::register dart
                         ${CMAKE_DL_LIBS})
