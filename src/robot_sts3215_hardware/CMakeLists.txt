# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

cmake_minimum_required(VERSION 3.10)
project(robot_sts3215_hardware)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

add_library(sts3215_system_plugins SHARED src/sts3215_system.cpp)
target_compile_features(sts3215_system_plugins PRIVATE cxx_std_17)
target_include_directories(sts3215_system_plugins PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(sts3215_system_plugins
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  lifecycle_msgs
)

# Header-only safety/protocol cores exposed via plain C ABI (zero ROS shared-lib
# dependencies) so pytest exercises the exact C++ code via ctypes on fast tier.
add_library(sts3215_safety_ctypes SHARED src/sts3215_safety_ctypes.cpp)
target_compile_features(sts3215_safety_ctypes PRIVATE cxx_std_17)
target_include_directories(sts3215_safety_ctypes PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY urdf/ DESTINATION share/${PROJECT_NAME}/urdf)
install(PROGRAMS scripts/hil_sts3215_smoke.py
  DESTINATION lib/${PROJECT_NAME}
)
install(TARGETS
  sts3215_system_plugins
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS
  sts3215_safety_ctypes
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION lib
)

ament_export_include_directories(include)
ament_export_libraries(sts3215_system_plugins)
pluginlib_export_plugin_description_file(hardware_interface sts3215_system_plugins.xml)

# Workspace colcon build passes -DBUILD_TESTING=OFF globally. Register tests
# unconditionally with explicit enable_testing() (same proven pattern as
# robot_moveit_ros_interfaces) so check_test_integrity.py finds real results.
enable_testing()
find_package(ament_cmake_pytest REQUIRED)
ament_add_pytest_test(test_safety_core_ctypes test/test_safety_core_ctypes.py TIMEOUT 60)
ament_add_pytest_test(test_column_safety_ctypes test/test_column_safety_ctypes.py TIMEOUT 120)
ament_add_pytest_test(test_hil_smoke_dryrun test/test_hil_smoke_dryrun.py TIMEOUT 120)
ament_add_pytest_test(test_ros2_control_launch_fake test/test_ros2_control_launch_fake.py TIMEOUT 300)

ament_package()
