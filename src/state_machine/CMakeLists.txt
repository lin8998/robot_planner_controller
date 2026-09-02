cmake_minimum_required(VERSION 3.8)
project(state_machine)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(state_machine_core SHARED
  src/state_ports.cpp
  src/state_machine.cpp)
target_include_directories(state_machine_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(state_machine_core PUBLIC cxx_std_17)
ament_target_dependencies(state_machine_core
  geometry_msgs
  nav_msgs
  pluginlib
  rclcpp)

add_library(state_plugins SHARED
  plugins/idle_state.cpp
  plugins/planning_state.cpp
  plugins/follow_path_state.cpp)
target_sources(state_plugins PRIVATE plugins/localization_recovery_state.cpp)
target_include_directories(state_plugins PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(state_plugins PUBLIC cxx_std_17)
ament_target_dependencies(state_plugins
  geometry_msgs
  nav2_msgs
  nav_msgs
  pluginlib
  rclcpp
  rclcpp_action)
ament_target_dependencies(state_plugins sensor_msgs std_msgs tf2 tf2_geometry_msgs tf2_ros)
target_link_libraries(state_plugins
  state_machine_core)

pluginlib_export_plugin_description_file(
  state_machine state_plugins.xml)

install(
  TARGETS state_machine_core state_plugins
  EXPORT export_state_machine
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(
  DIRECTORY include/
  DESTINATION include)

ament_export_targets(export_state_machine HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(
  geometry_msgs
  nav2_msgs
  nav_msgs
  pluginlib
  rclcpp
  rclcpp_action)
ament_export_dependencies(sensor_msgs std_msgs tf2 tf2_geometry_msgs tf2_ros)

ament_package()
