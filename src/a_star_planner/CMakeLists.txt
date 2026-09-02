cmake_minimum_required(VERSION 3.8)
project(a_star_planner)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(costmap_2d REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(planner REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(a_star_planner SHARED
  src/a_star_planner.cpp)
target_include_directories(a_star_planner PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(a_star_planner
  costmap_2d
  geometry_msgs
  nav_msgs
  planner
  pluginlib
  rclcpp
  tf2
  tf2_ros)

pluginlib_export_plugin_description_file(
  planner a_star_planner_plugin.xml)

install(
  TARGETS a_star_planner
  EXPORT export_a_star_planner
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(
  DIRECTORY include/
  DESTINATION include)

ament_export_targets(export_a_star_planner HAS_LIBRARY_TARGET)
ament_export_dependencies(
  costmap_2d
  geometry_msgs
  nav_msgs
  planner
  pluginlib
  rclcpp
  tf2
  tf2_ros)

ament_package()
