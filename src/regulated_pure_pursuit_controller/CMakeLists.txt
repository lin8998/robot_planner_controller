cmake_minimum_required(VERSION 3.8)
project(regulated_pure_pursuit_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(controller REQUIRED)
find_package(costmap_2d REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)

add_library(regulated_pure_pursuit_controller SHARED
  src/regulated_pure_pursuit_controller.cpp
  src/path_tracking_utils.cpp
  src/pure_pursuit_utils.cpp)
target_include_directories(regulated_pure_pursuit_controller PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(regulated_pure_pursuit_controller
  controller
  costmap_2d
  geometry_msgs
  nav_msgs
  pluginlib
  rclcpp
  tf2
  tf2_geometry_msgs
  tf2_ros
  visualization_msgs)

pluginlib_export_plugin_description_file(
  controller regulated_pure_pursuit_controller_plugin.xml)

install(
  TARGETS regulated_pure_pursuit_controller
  EXPORT export_regulated_pure_pursuit_controller
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(
  DIRECTORY include/
  DESTINATION include)

ament_export_targets(export_regulated_pure_pursuit_controller HAS_LIBRARY_TARGET)
ament_export_dependencies(
  controller
  costmap_2d
  geometry_msgs
  nav_msgs
  pluginlib
  rclcpp
  tf2
  tf2_geometry_msgs
  tf2_ros
  visualization_msgs)

ament_package()
