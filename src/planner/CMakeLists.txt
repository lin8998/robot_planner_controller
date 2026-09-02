cmake_minimum_required(VERSION 3.8)
project(planner)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(costmap_2d REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)

add_library(planner_server SHARED
  src/planner_server.cpp)
target_include_directories(planner_server PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(planner_server
  costmap_2d
  geometry_msgs
  nav2_msgs
  nav_msgs
  pluginlib
  rclcpp
  rclcpp_action
  tf2
  tf2_geometry_msgs
  tf2_ros
  visualization_msgs)

add_executable(planner_server_node
  src/main.cpp)
target_include_directories(planner_server_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(planner_server_node
  rclcpp)
target_link_libraries(planner_server_node
  planner_server)

install(
  TARGETS planner_server
  EXPORT export_planner
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(
  TARGETS planner_server_node
  DESTINATION lib/${PROJECT_NAME})
install(
  DIRECTORY include/
  DESTINATION include)
ament_export_targets(export_planner HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(
  costmap_2d
  geometry_msgs
  nav2_msgs
  nav_msgs
  pluginlib
  rclcpp
  rclcpp_action
  tf2
  tf2_geometry_msgs
  tf2_ros
  visualization_msgs)

ament_package()
