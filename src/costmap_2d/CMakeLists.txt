cmake_minimum_required(VERSION 3.8)
project(costmap_2d)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(laser_geometry REQUIRED)
find_package(message_filters REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(map_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(costmap_2d_core SHARED
  src/costmap_2d.cpp
  src/costmap_layer.cpp
  src/footprint_collision_checker.cpp
  src/layer.cpp
  src/layered_costmap.cpp
  src/costmap_2d_ros.cpp)
target_include_directories(costmap_2d_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(costmap_2d_core
  geometry_msgs
  laser_geometry
  message_filters
  nav_msgs
  nav2_msgs
  nav2_costmap_2d
  map_msgs
  pluginlib
  rclcpp
  tf2
  tf2_geometry_msgs
  tf2_ros)

add_library(costmap_2d_plugins SHARED
  plugins/static_layer.cpp
  plugins/obstacle_layer.cpp
  plugins/inflation_layer.cpp)
target_include_directories(costmap_2d_plugins PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(costmap_2d_plugins
  nav2_costmap_2d
  map_msgs
  geometry_msgs
  laser_geometry
  message_filters
  nav_msgs
  pluginlib
  rclcpp
  sensor_msgs
  tf2
  tf2_geometry_msgs
  tf2_ros)
target_link_libraries(costmap_2d_plugins costmap_2d_core)

add_executable(costmap_2d_node src/main.cpp)
target_include_directories(costmap_2d_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(costmap_2d_node rclcpp)
target_link_libraries(costmap_2d_node costmap_2d_core)

pluginlib_export_plugin_description_file(costmap_2d costmap_plugins.xml)

install(
  TARGETS costmap_2d_core costmap_2d_plugins
  EXPORT export_costmap_2d
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(
  TARGETS costmap_2d_node
  DESTINATION lib/${PROJECT_NAME})
install(
  DIRECTORY include/
  DESTINATION include)
ament_export_targets(export_costmap_2d HAS_LIBRARY_TARGET)
ament_export_dependencies(
  nav2_costmap_2d
  map_msgs
  geometry_msgs
  laser_geometry
  message_filters
  nav_msgs
  nav2_msgs
  pluginlib
  rclcpp
  sensor_msgs
  tf2
  tf2_geometry_msgs
  tf2_ros)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_layered_costmap test/test_layered_costmap.cpp)
  target_compile_definitions(test_layered_costmap PRIVATE
    TEST_PARAMS_FILE="${CMAKE_CURRENT_SOURCE_DIR}/../bringup/params/navigator.yaml")
  target_link_libraries(test_layered_costmap costmap_2d_core costmap_2d_plugins)
  ament_target_dependencies(test_layered_costmap rclcpp sensor_msgs nav2_costmap_2d)
endif()

ament_package()
