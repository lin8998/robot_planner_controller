cmake_minimum_required(VERSION 3.8)
project(navigator)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(state_machine REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(navigator_server SHARED
  src/navigator.cpp)
target_include_directories(navigator_server PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(navigator_server PUBLIC cxx_std_17)
ament_target_dependencies(navigator_server
  geometry_msgs
  nav2_msgs
  rclcpp
  rclcpp_action
  state_machine
  tf2
  tf2_ros)

add_executable(navigator_node
  src/main.cpp)
target_include_directories(navigator_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(navigator_node
  rclcpp)
target_link_libraries(navigator_node
  navigator_server)

install(
  TARGETS navigator_server
  EXPORT export_navigator
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(
  TARGETS navigator_node
  DESTINATION lib/${PROJECT_NAME})
install(
  DIRECTORY include/
  DESTINATION include)
ament_export_targets(export_navigator HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(
  geometry_msgs
  nav2_msgs
  rclcpp
  rclcpp_action
  state_machine
  tf2
  tf2_ros)

ament_package()
