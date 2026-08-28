cmake_minimum_required(VERSION 3.8)
project(robot_planner_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

# Create executable
add_executable(robot_planner_controller_node
  src/main.cpp
  src/controller_node.cpp
  src/a_star_planner.cpp
  src/path_tracking_utils.cpp
  src/collision_utils.cpp
  src/pure_pursuit_controller.cpp)
target_include_directories(robot_planner_controller_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

ament_target_dependencies(robot_planner_controller_node
  rclcpp
  nav_msgs
  geometry_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  visualization_msgs
  std_msgs
  sensor_msgs)

target_link_libraries(robot_planner_controller_node
  yaml-cpp)

install(TARGETS robot_planner_controller_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/
  DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_path_tracking_utils
    test/test_path_tracking_utils.cpp
    src/path_tracking_utils.cpp
  )
  target_include_directories(test_path_tracking_utils PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
  ament_target_dependencies(test_path_tracking_utils
    geometry_msgs
  )

  ament_add_gtest(test_a_star_planner
    test/test_a_star_planner.cpp
    src/a_star_planner.cpp
  )

  target_include_directories(test_a_star_planner PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)

  ament_target_dependencies(test_a_star_planner
    nav_msgs
    geometry_msgs
  )

  ament_add_gtest(test_pure_pursuit_controller
    test/test_pure_pursuit_controller.cpp
    src/pure_pursuit_controller.cpp
  )

  target_include_directories(test_pure_pursuit_controller PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)

  ament_target_dependencies(test_pure_pursuit_controller
    geometry_msgs
  )

  ament_add_gtest(test_collision_utils
    test/test_collision_utils.cpp
    src/collision_utils.cpp
  )

  target_include_directories(test_collision_utils PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)

  ament_target_dependencies(test_collision_utils
    nav_msgs
    sensor_msgs
  )

  ament_add_gtest(test_controller_node
    test/test_controller_node.cpp
    src/controller_node.cpp
    src/a_star_planner.cpp
    src/path_tracking_utils.cpp
    src/collision_utils.cpp
    src/pure_pursuit_controller.cpp
  )

  target_include_directories(test_controller_node PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)

  ament_target_dependencies(test_controller_node
    rclcpp
    nav_msgs
    geometry_msgs
    tf2
    tf2_ros
    tf2_geometry_msgs
    visualization_msgs
    std_msgs
    sensor_msgs
  )

  target_link_libraries(test_controller_node
    yaml-cpp)

endif()

ament_package()
