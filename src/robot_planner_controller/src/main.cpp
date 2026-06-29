#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "robot_planner_controller/controller_node.hpp"
#include <atomic>
#include <csignal>
#include <thread>
#include <chrono>

std::atomic_bool stop_requested{false};

void sigint_handler(int)
{
  stop_requested = true;
}

using robot_planner_controller::ControllerNode;

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto controller_node = std::make_shared<ControllerNode>();

  std::signal(SIGINT, sigint_handler);

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(controller_node);

  while (rclcpp::ok() && !stop_requested) {
    exec.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  for (int i = 0; i < 5; ++i) {
    controller_node->publish_zero_cmd();
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }

  //rclcpp::spin(node);

  rclcpp::shutdown();
  return 0;
}
