#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "robot_planner_controller/controller_node.hpp"
#include <atomic>
#include <csignal>
#include <thread>
#include <chrono>

std::atomic_bool stop_requested{false};

/**
 * @brief 捕获 Ctrl+C 信号，通知主循环退出。
 *
 * @param signal_number 信号编号，本函数不需要使用具体数值。
 * @return 无。
 */
void sigint_handler(int signal_number)
{
  (void)signal_number;
  stop_requested = true;
}

using robot_planner_controller::ControllerNode;

/**
 * @brief 初始化 ROS2 控制节点，并在退出前多次发布零速确保机器人停车。
 *
 * @param argc 命令行参数数量。
 * @param argv 命令行参数数组。
 * @return int 程序退出码，0 表示正常退出。
 */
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

  // 退出前连续发送几帧零速，降低最后一帧速度命令丢失导致机器人继续运动的风险。
  for (int i = 0; i < 5; ++i) {
    controller_node->publish_zero_cmd();
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }

  //rclcpp::spin(node);

  rclcpp::shutdown();
  return 0;
}
