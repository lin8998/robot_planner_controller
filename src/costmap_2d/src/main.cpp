#include <memory>

#include "costmap_2d/costmap_2d_ros.hpp"
#include "rclcpp/rclcpp.hpp"

/**
 * 功能：独立调试入口：同一进程启动 global/local costmap 并运行 ROS 执行器；导航服务器也可直接内嵌 Costmap2DROS 类。
 * 形参：argc：[输入] 命令行参数数量。
 *       argv：[输入] 命令行参数数组。
 * 返回值：正常退出返回 0。
 */
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  const rclcpp::NodeOptions options;
  auto global_costmap =
    std::make_shared<costmap_2d::Costmap2DROS>("global_costmap", options);
  auto local_costmap =
    std::make_shared<costmap_2d::Costmap2DROS>("local_costmap", options);

  // 两个节点交给执行器调度；具体回调并发仍受各自 callback group 约束。
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(global_costmap);
  executor.add_node(local_costmap);
  executor.spin();

  // spin 因退出信号结束后关闭 ROS 上下文，节点资源随局部对象析构释放。
  rclcpp::shutdown();
  return 0;
}
