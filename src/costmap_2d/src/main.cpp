#include <memory>

#include "costmap_2d/costmap_2d_ros.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  const rclcpp::NodeOptions options;
  auto global_costmap =
    std::make_shared<costmap_2d::Costmap2DROS>("global_costmap", options);
  auto local_costmap =
    std::make_shared<costmap_2d::Costmap2DROS>("local_costmap", options);

  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(global_costmap);
  executor.add_node(local_costmap);
  executor.spin();

  rclcpp::shutdown();
  return 0;
}
