#include <memory>

#include "planner/planner_server.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto planner_server = std::make_shared<planner::PlannerServer>();
  planner_server->initialize();

  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(planner_server);
  executor.add_node(planner_server->getCostmapROS());
  executor.spin();

  rclcpp::shutdown();
  return 0;
}
