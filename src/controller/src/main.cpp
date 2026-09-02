#include <memory>

#include "controller/controller_server.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto controller_server = std::make_shared<controller::ControllerServer>();
  controller_server->initialize();

  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(controller_server);
  executor.add_node(controller_server->getCostmapROS());
  executor.spin();

  rclcpp::shutdown();
  return 0;
}
