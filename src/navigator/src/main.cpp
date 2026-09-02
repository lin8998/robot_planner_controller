#include <memory>

#include "navigator/navigator.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto navigator = std::make_shared<navigator::Navigator>();
  navigator->initialize();

  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(navigator);
  executor.spin();

  rclcpp::shutdown();
  return 0;
}
