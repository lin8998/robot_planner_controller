#include "costmap_2d/layer.hpp"

namespace costmap_2d
{

void Layer::initialize(
  LayeredCostmap * parent,
  const std::string & name,
  const std::shared_ptr<tf2_ros::Buffer> & tf_buffer,
  rclcpp::Node * node)
{
  layered_costmap_ = parent;
  name_ = name;
  tf_buffer_ = tf_buffer;
  node_ = node;
  logger_ = node_->get_logger();
  onInitialize();
}

bool Layer::isCurrent() const
{
  return current_;
}

bool Layer::isEnabled() const
{
  return enabled_;
}

const std::string & Layer::getName() const
{
  return name_;
}

std::string Layer::getFullName(const std::string & parameter_name) const
{
  return name_ + "." + parameter_name;
}

}  // namespace costmap_2d
