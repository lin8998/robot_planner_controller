#include "costmap_2d/layer.hpp"

namespace costmap_2d
{

/**
 * 功能：先注入父容器、实例名、TF 和 ROS 节点，再调用具体图层初始化以声明参数并建立订阅。
 * 形参：parent：[输入] 所属 LayeredCostmap，生命周期由上层管理。
 *       name：[输入] 节点或图层实例名，用于 ROS 命名与参数前缀。
 *       tf_buffer：[输入] 共享 TF Buffer。
 *       node：[输入] 提供参数、时钟、日志和订阅的 ROS 节点。
 * 返回值：无（void）。
 */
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

/**
 * 功能：读取具体图层维护的有效性快照，不执行新的观测时效检查。
 * 形参：无。
 * 返回值：true 表示当前记录的有效条件满足，false 表示未满足。
 */
bool Layer::isCurrent() const
{
  return current_;
}

/**
 * 功能：查询是否启用图层，供容器决定调用 bounds/costs 及纳入 current 汇总。
 * 形参：无。
 * 返回值：true 表示启用，false 表示禁用。
 */
bool Layer::isEnabled() const
{
  return enabled_;
}

/**
 * 功能：取得图层实例名，它对应 YAML 参数前缀，不一定等于插件类名。
 * 形参：无。
 * 返回值：实例名字符串常量引用。
 */
const std::string & Layer::getName() const
{
  return name_;
}

/**
 * 功能：构造如 obstacle_layer.marking 的带实例前缀参数名，隔离各插件实例的配置。
 * 形参：parameter_name：[输入] 不含图层前缀的参数短名。
 * 返回值：形如 obstacle_layer.marking 的字符串。
 */
std::string Layer::getFullName(const std::string & parameter_name) const
{
  return name_ + "." + parameter_name;
}

}  // namespace costmap_2d
