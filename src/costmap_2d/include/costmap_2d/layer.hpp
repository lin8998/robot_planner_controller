#ifndef COSTMAP_2D__LAYER_HPP_
#define COSTMAP_2D__LAYER_HPP_

#include <memory>
#include <atomic>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"

namespace costmap_2d
{

class Costmap2D;
class LayeredCostmap;

/**
 * @brief 所有代价地图图层插件的统一接口。
 */
class Layer
{
public:
  /**
   * 功能：构造图层接口对象，具体资源由 initialize 初始化。
   * 形参：无。
   * 返回值：无（构造函数）。
   */
  Layer() = default;
  /**
   * 功能：通过虚析构接口释放图层对象。
   * 形参：无。
   * 返回值：无（析构函数）。
   */
  virtual ~Layer() = default;

  /**
   * 功能：注入父容器、名称、TF 和 ROS 节点，然后调用具体图层初始化。
   * 形参：parent：[输入] 所属 LayeredCostmap，生命周期由上层管理。
   *       name：[输入] 节点或图层实例名，用于 ROS 命名与参数前缀。
   *       tf_buffer：[输入] 共享 TF Buffer。
   *       node：[输入] 提供参数、时钟、日志和订阅的 ROS 节点。
   * 返回值：无（void）。
   */
  void initialize(
    LayeredCostmap * parent,
    const std::string & name,
    const std::shared_ptr<tf2_ros::Buffer> & tf_buffer,
    rclcpp::Node * node);

  /**
   * 功能：执行图层清图/失效操作：静态层保留源图，障碍层重置历史，膨胀层请求重新推导。
   * 形参：无。
   * 返回值：无（void）。
   */
  virtual void reset() = 0;
  /**
   * 功能：查询本层是否允许清图服务按区域清除历史栅格。
   * 形参：无。
   * 返回值：可清除返回 true，否则返回 false。
   */
  virtual bool isClearable() const = 0;
  /**
   * 功能：默认空回调；需要同步独立栅格或尺寸缓存的派生类自行重写。
   * 形参：无。
   * 返回值：无（void）。
   */
  virtual void matchSize() {}
  /**
   * 功能：默认空的轮廓变化回调；依赖 footprint 的派生类重写以刷新相关缓存。
   * 形参：无。
   * 返回值：无（void）。
   */
  virtual void onFootprintChanged() {}

  /**
   * 功能：更新第一阶段：消费输入并更新本层内部数据，只向外扩展传入的世界坐标更新范围。
   * 形参：robot_x：[输入] 机器人在本 costmap 坐标系中的 x，单位 m。
   *       robot_y：[输入] 机器人在本 costmap 坐标系中的 y，单位 m。
   *       robot_yaw：[输入] 机器人在本 costmap 坐标系中的 yaw，单位 rad。
   *       min_x：[输入/输出] 世界坐标更新矩形边界，单位 m；保留上游范围并向外扩展。
   *       min_y：[输入/输出] 世界坐标更新矩形边界，单位 m；保留上游范围并向外扩展。
   *       max_x：[输入/输出] 世界坐标更新矩形边界，单位 m；保留上游范围并向外扩展。
   *       max_y：[输入/输出] 世界坐标更新矩形边界，单位 m；保留上游范围并向外扩展。
   * 返回值：无（void）；通过 bounds 指针返回范围。
   */
  virtual void updateBounds(
    double robot_x,
    double robot_y,
    double robot_yaw,
    double * min_x,
    double * min_y,
    double * max_x,
    double * max_y) = 0;

  /**
   * 功能：更新第二阶段：在 master 指定范围已重置后，按插件顺序合成半开区间 [min_i,max_i)×[min_j,max_j)。
   * 形参：master_grid：[输入/输出] 待写入的合成主地图；调用者负责持有地图更新锁。
   *       min_i：[输入] 更新矩形栅格边界，下界包含、上界不包含。
   *       min_j：[输入] 更新矩形栅格边界，下界包含、上界不包含。
   *       max_i：[输入] 更新矩形栅格边界，下界包含、上界不包含。
   *       max_j：[输入] 更新矩形栅格边界，下界包含、上界不包含。
   * 返回值：无（void）。
   */
  virtual void updateCosts(
    Costmap2D & master_grid,
    int min_i,
    int min_j,
    int max_i,
    int max_j) = 0;

  /**
   * 功能：读取上一次维护的有效性状态，不在 getter 中重新计算观测 age。
   * 形参：无。
   * 返回值：true 表示当前记录的有效条件满足，false 表示未满足。
   */
  bool isCurrent() const;
  /**
   * 功能：查询图层是否参与 bounds、合成和有效性汇总。
   * 形参：无。
   * 返回值：true 表示启用，false 表示禁用。
   */
  bool isEnabled() const;
  /**
   * 功能：取得图层实例名称。
   * 形参：无。
   * 返回值：实例名字符串常量引用。
   */
  const std::string & getName() const;

protected:
  /**
   * 功能：初始化具体图层的参数、数据结构和所需 ROS 订阅。
   * 形参：无。
   * 返回值：无（void）；由 initialize 调用。
   */
  virtual void onInitialize() = 0;
  /**
   * 功能：构造带图层实例前缀的 ROS 参数名。
   * 形参：parameter_name：[输入] 不含图层前缀的参数短名。
   * 返回值：形如 obstacle_layer.marking 的字符串。
   */
  std::string getFullName(const std::string & parameter_name) const;

  LayeredCostmap * layered_costmap_{nullptr};
  std::string name_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  rclcpp::Node * node_{nullptr};
  rclcpp::Logger logger_{rclcpp::get_logger("costmap_2d")};
  // 只描述本层输入/处理是否有效，不是定位质量或障碍历史是否真实的证明。
  std::atomic_bool current_{false};
  bool enabled_{true};
};

}  // namespace costmap_2d

#endif  // COSTMAP_2D__LAYER_HPP_
