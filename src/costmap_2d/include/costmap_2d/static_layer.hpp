#ifndef COSTMAP_2D__STATIC_LAYER_HPP_
#define COSTMAP_2D__STATIC_LAYER_HPP_

#include <memory>
#include <mutex>
#include <string>

#include "costmap_2d/costmap_2d.hpp"
#include "costmap_2d/layer.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "map_msgs/msg/occupancy_grid_update.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"

namespace costmap_2d
{

// 静态源图与 master 分离保存；固定地图同 frame 采样，rolling 可通过 TF 采样。
class StaticLayer : public Layer
{
public:
  /**
   * 功能：构造静态图层，订阅和源图初始化由 onInitialize 完成。
   * 形参：无。
   * 返回值：无（构造函数）。
   */
  StaticLayer() = default;

  /**
   * 功能：保留静态源图，标记需要重新合成并暂置非 current。
   * 形参：无。
   * 返回值：无（void）。
   */
  void reset() override;
  /**
   * 功能：查询本层是否支持区域清除历史栅格。
   * 形参：无。
   * 返回值：可清除返回 true，否则返回 false。
   */
  bool isClearable() const override;
  /**
   * 功能：保持静态源图几何数据，仅标记下一周期重新采样/合成。
   * 形参：无。
   * 返回值：无（void）。
   */
  void matchSize() override;
  /**
   * 功能：应用完整/增量静态地图、准备采样 TF，并报告本次静态更新范围。
   * 形参：robot_x：[输入] 机器人在本 costmap 坐标系中的 x，单位 m。当前实现不使用该位姿形参。
   *       robot_y：[输入] 机器人在本 costmap 坐标系中的 y，单位 m。当前实现不使用该位姿形参。
   *       robot_yaw：[输入] 机器人在本 costmap 坐标系中的 yaw，单位 rad。当前实现不使用该位姿形参。
   *       min_x：[输入/输出] 世界坐标更新矩形边界，单位 m；保留上游范围并向外扩展。
   *       min_y：[输入/输出] 世界坐标更新矩形边界，单位 m；保留上游范围并向外扩展。
   *       max_x：[输入/输出] 世界坐标更新矩形边界，单位 m；保留上游范围并向外扩展。
   *       max_y：[输入/输出] 世界坐标更新矩形边界，单位 m；保留上游范围并向外扩展。
   * 返回值：无（void）；通过 bounds 指针返回范围。
   */
  void updateBounds(
    double robot_x,
    double robot_y,
    double robot_yaw,
    double * min_x,
    double * min_y,
    double * max_x,
    double * max_y) override;
  /**
   * 功能：在指定半开栅格范围内将本层结果合成到 master。
   * 形参：master_grid：[输入/输出] 待写入的合成主地图；调用者负责持有地图更新锁。
   *       min_i：[输入] 更新矩形栅格边界，下界包含、上界不包含。
   *       min_j：[输入] 更新矩形栅格边界，下界包含、上界不包含。
   *       max_i：[输入] 更新矩形栅格边界，下界包含、上界不包含。
   *       max_j：[输入] 更新矩形栅格边界，下界包含、上界不包含。
   * 返回值：无（void）。
   */
  void updateCosts(
    Costmap2D & master_grid,
    int min_i,
    int min_j,
    int max_i,
    int max_j) override;

protected:
  /**
   * 功能：初始化具体图层的参数、数据结构和所需 ROS 订阅。
   * 形参：无。
   * 返回值：无（void）；由 initialize 调用。
   */
  void onInitialize() override;

protected:
  /**
   * 功能：校验完整静态地图并暂存，等待地图更新线程正式应用。
   * 形参：msg：[输入] 完整静态 OccupancyGrid 地图消息。
   * 返回值：无（void）；非法消息记录日志并忽略。
   */
  void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
  /**
   * 功能：缓存静态地图增量，等待 updateBounds 校验并应用。
   * 形参：msg：[输入] 静态地图矩形增量消息。
   * 返回值：无（void）。
   */
  void incomingUpdate(const map_msgs::msg::OccupancyGridUpdate::SharedPtr msg);
  /**
   * 功能：将 OccupancyGrid 占据编码转换为三值或连续 costmap 代价。
   * 形参：value：[输入] OccupancyGrid 原始占据编码，通常 -1 或 0..100。
   * 返回值：转换后的字节代价：0..254 或 UNKNOWN（255）。
   */
  unsigned char interpretValue(int8_t value) const;

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<map_msgs::msg::OccupancyGridUpdate>::SharedPtr update_sub_;
  // 回调只缓存；持 master 更新锁的 updateBounds 再应用，避免并发 resize。
  nav_msgs::msg::OccupancyGrid::SharedPtr pending_map_;
  std::vector<map_msgs::msg::OccupancyGridUpdate::SharedPtr> pending_updates_;
  // 未膨胀的静态代价源图，reset 不删除此数据，也不允许障碍射线直接修改它。
  Costmap2D static_map_;
  mutable std::mutex map_mutex_;
  std::string map_topic_{"/map"};
  int lethal_threshold_{100};
  bool track_unknown_space_{true};
  bool map_received_{false};
  // 静态源需要重新覆盖完整 master；不等于每次都重新接收 /map。
  bool dirty_{true};
  bool trinary_costmap_{true};
  bool use_maximum_{false};
  bool subscribe_to_updates_{false};
  bool first_map_only_{false};
  int unknown_cost_value_{255};
  std::string map_frame_;
  // 当前周期 master frame → 静态地图 frame，用于 updateCosts 采样。
  geometry_msgs::msg::TransformStamped global_to_map_;
};

}  // namespace costmap_2d

#endif  // COSTMAP_2D__STATIC_LAYER_HPP_
