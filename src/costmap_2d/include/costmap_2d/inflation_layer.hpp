#ifndef COSTMAP_2D__INFLATION_LAYER_HPP_
#define COSTMAP_2D__INFLATION_LAYER_HPP_

#include "costmap_2d/layer.hpp"
#include <vector>
#include <limits>

namespace costmap_2d
{

// 不维护独立的膨胀历史地图；从已合成障碍源推导代价，并最后写入 master。
class InflationLayer : public Layer
{
public:
  /**
   * 功能：构造膨胀层，距离与代价缓存稍后初始化。
   * 形参：无。
   * 返回值：无（构造函数）。
   */
  InflationLayer() = default;

  /**
   * 功能：请求下一周期全图重建膨胀，不清除障碍源。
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
   * 功能：在 master 尺寸或模型变化后同步本层栅格/缓存，并安排必要重算。
   * 形参：无。
   * 返回值：无（void）。
   */
  void matchSize() override;
  /**
   * 功能：响应机器人轮廓变化；相关图层刷新尺寸或代价缓存。
   * 形参：无。
   * 返回值：无（void）。
   */
  void onFootprintChanged() override;
  /**
   * 功能：保存膨胀前 bounds，按全图重算或前后范围并集扩展膨胀半径。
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
   * 功能：从 master 障碍源按距离传播，只在指定范围写入重新计算的膨胀代价。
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
   * 功能：按格单位距离计算障碍代价：零距离为 254、内切区为 253、外侧指数衰减。
   * 形参：distance：[输入] 到障碍源的欧氏距离，单位格，不是 m。
   * 返回值：字节代价：源点 254、内切区 253、外侧 0..252。
   */
  unsigned char computeCost(double distance) const;

private:
  /**
   * 功能：重建第一象限距离/代价查找表，供膨胀传播按偏移复用。
   * 形参：无。
   * 返回值：无（void）。
   */
  void computeCaches();
  double resolution_{0.0};
  double inscribed_radius_{0.0};
  int cell_radius_{0};
  int cache_length_{0};
  // 以障碍源为原点的第一象限偏移缓存；对称象限通过 abs(dx/dy) 复用。
  std::vector<double> distances_;
  std::vector<unsigned char> costs_;
  // 每次 updateCosts 清空，避免不同源重复结算同一栅格。
  std::vector<bool> seen_;
  bool need_reinflation_{true};
  // 上次“膨胀前”的世界坐标 bounds，不是历史所有范围累积，也不是已扩展的范围。
  double last_min_x_{std::numeric_limits<double>::infinity()};
  double last_min_y_{std::numeric_limits<double>::infinity()};
  double last_max_x_{-std::numeric_limits<double>::infinity()};
  double last_max_y_{-std::numeric_limits<double>::infinity()};
  double inflation_radius_{0.5};
  double cost_scaling_factor_{10.0};
  // 是否允许普通正膨胀代价覆盖 UNKNOWN；false 时仍允许 253/254 覆盖。
  bool inflate_unknown_{false};
  // 是否把 UNKNOWN 本身当作膨胀源，与上面的目标格写入策略是两个独立开关。
  bool inflate_around_unknown_{false};
};

}  // namespace costmap_2d

#endif  // COSTMAP_2D__INFLATION_LAYER_HPP_
