#ifndef COSTMAP_2D__FOOTPRINT_COLLISION_CHECKER_HPP_
#define COSTMAP_2D__FOOTPRINT_COLLISION_CHECKER_HPP_

#include <memory>
#include <vector>

#include "costmap_2d/costmap_2d.hpp"
#include "geometry_msgs/msg/point.hpp"

namespace costmap_2d
{

using Footprint = std::vector<geometry_msgs::msg::Point>;

/**
 * @brief 在 Costmap2D 上检查机器人 footprint 边界的碰撞代价。
 *
 * @tparam CostmapT Costmap2D 指针类型，支持 Costmap2D * 和
 * std::shared_ptr<Costmap2D>。
 * 不填充扫描多边形内部，也不自动加锁；并发调用应绑定私有地图快照。
 * 此处“世界坐标系”指绑定的 costmap frame，不固定等于 map。
 */
template<typename CostmapT>
class FootprintCollisionChecker
{
public:
  /**
   * 功能：构造轮廓边界检查器；无参构造后须先绑定地图。
   * 形参：无。
   * 返回值：无（构造函数）。
   */
  FootprintCollisionChecker();
  /**
   * 功能：构造轮廓边界检查器；无参构造后须先绑定地图。
   * 形参：costmap：[输入] 待绑定地图指针/共享指针，使用期间须保持有效。
   * 返回值：无（构造函数）。
   */
  explicit FootprintCollisionChecker(CostmapT costmap);

  /**
   * 功能：遍历已变换多边形的闭合边界，求代价；不填充检查内部。
   * 形参：footprint：[输入] 已转换到绑定地图坐标系的多边形顶点。
   * 返回值：边界最大代价；顶点越界返回 254，顶点不足三个返回 -1。
   */
  double footprintCost(const Footprint footprint);

  /**
   * 功能：按给定位姿旋转、平移轮廓，再计算其边界最大代价。
   * 形参：x：[输入] 本地图坐标系中的位置，单位 m。
   *       y：[输入] 本地图坐标系中的位置，单位 m。
   *       theta：[输入] 机器人在目标地图坐标系中的航向，单位 rad。
   *       footprint：[输入] 机器人坐标系下已 padding 的多边形轮廓。
   * 返回值：变换后边界代价；异常约定同 footprintCost。
   */
  double footprintCostAtPose(
    double x,
    double y,
    double theta,
    const Footprint footprint);

  /**
   * 功能：用 Bresenham 遍历包含端点的栅格线，遇到 254 可提前结束；参数顺序为 x0,x1,y0,y1。
   * 形参：x0：[输入] 栅格线起点/终点的对应坐标，单位格；两个端点均参与检查。
   *       x1：[输入] 栅格线终点对应坐标，单位格。
   *       y0：[输入] 栅格线起点/终点的对应坐标，单位格；两个端点均参与检查。
   *       y1：[输入] 栅格线终点对应坐标，单位格。
   * 返回值：边上最大代价或提前检测到的 254。
   */
  double lineCost(int x0, int x1, int y0, int y1) const;
  /**
   * 功能：使用当前绑定地图的原点和分辨率，将世界坐标转换为栅格索引。
   * 形参：wx：[输入] 地图坐标系下的世界 x，单位 m。
   *       wy：[输入] 地图坐标系下的世界 y，单位 m。
   *       mx：[输出] 转换成功时的 x 栅格索引。
   *       my：[输出] 转换成功时的 y 栅格索引。
   * 返回值：在地图内返回 true 并写出索引，否则返回 false。
   */
  bool worldToMap(double wx, double wy, unsigned int & mx, unsigned int & my);
  /**
   * 功能：读取已校验范围内单格的原始代价。
   * 形参：x：[输入] 栅格坐标，单位格，调用者保证索引有效。
   *       y：[输入] 栅格坐标，单位格，调用者保证索引有效。
   * 返回值：该格代价，以 double 返回。
   */
  double pointCost(int x, int y) const;
  /**
   * 功能：绑定或解绑碰撞检查目标，不复制地图内容。
   * 形参：costmap：[输入] 待绑定地图指针/共享指针，使用期间须保持有效。
   * 返回值：无（void）。
   */
  void setCostmap(CostmapT costmap);

  /**
   * 功能：取得当前绑定地图，不隐含加锁或复制；生命周期由原始指针调用者或 shared_ptr 所有者负责。
   * 形参：无。
   * 返回值：地图指针/绑定对象；默认未绑定的检查器可返回空指针。
   */
  CostmapT getCostmap()
  {
    return costmap_;
  }

protected:
  CostmapT costmap_;
};

extern template class FootprintCollisionChecker<Costmap2D *>;
extern template class FootprintCollisionChecker<std::shared_ptr<Costmap2D>>;

}  // namespace costmap_2d

#endif  // COSTMAP_2D__FOOTPRINT_COLLISION_CHECKER_HPP_
