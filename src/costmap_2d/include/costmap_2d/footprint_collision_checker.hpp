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
 */
template<typename CostmapT>
class FootprintCollisionChecker
{
public:
  FootprintCollisionChecker();
  explicit FootprintCollisionChecker(CostmapT costmap);

  /**
   * @brief 计算已经转换到世界坐标系的 footprint 边界最大代价。
   *
   * @param footprint 世界坐标系下的机器人多边形顶点。
   * @return double 边界最大代价；任一顶点越界时返回 LETHAL_OBSTACLE；
   * 顶点少于三个时返回 -1.0。
   */
  double footprintCost(const Footprint footprint);

  /**
   * @brief 将机器人坐标系 footprint 变换到指定二维位姿后计算边界代价。
   *
   * @param x 机器人世界坐标 x。
   * @param y 机器人世界坐标 y。
   * @param theta 机器人世界坐标航向角。
   * @param footprint 机器人坐标系下的 footprint。
   * @return double 变换后 footprint 的边界最大代价。
   */
  double footprintCostAtPose(
    double x,
    double y,
    double theta,
    const Footprint footprint);

  double lineCost(int x0, int x1, int y0, int y1) const;
  bool worldToMap(double wx, double wy, unsigned int & mx, unsigned int & my);
  double pointCost(int x, int y) const;
  void setCostmap(CostmapT costmap);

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
