#include "costmap_2d/footprint_collision_checker.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <utility>

#include "costmap_2d/cost_values.hpp"

namespace costmap_2d
{

template<typename CostmapT>
/**
 * 功能：构造未绑定地图的轮廓检查器，执行查询前须先调用 setCostmap。
 * 形参：无。
 * 返回值：无（构造函数）。
 */
FootprintCollisionChecker<CostmapT>::FootprintCollisionChecker()
: costmap_(nullptr)
{
}

template<typename CostmapT>
/**
 * 功能：构造并绑定实时地图或私有快照的轮廓检查器；检查器不管理地图更新锁。
 * 形参：costmap：[输入] 待绑定地图指针/共享指针，使用期间须保持有效。
 * 返回值：无（构造函数）。
 */
FootprintCollisionChecker<CostmapT>::FootprintCollisionChecker(CostmapT costmap)
: costmap_(std::move(costmap))
{
}

template<typename CostmapT>
/**
 * 功能：遍历多边形各条闭合边求代价，不填充扫描内部；完全处于内部且未触及边界的小障碍可能漏检。
 * 形参：footprint：[输入] 已转换到绑定地图坐标系的多边形顶点。
 * 返回值：边界最大代价；顶点越界返回 254，顶点不足三个返回 -1。
 */
double FootprintCollisionChecker<CostmapT>::footprintCost(const Footprint footprint)
{
  // 顶点不足时返回负值，让上层把非法轮廓与正常非负代价区分。
  if (footprint.size() < 3) {
    return -1.0;
  }

  unsigned int first_x = 0;
  unsigned int first_y = 0;
  // 任一顶点越出地图按致命碰撞处理，不能将未覆盖区域当作安全。
  if (!worldToMap(footprint.front().x, footprint.front().y, first_x, first_y)) {
    return LETHAL_OBSTACLE;
  }

  unsigned int previous_x = first_x;
  unsigned int previous_y = first_y;
  double footprint_cost = 0.0;
  for (size_t index = 1; index < footprint.size(); ++index) {
    unsigned int current_x = 0;
    unsigned int current_y = 0;
    // 后续顶点也必须全部可落格，才能对相邻边执行安全的索引遍历。
    if (!worldToMap(footprint[index].x, footprint[index].y, current_x, current_y)) {
      return LETHAL_OBSTACLE;
    }

    footprint_cost = std::max(
      footprint_cost,
      lineCost(previous_x, current_x, previous_y, current_y));
    previous_x = current_x;
    previous_y = current_y;
  }

  // 补上最后顶点到首顶点的闭合边，不能遗漏车身的一侧。
  return std::max(
    footprint_cost,
    lineCost(previous_x, first_x, previous_y, first_y));
}

template<typename CostmapT>
/**
 * 功能：将已 padding 轮廓按给定位姿旋转、平移后求边界代价，不重复 padding 或膨胀；RPP 用 254 判碰撞，不因边界碰到 253 就停车。
 * 形参：x：[输入] 本地图坐标系中的位置，单位 m。
 *       y：[输入] 本地图坐标系中的位置，单位 m。
 *       theta：[输入] 机器人在目标地图坐标系中的航向，单位 rad。
 *       footprint：[输入] 机器人坐标系下已 padding 的多边形轮廓。
 * 返回值：变换后边界代价；异常约定同 footprintCost。
 */
double FootprintCollisionChecker<CostmapT>::footprintCostAtPose(
  double x,
  double y,
  double theta,
  const Footprint footprint)
{
  const double cos_theta = std::cos(theta);
  const double sin_theta = std::sin(theta);
  Footprint oriented_footprint;
  oriented_footprint.reserve(footprint.size());

  for (const auto & point : footprint) {
    geometry_msgs::msg::Point oriented_point;
    oriented_point.x = x + point.x * cos_theta - point.y * sin_theta;
    oriented_point.y = y + point.x * sin_theta + point.y * cos_theta;
    oriented_point.z = point.z;
    oriented_footprint.push_back(oriented_point);
  }

  return footprintCost(oriented_footprint);
}

template<typename CostmapT>
/**
 * 功能：用 Bresenham 遍历包含端点的栅格线并求代价，遇到 254 可提前结束，不做世界坐标插值。
 * 形参：x0：[输入] 栅格线起点/终点的对应坐标，单位格；两个端点均参与检查。
 *       x1：[输入] 栅格线终点对应坐标，单位格。
 *       y0：[输入] 栅格线起点/终点的对应坐标，单位格；两个端点均参与检查。
 *       y1：[输入] 栅格线终点对应坐标，单位格。
 * 返回值：边上最大代价或提前检测到的 254。
 */
double FootprintCollisionChecker<CostmapT>::lineCost(
  int x0,
  int x1,
  int y0,
  int y1) const
{
  const int dx = std::abs(x1 - x0);
  // 根据终点方向选择步进符号；垂直/水平线由误差条件控制对应轴是否真正移动。
  const int step_x = x0 < x1 ? 1 : -1;
  const int dy = -std::abs(y1 - y0);
  const int step_y = y0 < y1 ? 1 : -1;
  int error = dx + dy;
  double line_cost = 0.0;

  while (true) {
    const double point_cost = pointCost(x0, y0);
    // 发现 254 已足够判碰撞，可提前结束此边；255 等其他值由 Max 返回给上层。
    if (point_cost == LETHAL_OBSTACLE) {
      return point_cost;
    }
    line_cost = std::max(line_cost, point_cost);

    // 终点已经检查完成，结束遍历；起终点重合时也只检查一次。
    if (x0 == x1 && y0 == y1) {
      break;
    }

    // 两轴判断必须基于同一次误差快照；允许同一步同时移动 x/y。
    const int doubled_error = 2 * error;
    // 误差满足条件时沿 x 方向推进一格。
    if (doubled_error >= dy) {
      error += dy;
      x0 += step_x;
    }
    // 误差满足条件时沿 y 方向推进一格，不与 x 分支互斥。
    if (doubled_error <= dx) {
      error += dx;
      y0 += step_y;
    }
  }

  return line_cost;
}

template<typename CostmapT>
/**
 * 功能：转发绑定地图的世界坐标到栅格转换，使用该地图或快照的原点与分辨率。
 * 形参：wx：[输入] 地图坐标系下的世界 x，单位 m。
 *       wy：[输入] 地图坐标系下的世界 y，单位 m。
 *       mx：[输出] 转换成功时的 x 栅格索引。
 *       my：[输出] 转换成功时的 y 栅格索引。
 * 返回值：在地图内返回 true 并写出索引，否则返回 false。
 */
bool FootprintCollisionChecker<CostmapT>::worldToMap(
  double wx,
  double wy,
  unsigned int & mx,
  unsigned int & my)
{
  return costmap_->worldToMap(wx, wy, mx, my);
}

template<typename CostmapT>
/**
 * 功能：读取单格原始代价；调用路径须先通过顶点和直线边界确保索引有效。
 * 形参：x：[输入] 栅格坐标，单位格，调用者保证索引有效。
 *       y：[输入] 栅格坐标，单位格，调用者保证索引有效。
 * 返回值：该格代价，以 double 返回。
 */
double FootprintCollisionChecker<CostmapT>::pointCost(int x, int y) const
{
  return costmap_->getCost(
    static_cast<unsigned int>(x),
    static_cast<unsigned int>(y));
}

template<typename CostmapT>
/**
 * 功能：绑定或解绑碰撞检查目标，不复制内容；典型用法是绑定控制器私有快照对象并每周期刷新其内容。
 * 形参：costmap：[输入] 待绑定地图指针/共享指针，使用期间须保持有效。
 * 返回值：无（void）。
 */
void FootprintCollisionChecker<CostmapT>::setCostmap(CostmapT costmap)
{
  costmap_ = std::move(costmap);
}

template class FootprintCollisionChecker<Costmap2D *>;
template class FootprintCollisionChecker<std::shared_ptr<Costmap2D>>;

}  // namespace costmap_2d
