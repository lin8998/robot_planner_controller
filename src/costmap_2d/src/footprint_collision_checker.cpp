#include "costmap_2d/footprint_collision_checker.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <utility>

#include "costmap_2d/cost_values.hpp"

namespace costmap_2d
{

template<typename CostmapT>
FootprintCollisionChecker<CostmapT>::FootprintCollisionChecker()
: costmap_(nullptr)
{
}

template<typename CostmapT>
FootprintCollisionChecker<CostmapT>::FootprintCollisionChecker(CostmapT costmap)
: costmap_(std::move(costmap))
{
}

template<typename CostmapT>
double FootprintCollisionChecker<CostmapT>::footprintCost(const Footprint footprint)
{
  if (footprint.size() < 3) {
    return -1.0;
  }

  unsigned int first_x = 0;
  unsigned int first_y = 0;
  if (!worldToMap(footprint.front().x, footprint.front().y, first_x, first_y)) {
    return LETHAL_OBSTACLE;
  }

  unsigned int previous_x = first_x;
  unsigned int previous_y = first_y;
  double footprint_cost = 0.0;
  for (size_t index = 1; index < footprint.size(); ++index) {
    unsigned int current_x = 0;
    unsigned int current_y = 0;
    if (!worldToMap(footprint[index].x, footprint[index].y, current_x, current_y)) {
      return LETHAL_OBSTACLE;
    }

    footprint_cost = std::max(
      footprint_cost,
      lineCost(previous_x, current_x, previous_y, current_y));
    previous_x = current_x;
    previous_y = current_y;
  }

  return std::max(
    footprint_cost,
    lineCost(previous_x, first_x, previous_y, first_y));
}

template<typename CostmapT>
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
double FootprintCollisionChecker<CostmapT>::lineCost(
  int x0,
  int x1,
  int y0,
  int y1) const
{
  const int dx = std::abs(x1 - x0);
  const int step_x = x0 < x1 ? 1 : -1;
  const int dy = -std::abs(y1 - y0);
  const int step_y = y0 < y1 ? 1 : -1;
  int error = dx + dy;
  double line_cost = 0.0;

  while (true) {
    const double point_cost = pointCost(x0, y0);
    if (point_cost == LETHAL_OBSTACLE) {
      return point_cost;
    }
    line_cost = std::max(line_cost, point_cost);

    if (x0 == x1 && y0 == y1) {
      break;
    }

    const int doubled_error = 2 * error;
    if (doubled_error >= dy) {
      error += dy;
      x0 += step_x;
    }
    if (doubled_error <= dx) {
      error += dx;
      y0 += step_y;
    }
  }

  return line_cost;
}

template<typename CostmapT>
bool FootprintCollisionChecker<CostmapT>::worldToMap(
  double wx,
  double wy,
  unsigned int & mx,
  unsigned int & my)
{
  return costmap_->worldToMap(wx, wy, mx, my);
}

template<typename CostmapT>
double FootprintCollisionChecker<CostmapT>::pointCost(int x, int y) const
{
  return costmap_->getCost(
    static_cast<unsigned int>(x),
    static_cast<unsigned int>(y));
}

template<typename CostmapT>
void FootprintCollisionChecker<CostmapT>::setCostmap(CostmapT costmap)
{
  costmap_ = std::move(costmap);
}

template class FootprintCollisionChecker<Costmap2D *>;
template class FootprintCollisionChecker<std::shared_ptr<Costmap2D>>;

}  // namespace costmap_2d
