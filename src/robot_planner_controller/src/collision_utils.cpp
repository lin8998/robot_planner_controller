#include "robot_planner_controller/collision_utils.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>

namespace robot_planner_controller
{

std::vector<double> compute_distance_map_to_obstacle(
  const nav_msgs::msg::OccupancyGrid & map)
{
  const int width = static_cast<int>(map.info.width);
  const int height = static_cast<int>(map.info.height);

  struct NodeDist
  {
    int idx;
    double d;
  };

  struct CompareDist
  {
    bool operator()(const NodeDist & a, const NodeDist & b) const
    {
      return a.d > b.d;
    }
  };

  std::priority_queue<NodeDist, std::vector<NodeDist>, CompareDist> open;
  std::vector<double> dist(width * height, std::numeric_limits<double>::infinity());

  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      const int idx = y * width + x;
      if (map.data[idx] > 50) {
        dist[idx] = 0.0;
        open.push({idx, 0.0});
      }
    }
  }

  const int dirs[8][2] = {
    {1, 0}, {-1, 0}, {0, 1}, {0, -1}, {1, 1}, {1, -1}, {-1, 1}, {-1, -1}
  };

  while (!open.empty()) {
    const NodeDist current = open.top();
    open.pop();

    if (current.d > dist[current.idx]) {
      continue;
    }

    const int x = current.idx % width;
    const int y = current.idx / width;

    for (const auto & d : dirs) {
      const int nx = x + d[0];
      const int ny = y + d[1];

      if (nx < 0 || nx >= width || ny < 0 || ny >= height) {
        continue;
      }

      const int nidx = ny * width + nx;
      const double move_cost = std::sqrt(d[0] * d[0] + d[1] * d[1]);
      const double new_dist = dist[current.idx] + move_cost;

      if (new_dist < dist[nidx]) {
        dist[nidx] = new_dist;
        open.push({nidx, new_dist});
      }
    }
  }

  return dist;
}

nav_msgs::msg::OccupancyGrid compute_inflated_map(
  const nav_msgs::msg::OccupancyGrid & map,
  double robot_radius,
  double safety_margin,
  double inflation_radius,
  double cost_gain)
{
  nav_msgs::msg::OccupancyGrid inflated_map = map;

  const double resolution = map.info.resolution;
  const int width = static_cast<int>(map.info.width);
  const int height = static_cast<int>(map.info.height);
  const int size = width * height;

  const double lethal_grid = (robot_radius + safety_margin) / resolution;
  const double inflation_grid = inflation_radius / resolution;

  for (int i = 0; i < size; ++i) {
    const int x_grid = i % width;
    const int y_grid = i / width;

    if (map.data[i] <= 0) {
      continue;
    }

    for (int dx = -static_cast<int>(inflation_grid); dx <= static_cast<int>(inflation_grid); ++dx) {
      for (int dy = -static_cast<int>(inflation_grid); dy <= static_cast<int>(inflation_grid); ++dy) {
        const int x = x_grid + dx;
        const int y = y_grid + dy;

        if (x < 0 || x >= width || y < 0 || y >= height) {
          continue;
        }

        const int idx = i + dx + dy * width;
        const double grid_dist2 = dx * dx + dy * dy;

        if (grid_dist2 <= lethal_grid * lethal_grid) {
          inflated_map.data[idx] = 100;
        } else if (grid_dist2 <= inflation_grid * inflation_grid) {
          const double distance = std::hypot(dx, dy) * resolution;
          const double distance_from_lethal =
            std::max(0.0, distance - (robot_radius + safety_margin));
          const int8_t cost = static_cast<int8_t>(
            std::clamp(99.0 * std::exp(-cost_gain * distance_from_lethal), 1.0, 99.0));
          inflated_map.data[idx] = std::max(inflated_map.data[idx], cost);
        }
      }
    }
  }

  return inflated_map;
}

CollisionCheckResult check_collision(
  const nav_msgs::msg::OccupancyGrid & inflated_map,
  const std::vector<double> & static_distance_map,
  double robot_x,
  double robot_y,
  double collision_margin,
  double min_obstacle_dist)
{
  CollisionCheckResult result;

  if (inflated_map.data.empty() || static_distance_map.empty()) {
    result.message = "inflated_map_或distance_map_为空,发布零速";
    return result;
  }

  const int width = static_cast<int>(inflated_map.info.width);
  const int height = static_cast<int>(inflated_map.info.height);
  const double resolution = inflated_map.info.resolution;

  const int robot_grid_x = static_cast<int>(
    std::floor((robot_x - inflated_map.info.origin.position.x) / resolution));
  const int robot_grid_y = static_cast<int>(
    std::floor((robot_y - inflated_map.info.origin.position.y) / resolution));

  if (robot_grid_x < 0 || robot_grid_x >= width || robot_grid_y < 0 || robot_grid_y >= height) {
    result.message = "机器人位置转换为栅格坐标越界，发布零速";
    return result;
  }

  const int index = robot_grid_y * width + robot_grid_x;
  if (index >= static_cast<int>(static_distance_map.size())) {
    result.message = "机器人位置转换为栅格坐标越界，发布零速";
    return result;
  }

  result.static_obstacle_distance = static_distance_map[index] * resolution;

  if (result.static_obstacle_distance < collision_margin ||
    min_obstacle_dist < collision_margin)
  {
    result.message = "与障碍间距小于安全距离,发布零速";
    return result;
  }

  result.is_safe = true;
  return result;
}

double min_scan_distance_in_sector(
  const sensor_msgs::msg::LaserScan & scan,
  double left_angle,
  double right_angle)
{
  double min_distance = std::numeric_limits<double>::infinity();

  for (size_t i = 0; i < scan.ranges.size(); ++i) {
    const double angle = scan.angle_min + i * scan.angle_increment;
    if (angle > right_angle && angle < left_angle) {
      continue;
    }

    const double r = scan.ranges[i];
    if (!std::isfinite(r) || r < scan.range_min || r > scan.range_max) {
      continue;
    }

    min_distance = std::min(min_distance, r);
  }

  return min_distance;
}

}  // namespace robot_planner_controller
