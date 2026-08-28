#include "robot_planner_controller/collision_utils.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>

namespace robot_planner_controller
{

namespace
{

bool is_static_obstacle_or_unknown(int8_t value)
{
  return value > 50 || value == -1;
}

}  // namespace

/**
 * @brief 使用多源 Dijkstra/Brushfire 方法计算每个栅格到最近静态障碍物的距离。
 *
 * @param map 原始静态占据栅格地图，data > 50 或 data == -1 视为静态风险。
 * @return std::vector<double> 每个栅格到最近障碍的距离，单位为栅格数。
 */
std::vector<double> compute_distance_map_to_obstacle(
  const nav_msgs::msg::OccupancyGrid & map)
{
  const int width = static_cast<int>(map.info.width);
  const int height = static_cast<int>(map.info.height);
  const int size = width * height;

  if (width <= 0 || height <= 0 ||
    map.data.size() != static_cast<size_t>(size))
  {
    return {};
  }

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
  std::vector<double> dist(size, std::numeric_limits<double>::infinity());

  // 所有静态障碍栅格作为多源 Dijkstra 的起点，距离初始化为 0。
  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      const int idx = y * width + x;
      if (is_static_obstacle_or_unknown(map.data[idx])) {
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

    // 如果该节点已经被更短路径更新过，当前弹出的旧记录直接丢弃。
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

      // 用 8 邻接距离更新最近障碍距离，斜向移动代价为 sqrt(2)。
      if (new_dist < dist[nidx]) {
        dist[nidx] = new_dist;
        open.push({nidx, new_dist});
      }
    }
  }

  return dist;
}

/**
 * @brief 根据机器人外切圆半径和安全距离生成膨胀代价地图。
 *
 * @param map 原始占据栅格地图。
 * @param robot_radius 机器人外切圆半径，单位 m。
 * @param safety_margin 额外安全距离，单位 m。
 * @param inflation_radius 代价衰减膨胀半径，单位 m。
 * @param cost_gain 衰减代价增益，越大代价下降越快。
 * @return nav_msgs::msg::OccupancyGrid 膨胀后的占据/代价地图。
 */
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

  if (width <= 0 || height <= 0 || resolution <= 0.0 ||
    map.data.size() != static_cast<size_t>(size))
  {
    return inflated_map;
  }

  const double lethal_grid = (robot_radius + safety_margin) / resolution;
  const double inflation_grid = inflation_radius / resolution;

  for (int i = 0; i < size; ++i) {
    const int x_grid = i % width;
    const int y_grid = i / width;

    if (!is_static_obstacle_or_unknown(map.data[i])) {
      continue;
    }

    // 对每个障碍栅格向周围扩散代价：外切圆范围内为不可通行，外侧为衰减代价。
    for (int dx = -static_cast<int>(inflation_grid); dx <= static_cast<int>(inflation_grid); ++dx) {
      for (int dy = -static_cast<int>(inflation_grid); dy <= static_cast<int>(inflation_grid); ++dy) {
        const int x = x_grid + dx;
        const int y = y_grid + dy;

        if (x < 0 || x >= width || y < 0 || y >= height) {
          continue;
        }

        const int idx = i + dx + dy * width;
        const double grid_dist2 = dx * dx + dy * dy;

        // robot_radius + safety_margin 内设置为 100，A* 会把它当作障碍跳过。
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

/**
 * @brief 检查机器人当前位置是否满足静态障碍安全距离。
 *
 * @param inflated_map 膨胀地图，用于坐标和尺寸信息。
 * @param static_distance_map 原始静态障碍距离地图，单位为栅格数。
 * @param robot_x 机器人 x 坐标，单位 m。
 * @param robot_y 机器人 y 坐标，单位 m。
 * @param static_collision_margin 静态障碍安全距离阈值，单位 m。
 * @param dynamic_collision_margin 动态障碍安全距离阈值，当前函数未使用。
 * @param min_dynamic_obstacle_dist 最近动态障碍距离，当前函数未使用。
 * @return CollisionCheckResult 碰撞检查结果，包含是否安全、最近静态障碍距离和提示信息。
 */
CollisionCheckResult check_collision(
  const nav_msgs::msg::OccupancyGrid & inflated_map,
  const std::vector<double> & static_distance_map,
  double robot_x,
  double robot_y,
  double static_collision_margin,
  double dynamic_collision_margin,
  double min_dynamic_obstacle_dist)
{
  CollisionCheckResult result;
  (void)dynamic_collision_margin;
  (void)min_dynamic_obstacle_dist;

  if (inflated_map.data.empty() || static_distance_map.empty()) {
    result.message = "inflated_map_或distance_map_为空,发布零速";
    return result;
  }

  const int width = static_cast<int>(inflated_map.info.width);
  const int height = static_cast<int>(inflated_map.info.height);
  const double resolution = inflated_map.info.resolution;
  const int size = width * height;

  if (width <= 0 || height <= 0 || resolution <= 0.0 ||
    inflated_map.data.size() != static_cast<size_t>(size) ||
    static_distance_map.size() != static_cast<size_t>(size))
  {
    result.message = "inflated_map_或distance_map_尺寸非法,发布零速";
    return result;
  }

  const int robot_grid_x = static_cast<int>(
    std::floor((robot_x - inflated_map.info.origin.position.x) / resolution));
  const int robot_grid_y = static_cast<int>(
    std::floor((robot_y - inflated_map.info.origin.position.y) / resolution));

  if (robot_grid_x < 0 || robot_grid_x >= width || robot_grid_y < 0 || robot_grid_y >= height) {
    result.message = "机器人位置转换为栅格坐标越界，发布零速";
    return result;
  }

  const int index = robot_grid_y * width + robot_grid_x;
  if ((index<0) || (index>=static_cast<int>(static_distance_map.size()))) {
    result.message = "机器人位置转换为栅格坐标越界，发布零速";
    return result;
  }

  // distance map 存的是“格子距离”，乘地图分辨率后才是米制距离。
  result.static_obstacle_distance = static_distance_map[index] * resolution;

  if (result.static_obstacle_distance < static_collision_margin)
  {
    result.message = "与静态障碍间距小于安全距离,发布零速";
    return result;
  }

  result.is_safe = true;
  return result;
}

}  // namespace robot_planner_controller
