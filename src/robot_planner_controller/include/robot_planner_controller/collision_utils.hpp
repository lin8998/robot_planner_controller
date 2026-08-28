#ifndef ROBOT_PLANNER_CONTROLLER__COLLISION_UTILS_HPP_
#define ROBOT_PLANNER_CONTROLLER__COLLISION_UTILS_HPP_

#include <string>
#include <vector>

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace robot_planner_controller
{

/**
 * @brief 碰撞检查结果，包含是否安全、提示信息和最近静态障碍距离。
 */
struct CollisionCheckResult
{
  bool is_safe{false};
  std::string message;
  double static_obstacle_distance{0.0};
};

/**
 * @brief 计算每个栅格到最近静态障碍物的距离地图。
 */
std::vector<double> compute_distance_map_to_obstacle(
  const nav_msgs::msg::OccupancyGrid & map);

/**
 * @brief 根据机器人半径和安全距离生成膨胀代价地图。
 */
nav_msgs::msg::OccupancyGrid compute_inflated_map(
  const nav_msgs::msg::OccupancyGrid & map,
  double robot_radius,
  double safety_margin,
  double inflation_radius,
  double cost_gain);

/**
 * @brief 检查机器人当前位置是否满足静态障碍安全距离。
 */
CollisionCheckResult check_collision(
  const nav_msgs::msg::OccupancyGrid & inflated_map,
  const std::vector<double> & static_distance_map,
  double robot_x,
  double robot_y,
  double static_collision_margin,
  double dynamic_collision_margin,
  double min_dynamic_obstacle_dist);

}  // namespace robot_planner_controller

#endif  // ROBOT_PLANNER_CONTROLLER__COLLISION_UTILS_HPP_
