#ifndef ROBOT_PLANNER_CONTROLLER__COLLISION_UTILS_HPP_
#define ROBOT_PLANNER_CONTROLLER__COLLISION_UTILS_HPP_

#include <string>
#include <vector>

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace robot_planner_controller
{

struct CollisionCheckResult
{
  bool is_safe{false};
  std::string message;
  double static_obstacle_distance{0.0};
};

std::vector<double> compute_distance_map_to_obstacle(
  const nav_msgs::msg::OccupancyGrid & map);

nav_msgs::msg::OccupancyGrid compute_inflated_map(
  const nav_msgs::msg::OccupancyGrid & map,
  double robot_radius,
  double safety_margin,
  double inflation_radius,
  double cost_gain);

CollisionCheckResult check_collision(
  const nav_msgs::msg::OccupancyGrid & inflated_map,
  const std::vector<double> & static_distance_map,
  double robot_x,
  double robot_y,
  double collision_margin,
  double min_obstacle_dist);

double min_scan_distance_in_sector(
  const sensor_msgs::msg::LaserScan & scan,
  double left_angle,
  double right_angle);

}  // namespace robot_planner_controller

#endif  // ROBOT_PLANNER_CONTROLLER__COLLISION_UTILS_HPP_
