#ifndef ROBOT_PLANNER_CONTROLLER__PATH_TRACKING_UTILS_HPP_
#define ROBOT_PLANNER_CONTROLLER__PATH_TRACKING_UTILS_HPP_

#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"

namespace robot_planner_controller
{

bool find_nearest_path_index(
  const std::vector<geometry_msgs::msg::PoseStamped> & poses,
  double robot_x,
  double robot_y,
  int last_index,
  double search_length,
  int & nearest_index);

double compute_lateral_error(
  const std::vector<geometry_msgs::msg::PoseStamped> & poses,
  double robot_x,
  double robot_y,
  int & nearest_index,
  double search_length);

std::vector<double> compute_path_curvatures(
  const std::vector<geometry_msgs::msg::PoseStamped> & poses);

double compute_adaptive_look_ahead_distance(
  const std::vector<geometry_msgs::msg::PoseStamped> & poses,
  const std::vector<double> & curvatures,
  int start_index,
  double linear_speed,
  double base_ld,
  double min_ld,
  double max_ld,
  double k_v,
  double k_c);

int find_look_ahead_point_index(
  const std::vector<geometry_msgs::msg::PoseStamped> & poses,
  int nearest_index,
  double look_ahead_dist);

}  // namespace robot_planner_controller

#endif  // ROBOT_PLANNER_CONTROLLER__PATH_TRACKING_UTILS_HPP_
