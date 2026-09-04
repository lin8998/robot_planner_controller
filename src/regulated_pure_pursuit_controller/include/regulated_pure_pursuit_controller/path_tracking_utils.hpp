#ifndef REGULATED_PURE_PURSUIT_CONTROLLER__PATH_TRACKING_UTILS_HPP_
#define REGULATED_PURE_PURSUIT_CONTROLLER__PATH_TRACKING_UTILS_HPP_

#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"

namespace regulated_pure_pursuit_controller
{

bool find_nearest_path_index(
  const std::vector<geometry_msgs::msg::PoseStamped> & poses,
  double robot_x,
  double robot_y,
  int last_index,
  double search_length,
  int & nearest_index,
  double relocalize_distance = 0.3);

bool find_nearest_path_index_global(
  const std::vector<geometry_msgs::msg::PoseStamped> & poses,
  double robot_x,
  double robot_y,
  int & nearest_index);

std::vector<double> compute_path_curvatures(
  const std::vector<geometry_msgs::msg::PoseStamped> & poses);

double compute_max_path_curvature(
  const std::vector<double> & curvatures,
  int start_index,
  int end_index);

double compute_lateral_error(
  const std::vector<geometry_msgs::msg::PoseStamped> & poses,
  double robot_x,
  double robot_y,
  int nearest_index);

double compute_adaptive_look_ahead_distance(
  const std::vector<geometry_msgs::msg::PoseStamped> & poses,
  const std::vector<double> & curvatures,
  int start_index,
  double linear_speed,
  double base_ld,
  double min_ld,
  double max_ld,
  double k_v,
  double k_c,
  double curvature_preview_distance,
  double lateral_error,
  double lateral_error_gain);

bool find_look_ahead_point(
  const std::vector<geometry_msgs::msg::PoseStamped> & poses,
  int nearest_index,
  double look_ahead_dist,
  geometry_msgs::msg::PoseStamped & look_ahead_pose,
  int & upper_index);

}  // namespace regulated_pure_pursuit_controller

#endif  // REGULATED_PURE_PURSUIT_CONTROLLER__PATH_TRACKING_UTILS_HPP_
