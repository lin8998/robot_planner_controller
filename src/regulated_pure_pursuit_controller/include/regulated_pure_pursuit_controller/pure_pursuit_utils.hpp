#ifndef REGULATED_PURE_PURSUIT_CONTROLLER__PURE_PURSUIT_UTILS_HPP_
#define REGULATED_PURE_PURSUIT_CONTROLLER__PURE_PURSUIT_UTILS_HPP_

#include "geometry_msgs/msg/twist.hpp"

namespace regulated_pure_pursuit_controller
{

double apply_goal_slowdown(
  double dist_to_goal,
  double slow_down_distance,
  double min_linear_speed,
  double max_linear_speed);

double apply_curvature_speed_limit(
  double current_speed,
  double max_linear_speed,
  double gain,
  double curvature);

double apply_lateral_error_speed_limit(
  double current_speed,
  double min_linear_speed,
  double max_linear_speed,
  double lateral_error,
  double slowdown_start,
  double slowdown_end);

geometry_msgs::msg::Twist compute_pure_pursuit_twist(
  double look_ahead_x,
  double look_ahead_y,
  double linear_speed,
  double max_angular_speed);

}  // namespace regulated_pure_pursuit_controller

#endif  // REGULATED_PURE_PURSUIT_CONTROLLER__PURE_PURSUIT_UTILS_HPP_
