#include "regulated_pure_pursuit_controller/pure_pursuit_utils.hpp"

#include <algorithm>
#include <cmath>

namespace regulated_pure_pursuit_controller
{

double apply_goal_slowdown(
  double dist_to_goal,
  double slow_down_distance,
  double min_linear_speed,
  double max_linear_speed)
{
  if (dist_to_goal >= slow_down_distance || slow_down_distance <= 1e-6) {
    return max_linear_speed;
  }
  const double speed = max_linear_speed * dist_to_goal / slow_down_distance;
  return std::clamp(speed, min_linear_speed, max_linear_speed);
}

double apply_curvature_speed_limit(
  double current_speed,
  double max_linear_speed,
  double gain,
  double curvature)
{
  const double curve_speed = max_linear_speed /
    (1.0 + gain * std::abs(curvature));
  return std::min(current_speed, curve_speed);
}

double apply_lateral_error_speed_limit(
  double current_speed,
  double min_linear_speed,
  double max_linear_speed,
  double lateral_error,
  double slowdown_start,
  double slowdown_end)
{
  const double bounded_max_speed = std::max(0.0, max_linear_speed);
  const double bounded_min_speed = std::clamp(
    min_linear_speed, 0.0, bounded_max_speed);
  const double bounded_start = std::max(0.0, slowdown_start);
  const double bounded_end = std::max(bounded_start, slowdown_end);
  const double absolute_error = std::abs(lateral_error);
  if (absolute_error <= bounded_start) {
    return current_speed;
  }
  if (bounded_end - bounded_start <= 1e-6 || absolute_error >= bounded_end) {
    return std::min(current_speed, bounded_min_speed);
  }

  const double ratio = std::clamp(
    (absolute_error - bounded_start) / (bounded_end - bounded_start),
    0.0,
    1.0);
  const double remaining_ratio = 1.0 - ratio;
  const double lateral_speed_limit = bounded_min_speed +
    (bounded_max_speed - bounded_min_speed) *
    remaining_ratio * remaining_ratio;
  return std::min(current_speed, lateral_speed_limit);
}

geometry_msgs::msg::Twist compute_pure_pursuit_twist(
  double look_ahead_x,
  double look_ahead_y,
  double linear_speed,
  double max_angular_speed)
{
  geometry_msgs::msg::Twist command;
  const double look_ahead_distance = std::hypot(look_ahead_x, look_ahead_y);
  command.linear.x = linear_speed;
  if (look_ahead_distance > 1e-6) {
    const double curvature = 2.0 * look_ahead_y /
      (look_ahead_distance * look_ahead_distance);
    const double desired_angular_speed = linear_speed * curvature;
    const double angular_speed_limit = std::max(0.0, std::abs(max_angular_speed));

    // 角速度超限时同比例降低线速度，保持 Pure Pursuit 要求的曲率不变。
    if (std::abs(desired_angular_speed) > angular_speed_limit) {
      const double speed_scale = angular_speed_limit /
        std::abs(desired_angular_speed);
      command.linear.x = linear_speed * speed_scale;
      command.angular.z = desired_angular_speed * speed_scale;
    } else {
      command.angular.z = desired_angular_speed;
    }
  }
  return command;
}

}  // namespace regulated_pure_pursuit_controller
