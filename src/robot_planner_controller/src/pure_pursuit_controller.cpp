#include "robot_planner_controller/pure_pursuit_controller.hpp"

#include <algorithm>
#include <cmath>

namespace robot_planner_controller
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
  const double curve_speed = max_linear_speed / (1.0 + gain * std::abs(curvature));
  return std::min(current_speed, curve_speed);
}

geometry_msgs::msg::Twist compute_pure_pursuit_twist(
  double look_ahead_x,
  double look_ahead_y,
  double linear_speed,
  double max_angular_speed)
{
  geometry_msgs::msg::Twist cmd{};
  const double look_ahead_dist = std::hypot(look_ahead_x, look_ahead_y);

  cmd.linear.x = linear_speed;

  if (look_ahead_dist > 1e-6) {
    cmd.angular.z = linear_speed * 2.0 * look_ahead_y /
      (look_ahead_dist * look_ahead_dist);
    cmd.angular.z = std::clamp(cmd.angular.z, -max_angular_speed, max_angular_speed);
  }

  return cmd;
}

}  // namespace robot_planner_controller
