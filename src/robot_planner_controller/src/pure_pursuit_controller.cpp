#include "robot_planner_controller/pure_pursuit_controller.hpp"

#include <algorithm>
#include <cmath>

namespace robot_planner_controller
{

/**
 * @brief 根据机器人到目标点的距离，对线速度做临近目标减速。
 *
 * @param dist_to_goal 机器人当前位置到目标点的距离，单位 m。
 * @param slow_down_distance 开始减速的距离阈值，单位 m。
 * @param min_linear_speed 允许输出的最小线速度，单位 m/s。
 * @param max_linear_speed 允许输出的最大线速度，单位 m/s。
 * @return double 减速后的线速度。
 */
double apply_goal_slowdown(
  double dist_to_goal,
  double slow_down_distance,
  double min_linear_speed,
  double max_linear_speed)
{
  // 距离目标还较远时保持最大速度，只在目标附近线性减速。
  if (dist_to_goal >= slow_down_distance || slow_down_distance <= 1e-6) {
    return max_linear_speed;
  }

  const double speed = max_linear_speed * dist_to_goal / slow_down_distance;
  return std::clamp(speed, min_linear_speed, max_linear_speed);
}

/**
 * @brief 根据路径曲率限制线速度，弯道越急速度越低。
 *
 * @param current_speed 当前期望线速度，单位 m/s。
 * @param max_linear_speed 最大线速度上限，单位 m/s。
 * @param gain 曲率限速增益，越大弯道降速越明显。
 * @param curvature 当前路径曲率。
 * @return double 经过曲率约束后的线速度。
 */
double apply_curvature_speed_limit(
  double current_speed,
  double max_linear_speed,
  double gain,
  double curvature)
{
  // 曲率为 0 时不降速，曲率增大时按 1/(1+k*c) 降低速度。
  const double curve_speed = max_linear_speed / (1.0 + gain * std::abs(curvature));
  return std::min(current_speed, curve_speed);
}

/**
 * @brief 根据机器人坐标系下的前视点计算 Pure Pursuit 速度指令。
 *
 * @param look_ahead_x 前视点在机器人坐标系下的 x 坐标，单位 m。
 * @param look_ahead_y 前视点在机器人坐标系下的 y 坐标，单位 m。
 * @param linear_speed 期望线速度，单位 m/s。
 * @param max_angular_speed 最大角速度绝对值，单位 rad/s。
 * @return geometry_msgs::msg::Twist 线速度和角速度控制指令。
 */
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
    // Pure Pursuit 曲率公式：kappa = 2*y/L^2，角速度 = v*kappa。
    cmd.angular.z = linear_speed * 2.0 * look_ahead_y /
      (look_ahead_dist * look_ahead_dist);
    cmd.angular.z = std::clamp(cmd.angular.z, -max_angular_speed, max_angular_speed);
  }

  return cmd;
}

}  // namespace robot_planner_controller
