#ifndef ROBOT_PLANNER_CONTROLLER__PURE_PURSUIT_CONTROLLER_HPP_
#define ROBOT_PLANNER_CONTROLLER__PURE_PURSUIT_CONTROLLER_HPP_

#include "geometry_msgs/msg/twist.hpp"

namespace robot_planner_controller
{

/**
 * @brief 根据到目标点的距离对线速度做临近目标减速。
 */
double apply_goal_slowdown(
  double dist_to_goal,
  double slow_down_distance,
  double min_linear_speed,
  double max_linear_speed);

/**
 * @brief 根据路径曲率限制线速度。
 */
double apply_curvature_speed_limit(
  double current_speed,
  double max_linear_speed,
  double gain,
  double curvature);

/**
 * @brief 根据机器人坐标系下的前视点计算 Pure Pursuit 速度指令。
 */
geometry_msgs::msg::Twist compute_pure_pursuit_twist(
  double look_ahead_x,
  double look_ahead_y,
  double linear_speed,
  double max_angular_speed);

}  // namespace robot_planner_controller

#endif  // ROBOT_PLANNER_CONTROLLER__PURE_PURSUIT_CONTROLLER_HPP_
