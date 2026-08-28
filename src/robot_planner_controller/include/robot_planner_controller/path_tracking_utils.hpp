#ifndef ROBOT_PLANNER_CONTROLLER__PATH_TRACKING_UTILS_HPP_
#define ROBOT_PLANNER_CONTROLLER__PATH_TRACKING_UTILS_HPP_

#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"

namespace robot_planner_controller
{

/**
 * @brief 从上一次最近点开始，在局部前向窗口内搜索最近路径点。
 */
bool find_nearest_path_index(
  const std::vector<geometry_msgs::msg::PoseStamped> & poses,
  double robot_x,
  double robot_y,
  int last_index,
  double search_length,
  int & nearest_index,
  double relocalize_distance = 0.3);

/**
 * @brief 在整条路径上搜索距离机器人最近的路径点。
 */
bool find_nearest_path_index_global(
  const std::vector<geometry_msgs::msg::PoseStamped> & poses,
  double robot_x,
  double robot_y,
  int & nearest_index);

/**
 * @brief 计算机器人相对路径线段的有符号横向误差。
 */
double compute_lateral_error(
  const std::vector<geometry_msgs::msg::PoseStamped> & poses,
  double robot_x,
  double robot_y,
  int & nearest_index,
  double search_length,
  double relocalize_distance = 0.3);

/**
 * @brief 估算路径点曲率数组。
 */
std::vector<double> compute_path_curvatures(
  const std::vector<geometry_msgs::msg::PoseStamped> & poses);

/**
 * @brief 根据速度和局部路径曲率计算自适应前视距离。
 */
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

/**
 * @brief 根据最近路径点和前视距离寻找前视点索引。
 */
int find_look_ahead_point_index(
  const std::vector<geometry_msgs::msg::PoseStamped> & poses,
  int nearest_index,
  double look_ahead_dist);

/**
 * @brief 计算动态障碍物到机器人前方路径线段的最近距离。
 */
double compute_dynamic_obstacle_path_dist(const std::vector<geometry_msgs::msg::PoseStamped> & poses,
                                      int start_index,
                                      double obstacle_x,
                                      double obstacle_y,
                                      double detect_range);

}  // namespace robot_planner_controller

#endif  // ROBOT_PLANNER_CONTROLLER__PATH_TRACKING_UTILS_HPP_
