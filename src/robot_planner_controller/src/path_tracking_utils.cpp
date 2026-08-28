#include "robot_planner_controller/path_tracking_utils.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace robot_planner_controller
{

namespace
{

constexpr double kNearestPathRelocalizeDistance = 0.3;

/**
 * @brief 计算两个二维点之间的欧氏距离。
 *
 * @param a 第一个点。
 * @param b 第二个点。
 * @return double 两点距离，单位 m。
 */
double point_distance(
  const geometry_msgs::msg::Point & a,
  const geometry_msgs::msg::Point & b)
{
  return std::hypot(b.x - a.x, b.y - a.y);
}

/**
 * @brief 计算指定点到路径线段的最近距离。
 *
 * @param poses 路径点序列。
 * @param robot_x 待测点 x 坐标，单位 m。
 * @param robot_y 待测点 y 坐标，单位 m。
 * @param start_index 线段起点在路径中的索引。
 * @param end_index 线段终点在路径中的索引。
 * @return double 点到线段的最近距离，单位 m。
 */
double robot_to_segment_distance(
  const std::vector<geometry_msgs::msg::PoseStamped> & poses,
  double robot_x,
  double robot_y,
  int start_index,
  int end_index)
{
  const auto & a = poses[start_index].pose.position;
  const auto & b = poses[end_index].pose.position;

  const double vx = b.x - a.x;
  const double vy = b.y - a.y;
  const double wx = robot_x - a.x;
  const double wy = robot_y - a.y;
  const double len2 = vx * vx + vy * vy;

  if (len2 < 1e-12) {
    return std::hypot(robot_x - a.x, robot_y - a.y);
  }

  // 将投影系数限制在 [0,1]，避免把线段当成无限延长线。
  const double t = std::clamp((wx * vx + wy * vy) / len2, 0.0, 1.0);
  const double proj_x = a.x + t * vx;
  const double proj_y = a.y + t * vy;
  return std::hypot(robot_x - proj_x, robot_y - proj_y);
}

}  // namespace

/**
 * @brief 在整条路径上搜索距离机器人最近的路径点。
 *
 * @param poses 路径点序列。
 * @param robot_x 机器人 x 坐标，单位 m。
 * @param robot_y 机器人 y 坐标，单位 m。
 * @param[out] nearest_index 输出最近路径点索引。
 * @return bool 找到最近点返回 true，路径为空返回 false。
 */
bool find_nearest_path_index_global(
  const std::vector<geometry_msgs::msg::PoseStamped> & poses,
  double robot_x,
  double robot_y,
  int & nearest_index)
{
  if (poses.empty()) {
    return false;
  }

  const int path_size = static_cast<int>(poses.size());
  double min_dist = std::numeric_limits<double>::infinity();

  for (int i = 0; i < path_size; ++i) {
    const auto & p = poses[i].pose.position;
    const double dist = std::hypot(robot_x - p.x, robot_y - p.y);
    if (dist < min_dist) {
      min_dist = dist;
      nearest_index = i;
    }
  }

  return true;
}

/**
 * @brief 从上一次最近点开始，在有限前向距离内搜索新的最近路径点。
 *
 * @param poses 路径点序列。
 * @param robot_x 机器人 x 坐标，单位 m。
 * @param robot_y 机器人 y 坐标，单位 m。
 * @param last_index 上一周期最近路径点索引。
 * @param search_length 沿路径向前搜索的最大距离，单位 m。
 * @param[out] nearest_index 输出最近路径点索引。
 * @return bool 找到最近点返回 true，路径为空返回 false。
 */
bool find_nearest_path_index(
  const std::vector<geometry_msgs::msg::PoseStamped> & poses,
  double robot_x,
  double robot_y,
  int last_index,
  double search_length,
  int & nearest_index,
  double relocalize_distance)
{
  if (poses.empty()) {
    return false;
  }

  const int path_size = static_cast<int>(poses.size());
  const int start_index = std::clamp(last_index, 0, path_size - 1);
  const double bounded_search_length = std::max(0.0, search_length);
  const double bounded_relocalize_distance = std::max(0.0, relocalize_distance);

  nearest_index = start_index;
  double min_dist = std::numeric_limits<double>::infinity();
  double accumulated_length = 0.0;

  for (int i = start_index; i < path_size; ++i) {
    if (i > start_index) {
      const auto & prev = poses[i - 1].pose.position;
      const auto & curr = poses[i].pose.position;
      accumulated_length += point_distance(prev, curr);
    }

    // 只在上一次最近点前方的局部窗口内找最近点，减少路径回退匹配。
    const auto & p = poses[i].pose.position;
    const double dist = std::hypot(robot_x - p.x, robot_y - p.y);
    if (dist < min_dist) {
      min_dist = dist;
      nearest_index = i;
    }

    if (accumulated_length > bounded_search_length) {
      break;
    }
  }

  if (bounded_relocalize_distance > 0.0 && min_dist > bounded_relocalize_distance) {
    int global_nearest_index = nearest_index;
    double global_min_dist = std::numeric_limits<double>::infinity();

    for (int i = 0; i < path_size; ++i) {
      const auto & p = poses[i].pose.position;
      const double dist = std::hypot(robot_x - p.x, robot_y - p.y);
      if (dist < global_min_dist) {
        global_min_dist = dist;
        global_nearest_index = i;
      }
    }

    // 当前向窗口匹配失败且全局最近点已经回到定位阈值内时，允许索引重定位。
    // 这里仍要求全局结果明显更近，避免正常跟踪时因为平行路径或噪声频繁回跳。
    if (global_min_dist <= bounded_relocalize_distance &&
      global_min_dist + 0.5 * bounded_relocalize_distance < min_dist)
    {
      nearest_index = global_nearest_index;
    }
  }

  return true;
}

/**
 * @brief 计算动态障碍物到机器人前方路径线段的最近距离。
 *
 * @param poses 当前跟踪路径。
 * @param start_index 当前路径跟踪进度对应的路径点索引。
 * @param obstacle_x 动态障碍物 x 坐标，单位 m。
 * @param obstacle_y 动态障碍物 y 坐标，单位 m。
 * @param detect_range 从 start_index 向前检查的路径长度，单位 m。
 * @return double 障碍物到前方路径线段的最近距离，路径无效时返回 infinity。
 */
double compute_dynamic_obstacle_path_dist(const std::vector<geometry_msgs::msg::PoseStamped> & poses,
                                        int start_index,
                                        double obstacle_x,
                                        double obstacle_y,
                                        double detect_range)
{
  if (poses.size() < 2) {
    return std::numeric_limits<double>::infinity();
  }

  //只检查机器人前方detect_range范围内的路径线段
  double min_dist = std::numeric_limits<double>::infinity();
  double accumulated_length = 0.0;
  const int path_size = static_cast<int>(poses.size());
  const int bounded_start_index = std::clamp(start_index, 0, path_size - 2);

  for (int i = bounded_start_index; i + 1 < path_size; ++i) {
    // 对每段真实线段求点到线段距离，而不是只算路径方向横向误差。
    min_dist = std::min(
      min_dist,
      robot_to_segment_distance(poses, obstacle_x, obstacle_y, i, i + 1));

    const auto & curr = poses[i].pose.position;
    const auto & next = poses[i + 1].pose.position;
    accumulated_length += point_distance(curr, next);
    if (accumulated_length >= detect_range) {
      break;
    }
  }

  return min_dist;
}

/**
 * @brief 计算机器人相对最近路径线段的有符号横向误差。
 *
 * @param poses 路径点序列。
 * @param robot_x 机器人 x 坐标，单位 m。
 * @param robot_y 机器人 y 坐标，单位 m。
 * @param[in,out] nearest_index 输入上一周期最近点索引，输出本周期最近点索引。
 * @param search_length 沿路径向前搜索最近点的距离，单位 m。
 * @return double 有符号横向误差，左/右偏由路径方向叉乘符号决定。
 */
double compute_lateral_error(
  const std::vector<geometry_msgs::msg::PoseStamped> & poses,
  double robot_x,
  double robot_y,
  int & nearest_index,
  double search_length,
  double relocalize_distance)
{
  if (poses.size() < 2) {
    return 0.0;
  }

  const int last_index = nearest_index;
  if (!find_nearest_path_index(
      poses, robot_x, robot_y, last_index, search_length, nearest_index, relocalize_distance))
  {
    return 0.0;
  }

  int seg_start = 0;
  int seg_end = 1;
  const int path_size = static_cast<int>(poses.size());

  if (nearest_index <= 0) {
    seg_start = 0;
    seg_end = 1;
  } else if (nearest_index >= path_size - 1) {
    seg_start = path_size - 2;
    seg_end = path_size - 1;
  } else {
    const double prev_dist =
      robot_to_segment_distance(poses, robot_x, robot_y, nearest_index - 1, nearest_index);
    const double next_dist =
      robot_to_segment_distance(poses, robot_x, robot_y, nearest_index, nearest_index + 1);

    // 最近点在路径中段时，选择前后两条相邻线段中离机器人更近的一条。
    if (prev_dist <= next_dist) {
      seg_start = nearest_index - 1;
      seg_end = nearest_index;
    } else {
      seg_start = nearest_index;
      seg_end = nearest_index + 1;
    }
  }

  const auto & a = poses[seg_start].pose.position;
  const auto & b = poses[seg_end].pose.position;

  const double path_dx = b.x - a.x;
  const double path_dy = b.y - a.y;
  const double path_len = std::hypot(path_dx, path_dy);

  if (path_len < 1e-6) {
    return 0.0;
  }

  const double robot_dx = robot_x - a.x;
  const double robot_dy = robot_y - a.y;

  return (path_dx * robot_dy - path_dy * robot_dx) / path_len;
}

/**
 * @brief 根据路径局部三点估算每个路径点处的曲率。
 *
 * @param poses 路径点序列。
 * @return std::vector<double> 与路径点数量相同的曲率数组。
 */
std::vector<double> compute_path_curvatures(
  const std::vector<geometry_msgs::msg::PoseStamped> & poses)
{
  std::vector<double> curvatures(poses.size(), 0.0);

  for (size_t i = 3; i + 3 < poses.size(); ++i) {
    const auto & a = poses[i - 3].pose.position;
    const auto & b = poses[i].pose.position;
    const auto & c = poses[i + 3].pose.position;

    const double ab = point_distance(a, b);
    const double bc = point_distance(b, c);
    const double ac = point_distance(a, c);

    if (ab <= 1e-6 || bc <= 1e-6 || ac <= 1e-6) {
      continue;
    }

    const double cross =
      (b.x - a.x) * (c.y - a.y) -
      (b.y - a.y) * (c.x - a.x);

    // 三角形面积公式换算曲率：k = 2*area/(ab*bc*ac)，这里 cross 已是两倍面积。
    curvatures[i] = 2.0 * std::abs(cross) / (ab * bc * ac);
  }

  return curvatures;
}

/**
 * @brief 根据速度和前方路径曲率自适应计算前视距离。
 *
 * @param poses 路径点序列。
 * @param curvatures 每个路径点对应的曲率数组。
 * @param start_index 从该路径点开始向前观察曲率。
 * @param linear_speed 当前线速度，单位 m/s。
 * @param base_ld 基础前视距离，单位 m。
 * @param min_ld 前视距离下限，单位 m。
 * @param max_ld 前视距离上限，单位 m。
 * @param k_v 速度增益，速度越大前视距离越长。
 * @param k_c 曲率增益，曲率越大前视距离越短。
 * @return double 自适应前视距离，单位 m。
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
  double k_c)
{
  if (poses.empty()) {
    return std::clamp(base_ld, min_ld, max_ld);
  }

  const int path_size = static_cast<int>(poses.size());
  const int bounded_start = std::clamp(start_index, 0, path_size - 1);
  double dist = 0.0;
  double curvature = 0.0;

  for (int i = bounded_start; i < path_size - 1; ++i) {
    const auto & a = poses[i].pose.position;
    const auto & b = poses[i + 1].pose.position;
    dist += point_distance(a, b);

    if (i < static_cast<int>(curvatures.size())) {
      curvature = std::max(curvature, curvatures[i]);
    }

    // 只看机器人前方一小段路径的最大曲率，避免远处弯道过早影响当前控制。
    if (dist > 0.5) {
      break;
    }
  }

  return std::clamp(base_ld + k_v * std::abs(linear_speed) - k_c * curvature, min_ld, max_ld);
}

/**
 * @brief 从最近路径点开始，按累计距离寻找前视点索引。
 *
 * @param poses 路径点序列。
 * @param nearest_index 当前最近路径点索引。
 * @param look_ahead_dist 前视距离，单位 m。
 * @return int 前视点在路径中的索引，路径为空时返回 0。
 */
int find_look_ahead_point_index(
  const std::vector<geometry_msgs::msg::PoseStamped> & poses,
  int nearest_index,
  double look_ahead_dist)
{
  if (poses.empty()) {
    return 0;
  }

  const int path_size = static_cast<int>(poses.size());
  const int bounded_nearest = std::clamp(nearest_index, 0, path_size - 1);

  if (bounded_nearest >= path_size - 1) {
    return path_size - 1;
  }

  double dist_sum = 0.0;
  for (int i = bounded_nearest; i < path_size - 1; ++i) {
    const auto & a = poses[i].pose.position;
    const auto & b = poses[i + 1].pose.position;
    dist_sum += point_distance(a, b);

    if (dist_sum > look_ahead_dist) {
      return i + 1;
    }
  }

  return path_size - 1;
}

}  // namespace robot_planner_controller
