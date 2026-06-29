#include "robot_planner_controller/path_tracking_utils.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace robot_planner_controller
{

namespace
{

double point_distance(
  const geometry_msgs::msg::Point & a,
  const geometry_msgs::msg::Point & b)
{
  return std::hypot(b.x - a.x, b.y - a.y);
}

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

  const double t = std::clamp((wx * vx + wy * vy) / len2, 0.0, 1.0);
  const double proj_x = a.x + t * vx;
  const double proj_y = a.y + t * vy;
  return std::hypot(robot_x - proj_x, robot_y - proj_y);
}

}  // namespace

bool find_nearest_path_index(
  const std::vector<geometry_msgs::msg::PoseStamped> & poses,
  double robot_x,
  double robot_y,
  int last_index,
  double search_length,
  int & nearest_index)
{
  if (poses.empty()) {
    return false;
  }

  const int path_size = static_cast<int>(poses.size());
  const int start_index = std::clamp(last_index, 0, path_size - 1);
  const double bounded_search_length = std::max(0.0, search_length);

  nearest_index = start_index;
  double min_dist = std::numeric_limits<double>::infinity();
  double accumulated_length = 0.0;

  for (int i = start_index; i < path_size; ++i) {
    if (i > start_index) {
      const auto & prev = poses[i - 1].pose.position;
      const auto & curr = poses[i].pose.position;
      accumulated_length += point_distance(prev, curr);
    }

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

  return true;
}

double compute_lateral_error(
  const std::vector<geometry_msgs::msg::PoseStamped> & poses,
  double robot_x,
  double robot_y,
  int & nearest_index,
  double search_length)
{
  if (poses.size() < 2) {
    return 0.0;
  }

  const int last_index = nearest_index;
  if (!find_nearest_path_index(poses, robot_x, robot_y, last_index, search_length, nearest_index)) {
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

    curvatures[i] = 2.0 * std::abs(cross) / (ab * bc * ac);
  }

  return curvatures;
}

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

    if (dist > 0.5) {
      break;
    }
  }

  return std::clamp(base_ld + k_v * std::abs(linear_speed) - k_c * curvature, min_ld, max_ld);
}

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
