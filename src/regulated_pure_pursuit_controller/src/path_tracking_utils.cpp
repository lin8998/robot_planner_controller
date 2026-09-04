#include "regulated_pure_pursuit_controller/path_tracking_utils.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "tf2/utils.h"

namespace regulated_pure_pursuit_controller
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
  const auto & start = poses[start_index].pose.position;
  const auto & end = poses[end_index].pose.position;
  const double segment_x = end.x - start.x;
  const double segment_y = end.y - start.y;
  const double robot_x_from_start = robot_x - start.x;
  const double robot_y_from_start = robot_y - start.y;
  const double segment_length_squared =
    segment_x * segment_x + segment_y * segment_y;
  if (segment_length_squared < 1e-12) {
    return std::hypot(robot_x_from_start, robot_y_from_start);
  }

  const double projection = std::clamp(
    (robot_x_from_start * segment_x + robot_y_from_start * segment_y) /
    segment_length_squared,
    0.0,
    1.0);
  const double nearest_x = start.x + projection * segment_x;
  const double nearest_y = start.y + projection * segment_y;
  return std::hypot(robot_x - nearest_x, robot_y - nearest_y);
}

}  // namespace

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
    const auto & point = poses[i].pose.position;
    const double distance = std::hypot(robot_x - point.x, robot_y - point.y);
    if (distance < min_dist) {
      min_dist = distance;
      nearest_index = i;
    }
  }
  return true;
}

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
      accumulated_length += point_distance(
        poses[i - 1].pose.position, poses[i].pose.position);
    }
    const auto & point = poses[i].pose.position;
    const double distance = std::hypot(robot_x - point.x, robot_y - point.y);
    if (distance < min_dist) {
      min_dist = distance;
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
      const auto & point = poses[i].pose.position;
      const double distance = std::hypot(robot_x - point.x, robot_y - point.y);
      if (distance < global_min_dist) {
        global_min_dist = distance;
        global_nearest_index = i;
      }
    }
    if (global_min_dist <= bounded_relocalize_distance &&
      global_min_dist + 0.5 * bounded_relocalize_distance < min_dist)
    {
      nearest_index = global_nearest_index;
    }
  }
  return true;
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

double compute_max_path_curvature(
  const std::vector<double> & curvatures,
  int start_index,
  int end_index)
{
  if (curvatures.empty()) {
    return 0.0;
  }

  const int last_index = static_cast<int>(curvatures.size()) - 1;
  const int bounded_start = std::clamp(start_index, 0, last_index);
  const int bounded_end = std::clamp(end_index, bounded_start, last_index);
  double max_curvature = 0.0;
  for (int i = bounded_start; i <= bounded_end; ++i) {
    max_curvature = std::max(max_curvature, std::abs(curvatures[i]));
  }
  return max_curvature;
}

double compute_lateral_error(
  const std::vector<geometry_msgs::msg::PoseStamped> & poses,
  double robot_x,
  double robot_y,
  int nearest_index)
{
  if (poses.size() < 2) {
    return 0.0;
  }

  const int path_size = static_cast<int>(poses.size());
  const int bounded_nearest = std::clamp(nearest_index, 0, path_size - 1);
  int segment_start = 0;
  int segment_end = 1;
  if (bounded_nearest >= path_size - 1) {
    segment_start = path_size - 2;
    segment_end = path_size - 1;
  } else if (bounded_nearest > 0) {
    const double previous_distance = robot_to_segment_distance(
      poses, robot_x, robot_y, bounded_nearest - 1, bounded_nearest);
    const double next_distance = robot_to_segment_distance(
      poses, robot_x, robot_y, bounded_nearest, bounded_nearest + 1);
    if (previous_distance <= next_distance) {
      segment_start = bounded_nearest - 1;
      segment_end = bounded_nearest;
    } else {
      segment_start = bounded_nearest;
      segment_end = bounded_nearest + 1;
    }
  }

  const auto & start = poses[segment_start].pose.position;
  const auto & end = poses[segment_end].pose.position;
  const double segment_x = end.x - start.x;
  const double segment_y = end.y - start.y;
  const double segment_length = std::hypot(segment_x, segment_y);
  if (segment_length < 1e-6) {
    return 0.0;
  }

  const double robot_x_from_start = robot_x - start.x;
  const double robot_y_from_start = robot_y - start.y;
  return
    (segment_x * robot_y_from_start - segment_y * robot_x_from_start) /
    segment_length;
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
  double k_c,
  double curvature_preview_distance,
  double lateral_error,
  double lateral_error_gain)
{
  if (poses.empty()) {
    return std::clamp(base_ld, min_ld, max_ld);
  }

  const int path_size = static_cast<int>(poses.size());
  const int bounded_start = std::clamp(start_index, 0, path_size - 1);
  const double bounded_preview_distance = std::max(0.0, curvature_preview_distance);
  double distance = 0.0;
  double curvature = 0.0;
  for (int i = bounded_start; i < path_size - 1; ++i) {
    distance += point_distance(
      poses[i].pose.position, poses[i + 1].pose.position);
    if (i < static_cast<int>(curvatures.size())) {
      curvature = std::max(curvature, curvatures[i]);
    }
    if (distance > bounded_preview_distance) {
      break;
    }
  }
  return std::clamp(
    base_ld + k_v * std::abs(linear_speed) - k_c * curvature -
    lateral_error_gain * std::abs(lateral_error),
    min_ld,
    max_ld);
}

bool find_look_ahead_point(
  const std::vector<geometry_msgs::msg::PoseStamped> & poses,
  int nearest_index,
  double look_ahead_dist,
  geometry_msgs::msg::PoseStamped & look_ahead_pose,
  int & upper_index)
{
  if (poses.empty()) {
    return false;
  }

  const int path_size = static_cast<int>(poses.size());
  const int bounded_nearest = std::clamp(nearest_index, 0, path_size - 1);
  const double target_distance = std::max(0.0, look_ahead_dist);
  if (bounded_nearest >= path_size - 1 || target_distance <= 1e-9) {
    look_ahead_pose = poses[bounded_nearest];
    upper_index = bounded_nearest;
    return true;
  }

  double distance = 0.0;
  for (int i = bounded_nearest; i < path_size - 1; ++i) {
    const double segment_length = point_distance(
      poses[i].pose.position, poses[i + 1].pose.position);
    if (segment_length <= 1e-9) {
      continue;
    }
    if (distance + segment_length >= target_distance) {
      const double ratio = std::clamp(
        (target_distance - distance) / segment_length, 0.0, 1.0);
      look_ahead_pose = poses[i];
      look_ahead_pose.pose.position.x += ratio *
        (poses[i + 1].pose.position.x - poses[i].pose.position.x);
      look_ahead_pose.pose.position.y += ratio *
        (poses[i + 1].pose.position.y - poses[i].pose.position.y);
      look_ahead_pose.pose.position.z += ratio *
        (poses[i + 1].pose.position.z - poses[i].pose.position.z);

      const double start_yaw = tf2::getYaw(poses[i].pose.orientation);
      const double end_yaw = tf2::getYaw(poses[i + 1].pose.orientation);
      const double yaw_delta = std::atan2(
        std::sin(end_yaw - start_yaw), std::cos(end_yaw - start_yaw));
      const double interpolated_yaw = start_yaw + ratio * yaw_delta;
      look_ahead_pose.pose.orientation.x = 0.0;
      look_ahead_pose.pose.orientation.y = 0.0;
      look_ahead_pose.pose.orientation.z = std::sin(0.5 * interpolated_yaw);
      look_ahead_pose.pose.orientation.w = std::cos(0.5 * interpolated_yaw);
      upper_index = i + 1;
      return true;
    }
    distance += segment_length;
  }
  look_ahead_pose = poses.back();
  upper_index = path_size - 1;
  return true;
}

}  // namespace regulated_pure_pursuit_controller
