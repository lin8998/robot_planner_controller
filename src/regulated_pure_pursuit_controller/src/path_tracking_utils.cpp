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

bool project_to_segment(
  const std::vector<geometry_msgs::msg::PoseStamped> & poses,
  double robot_x,
  double robot_y,
  int segment_start_index,
  PathProjection & result)
{
  const auto & start = poses[segment_start_index].pose.position;
  const auto & end = poses[segment_start_index + 1].pose.position;
  const double segment_x = end.x - start.x;
  const double segment_y = end.y - start.y;
  const double robot_x_from_start = robot_x - start.x;
  const double robot_y_from_start = robot_y - start.y;
  const double segment_length_squared =
    segment_x * segment_x + segment_y * segment_y;
  if (segment_length_squared < 1e-12) {
    return false;
  }

  const double fraction = std::clamp(
    (robot_x_from_start * segment_x + robot_y_from_start * segment_y) /
    segment_length_squared,
    0.0,
    1.0);
  result.segment_start_index = segment_start_index;
  result.fraction = fraction;
  result.pose = interpolate_path_pose(
    poses[segment_start_index], poses[segment_start_index + 1], fraction);
  result.distance = std::hypot(
    robot_x - result.pose.pose.position.x,
    robot_y - result.pose.pose.position.y);
  result.lateral_error =
    (segment_x * robot_y_from_start - segment_y * robot_x_from_start) /
    std::sqrt(segment_length_squared);
  return true;
}

}  // namespace

geometry_msgs::msg::PoseStamped interpolate_path_pose(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & end,
  double fraction)
{
  const double bounded_fraction = std::clamp(fraction, 0.0, 1.0);
  geometry_msgs::msg::PoseStamped result = start;
  result.pose.position.x += bounded_fraction *
    (end.pose.position.x - start.pose.position.x);
  result.pose.position.y += bounded_fraction *
    (end.pose.position.y - start.pose.position.y);
  result.pose.position.z += bounded_fraction *
    (end.pose.position.z - start.pose.position.z);

  const double start_yaw = tf2::getYaw(start.pose.orientation);
  const double end_yaw = tf2::getYaw(end.pose.orientation);
  const double yaw_delta = std::atan2(
    std::sin(end_yaw - start_yaw), std::cos(end_yaw - start_yaw));
  const double yaw = start_yaw + bounded_fraction * yaw_delta;
  result.pose.orientation.x = 0.0;
  result.pose.orientation.y = 0.0;
  result.pose.orientation.z = std::sin(0.5 * yaw);
  result.pose.orientation.w = std::cos(0.5 * yaw);
  return result;
}

bool find_nearest_path_projection(
  const std::vector<geometry_msgs::msg::PoseStamped> & poses,
  double robot_x,
  double robot_y,
  int last_segment_index,
  double search_length,
  PathProjection & projection,
  double relocalize_distance)
{
  if (poses.empty()) {
    return false;
  }
  if (poses.size() == 1) {
    projection.segment_start_index = 0;
    projection.fraction = 0.0;
    projection.pose = poses.front();
    projection.lateral_error = 0.0;
    projection.distance = std::hypot(
      robot_x - projection.pose.pose.position.x,
      robot_y - projection.pose.pose.position.y);
    return true;
  }

  const int path_size = static_cast<int>(poses.size());
  const int segment_count = path_size - 1;
  const int start_segment = std::clamp(last_segment_index, 0, segment_count - 1);
  const double bounded_search_length = std::max(0.0, search_length);
  const double bounded_relocalize_distance = std::max(0.0, relocalize_distance);
  PathProjection local_projection;
  local_projection.distance = std::numeric_limits<double>::infinity();
  bool local_projection_valid = false;
  double accumulated_length = 0.0;

  for (int segment = start_segment; segment < segment_count; ++segment) {
    PathProjection candidate;
    if (project_to_segment(poses, robot_x, robot_y, segment, candidate) &&
      candidate.distance < local_projection.distance)
    {
      local_projection = candidate;
      local_projection_valid = true;
    }
    accumulated_length += point_distance(
      poses[segment].pose.position, poses[segment + 1].pose.position);
    if (accumulated_length >= bounded_search_length) {
      break;
    }
  }
  if (!local_projection_valid) {
    return false;
  }
  projection = local_projection;

  if (bounded_relocalize_distance > 0.0 &&
    local_projection.distance > bounded_relocalize_distance)
  {
    PathProjection global_projection;
    global_projection.distance = std::numeric_limits<double>::infinity();
    bool global_projection_valid = false;
    for (int segment = 0; segment < segment_count; ++segment) {
      PathProjection candidate;
      if (project_to_segment(poses, robot_x, robot_y, segment, candidate) &&
        candidate.distance < global_projection.distance)
      {
        global_projection = candidate;
        global_projection_valid = true;
      }
    }
    if (global_projection_valid &&
      global_projection.distance <= bounded_relocalize_distance &&
      global_projection.distance + 0.5 * bounded_relocalize_distance <
      local_projection.distance)
    {
      projection = global_projection;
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

double compute_adaptive_look_ahead_distance(
  const std::vector<geometry_msgs::msg::PoseStamped> & poses,
  const std::vector<double> & curvatures,
  const PathProjection & projection,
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
  const int bounded_start = std::clamp(
    projection.segment_start_index, 0, std::max(0, path_size - 2));
  const double bounded_fraction = std::clamp(projection.fraction, 0.0, 1.0);
  const double bounded_preview_distance = std::max(0.0, curvature_preview_distance);
  double distance = 0.0;
  double curvature = 0.0;
  for (int i = bounded_start; i < path_size - 1; ++i) {
    double segment_length = point_distance(
      poses[i].pose.position, poses[i + 1].pose.position);
    if (i == bounded_start) {
      segment_length *= 1.0 - bounded_fraction;
    }
    distance += segment_length;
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
  const PathProjection & projection,
  double look_ahead_dist,
  geometry_msgs::msg::PoseStamped & look_ahead_pose,
  int & upper_index)
{
  if (poses.empty()) {
    return false;
  }

  const int path_size = static_cast<int>(poses.size());
  if (path_size == 1) {
    look_ahead_pose = poses.front();
    upper_index = 0;
    return true;
  }
  const int start_segment = std::clamp(
    projection.segment_start_index, 0, path_size - 2);
  const double start_fraction = std::clamp(projection.fraction, 0.0, 1.0);
  const double target_distance = std::max(0.0, look_ahead_dist);
  if (target_distance <= 1e-9) {
    look_ahead_pose = projection.pose;
    upper_index = start_segment + 1;
    return true;
  }

  double distance = 0.0;
  for (int i = start_segment; i < path_size - 1; ++i) {
    const double segment_length = point_distance(
      poses[i].pose.position, poses[i + 1].pose.position);
    if (segment_length <= 1e-9) {
      continue;
    }
    const double segment_start_fraction = i == start_segment ? start_fraction : 0.0;
    const double available_length = (1.0 - segment_start_fraction) * segment_length;
    if (distance + available_length >= target_distance) {
      const double ratio = std::clamp(
        segment_start_fraction +
        (target_distance - distance) / segment_length,
        segment_start_fraction,
        1.0);
      look_ahead_pose = interpolate_path_pose(poses[i], poses[i + 1], ratio);
      upper_index = i + 1;
      return true;
    }
    distance += available_length;
  }
  look_ahead_pose = poses.back();
  upper_index = path_size - 1;
  return true;
}

}  // namespace regulated_pure_pursuit_controller
