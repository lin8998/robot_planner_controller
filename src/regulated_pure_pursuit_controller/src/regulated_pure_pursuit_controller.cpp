#include "regulated_pure_pursuit_controller/regulated_pure_pursuit_controller.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <mutex>
#include <sstream>
#include <stdexcept>

#include "controller/exceptions.hpp"
#include "costmap_2d/cost_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "regulated_pure_pursuit_controller/path_tracking_utils.hpp"
#include "regulated_pure_pursuit_controller/pure_pursuit_utils.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace regulated_pure_pursuit_controller
{

namespace
{

double crossProduct(
  const geometry_msgs::msg::Point & origin,
  const geometry_msgs::msg::Point & first,
  const geometry_msgs::msg::Point & second)
{
  return
    (first.x - origin.x) * (second.y - origin.y) -
    (first.y - origin.y) * (second.x - origin.x);
}

costmap_2d::Footprint makeWaffleFootprint(double padding)
{
  // Convex hull of the SDF base box and wheel collision geometry in base_footprint.
  const costmap_2d::Footprint footprint = {
    geometry_msgs::msg::Point().set__x(-0.1965).set__y(-0.1325),
    geometry_msgs::msg::Point().set__x(-0.0330).set__y(-0.1530),
    geometry_msgs::msg::Point().set__x(0.0330).set__y(-0.1530),
    geometry_msgs::msg::Point().set__x(0.0685).set__y(-0.1325),
    geometry_msgs::msg::Point().set__x(0.0685).set__y(0.1325),
    geometry_msgs::msg::Point().set__x(0.0330).set__y(0.1530),
    geometry_msgs::msg::Point().set__x(-0.0330).set__y(0.1530),
    geometry_msgs::msg::Point().set__x(-0.1965).set__y(0.1325)};
  if (padding <= 0.0) {
    return footprint;
  }

  // Minkowski sum with a circumscribed regular polygon approximates round padding.
  constexpr int padding_sides = 32;
  const double angle_step = 2.0 * std::acos(-1.0) / padding_sides;
  const double padding_radius = padding / std::cos(std::acos(-1.0) / padding_sides);
  costmap_2d::Footprint candidates;
  candidates.reserve(footprint.size() * padding_sides);
  for (const auto & point : footprint) {
    for (int side = 0; side < padding_sides; ++side) {
      const double angle = side * angle_step;
      geometry_msgs::msg::Point candidate;
      candidate.x = point.x + padding_radius * std::cos(angle);
      candidate.y = point.y + padding_radius * std::sin(angle);
      candidates.push_back(candidate);
    }
  }

  std::sort(
    candidates.begin(), candidates.end(),
    [](const auto & first, const auto & second) {
      return first.x < second.x ||
             (first.x == second.x && first.y < second.y);
    });

  costmap_2d::Footprint lower_hull;
  for (const auto & point : candidates) {
    while (lower_hull.size() >= 2 &&
      crossProduct(
        lower_hull[lower_hull.size() - 2], lower_hull.back(), point) <= 0.0)
    {
      lower_hull.pop_back();
    }
    lower_hull.push_back(point);
  }

  costmap_2d::Footprint upper_hull;
  for (auto iterator = candidates.rbegin(); iterator != candidates.rend(); ++iterator) {
    while (upper_hull.size() >= 2 &&
      crossProduct(
        upper_hull[upper_hull.size() - 2], upper_hull.back(), *iterator) <= 0.0)
    {
      upper_hull.pop_back();
    }
    upper_hull.push_back(*iterator);
  }

  lower_hull.pop_back();
  upper_hull.pop_back();
  lower_hull.insert(lower_hull.end(), upper_hull.begin(), upper_hull.end());
  return lower_hull;
}

}  // namespace

void RegulatedPurePursuitController::configure(
  const rclcpp::Node::WeakPtr & parent,
  const std::string & name,
  const std::shared_ptr<tf2_ros::Buffer> & tf,
  const std::shared_ptr<costmap_2d::Costmap2DROS> & costmap_ros)
{
  node_ = parent;
  name_ = name;
  tf_buffer_ = tf;
  costmap_ros_ = costmap_ros;
  costmap_ = costmap_ros_->getCostmap();

  const auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("RegulatedPurePursuitController 的父节点已经失效");
  }

  base_lookahead_ = node->declare_parameter<double>(name_ + ".base_lookahead", 0.45);
  min_lookahead_ = node->declare_parameter<double>(name_ + ".min_lookahead", 0.3);
  max_lookahead_ = node->declare_parameter<double>(name_ + ".max_lookahead", 0.8);
  velocity_gain_ = node->declare_parameter<double>(name_ + ".velocity_gain", 1.8);
  curvature_lookahead_gain_ = node->declare_parameter<double>(
    name_ + ".curvature_lookahead_gain", 0.1);
  curvature_preview_distance_ = node->declare_parameter<double>(
    name_ + ".curvature_preview_distance", 0.5);
  lateral_error_lookahead_gain_ = node->declare_parameter<double>(
    name_ + ".lateral_error_lookahead_gain", 2.5);
  path_relocalize_distance_ = node->declare_parameter<double>(
    name_ + ".path_relocalize_distance", 0.3);
  slow_down_distance_ = node->declare_parameter<double>(name_ + ".slow_down_distance", 0.6);
  min_linear_speed_ = node->declare_parameter<double>(name_ + ".min_linear_speed", 0.03);
  configured_max_linear_speed_ = node->declare_parameter<double>(
    name_ + ".max_linear_speed", 0.2);
  curvature_speed_gain_ = node->declare_parameter<double>(
    name_ + ".curvature_speed_gain", 0.9);
  lateral_error_slowdown_start_ = node->declare_parameter<double>(
    name_ + ".lateral_error_slowdown_start", 0.02);
  lateral_error_slowdown_end_ = node->declare_parameter<double>(
    name_ + ".lateral_error_slowdown_end", 0.10);
  max_angular_speed_ = node->declare_parameter<double>(name_ + ".max_angular_speed", 0.3);
  rotate_max_angular_speed_ = node->declare_parameter<double>(
    name_ + ".rotate_max_angular_speed", 0.3);
  yaw_align_threshold_ = node->declare_parameter<double>(
    name_ + ".yaw_align_threshold", 0.7853981633974483);
  yaw_align_exit_threshold_ = node->declare_parameter<double>(
    name_ + ".yaw_align_exit_threshold", 0.17453292519943295);
  node->get_parameter("xy_goal_tolerance", goal_dist_tolerance_);
  node->get_parameter("yaw_goal_tolerance", goal_yaw_tolerance_);
  goal_heading_escape_distance_ = node->declare_parameter<double>(
    name_ + ".goal_heading_escape_distance", 0.30);
  yaw_gain_ = node->declare_parameter<double>(name_ + ".yaw_gain", 0.5);
  path_collision_check_distance_ = node->declare_parameter<double>(
    name_ + ".path_collision_check_distance", 0.6);
  path_collision_sample_step_ = node->declare_parameter<double>(
    name_ + ".path_collision_sample_step", 0.05);
  max_allowed_time_to_collision_up_to_carrot_ = node->declare_parameter<double>(
    name_ + ".max_allowed_time_to_collision_up_to_carrot", 1.0);
  footprint_padding_ = node->declare_parameter<double>(
    name_ + ".footprint_padding", 0.02);
  collision_check_enabled_ = node->declare_parameter<bool>(
    name_ + ".collision_check_enabled", true);

  lookahead_point_publisher_ =
    node->create_publisher<visualization_msgs::msg::Marker>("lookahead_point_marker", 1);

  min_lookahead_ = std::max(0.0, min_lookahead_);
  max_lookahead_ = std::max(min_lookahead_, max_lookahead_);
  base_lookahead_ = std::clamp(base_lookahead_, min_lookahead_, max_lookahead_);
  velocity_gain_ = std::max(0.0, velocity_gain_);
  curvature_lookahead_gain_ = std::max(0.0, curvature_lookahead_gain_);
  curvature_preview_distance_ = std::max(0.0, curvature_preview_distance_);
  lateral_error_lookahead_gain_ = std::max(0.0, lateral_error_lookahead_gain_);
  path_relocalize_distance_ = std::max(0.0, path_relocalize_distance_);
  slow_down_distance_ = std::max(0.0, slow_down_distance_);
  min_linear_speed_ = std::max(0.0, min_linear_speed_);
  configured_max_linear_speed_ = std::max(min_linear_speed_, configured_max_linear_speed_);
  max_linear_speed_ = configured_max_linear_speed_;
  curvature_speed_gain_ = std::max(0.0, curvature_speed_gain_);
  lateral_error_slowdown_start_ = std::max(0.0, lateral_error_slowdown_start_);
  lateral_error_slowdown_end_ = std::max(
    lateral_error_slowdown_start_, lateral_error_slowdown_end_);
  max_angular_speed_ = std::max(0.0, max_angular_speed_);
  rotate_max_angular_speed_ = std::max(0.0, rotate_max_angular_speed_);
  yaw_align_threshold_ = std::max(0.0, yaw_align_threshold_);
  yaw_align_exit_threshold_ = std::clamp(
    yaw_align_exit_threshold_, 0.0, yaw_align_threshold_);
  goal_dist_tolerance_ = std::max(0.0, goal_dist_tolerance_);
  goal_yaw_tolerance_ = std::max(0.0, goal_yaw_tolerance_);
  goal_heading_escape_distance_ = std::max(
    goal_dist_tolerance_, goal_heading_escape_distance_);
  yaw_gain_ = std::max(0.0, yaw_gain_);
  path_collision_check_distance_ = std::max(0.0, path_collision_check_distance_);
  path_collision_sample_step_ = std::max(1e-3, path_collision_sample_step_);
  max_allowed_time_to_collision_up_to_carrot_ = std::max(
    0.0, max_allowed_time_to_collision_up_to_carrot_);
  footprint_padding_ = std::max(0.0, footprint_padding_);
  footprint_ = makeWaffleFootprint(footprint_padding_);
  footprint_radius_ = 0.0;
  for (const auto & point : footprint_) {
    footprint_radius_ = std::max(footprint_radius_, std::hypot(point.x, point.y));
  }
  collision_checker_.setCostmap(costmap_);

  RCLCPP_INFO(
    node->get_logger(),
    "%s 已配置: max_linear=%.3f, lookahead=%.3f, path_collision_distance=%.3f, "
    "collision_time=%.3f",
    name_.c_str(), max_linear_speed_, base_lookahead_,
    path_collision_check_distance_,
    max_allowed_time_to_collision_up_to_carrot_);
}

void RegulatedPurePursuitController::cleanup()
{
  plan_ = nav_msgs::msg::Path{};
  curvatures_.clear();
  rotating_to_path_ = false;
  rotating_to_goal_heading_ = false;
  footprint_.clear();
  footprint_radius_ = 0.0;
  collision_checker_.setCostmap(nullptr);
  costmap_ = nullptr;
  costmap_ros_.reset();
  tf_buffer_.reset();
  lookahead_point_publisher_.reset();
  debug_text_.clear();
}

void RegulatedPurePursuitController::activate()
{
}

void RegulatedPurePursuitController::deactivate()
{
}

void RegulatedPurePursuitController::setPlan(const nav_msgs::msg::Path & path)
{
  if (path.poses.empty() || path.header.frame_id.empty()) {
    throw controller::InvalidPath("RPP 收到的路径为空或 frame_id 为空");
  }
  plan_ = path;
  curvatures_ = compute_path_curvatures(plan_.poses);
  last_near_point_index_ = 0;
  rotating_to_path_ = false;
  rotating_to_goal_heading_ = false;
}

geometry_msgs::msg::TwistStamped
RegulatedPurePursuitController::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & velocity)
{
  const auto node = node_.lock();
  if (!node || !tf_buffer_ || !costmap_ros_ || !costmap_) {
    throw controller::NoValidControl("RPP 尚未配置");
  }
  if (plan_.poses.empty()) {
    throw controller::InvalidPath("RPP 没有可跟踪路径");
  }

  geometry_msgs::msg::PoseStamped robot_in_plan;
  if (!transformPose(pose, plan_.header.frame_id, robot_in_plan)) {
    throw controller::ControllerTFError("无法把机器人位姿转换到路径坐标系");
  }

  int nearest_index = last_near_point_index_;
  if (!find_nearest_path_index(
      plan_.poses,
      robot_in_plan.pose.position.x,
      robot_in_plan.pose.position.y,
      last_near_point_index_,
      std::max(2.0, 4.0 * base_lookahead_),
      nearest_index,
      path_relocalize_distance_))
  {
    throw controller::NoValidControl("无法找到机器人附近的路径点");
  }
  last_near_point_index_ = nearest_index;

  const double lateral_error = compute_lateral_error(
    plan_.poses,
    robot_in_plan.pose.position.x,
    robot_in_plan.pose.position.y,
    last_near_point_index_);
  const double lookahead_distance = compute_adaptive_look_ahead_distance(
    plan_.poses,
    curvatures_,
    last_near_point_index_,
    velocity.linear.x,
    base_lookahead_,
    min_lookahead_,
    max_lookahead_,
    velocity_gain_,
    curvature_lookahead_gain_,
    curvature_preview_distance_,
    lateral_error,
    lateral_error_lookahead_gain_);
  geometry_msgs::msg::PoseStamped lookahead_pose;
  int lookahead_index = nearest_index;
  if (!find_look_ahead_point(
      plan_.poses, nearest_index, lookahead_distance,
      lookahead_pose, lookahead_index))
  {
    throw controller::InvalidPath("无法计算路径前视点");
  }
  const double preview_max_curvature = compute_max_path_curvature(
    curvatures_, nearest_index, lookahead_index);
  std::ostringstream debug_text;
  debug_text << std::fixed << std::setprecision(2)
             << "e_y=" << lateral_error << "m";
  debug_text_ = debug_text.str();

  geometry_msgs::msg::PoseStamped lookahead_in_base;
  if (!transformPose(
      lookahead_pose,
      costmap_ros_->getBaseFrameID(),
      lookahead_in_base))
  {
    throw controller::ControllerTFError("无法把前视点转换到机器人坐标系");
  }
  publishLookaheadPoint(lookahead_pose);

  geometry_msgs::msg::PoseStamped goal_in_base;
  if (!transformPose(
      plan_.poses.back(),
      costmap_ros_->getBaseFrameID(),
      goal_in_base))
  {
    throw controller::ControllerTFError("无法把终点姿态转换到机器人坐标系");
  }

  geometry_msgs::msg::Twist command;
  const double heading_error = std::atan2(
    lookahead_in_base.pose.position.y,
    lookahead_in_base.pose.position.x);
  const double goal_heading_error = tf2::getYaw(goal_in_base.pose.orientation);
  if (shouldRotateToGoalHeading(goal_in_base)) {
    command = rotateToHeading(goal_heading_error);
  } else if (shouldRotateToPath(
      lookahead_in_base.pose.position.x,
      lookahead_in_base.pose.position.y))
  {
    command = rotateToHeading(heading_error);
  } else {
    const auto & goal = plan_.poses.back().pose.position;
    const double distance_to_goal = std::hypot(
      goal.x - robot_in_plan.pose.position.x,
      goal.y - robot_in_plan.pose.position.y);
    double linear_speed = apply_goal_slowdown(
      distance_to_goal,
      slow_down_distance_,
      std::min(min_linear_speed_, max_linear_speed_),
      max_linear_speed_);
    linear_speed = apply_curvature_speed_limit(
      linear_speed,
      max_linear_speed_,
      curvature_speed_gain_,
      preview_max_curvature);
    linear_speed = apply_lateral_error_speed_limit(
      linear_speed,
      std::min(min_linear_speed_, max_linear_speed_),
      max_linear_speed_,
      lateral_error,
      lateral_error_slowdown_start_,
      lateral_error_slowdown_end_);
    command = compute_pure_pursuit_twist(
      lookahead_in_base.pose.position.x,
      lookahead_in_base.pose.position.y,
      linear_speed,
      max_angular_speed_);
  }

  const double carrot_distance = std::hypot(
    lookahead_in_base.pose.position.x,
    lookahead_in_base.pose.position.y);
  if (collision_check_enabled_) {
    if (isPathBlockedAhead(nearest_index)) {
      throw controller::CollisionAhead("前方路径在 local_costmap 中被阻挡");
    }
    if (isCollisionImminent(pose, command, carrot_distance)) {
      throw controller::CollisionAhead("预测轨迹在 local_costmap 中发生碰撞");
    }
  }

  geometry_msgs::msg::TwistStamped stamped_command;
  stamped_command.header.stamp = node->now();
  stamped_command.header.frame_id = costmap_ros_->getBaseFrameID();
  stamped_command.twist = command;
  return stamped_command;
}

std::string RegulatedPurePursuitController::getDebugText() const
{
  return debug_text_;
}

void RegulatedPurePursuitController::setSpeedLimit(
  double speed_limit,
  bool percentage)
{
  if (!std::isfinite(speed_limit) || speed_limit < 0.0) {
    max_linear_speed_ = configured_max_linear_speed_;
    return;
  }
  if (percentage) {
    max_linear_speed_ = configured_max_linear_speed_ *
      std::clamp(speed_limit, 0.0, 100.0) / 100.0;
  } else {
    max_linear_speed_ = std::min(configured_max_linear_speed_, speed_limit);
  }
}

bool RegulatedPurePursuitController::transformPose(
  const geometry_msgs::msg::PoseStamped & input,
  const std::string & target_frame,
  geometry_msgs::msg::PoseStamped & output) const
{
  std::string source_frame = input.header.frame_id;
  if (source_frame.empty()) {
    source_frame = plan_.header.frame_id;
  }
  if (source_frame.empty()) {
    return false;
  }
  if (source_frame == target_frame) {
    output = input;
    output.header.frame_id = target_frame;
    return true;
  }

  try {
    const auto transform = tf_buffer_->lookupTransform(
      target_frame, source_frame, tf2::TimePointZero);
    auto stamped_input = input;
    stamped_input.header.frame_id = source_frame;
    tf2::doTransform(stamped_input, output, transform);
    output.header.frame_id = target_frame;
    return true;
  } catch (const tf2::TransformException & ex) {
    const auto node = node_.lock();
    if (node) {
      RCLCPP_ERROR(
        node->get_logger(), "RPP 无法把位姿从 %s 转换到 %s: %s",
        source_frame.c_str(), target_frame.c_str(), ex.what());
    }
    return false;
  }
}

bool RegulatedPurePursuitController::shouldRotateToGoalHeading(
  const geometry_msgs::msg::PoseStamped & goal_in_base)
{
  const double distance_to_goal = std::hypot(
    goal_in_base.pose.position.x,
    goal_in_base.pose.position.y);
  const double yaw_error = std::fabs(tf2::getYaw(goal_in_base.pose.orientation));

  if (rotating_to_goal_heading_) {
    if (yaw_error <= goal_yaw_tolerance_) {
      rotating_to_goal_heading_ = false;
      return false;
    }
    if (distance_to_goal > goal_heading_escape_distance_) {
      rotating_to_goal_heading_ = false;
      return false;
    }
    return true;
  }

  if (distance_to_goal <= goal_dist_tolerance_ && yaw_error > goal_yaw_tolerance_) {
    rotating_to_goal_heading_ = true;
    // Goal-heading alignment takes precedence over a previously latched path alignment.
    rotating_to_path_ = false;
    return true;
  }
  return false;
}

bool RegulatedPurePursuitController::shouldRotateToPath(
  double lookahead_x,
  double lookahead_y)
{
  const double heading_error = std::atan2(lookahead_y, lookahead_x);
  const double absolute_error = std::fabs(heading_error);
  if (rotating_to_path_) {
    if (absolute_error <= yaw_align_exit_threshold_) {
      rotating_to_path_ = false;
      return false;
    }
    return true;
  }

  if (absolute_error > yaw_align_threshold_) {
    rotating_to_path_ = true;
    return true;
  }
  return false;
}

geometry_msgs::msg::Twist RegulatedPurePursuitController::rotateToHeading(
  double heading_error) const
{
  geometry_msgs::msg::Twist command;
  command.angular.z = std::clamp(
    yaw_gain_ * heading_error,
    -rotate_max_angular_speed_,
    rotate_max_angular_speed_);
  return command;
}

void RegulatedPurePursuitController::publishLookaheadPoint(
  const geometry_msgs::msg::PoseStamped & lookahead_pose) const
{
  const auto node = node_.lock();
  if (!node || !lookahead_point_publisher_) {
    return;
  }

  visualization_msgs::msg::Marker marker;
  marker.header = lookahead_pose.header;
  if (marker.header.frame_id.empty()) {
    marker.header.frame_id = plan_.header.frame_id;
  }
  marker.header.stamp = node->now();
  marker.ns = "pure_pursuit";
  marker.id = 0;
  marker.type = visualization_msgs::msg::Marker::SPHERE;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.pose = lookahead_pose.pose;
  marker.pose.position.z = 0.1;
  marker.scale.x = 0.08;
  marker.scale.y = 0.08;
  marker.scale.z = 0.08;
  marker.color.r = 1.0;
  marker.color.a = 1.0;
  lookahead_point_publisher_->publish(marker);
}

bool RegulatedPurePursuitController::isCollisionImminent(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & command,
  double carrot_distance) const
{
  std::unique_lock<std::recursive_mutex> lock(costmap_->getMutex());
  const double linear_velocity = command.linear.x;
  const double angular_velocity = command.angular.z;
  const double initial_yaw = tf2::getYaw(pose.pose.orientation);
  const double initial_x = pose.pose.position.x;
  const double initial_y = pose.pose.position.y;

  const auto log_collision =
    [this, linear_velocity, angular_velocity](
    const char * stage, double time, double x, double y, double yaw,
    double footprint_cost)
    {
      const auto node = node_.lock();
      if (!node) {
        return;
      }

      unsigned int map_x = 0;
      unsigned int map_y = 0;
      if (!costmap_->worldToMap(x, y, map_x, map_y)) {
        RCLCPP_ERROR(
          node->get_logger(),
          "预测碰撞[%s]: t=%.3fs, world=(%.3f, %.3f), 超出 local_costmap, "
          "yaw=%.3frad, footprint_cost=%.0f, v=%.3fm/s, w=%.3frad/s",
          stage, time, x, y, yaw, footprint_cost,
          linear_velocity, angular_velocity);
        return;
      }

      const unsigned char center_cost = costmap_->getCost(map_x, map_y);
      RCLCPP_ERROR(
        node->get_logger(),
        "预测碰撞[%s]: t=%.3fs, world=(%.3f, %.3f), grid=(%u, %u), "
        "yaw=%.3frad, center_cost=%u, footprint_cost=%.0f, "
        "collision_threshold=%u, v=%.3fm/s, w=%.3frad/s",
        stage, time, x, y, map_x, map_y,
        yaw, static_cast<unsigned int>(center_cost), footprint_cost,
        static_cast<unsigned int>(costmap_2d::LETHAL_OBSTACLE),
        linear_velocity, angular_velocity);
    };

  double footprint_cost = 0.0;
  if (isCollisionAtPose(initial_x, initial_y, initial_yaw, footprint_cost)) {
    log_collision(
      "当前位置", 0.0, initial_x, initial_y, initial_yaw, footprint_cost);
    return true;
  }
  if (max_allowed_time_to_collision_up_to_carrot_ <= 0.0 ||
    (std::fabs(linear_velocity) <= 1e-6 && std::fabs(angular_velocity) <= 1e-6))
  {
    return false;
  }

  double prediction_time = max_allowed_time_to_collision_up_to_carrot_;
  if (carrot_distance > 0.0 && std::fabs(linear_velocity) > 1e-6) {
    prediction_time = std::min(
      prediction_time,
      carrot_distance / std::fabs(linear_velocity));
  }
  if (prediction_time <= 0.0) {
    return false;
  }

  const double resolution = costmap_->getResolution();
  const double maximum_footprint_speed =
    std::fabs(linear_velocity) + std::fabs(angular_velocity) * footprint_radius_;
  const double time_step = std::clamp(
    resolution / maximum_footprint_speed,
    0.01,
    prediction_time);
  for (double time = time_step; time <= prediction_time + 1e-9; time += time_step) {
    double x = initial_x;
    double y = initial_y;
    const double yaw = initial_yaw + angular_velocity * time;
    if (std::fabs(angular_velocity) <= 1e-6) {
      x += linear_velocity * std::cos(initial_yaw) * time;
      y += linear_velocity * std::sin(initial_yaw) * time;
    } else {
      x += linear_velocity / angular_velocity *
        (std::sin(yaw) - std::sin(initial_yaw));
      y -= linear_velocity / angular_velocity *
        (std::cos(yaw) - std::cos(initial_yaw));
    }
    if (isCollisionAtPose(x, y, yaw, footprint_cost)) {
      log_collision("未来轨迹", time, x, y, yaw, footprint_cost);
      return true;
    }
  }
  return false;
}

bool RegulatedPurePursuitController::isPathBlockedAhead(int nearest_index) const
{
  if (path_collision_check_distance_ <= 0.0 || plan_.poses.size() < 2) {
    return false;
  }

  const int path_size = static_cast<int>(plan_.poses.size());
  const int start_index = std::clamp(nearest_index, 0, path_size - 1);
  double checked_distance = 0.0;
  for (int index = start_index; index + 1 < path_size; ++index) {
    const auto & start = plan_.poses[index];
    const auto & end = plan_.poses[index + 1];
    const double dx = end.pose.position.x - start.pose.position.x;
    const double dy = end.pose.position.y - start.pose.position.y;
    const double segment_length = std::hypot(dx, dy);
    if (segment_length <= 1e-6) {
      continue;
    }

    const double remaining_distance = path_collision_check_distance_ - checked_distance;
    const double distance_on_segment = std::min(segment_length, remaining_distance);
    const int sample_count = std::max(
      1, static_cast<int>(std::ceil(distance_on_segment / path_collision_sample_step_)));
    for (int sample_index = 1; sample_index <= sample_count; ++sample_index) {
      const double sample_distance = std::min(
        sample_index * path_collision_sample_step_, distance_on_segment);
      const double fraction = sample_distance / segment_length;
      geometry_msgs::msg::PoseStamped sample = start;
      sample.pose.position.x += fraction * dx;
      sample.pose.position.y += fraction * dy;

      geometry_msgs::msg::PoseStamped sample_in_costmap;
      if (!transformPose(sample, costmap_ros_->getGlobalFrameID(), sample_in_costmap)) {
        return true;
      }

      const double yaw = tf2::getYaw(sample_in_costmap.pose.orientation);
      double footprint_cost = 0.0;
      if (isCollisionAtPose(
          sample_in_costmap.pose.position.x,
          sample_in_costmap.pose.position.y,
          yaw,
          footprint_cost))
      {
        const auto node = node_.lock();
        if (node) {
          unsigned int map_x = 0;
          unsigned int map_y = 0;
          const double path_distance = checked_distance + sample_distance;
          if (costmap_->worldToMap(
              sample_in_costmap.pose.position.x,
              sample_in_costmap.pose.position.y,
              map_x,
              map_y))
          {
            RCLCPP_ERROR(
              node->get_logger(),
              "预测碰撞[前方路径]: path_distance=%.3fm, world=(%.3f, %.3f), "
              "grid=(%u, %u), yaw=%.3frad, center_cost=%u, footprint_cost=%.0f",
              path_distance,
              sample_in_costmap.pose.position.x,
              sample_in_costmap.pose.position.y,
              map_x, map_y, yaw,
              static_cast<unsigned int>(costmap_->getCost(map_x, map_y)),
              footprint_cost);
          } else {
            RCLCPP_ERROR(
              node->get_logger(),
              "预测碰撞[前方路径]: path_distance=%.3fm, world=(%.3f, %.3f), "
              "超出 local_costmap, yaw=%.3frad, footprint_cost=%.0f",
              path_distance,
              sample_in_costmap.pose.position.x,
              sample_in_costmap.pose.position.y,
              yaw, footprint_cost);
          }
        }
        return true;
      }
    }

    checked_distance += segment_length;
    if (checked_distance >= path_collision_check_distance_ - 1e-9) {
      break;
    }
  }
  return false;
}

bool RegulatedPurePursuitController::isCollisionAtPose(
  double x,
  double y,
  double yaw,
  double & footprint_cost) const
{
  footprint_cost = collision_checker_.footprintCostAtPose(
    x, y, yaw, footprint_);
  return footprint_cost < 0.0 ||
         footprint_cost >= costmap_2d::LETHAL_OBSTACLE;
}

}  // namespace regulated_pure_pursuit_controller

PLUGINLIB_EXPORT_CLASS(
  regulated_pure_pursuit_controller::RegulatedPurePursuitController,
  controller::Controller)
