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

geometry_msgs::msg::TransformStamped invertPlanarTransform(
  const geometry_msgs::msg::TransformStamped & transform)
{
  geometry_msgs::msg::TransformStamped inverse;
  inverse.header.stamp = transform.header.stamp;
  inverse.header.frame_id = transform.child_frame_id;
  inverse.child_frame_id = transform.header.frame_id;

  const double yaw = tf2::getYaw(transform.transform.rotation);
  const double cos_yaw = std::cos(yaw);
  const double sin_yaw = std::sin(yaw);
  const double x = transform.transform.translation.x;
  const double y = transform.transform.translation.y;
  inverse.transform.translation.x = -cos_yaw * x - sin_yaw * y;
  inverse.transform.translation.y = sin_yaw * x - cos_yaw * y;
  inverse.transform.translation.z = -transform.transform.translation.z;
  inverse.transform.rotation.z = -std::sin(0.5 * yaw);
  inverse.transform.rotation.w = std::cos(0.5 * yaw);
  return inverse;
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
  transform_tolerance_ = node->declare_parameter<double>(
    name_ + ".transform_tolerance", 0.5);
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
  transform_tolerance_ = std::max(0.0, transform_tolerance_);
  footprint_ = costmap_ros_->getRobotFootprint();
  footprint_radius_ = 0.0;
  for (const auto & point : footprint_) {
    footprint_radius_ = std::max(footprint_radius_, std::hypot(point.x, point.y));
  }
  collision_checker_.setCostmap(&costmap_snapshot_);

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
  last_projection_segment_index_ = 0;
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

  // One map/footprint snapshot for ALL collision checks in this control cycle.
  captureCostmapSnapshot();
  TransformSnapshot transforms;
  if (!captureTransformSnapshot(pose, transforms)) {
    throw controller::ControllerTFError("无法获取控制周期的统一 TF 快照");
  }
  const auto & robot_in_plan = transforms.robot_in_plan;

  PathProjection projection;
  if (!find_nearest_path_projection(
      plan_.poses,
      robot_in_plan.pose.position.x,
      robot_in_plan.pose.position.y,
      last_projection_segment_index_,
      std::max(2.0, 4.0 * base_lookahead_),
      projection,
      path_relocalize_distance_))
  {
    throw controller::NoValidControl("无法找到机器人在路径上的最近投影位置");
  }
  last_projection_segment_index_ = projection.segment_start_index;

  const double lateral_error = projection.lateral_error;
  const double lookahead_distance = compute_adaptive_look_ahead_distance(
    plan_.poses,
    curvatures_,
    projection,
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
  int lookahead_index = projection.segment_start_index;
  if (!find_look_ahead_point(
      plan_.poses, projection, lookahead_distance,
      lookahead_pose, lookahead_index))
  {
    throw controller::InvalidPath("无法计算路径前视点");
  }
  const double preview_max_curvature = compute_max_path_curvature(
    curvatures_, projection.segment_start_index, lookahead_index);
  std::ostringstream debug_text;
  debug_text << std::fixed << std::setprecision(2)
             << "e_y=" << lateral_error << "m";
  debug_text_ = debug_text.str();

  geometry_msgs::msg::PoseStamped lookahead_in_base;
  if (!transformPlanPoseToBase(lookahead_pose, transforms, lookahead_in_base))
  {
    throw controller::ControllerTFError("无法把前视点转换到机器人坐标系");
  }
  publishLookaheadPoint(lookahead_pose);

  geometry_msgs::msg::PoseStamped goal_in_base;
  if (!transformPlanPoseToBase(plan_.poses.back(), transforms, goal_in_base))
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
    if (isPathBlockedAhead(projection, transforms.plan_to_costmap)) {
      throw controller::CollisionAhead("前方路径在 local_costmap 中被阻挡");
    }
    if (isCollisionImminent(transforms.robot_in_costmap, command, carrot_distance)) {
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

void RegulatedPurePursuitController::captureCostmapSnapshot()
{
  costmap_ros_->getCostmapSnapshot(costmap_snapshot_, footprint_);
  if (costmap_snapshot_.getSizeInCellsX() == 0 ||
    costmap_snapshot_.getSizeInCellsY() == 0 || footprint_.size() < 3)
  {
    throw controller::NoValidControl("local costmap 地图或 footprint 快照无效");
  }
  // No live-map lock is held during geometry calculations or collision checks.
  footprint_radius_ = 0.0;
  for (const auto & p : footprint_) {
    footprint_radius_ = std::max(footprint_radius_, std::hypot(p.x, p.y));
  }
}

bool RegulatedPurePursuitController::captureTransformSnapshot(
  const geometry_msgs::msg::PoseStamped & robot_pose,
  TransformSnapshot & snapshot) const
{
  const auto node = node_.lock();
  if (!node || !tf_buffer_ || !costmap_ros_) {
    return false;
  }

  const std::string & plan_frame = plan_.header.frame_id;
  const std::string & base_frame = costmap_ros_->getBaseFrameID();
  const std::string & costmap_frame = costmap_ros_->getGlobalFrameID();
  if (robot_pose.header.frame_id != costmap_frame) {
    RCLCPP_ERROR(
      node->get_logger(), "RPP 机器人位姿坐标系为 %s，期望 %s",
      robot_pose.header.frame_id.c_str(), costmap_frame.c_str());
    return false;
  }

  try {
    if (plan_frame == costmap_frame) {
      snapshot.stamp = robot_pose.header.stamp;
      snapshot.plan_to_costmap.header.stamp = robot_pose.header.stamp;
      snapshot.plan_to_costmap.header.frame_id = costmap_frame;
      snapshot.plan_to_costmap.child_frame_id = plan_frame;
      snapshot.plan_to_costmap.transform.rotation.w = 1.0;
      snapshot.costmap_to_plan = snapshot.plan_to_costmap;
    } else {
      // Cache the latest localization transform once; all calculations below reuse it.
      snapshot.plan_to_costmap = tf_buffer_->lookupTransform(
        costmap_frame, plan_frame, tf2::TimePointZero);
      snapshot.stamp = rclcpp::Time(
        snapshot.plan_to_costmap.header.stamp,
        node->get_clock()->get_clock_type());
      const double transform_age = (node->now() - snapshot.stamp).seconds();
      // AMCL intentionally future-dates map -> odom by its transform tolerance.
      // Only reject a transform that is stale in the past.
      if (transform_tolerance_ > 0.0 && transform_age > transform_tolerance_)
      {
        RCLCPP_ERROR_THROTTLE(
          node->get_logger(), *node->get_clock(), 2000,
          "RPP TF 快照已过期: age=%.3f s, tolerance=%.3f s",
          transform_age, transform_tolerance_);
        return false;
      }
      snapshot.costmap_to_plan = invertPlanarTransform(snapshot.plan_to_costmap);
    }

    snapshot.robot_in_costmap = robot_pose;
    if (!transformPoseUsingSnapshot(
        robot_pose, snapshot.costmap_to_plan, snapshot.robot_in_plan))
    {
      return false;
    }

    // Build costmap -> base from the fixed robot pose without another TF query.
    const double robot_yaw = tf2::getYaw(robot_pose.pose.orientation);
    const double cos_yaw = std::cos(robot_yaw);
    const double sin_yaw = std::sin(robot_yaw);
    const double robot_x = robot_pose.pose.position.x;
    const double robot_y = robot_pose.pose.position.y;
    snapshot.costmap_to_base.header.stamp = snapshot.stamp;
    snapshot.costmap_to_base.header.frame_id = base_frame;
    snapshot.costmap_to_base.child_frame_id = costmap_frame;
    snapshot.costmap_to_base.transform.translation.x =
      -cos_yaw * robot_x - sin_yaw * robot_y;
    snapshot.costmap_to_base.transform.translation.y =
      sin_yaw * robot_x - cos_yaw * robot_y;
    snapshot.costmap_to_base.transform.translation.z =
      -robot_pose.pose.position.z;
    snapshot.costmap_to_base.transform.rotation.z = -std::sin(0.5 * robot_yaw);
    snapshot.costmap_to_base.transform.rotation.w = std::cos(0.5 * robot_yaw);
    return true;
  } catch (const tf2::TransformException & ex) {
    RCLCPP_ERROR(
      node->get_logger(), "RPP 获取统一 TF 快照失败: %s", ex.what());
    return false;
  }
}

bool RegulatedPurePursuitController::transformPoseUsingSnapshot(
  const geometry_msgs::msg::PoseStamped & input,
  const geometry_msgs::msg::TransformStamped & transform,
  geometry_msgs::msg::PoseStamped & output) const
{
  std::string source_frame = input.header.frame_id;
  if (source_frame.empty()) {
    source_frame = transform.child_frame_id;
  }
  if (source_frame.empty()) {
    return false;
  }
  if (source_frame != transform.child_frame_id) {
    return false;
  }

  auto stamped_input = input;
  stamped_input.header.frame_id = source_frame;
  stamped_input.header.stamp = transform.header.stamp;
  tf2::doTransform(stamped_input, output, transform);
  output.header.stamp = transform.header.stamp;
  output.header.frame_id = transform.header.frame_id;
  return true;
}

bool RegulatedPurePursuitController::transformPlanPoseToBase(
  const geometry_msgs::msg::PoseStamped & input,
  const TransformSnapshot & snapshot,
  geometry_msgs::msg::PoseStamped & output) const
{
  geometry_msgs::msg::PoseStamped pose_in_costmap;
  return transformPoseUsingSnapshot(input, snapshot.plan_to_costmap, pose_in_costmap) &&
         transformPoseUsingSnapshot(pose_in_costmap, snapshot.costmap_to_base, output);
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
      if (!costmap_snapshot_.worldToMap(x, y, map_x, map_y)) {
        RCLCPP_ERROR(
          node->get_logger(),
          "预测碰撞[%s]: t=%.3fs, world=(%.3f, %.3f), 超出 local_costmap, "
          "yaw=%.3frad, footprint_cost=%.0f, v=%.3fm/s, w=%.3frad/s",
          stage, time, x, y, yaw, footprint_cost,
          linear_velocity, angular_velocity);
        return;
      }

      const unsigned char center_cost = costmap_snapshot_.getCost(map_x, map_y);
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

  const double resolution = costmap_snapshot_.getResolution();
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

bool RegulatedPurePursuitController::isPathBlockedAhead(
  const PathProjection & projection,
  const geometry_msgs::msg::TransformStamped & plan_to_costmap) const
{
  if (path_collision_check_distance_ <= 0.0 || plan_.poses.size() < 2) {
    return false;
  }

  const int path_size = static_cast<int>(plan_.poses.size());
  const int start_segment = std::clamp(
    projection.segment_start_index, 0, path_size - 2);
  const double start_fraction = std::clamp(projection.fraction, 0.0, 1.0);
  double checked_distance = 0.0;
  for (int index = start_segment; index + 1 < path_size; ++index) {
    const auto & start = plan_.poses[index];
    const auto & end = plan_.poses[index + 1];
    const double dx = end.pose.position.x - start.pose.position.x;
    const double dy = end.pose.position.y - start.pose.position.y;
    const double segment_length = std::hypot(dx, dy);
    if (segment_length <= 1e-6) {
      continue;
    }

    const double segment_start_fraction = index == start_segment ? start_fraction : 0.0;
    const double available_length = (1.0 - segment_start_fraction) * segment_length;
    if (available_length <= 1e-9) {
      continue;
    }
    const double remaining_distance = path_collision_check_distance_ - checked_distance;
    const double distance_on_segment = std::min(available_length, remaining_distance);
    const int sample_count = std::max(
      1, static_cast<int>(std::ceil(distance_on_segment / path_collision_sample_step_)));
    for (int sample_index = 1; sample_index <= sample_count; ++sample_index) {
      const double sample_distance = std::min(
        sample_index * path_collision_sample_step_, distance_on_segment);
      const double fraction = segment_start_fraction + sample_distance / segment_length;
      const geometry_msgs::msg::PoseStamped sample =
        interpolate_path_pose(start, end, fraction);

      geometry_msgs::msg::PoseStamped sample_in_costmap;
      if (!transformPoseUsingSnapshot(sample, plan_to_costmap, sample_in_costmap)) {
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
          if (costmap_snapshot_.worldToMap(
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
              static_cast<unsigned int>(costmap_snapshot_.getCost(map_x, map_y)),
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

    checked_distance += distance_on_segment;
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
