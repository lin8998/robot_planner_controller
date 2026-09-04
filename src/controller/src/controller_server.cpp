#include "controller/controller_server.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <utility>

#include "controller/exceptions.hpp"
#include "pluginlib/exceptions.hpp"
#include "tf2/exceptions.h"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace controller
{

using namespace std::chrono_literals;

ControllerServer::ControllerServer(const rclcpp::NodeOptions & options)
: Node("controller_server", options),
  controller_loader_("controller", "controller::Controller")
{
  controller_ids_ = declare_parameter<std::vector<std::string>>(
    "controller_plugins", std::vector<std::string>{"FollowPath"});
  controller_frequency_ = declare_parameter<double>("controller_frequency", 20.0);
  costmap_update_timeout_ = declare_parameter<double>("costmap_update_timeout", 1.0);
  odom_wait_timeout_ = declare_parameter<double>("odom_wait_timeout", 1.0);
  odom_timeout_ = declare_parameter<double>("odom_timeout", 0.3);
  odom_stale_abort_timeout_ = declare_parameter<double>(
    "odom_stale_abort_timeout", 1.0);
  xy_goal_tolerance_ = declare_parameter<double>("xy_goal_tolerance", 0.15);
  yaw_goal_tolerance_ = declare_parameter<double>("yaw_goal_tolerance", 0.25);
  odom_topic_ = declare_parameter<std::string>("odom_topic", "/odom");
  collision_failure_topic_ = declare_parameter<std::string>(
    "collision_failure_topic", "/controller_server/collision_failure");

  controller_frequency_ = std::max(1.0, controller_frequency_);
  costmap_update_timeout_ = std::max(0.0, costmap_update_timeout_);
  odom_wait_timeout_ = std::max(0.0, odom_wait_timeout_);
  odom_timeout_ = std::max(0.0, odom_timeout_);
  odom_stale_abort_timeout_ = std::max(0.0, odom_stale_abort_timeout_);
  xy_goal_tolerance_ = std::max(0.0, xy_goal_tolerance_);
  yaw_goal_tolerance_ = std::max(0.0, yaw_goal_tolerance_);

  velocity_publisher_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 1);
  collision_failure_publisher_ = create_publisher<std_msgs::msg::Bool>(
    collision_failure_topic_, rclcpp::QoS(1).reliable());
  velocity_marker_publisher_ =
    create_publisher<visualization_msgs::msg::Marker>("cmd_marker", 1);
  odom_subscriber_ = create_subscription<nav_msgs::msg::Odometry>(
    odom_topic_, rclcpp::SensorDataQoS(),
    std::bind(&ControllerServer::odomCallback, this, std::placeholders::_1));
}

ControllerServer::~ControllerServer()
{
  {
    std::lock_guard<std::mutex> lock(control_thread_mutex_);
    if (control_thread_.joinable()) {
      control_thread_.join();
    }
  }

  for (auto & controller_entry : controllers_) {
    try {
      controller_entry.second->deactivate();
      controller_entry.second->cleanup();
    } catch (const std::exception & ex) {
      RCLCPP_ERROR(
        get_logger(), "清理控制插件 %s 失败: %s",
        controller_entry.first.c_str(), ex.what());
    }
  }
}

void ControllerServer::initialize()
{
  if (initialized_) {
    return;
  }

  costmap_ros_ = std::make_shared<costmap_2d::Costmap2DROS>("local_costmap");
  tf_buffer_ = costmap_ros_->getTfBuffer();
  if (!tf_buffer_) {
    throw std::runtime_error("local_costmap 没有可用的 TF Buffer");
  }

  loadControllerPlugins();
  action_server_ = rclcpp_action::create_server<FollowPath>(
    shared_from_this(),
    "follow_path",
    std::bind(
      &ControllerServer::handleGoal, this,
      std::placeholders::_1, std::placeholders::_2),
    std::bind(
      &ControllerServer::handleCancel, this,
      std::placeholders::_1),
    std::bind(
      &ControllerServer::handleAccepted, this,
      std::placeholders::_1));

  initialized_ = true;
  RCLCPP_INFO(
    get_logger(), "ControllerServer 已启动，加载了 %zu 个控制插件",
    controllers_.size());
}

std::shared_ptr<costmap_2d::Costmap2DROS> ControllerServer::getCostmapROS() const
{
  return costmap_ros_;
}

rclcpp_action::GoalResponse ControllerServer::handleGoal(
  const rclcpp_action::GoalUUID & uuid,
  std::shared_ptr<const FollowPath::Goal> goal)
{
  (void)uuid;

  if (goal->path.poses.empty() || goal->path.header.frame_id.empty()) {
    RCLCPP_WARN(get_logger(), "拒绝 FollowPath: 路径为空或 frame_id 为空");
    return rclcpp_action::GoalResponse::REJECT;
  }

  try {
    (void)resolveControllerId(goal->controller_id);
  } catch (const std::exception & ex) {
    RCLCPP_WARN(get_logger(), "拒绝 FollowPath: %s", ex.what());
    return rclcpp_action::GoalResponse::REJECT;
  }

  bool expected = false;
  if (!control_in_progress_.compare_exchange_strong(expected, true)) {
    RCLCPP_WARN(get_logger(), "已有路径跟踪任务正在执行，拒绝新的 FollowPath");
    return rclcpp_action::GoalResponse::REJECT;
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse ControllerServer::handleCancel(
  const std::shared_ptr<GoalHandleFollowPath> goal_handle)
{
  (void)goal_handle;
  RCLCPP_INFO(get_logger(), "收到取消路径跟踪请求");
  return rclcpp_action::CancelResponse::ACCEPT;
}

void ControllerServer::handleAccepted(
  const std::shared_ptr<GoalHandleFollowPath> goal_handle)
{
  std::lock_guard<std::mutex> lock(control_thread_mutex_);
  if (control_thread_.joinable()) {
    control_thread_.join();
  }
  control_thread_ = std::thread(
    &ControllerServer::followPath, this, goal_handle);
}

void ControllerServer::followPath(
  const std::shared_ptr<GoalHandleFollowPath> goal_handle)
{
  struct ControlFlagGuard
  {
    explicit ControlFlagGuard(std::atomic_bool & flag)
    : flag_(flag) {}
    ~ControlFlagGuard() {flag_.store(false);}
    std::atomic_bool & flag_;
  } control_guard(control_in_progress_);

  auto result = std::make_shared<FollowPath::Result>();
  const auto goal = goal_handle->get_goal();
  std_msgs::msg::Bool collision_failure;
  collision_failure.data = false;
  collision_failure_publisher_->publish(collision_failure);

  try {
    if (!waitForCostmap(goal_handle) || !waitForOdom(goal_handle)) {
      publishZeroVelocity();
      if (goal_handle->is_canceling()) {
        goal_handle->canceled(result);
      } else {
        goal_handle->abort(result);
      }
      return;
    }

    const std::string controller_id = resolveControllerId(goal->controller_id);
    auto controller = controllers_.at(controller_id);
    controller->setPlan(goal->path);
    auto goal_pose = goal->path.poses.back();
    if (goal_pose.header.frame_id.empty()) {
      goal_pose.header = goal->path.header;
    }

    rclcpp::WallRate loop_rate(controller_frequency_);
    auto costmap_stale_since = std::chrono::steady_clock::time_point{};
    auto odom_stale_since = std::chrono::steady_clock::time_point{};
    while (rclcpp::ok()) {
      if (goal_handle->is_canceling()) {
        publishZeroVelocity();
        goal_handle->canceled(result);
        return;
      }

      if (!costmap_ros_->isCurrent()) {
        publishZeroVelocity();
        if (costmap_stale_since == std::chrono::steady_clock::time_point{}) {
          costmap_stale_since = std::chrono::steady_clock::now();
        }
        const double stale_time = std::chrono::duration<double>(
          std::chrono::steady_clock::now() - costmap_stale_since).count();
        if (costmap_update_timeout_ > 0.0 && stale_time >= costmap_update_timeout_) {
          throw ControllerException("local_costmap 已超过允许时间未更新");
        }
        loop_rate.sleep();
        continue;
      }
      costmap_stale_since = std::chrono::steady_clock::time_point{};

      geometry_msgs::msg::PoseStamped robot_pose;
      if (!getRobotPose(robot_pose)) {
        throw ControllerTFError("无法获取机器人在 local_costmap 坐标系中的位姿");
      }

      geometry_msgs::msg::Twist velocity;
      if (!getCurrentVelocity(velocity)) {
        publishZeroVelocity();
        if (odom_stale_since == std::chrono::steady_clock::time_point{}) {
          odom_stale_since = std::chrono::steady_clock::now();
          RCLCPP_WARN(
            get_logger(),
            "/odom 超过 %.3f s 未更新，控制器停车等待",
            odom_timeout_);
        }
        const double stale_time = std::chrono::duration<double>(
          std::chrono::steady_clock::now() - odom_stale_since).count();
        if (odom_stale_abort_timeout_ > 0.0 &&
          stale_time >= odom_stale_abort_timeout_)
        {
          throw ControllerException(
                  "/odom 连续超时 " + std::to_string(stale_time) + " s");
        }
        loop_rate.sleep();
        continue;
      }
      if (odom_stale_since != std::chrono::steady_clock::time_point{}) {
        const double recovered_after = std::chrono::duration<double>(
          std::chrono::steady_clock::now() - odom_stale_since).count();
        RCLCPP_INFO(
          get_logger(), "/odom 已恢复，暂停控制 %.3f s", recovered_after);
        odom_stale_since = std::chrono::steady_clock::time_point{};
      }

      double euclidean_distance_to_goal = 0.0;
      if (isGoalReached(robot_pose, goal_pose, euclidean_distance_to_goal)) {
        publishZeroVelocity();
        goal_handle->succeed(result);
        RCLCPP_INFO(get_logger(), "路径跟踪完成");
        return;
      }

      const auto command = controller->computeVelocityCommands(robot_pose, velocity);
      publishVelocity(command, controller->getDebugText());

      auto feedback = std::make_shared<FollowPath::Feedback>();
      feedback->distance_to_goal = static_cast<float>(
        computeRemainingPathLength(robot_pose, goal->path));
      feedback->speed = static_cast<float>(
        std::hypot(command.twist.linear.x, command.twist.linear.y));
      goal_handle->publish_feedback(feedback);
      loop_rate.sleep();
    }

    publishZeroVelocity();
    goal_handle->abort(result);
  } catch (const CollisionAhead & ex) {
    publishZeroVelocity();
    collision_failure.data = true;
    collision_failure_publisher_->publish(collision_failure);
    RCLCPP_ERROR(get_logger(), "路径跟踪失败: %s", ex.what());
    if (goal_handle->is_canceling()) {
      goal_handle->canceled(result);
    } else {
      goal_handle->abort(result);
    }
  } catch (const std::exception & ex) {
    publishZeroVelocity();
    RCLCPP_ERROR(get_logger(), "路径跟踪失败: %s", ex.what());
    if (goal_handle->is_canceling()) {
      goal_handle->canceled(result);
    } else {
      goal_handle->abort(result);
    }
  }
}

void ControllerServer::loadControllerPlugins()
{
  if (controller_ids_.empty()) {
    throw std::runtime_error("controller_plugins 不能为空");
  }

  controller_types_.clear();
  controller_types_.reserve(controller_ids_.size());
  const auto parent = shared_from_this();
  for (const auto & controller_id : controller_ids_) {
    const std::string parameter_name = controller_id + ".plugin";
    const std::string default_type = controller_id == "FollowPath" ?
      "regulated_pure_pursuit_controller::RegulatedPurePursuitController" : "";
    const std::string controller_type =
      declare_parameter<std::string>(parameter_name, default_type);
    if (controller_type.empty()) {
      throw std::runtime_error(
              "控制插件 " + controller_id + " 没有配置 plugin 类型");
    }

    try {
      auto controller = controller_loader_.createSharedInstance(controller_type);
      controller->configure(parent, controller_id, tf_buffer_, costmap_ros_);
      controller->activate();
      controllers_[controller_id] = controller;
      controller_types_.push_back(controller_type);
      RCLCPP_INFO(
        get_logger(), "已加载控制插件 %s (%s)",
        controller_id.c_str(), controller_type.c_str());
    } catch (const pluginlib::PluginlibException & ex) {
      throw std::runtime_error(
              "无法加载控制插件 " + controller_id + " (" +
              controller_type + "): " + ex.what());
    }
  }
}

std::string ControllerServer::resolveControllerId(
  const std::string & requested_id) const
{
  if (!requested_id.empty()) {
    if (controllers_.find(requested_id) == controllers_.end()) {
      throw std::runtime_error("未知 controller_id: " + requested_id);
    }
    return requested_id;
  }
  if (controller_ids_.size() == 1) {
    return controller_ids_.front();
  }
  throw std::runtime_error(
          "配置了多个控制插件时，controller_id 不能为空");
}

bool ControllerServer::waitForCostmap(
  const std::shared_ptr<GoalHandleFollowPath> & goal_handle) const
{
  const auto begin = std::chrono::steady_clock::now();
  while (rclcpp::ok() && !costmap_ros_->isCurrent()) {
    if (goal_handle->is_canceling()) {
      return false;
    }
    const double elapsed = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - begin).count();
    if (costmap_update_timeout_ > 0.0 && elapsed >= costmap_update_timeout_) {
      RCLCPP_ERROR(get_logger(), "等待 local_costmap 更新超时: %.3f s", elapsed);
      return false;
    }
    std::this_thread::sleep_for(20ms);
  }
  return rclcpp::ok();
}

bool ControllerServer::waitForOdom(
  const std::shared_ptr<GoalHandleFollowPath> & goal_handle) const
{
  const auto begin = std::chrono::steady_clock::now();
  while (rclcpp::ok()) {
    geometry_msgs::msg::Twist velocity;
    if (getCurrentVelocity(velocity)) {
      return true;
    }
    if (goal_handle->is_canceling()) {
      return false;
    }
    const double elapsed = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - begin).count();
    if (odom_wait_timeout_ > 0.0 && elapsed >= odom_wait_timeout_) {
      RCLCPP_ERROR(get_logger(), "等待 /odom 超时: %.3f s", elapsed);
      return false;
    }
    std::this_thread::sleep_for(20ms);
  }
  return false;
}

bool ControllerServer::getRobotPose(geometry_msgs::msg::PoseStamped & pose) const
{
  double robot_x = 0.0;
  double robot_y = 0.0;
  double robot_yaw = 0.0;
  if (!costmap_ros_->getRobotPose(robot_x, robot_y, robot_yaw)) {
    return false;
  }

  pose.header.stamp = now();
  pose.header.frame_id = costmap_ros_->getGlobalFrameID();
  pose.pose.position.x = robot_x;
  pose.pose.position.y = robot_y;
  pose.pose.orientation.z = std::sin(robot_yaw * 0.5);
  pose.pose.orientation.w = std::cos(robot_yaw * 0.5);
  return true;
}

bool ControllerServer::transformPose(
  const geometry_msgs::msg::PoseStamped & input,
  const std::string & target_frame,
  geometry_msgs::msg::PoseStamped & output) const
{
  if (input.header.frame_id.empty()) {
    return false;
  }
  if (input.header.frame_id == target_frame) {
    output = input;
    return true;
  }

  try {
    const auto transform = tf_buffer_->lookupTransform(
      target_frame, input.header.frame_id, tf2::TimePointZero);
    tf2::doTransform(input, output, transform);
    output.header.frame_id = target_frame;
    return true;
  } catch (const tf2::TransformException & ex) {
    RCLCPP_ERROR(
      get_logger(), "无法把位姿从 %s 转换到 %s: %s",
      input.header.frame_id.c_str(), target_frame.c_str(), ex.what());
    return false;
  }
}

bool ControllerServer::isGoalReached(
  const geometry_msgs::msg::PoseStamped & robot_pose,
  const geometry_msgs::msg::PoseStamped & goal_pose,
  double & euclidean_distance_to_goal) const
{
  geometry_msgs::msg::PoseStamped local_goal;
  if (!transformPose(goal_pose, robot_pose.header.frame_id, local_goal)) {
    throw ControllerTFError("无法把路径终点转换到 local_costmap 坐标系");
  }
  euclidean_distance_to_goal = std::hypot(
    local_goal.pose.position.x - robot_pose.pose.position.x,
    local_goal.pose.position.y - robot_pose.pose.position.y);
  const double goal_yaw = tf2::getYaw(local_goal.pose.orientation);
  const double robot_yaw = tf2::getYaw(robot_pose.pose.orientation);
  const double yaw_error = std::atan2(
    std::sin(goal_yaw - robot_yaw),
    std::cos(goal_yaw - robot_yaw));
  return euclidean_distance_to_goal <= xy_goal_tolerance_ &&
         std::fabs(yaw_error) <= yaw_goal_tolerance_;
}

double ControllerServer::computeRemainingPathLength(
  const geometry_msgs::msg::PoseStamped & robot_pose,
  const nav_msgs::msg::Path & path) const
{
  if (path.poses.empty() || path.header.frame_id.empty()) {
    return 0.0;
  }

  geometry_msgs::msg::PoseStamped robot_in_path;
  if (!transformPose(robot_pose, path.header.frame_id, robot_in_path)) {
    throw ControllerTFError("无法把机器人位姿转换到路径坐标系以计算剩余距离");
  }

  size_t nearest_index = 0;
  double nearest_distance = std::numeric_limits<double>::infinity();
  for (size_t index = 0; index < path.poses.size(); ++index) {
    const auto & path_point = path.poses[index].pose.position;
    const double distance = std::hypot(
      robot_in_path.pose.position.x - path_point.x,
      robot_in_path.pose.position.y - path_point.y);
    if (distance < nearest_distance) {
      nearest_distance = distance;
      nearest_index = index;
    }
  }

  double remaining_length = 0.0;
  for (size_t index = nearest_index; index + 1 < path.poses.size(); ++index) {
    const auto & current = path.poses[index].pose.position;
    const auto & next = path.poses[index + 1].pose.position;
    remaining_length += std::hypot(next.x - current.x, next.y - current.y);
  }
  return remaining_length;
}

bool ControllerServer::getCurrentVelocity(geometry_msgs::msg::Twist & velocity) const
{
  std::lock_guard<std::mutex> lock(odom_mutex_);
  if (!has_odom_) {
    return false;
  }
  if (odom_timeout_ > 0.0) {
    const double age = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - last_odom_time_).count();
    if (age > odom_timeout_) {
      return false;
    }
  }
  velocity = current_velocity_;
  return true;
}

void ControllerServer::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(odom_mutex_);
  current_velocity_ = msg->twist.twist;
  last_odom_time_ = std::chrono::steady_clock::now();
  has_odom_ = true;
}

void ControllerServer::publishVelocity(
  const geometry_msgs::msg::TwistStamped & command,
  const std::string & debug_text)
{
  velocity_publisher_->publish(command.twist);
  publishVelocityMarker(command.twist, debug_text);
}

void ControllerServer::publishZeroVelocity()
{
  const geometry_msgs::msg::Twist zero_velocity;
  velocity_publisher_->publish(zero_velocity);
  publishVelocityMarker(zero_velocity);
}

void ControllerServer::publishVelocityMarker(
  const geometry_msgs::msg::Twist & velocity,
  const std::string & debug_text)
{
  if (!velocity_marker_publisher_) {
    return;
  }

  visualization_msgs::msg::Marker marker;
  marker.header.stamp = now();
  marker.header.frame_id = costmap_ros_ ? costmap_ros_->getBaseFrameID() : "base_footprint";
  marker.ns = "debug_text";
  marker.id = 0;
  marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.pose.position.z = 0.9;
  marker.pose.orientation.w = 1.0;
  marker.scale.z = 0.15;
  marker.color.a = 1.0;
  marker.color.b = 1.0;

  std::ostringstream text;
  const double angular_velocity_degrees =
    velocity.angular.z * 180.0 / std::acos(-1.0);
  text << std::fixed << std::setprecision(2)
       << "v=" << velocity.linear.x << "m/s"
       << "\nw=" << angular_velocity_degrees << "deg/s";
  if (!debug_text.empty()) {
    text << "\n" << debug_text;
  }
  marker.text = text.str();
  velocity_marker_publisher_->publish(marker);
}

}  // namespace controller
