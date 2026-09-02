#include "planner/planner_server.hpp"

#include <chrono>
#include <cmath>
#include <functional>
#include <stdexcept>
#include <utility>

#include "pluginlib/exceptions.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/exceptions.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace planner
{

using namespace std::chrono_literals;

PlannerServer::PlannerServer(const rclcpp::NodeOptions & options)
: Node("planner_server", options),
  planner_loader_("planner", "planner::GlobalPlanner")
{
  planner_ids_ = declare_parameter<std::vector<std::string>>(
    "planner_plugins", std::vector<std::string>{"GridBased"});
  costmap_update_timeout_ =
    declare_parameter<double>("costmap_update_timeout", 2.0);
  expected_planner_frequency_ =
    declare_parameter<double>("expected_planner_frequency", 1.0);

  costmap_update_timeout_ = std::max(0.0, costmap_update_timeout_);
  expected_planner_frequency_ = std::max(0.0, expected_planner_frequency_);

  plan_publisher_ = create_publisher<nav_msgs::msg::Path>(
    "plan", rclcpp::QoS(1).reliable().transient_local());
  plan_marker_publisher_ = create_publisher<visualization_msgs::msg::Marker>(
    "global_path_smooth_marker", rclcpp::QoS(1).reliable().transient_local());
}

PlannerServer::~PlannerServer()
{
  {
    std::lock_guard<std::mutex> lock(planning_thread_mutex_);
    if (planning_thread_.joinable()) {
      planning_thread_.join();
    }
  }

  for (auto & planner_entry : planners_) {
    try {
      planner_entry.second->deactivate();
      planner_entry.second->cleanup();
    } catch (const std::exception & ex) {
      RCLCPP_ERROR(
        get_logger(), "清理规划插件 %s 失败: %s",
        planner_entry.first.c_str(), ex.what());
    }
  }
}

void PlannerServer::initialize()
{
  if (initialized_) {
    return;
  }

  costmap_ros_ = std::make_shared<costmap_2d::Costmap2DROS>(
    "global_costmap");
  tf_buffer_ = costmap_ros_->getTfBuffer();
  if (!tf_buffer_) {
    throw std::runtime_error("global_costmap 没有可用的 TF Buffer");
  }
  loadPlannerPlugins();

  action_server_ = rclcpp_action::create_server<ComputePathToPose>(
    shared_from_this(),
    "compute_path_to_pose",
    std::bind(
      &PlannerServer::handleGoal, this,
      std::placeholders::_1, std::placeholders::_2),
    std::bind(
      &PlannerServer::handleCancel, this,
      std::placeholders::_1),
    std::bind(
      &PlannerServer::handleAccepted, this,
      std::placeholders::_1));

  initialized_ = true;
  RCLCPP_INFO(
    get_logger(), "PlannerServer 已启动，加载了 %zu 个规划插件",
    planners_.size());
}

nav_msgs::msg::Path PlannerServer::getPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal,
  const std::string & planner_id)
{
  const std::string selected_id = resolvePlannerId(planner_id);
  const auto planner_it = planners_.find(selected_id);
  if (planner_it == planners_.end()) {
    throw std::runtime_error("没有找到规划插件: " + selected_id);
  }
  return planner_it->second->createPlan(start, goal);
}

std::shared_ptr<costmap_2d::Costmap2DROS> PlannerServer::getCostmapROS() const
{
  return costmap_ros_;
}

rclcpp_action::GoalResponse PlannerServer::handleGoal(
  const rclcpp_action::GoalUUID & uuid,
  std::shared_ptr<const ComputePathToPose::Goal> goal)
{
  (void)uuid;

  try {
    (void)resolvePlannerId(goal->planner_id);
  } catch (const std::exception & ex) {
    RCLCPP_WARN(get_logger(), "拒绝规划请求: %s", ex.what());
    return rclcpp_action::GoalResponse::REJECT;
  }

  bool expected = false;
  if (!planning_in_progress_.compare_exchange_strong(expected, true)) {
    RCLCPP_WARN(get_logger(), "已有规划任务正在执行，拒绝新的规划请求");
    return rclcpp_action::GoalResponse::REJECT;
  }

  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse PlannerServer::handleCancel(
  const std::shared_ptr<GoalHandleComputePathToPose> goal_handle)
{
  (void)goal_handle;
  RCLCPP_INFO(get_logger(), "收到取消规划请求");
  return rclcpp_action::CancelResponse::ACCEPT;
}

void PlannerServer::handleAccepted(
  const std::shared_ptr<GoalHandleComputePathToPose> goal_handle)
{
  std::lock_guard<std::mutex> lock(planning_thread_mutex_);
  if (planning_thread_.joinable()) {
    planning_thread_.join();
  }
  planning_thread_ = std::thread(
    &PlannerServer::computePlan, this, goal_handle);
}

void PlannerServer::computePlan(
  const std::shared_ptr<GoalHandleComputePathToPose> goal_handle)
{
  struct PlanningFlagGuard
  {
    explicit PlanningFlagGuard(std::atomic_bool & flag)
    : flag_(flag) {}
    ~PlanningFlagGuard() {flag_.store(false);}
    std::atomic_bool & flag_;
  } planning_guard(planning_in_progress_);

  const auto begin = std::chrono::steady_clock::now();
  auto result = std::make_shared<ComputePathToPose::Result>();
  const auto goal = goal_handle->get_goal();

  try {
    if (!waitForCostmap(goal_handle)) {
      if (goal_handle->is_canceling()) {
        goal_handle->canceled(result);
      } else {
        goal_handle->abort(result);
      }
      return;
    }

    geometry_msgs::msg::PoseStamped start;
    if (!getStartPose(*goal, start)) {
      RCLCPP_ERROR(get_logger(), "无法获得规划起点");
      goal_handle->abort(result);
      return;
    }

    geometry_msgs::msg::PoseStamped global_start;
    geometry_msgs::msg::PoseStamped global_goal;
    if (!transformPoseToGlobalFrame(start, global_start) ||
      !transformPoseToGlobalFrame(goal->goal, global_goal))
    {
      goal_handle->abort(result);
      return;
    }

    if (goal_handle->is_canceling()) {
      goal_handle->canceled(result);
      return;
    }

    result->path = getPlan(global_start, global_goal, goal->planner_id);
    if (goal_handle->is_canceling()) {
      goal_handle->canceled(result);
      return;
    }

    if (result->path.poses.empty()) {
      RCLCPP_WARN(get_logger(), "规划插件返回了空路径");
      goal_handle->abort(result);
      return;
    }

    const auto elapsed = std::chrono::steady_clock::now() - begin;
    result->planning_time = rclcpp::Duration(elapsed);
    publishPlan(result->path);

    const double elapsed_seconds =
      std::chrono::duration<double>(elapsed).count();
    if (expected_planner_frequency_ > 0.0 &&
      elapsed_seconds > 1.0 / expected_planner_frequency_)
    {
      RCLCPP_WARN(
        get_logger(),
        "规划耗时 %.3f s，超过期望周期 %.3f s",
        elapsed_seconds, 1.0 / expected_planner_frequency_);
    }

    goal_handle->succeed(result);
    RCLCPP_INFO(
      get_logger(), "规划成功，路径包含 %zu 个点，耗时 %.3f s",
      result->path.poses.size(), elapsed_seconds);
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(get_logger(), "路径规划失败: %s", ex.what());
    goal_handle->abort(result);
  }
}

bool PlannerServer::waitForCostmap(
  const std::shared_ptr<GoalHandleComputePathToPose> & goal_handle)
{
  const auto begin = std::chrono::steady_clock::now();
  while (rclcpp::ok() && !costmap_ros_->isCurrent()) {
    if (goal_handle->is_canceling()) {
      return false;
    }

    const double elapsed = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - begin).count();
    if (costmap_update_timeout_ > 0.0 &&
      elapsed >= costmap_update_timeout_)
    {
      RCLCPP_ERROR(
        get_logger(), "等待 global_costmap 更新超时: %.3f s", elapsed);
      return false;
    }
    std::this_thread::sleep_for(20ms);
  }
  return rclcpp::ok();
}

bool PlannerServer::getStartPose(
  const ComputePathToPose::Goal & goal,
  geometry_msgs::msg::PoseStamped & start)
{
  if (goal.use_start) {
    start = goal.start;
    return true;
  }

  double robot_x = 0.0;
  double robot_y = 0.0;
  double robot_yaw = 0.0;
  if (!costmap_ros_->getRobotPose(robot_x, robot_y, robot_yaw)) {
    return false;
  }

  start.header.stamp = now();
  start.header.frame_id =
    costmap_ros_->getLayeredCostmap()->getGlobalFrameID();
  start.pose.position.x = robot_x;
  start.pose.position.y = robot_y;
  start.pose.orientation.w = std::cos(robot_yaw * 0.5);
  start.pose.orientation.z = std::sin(robot_yaw * 0.5);
  return true;
}

bool PlannerServer::transformPoseToGlobalFrame(
  const geometry_msgs::msg::PoseStamped & input,
  geometry_msgs::msg::PoseStamped & output)
{
  const std::string global_frame =
    costmap_ros_->getLayeredCostmap()->getGlobalFrameID();
  if (input.header.frame_id.empty()) {
    RCLCPP_ERROR(get_logger(), "规划位姿的 frame_id 为空");
    return false;
  }
  if (input.header.frame_id == global_frame) {
    output = input;
    return true;
  }

  try {
    const auto transform = tf_buffer_->lookupTransform(
      global_frame, input.header.frame_id, tf2::TimePointZero);
    tf2::doTransform(input, output, transform);
    output.header.frame_id = global_frame;
    return true;
  } catch (const tf2::TransformException & ex) {
    RCLCPP_ERROR(
      get_logger(), "无法把规划位姿从 %s 转换到 %s: %s",
      input.header.frame_id.c_str(), global_frame.c_str(), ex.what());
    return false;
  }
}

std::string PlannerServer::resolvePlannerId(
  const std::string & requested_id) const
{
  if (!requested_id.empty()) {
    if (planners_.find(requested_id) == planners_.end()) {
      throw std::runtime_error("未知 planner_id: " + requested_id);
    }
    return requested_id;
  }

  if (planner_ids_.size() == 1) {
    return planner_ids_.front();
  }
  throw std::runtime_error(
          "配置了多个规划插件时，planner_id 不能为空");
}

void PlannerServer::publishPlan(const nav_msgs::msg::Path & path)
{
  plan_publisher_->publish(path);

  visualization_msgs::msg::Marker marker;
  marker.header = path.header;
  marker.header.stamp = now();
  marker.ns = "global_path_smooth_points";
  marker.id = 0;
  marker.type = visualization_msgs::msg::Marker::SPHERE_LIST;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.pose.orientation.w = 1.0;
  marker.scale.x = 0.08;
  marker.scale.y = 0.08;
  marker.scale.z = 0.08;
  marker.color.a = 1.0;
  marker.color.b = 1.0;
  marker.points.reserve(path.poses.size());
  for (const auto & pose : path.poses) {
    geometry_msgs::msg::Point point;
    point.x = pose.pose.position.x;
    point.y = pose.pose.position.y;
    point.z = 0.05;
    marker.points.push_back(point);
  }
  plan_marker_publisher_->publish(marker);
}

void PlannerServer::loadPlannerPlugins()
{
  if (planner_ids_.empty()) {
    throw std::runtime_error("planner_plugins 不能为空");
  }

  planner_types_.clear();
  planner_types_.reserve(planner_ids_.size());
  const auto parent = shared_from_this();

  for (const auto & planner_id : planner_ids_) {
    const std::string parameter_name = planner_id + ".plugin";
    const std::string default_type =
      planner_id == "GridBased" ? "a_star_planner::AStarPlanner" : "";
    const std::string planner_type =
      declare_parameter<std::string>(parameter_name, default_type);
    if (planner_type.empty()) {
      throw std::runtime_error(
              "规划插件 " + planner_id + " 没有配置 plugin 类型");
    }

    try {
      auto planner = planner_loader_.createSharedInstance(planner_type);
      planner->configure(
        parent, planner_id, tf_buffer_, costmap_ros_);
      planner->activate();
      planners_[planner_id] = planner;
      planner_types_.push_back(planner_type);
      RCLCPP_INFO(
        get_logger(), "已加载规划插件 %s (%s)",
        planner_id.c_str(), planner_type.c_str());
    } catch (const pluginlib::PluginlibException & ex) {
      throw std::runtime_error(
              "无法加载规划插件 " + planner_id + " (" +
              planner_type + "): " + ex.what());
    }
  }
}

}  // namespace planner
