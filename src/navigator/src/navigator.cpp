#include "navigator/navigator.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <stdexcept>
#include <utility>

#include "rclcpp/duration.hpp"
#include "tf2/exceptions.h"
#include "tf2/utils.h"

namespace navigator
{

Navigator::Navigator(const rclcpp::NodeOptions & options)
: Node("navigator", options)
{
  tick_frequency_ = declare_parameter<double>("tick_frequency", 20.0);
  transform_tolerance_ = declare_parameter<double>("transform_tolerance", 0.5);
  global_frame_ = declare_parameter<std::string>("global_frame", "map");
  robot_base_frame_ = declare_parameter<std::string>("robot_base_frame", "base_footprint");
  planner_id_ = declare_parameter<std::string>("planner_id", "GridBased");
  controller_id_ = declare_parameter<std::string>("controller_id", "FollowPath");
  goal_checker_id_ = declare_parameter<std::string>("goal_checker_id", "");

  tick_frequency_ = std::max(1.0, tick_frequency_);
  transform_tolerance_ = std::max(0.0, transform_tolerance_);
}

Navigator::~Navigator()
{
  std::lock_guard<std::mutex> lock(navigation_mutex_);
  if (state_machine_ && state_machine_->isRunning()) {
    state_machine_->cancel();
  }
}

void Navigator::initialize()
{
  if (initialized_) {
    return;
  }

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(
    *tf_buffer_, this, true);

  state_machine_ = std::make_unique<state_machine::StateMachine>();
  state_machine_->configure(shared_from_this());

  action_server_ = rclcpp_action::create_server<NavigateToPose>(
    shared_from_this(),
    "navigate_to_pose",
    std::bind(
      &Navigator::handleGoal, this,
      std::placeholders::_1, std::placeholders::_2),
    std::bind(
      &Navigator::handleCancel, this,
      std::placeholders::_1),
    std::bind(
      &Navigator::handleAccepted, this,
      std::placeholders::_1));

  const auto period = std::chrono::duration<double>(1.0 / tick_frequency_);
  navigation_timer_ = create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(period),
    std::bind(&Navigator::navigationTick, this));

  initialized_ = true;
  RCLCPP_INFO(get_logger(), "Navigator 已启动，状态机频率 %.1f Hz", tick_frequency_);
}

rclcpp_action::GoalResponse Navigator::handleGoal(
  const rclcpp_action::GoalUUID & uuid,
  std::shared_ptr<const NavigateToPose::Goal> goal)
{
  (void)uuid;

  if (goal->pose.header.frame_id.empty() ||
    !std::isfinite(goal->pose.pose.position.x) ||
    !std::isfinite(goal->pose.pose.position.y))
  {
    RCLCPP_WARN(get_logger(), "拒绝 NavigateToPose: 目标位姿无效");
    return rclcpp_action::GoalResponse::REJECT;
  }
  if (!goal->behavior_tree.empty()) {
    RCLCPP_WARN(get_logger(), "当前状态机 Navigator 不支持自定义 behavior_tree");
    return rclcpp_action::GoalResponse::REJECT;
  }

  bool expected = false;
  if (!navigation_in_progress_.compare_exchange_strong(expected, true)) {
    RCLCPP_WARN(get_logger(), "已有导航任务正在执行，拒绝新的 NavigateToPose");
    return rclcpp_action::GoalResponse::REJECT;
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse Navigator::handleCancel(
  const std::shared_ptr<GoalHandleNavigateToPose> goal_handle)
{
  (void)goal_handle;
  cancel_requested_.store(true);
  RCLCPP_INFO(get_logger(), "收到取消导航请求");
  return rclcpp_action::CancelResponse::ACCEPT;
}

void Navigator::handleAccepted(
  const std::shared_ptr<GoalHandleNavigateToPose> goal_handle)
{
  std::lock_guard<std::mutex> lock(navigation_mutex_);
  active_goal_handle_ = goal_handle;
  cancel_requested_.store(false);
  cancel_forwarded_ = false;
  navigation_start_time_ = std::chrono::steady_clock::now();

  const auto goal = goal_handle->get_goal();
  if (!state_machine_->start(
      goal->pose, planner_id_, controller_id_, goal_checker_id_))
  {
    auto result = std::make_shared<NavigateToPose::Result>();
    goal_handle->abort(result);
    active_goal_handle_.reset();
    navigation_in_progress_.store(false);
    RCLCPP_ERROR(get_logger(), "无法启动导航状态机");
  }
}

void Navigator::navigationTick()
{
  std::lock_guard<std::mutex> lock(navigation_mutex_);
  if (!active_goal_handle_ || !state_machine_ || !state_machine_->isRunning()) {
    return;
  }

  if ((cancel_requested_.load() || active_goal_handle_->is_canceling()) &&
    !cancel_forwarded_)//如果取消了action并且cancel请求还没有转发给内部状态机，那么进行转发
  {
    state_machine_->cancel();
    cancel_forwarded_ = true;
  }

  const auto status = state_machine_->tick();
  if (status == state_machine::TaskStatus::RUNNING) {
    publishFeedback(active_goal_handle_);
    return;
  }
  finishNavigation(active_goal_handle_, status);
}

bool Navigator::getCurrentPose(geometry_msgs::msg::PoseStamped & pose)
{
  try {
    const auto transform = tf_buffer_->lookupTransform(
      global_frame_, robot_base_frame_, tf2::TimePointZero);
    const rclcpp::Time transform_stamp(
      transform.header.stamp, get_clock()->get_clock_type());
    const double transform_age = (now() - transform_stamp).seconds();
    if (transform_tolerance_ > 0.0 &&
      std::fabs(transform_age) > transform_tolerance_)
    {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Navigator 机器人 TF 时间无效: %.3f s", transform_age);
      return false;
    }

    pose.header = transform.header;
    pose.header.frame_id = global_frame_;
    pose.pose.position.x = transform.transform.translation.x;
    pose.pose.position.y = transform.transform.translation.y;
    pose.pose.position.z = transform.transform.translation.z;
    pose.pose.orientation = transform.transform.rotation;
    return true;
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "Navigator 无法查询 %s 到 %s 的 TF: %s",
      robot_base_frame_.c_str(), global_frame_.c_str(), ex.what());
    return false;
  }
}

void Navigator::publishFeedback(
  const std::shared_ptr<GoalHandleNavigateToPose> & goal_handle)
{
  auto feedback = std::make_shared<NavigateToPose::Feedback>();
  const auto state_feedback = state_machine_->getFeedback();
  const double navigation_seconds = std::chrono::duration<double>(
    std::chrono::steady_clock::now() - navigation_start_time_).count();

  (void)getCurrentPose(feedback->current_pose);
  feedback->navigation_time = rclcpp::Duration::from_seconds(navigation_seconds);
  feedback->distance_remaining = state_feedback.distance_remaining;
  feedback->number_of_recoveries = state_feedback.number_of_recoveries;

  if (std::fabs(state_feedback.current_speed) > 1e-3F) {
    const double remaining_seconds =
      state_feedback.distance_remaining / std::fabs(state_feedback.current_speed);
    feedback->estimated_time_remaining = rclcpp::Duration::from_seconds(
      std::max(0.0, remaining_seconds));
  } else {
    feedback->estimated_time_remaining = rclcpp::Duration::from_seconds(0.0);
  }
  goal_handle->publish_feedback(feedback);
}

void Navigator::finishNavigation(
  const std::shared_ptr<GoalHandleNavigateToPose> & goal_handle,
  state_machine::TaskStatus status)
{
  auto result = std::make_shared<NavigateToPose::Result>();
  if (status == state_machine::TaskStatus::SUCCEEDED) {
    goal_handle->succeed(result);
    RCLCPP_INFO(get_logger(), "导航任务成功");
  } else if (status == state_machine::TaskStatus::CANCELED ||
    goal_handle->is_canceling())
  {
    goal_handle->canceled(result);
    RCLCPP_INFO(get_logger(), "导航任务已取消");
  } else {
    goal_handle->abort(result);
    RCLCPP_ERROR(get_logger(), "导航任务失败，当前策略不进行自动重试");
  }

  active_goal_handle_.reset();
  cancel_requested_.store(false);
  cancel_forwarded_ = false;
  navigation_in_progress_.store(false);
}

}  // namespace navigator
