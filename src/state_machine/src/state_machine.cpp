#include "state_machine/state_machine.hpp"

#include <algorithm>
#include <stdexcept>
#include <utility>

#include "blackboard.hpp"
#include "pluginlib/exceptions.hpp"

namespace state_machine
{

StateMachine::StateMachine()
: state_loader_("state_machine", "state_machine::State")
{
}

StateMachine::~StateMachine()
{
  if (current_state_) {
    current_state_->cancel();
    current_state_->onExit();
  }
}

void StateMachine::configure(const rclcpp::Node::WeakPtr & parent)
{
  if (initialized_) {
    return;
  }

  node_ = parent;
  const auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("StateMachine 的父节点已经失效");
  }

  state_ids_ = node->declare_parameter<std::vector<std::string>>(
    "state_plugins", std::vector<std::string>{
      "Idle", "Planning", "FollowPath", "ObstacleWaiting"});
  idle_state_id_ = node->declare_parameter<std::string>("idle_state_id", "Idle");
  planning_state_id_ = node->declare_parameter<std::string>("planning_state_id", "Planning");
  follow_path_state_id_ = node->declare_parameter<std::string>(
    "follow_path_state_id", "FollowPath");
  obstacle_waiting_state_id_ = node->declare_parameter<std::string>(
    "obstacle_waiting_state_id", "ObstacleWaiting");
  max_obstacle_replans_ = static_cast<int>(std::max<int64_t>(
    0, node->declare_parameter<int64_t>("max_obstacle_replans", 3)));

  loadStatePlugins();
  blackboard_ = std::make_shared<Blackboard>();
  transitionTo(idle_state_id_);
  initialized_ = true;
}

bool StateMachine::start(
  const geometry_msgs::msg::PoseStamped & goal,
  const std::string & planner_id,
  const std::string & controller_id,
  const std::string & goal_checker_id)
{
  if (!initialized_ || running_ || goal.header.frame_id.empty()) {
    return false;
  }

  blackboard_ = std::make_shared<Blackboard>();
  blackboard_->set(keys::Goal, goal);
  blackboard_->set(keys::PlannerId, planner_id);
  blackboard_->set(keys::ControllerId, controller_id);
  blackboard_->set(keys::GoalCheckerId, goal_checker_id);
  blackboard_->set(keys::DistanceRemaining, 0.0F);
  blackboard_->set(keys::CurrentSpeed, 0.0F);
  blackboard_->set(keys::ObstacleBlocked, false);
  blackboard_->set(keys::ReplanRequested, false);
  obstacle_replans_ = 0;

  try {
    running_ = true;
    transitionTo(planning_state_id_);
    return true;
  } catch (const std::exception & ex) {
    const auto node = node_.lock();
    if (node) {
      RCLCPP_ERROR(node->get_logger(), "启动导航状态机失败: %s", ex.what());
    }
    running_ = false;
    transitionTo(idle_state_id_);
    return false;
  }
}

TaskStatus StateMachine::tick()
{
  if (!running_) {
    return TaskStatus::IDLE;
  }
  if (!current_state_ || !current_ports_) {
    return finish(TaskStatus::FAILED);
  }

  StateResult result = StateResult::FAILED;
  try {
    result = current_state_->onTick(*current_ports_);
  } catch (const std::exception & ex) {
    const auto node = node_.lock();
    if (node) {
      RCLCPP_ERROR(
        node->get_logger(), "状态 %s 执行失败: %s",
        current_state_id_.c_str(), ex.what());
    }
    return finish(TaskStatus::FAILED);
  }

  if (result == StateResult::RUNNING) {
    return TaskStatus::RUNNING;
  }
  if (result == StateResult::CANCELED) {
    return finish(TaskStatus::CANCELED);
  }
  if (result == StateResult::FAILED) {
    if (current_state_id_ == follow_path_state_id_) {
      bool obstacle_blocked = false;
      (void)blackboard_->get(keys::ObstacleBlocked, obstacle_blocked);
      if (obstacle_blocked) {
        transitionTo(obstacle_waiting_state_id_);
        return TaskStatus::RUNNING;
      }
    }
    return finish(TaskStatus::FAILED);
  }

  if (current_state_id_ == planning_state_id_) {
    transitionTo(follow_path_state_id_);
    return TaskStatus::RUNNING;
  }
  if (current_state_id_ == follow_path_state_id_) {
    return finish(TaskStatus::SUCCEEDED);
  }
  if (current_state_id_ == obstacle_waiting_state_id_) {
    bool replan_requested = false;
    (void)blackboard_->get(keys::ReplanRequested, replan_requested);
    blackboard_->set(keys::ObstacleBlocked, false);
    blackboard_->set(keys::ReplanRequested, false);
    if (replan_requested) {
      if (obstacle_replans_ >= max_obstacle_replans_) {
        const auto node = node_.lock();
        if (node) {
          RCLCPP_ERROR(
            node->get_logger(), "持续阻挡后的重规划次数已达到上限: %d",
            max_obstacle_replans_);
        }
        return finish(TaskStatus::FAILED);
      }
      ++obstacle_replans_;
      transitionTo(planning_state_id_);
    } else {
      transitionTo(follow_path_state_id_);
    }
    return TaskStatus::RUNNING;
  }
  return finish(TaskStatus::FAILED);
}

void StateMachine::cancel()
{
  if (running_ && current_state_) {
    current_state_->cancel();
  }
}

bool StateMachine::isRunning() const
{
  return running_;
}

std::string StateMachine::getCurrentStateName() const
{
  return current_state_id_;
}

Feedback StateMachine::getFeedback() const
{
  Feedback feedback;
  if (!blackboard_) {
    return feedback;
  }
  (void)blackboard_->get(keys::DistanceRemaining, feedback.distance_remaining);
  (void)blackboard_->get(keys::CurrentSpeed, feedback.current_speed);
  feedback.number_of_recoveries = static_cast<uint16_t>(obstacle_replans_);
  return feedback;
}

void StateMachine::loadStatePlugins()
{
  const auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("加载状态插件时父节点已经失效");
  }
  if (state_ids_.empty()) {
    throw std::runtime_error("state_plugins 不能为空");
  }

  for (const auto & state_id : state_ids_) {
    const std::string parameter_name = state_id + ".plugin";
    std::string default_type;
    if (state_id == "Idle") {
      default_type = "state_machine::IdleState";
    } else if (state_id == "Planning") {
      default_type = "state_machine::PlanningState";
    } else if (state_id == "FollowPath") {
      default_type = "state_machine::FollowPathState";
    } else if (state_id == "ObstacleWaiting") {
      default_type = "state_machine::ObstacleWaitingState";
    }

    const std::string state_type =
      node->declare_parameter<std::string>(parameter_name, default_type);
    if (state_type.empty()) {
      throw std::runtime_error("状态插件 " + state_id + " 没有配置 plugin 类型");
    }

    try {
      auto state = state_loader_.createSharedInstance(state_type);
      state->configure(node_, state_id);
      states_[state_id] = state;
      RCLCPP_INFO(
        node->get_logger(), "已加载状态插件 %s (%s)",
        state_id.c_str(), state_type.c_str());
    } catch (const pluginlib::PluginlibException & ex) {
      throw std::runtime_error(
              "无法加载状态插件 " + state_id + " (" + state_type + "): " + ex.what());
    }
  }

  if (states_.find(idle_state_id_) == states_.end() ||
    states_.find(planning_state_id_) == states_.end() ||
    states_.find(follow_path_state_id_) == states_.end() ||
    states_.find(obstacle_waiting_state_id_) == states_.end())
  {
    throw std::runtime_error("空闲、规划或跟踪状态插件配置不完整");
  }
}

void StateMachine::transitionTo(const std::string & state_id)
{
  const auto state = states_.find(state_id);
  if (state == states_.end()) {
    throw std::runtime_error("找不到状态插件: " + state_id);
  }

  if (current_state_) {
    current_state_->onExit();
  }
  current_state_ = state->second;
  current_state_id_ = state_id;
  current_ports_ = std::unique_ptr<StatePorts>(
    new StatePorts(blackboard_, current_state_->providedPorts()));
  current_state_->onEnter();

  const auto node = node_.lock();
  if (node) {
    RCLCPP_INFO(node->get_logger(), "导航状态切换到 %s", state_id.c_str());
  }
}

TaskStatus StateMachine::finish(TaskStatus status)
{
  running_ = false;
  transitionTo(idle_state_id_);
  return status;
}

}  // namespace state_machine
