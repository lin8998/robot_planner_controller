#include <algorithm>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>

#include "nav2_msgs/action/compute_path_to_pose.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "state_machine/state.hpp"

namespace state_machine
{

class PlanningState : public State
{
public:
  using ComputePathToPose = nav2_msgs::action::ComputePathToPose;
  using GoalHandle = rclcpp_action::ClientGoalHandle<ComputePathToPose>;

  void configure(
    const rclcpp::Node::WeakPtr & parent,
    const std::string & name) override
  {
    node_ = parent;
    name_ = name;
    const auto node = node_.lock();
    if (!node) {
      throw std::runtime_error("PlanningState 的父节点已经失效");
    }

    action_name_ = node->declare_parameter<std::string>(
      name_ + ".action_name", "compute_path_to_pose");
    server_timeout_ = node->declare_parameter<double>(
      name_ + ".server_timeout", 1.0);
    server_timeout_ = std::max(0.0, server_timeout_);
    action_client_ = rclcpp_action::create_client<ComputePathToPose>(node, action_name_);
  }

  PortDefinitions providedPorts() const override
  {
    return {
      inputPort(keys::Goal),
      inputPort(keys::PlannerId),
      outputPort(keys::Path)
    };
  }

  void onEnter() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ++execution_id_;
    phase_ = Phase::NOT_STARTED;
    cancel_requested_ = false;
    goal_handle_.reset();
    result_path_ = nav_msgs::msg::Path{};
    entered_at_ = std::chrono::steady_clock::now();
  }

  StateResult onTick(StatePorts & ports) override
  {
    Phase phase;
    nav_msgs::msg::Path result_path;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      phase = phase_;
      if (phase == Phase::SUCCEEDED) {
        result_path = result_path_;
      }
    }

    if (phase == Phase::SUCCEEDED) {
      ports.setOutput(keys::Path, result_path);
      return StateResult::SUCCEEDED;
    }
    if (phase == Phase::FAILED) {
      return StateResult::FAILED;
    }
    if (phase == Phase::CANCELED) {
      return StateResult::CANCELED;
    }
    if (phase != Phase::NOT_STARTED) {
      return StateResult::RUNNING;
    }

    if (!action_client_->action_server_is_ready()) {
      const double elapsed = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - entered_at_).count();
      if (server_timeout_ > 0.0 && elapsed >= server_timeout_) {
        const auto node = node_.lock();
        if (node) {
          RCLCPP_ERROR(node->get_logger(), "等待规划 Action Server 超时: %.3f s", elapsed);
        }
        std::lock_guard<std::mutex> lock(mutex_);
        phase_ = Phase::FAILED;
        return StateResult::FAILED;
      }
      return StateResult::RUNNING;
    }

    ComputePathToPose::Goal action_goal;
    action_goal.goal = ports.getInput(keys::Goal);
    action_goal.planner_id = ports.getInput(keys::PlannerId);
    action_goal.use_start = false;
    sendGoal(action_goal);
    return StateResult::RUNNING;
  }

  void onExit() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    goal_handle_.reset();
  }

  void cancel() override
  {
    GoalHandle::SharedPtr goal_handle;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      cancel_requested_ = true;
      if (phase_ == Phase::NOT_STARTED) {
        phase_ = Phase::CANCELED;
        return;
      }
      goal_handle = goal_handle_;
    }
    if (goal_handle) {
      (void)action_client_->async_cancel_goal(goal_handle);
    }
  }

private:
  enum class Phase
  {
    NOT_STARTED,
    WAITING_FOR_GOAL,
    RUNNING,
    SUCCEEDED,
    FAILED,
    CANCELED
  };

  void sendGoal(const ComputePathToPose::Goal & goal)
  {
    uint64_t execution_id = 0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (phase_ != Phase::NOT_STARTED) {
        return;
      }
      phase_ = Phase::WAITING_FOR_GOAL;
      execution_id = execution_id_;
    }

    typename rclcpp_action::Client<ComputePathToPose>::SendGoalOptions options;
    options.goal_response_callback =
      [this, execution_id](const GoalHandle::SharedPtr & goal_handle) {
        bool cancel_goal = false;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          if (execution_id != execution_id_) {
            return;
          }
          if (!goal_handle) {
            phase_ = cancel_requested_ ? Phase::CANCELED : Phase::FAILED;
            return;
          }
          goal_handle_ = goal_handle;
          phase_ = Phase::RUNNING;
          cancel_goal = cancel_requested_;
        }
        if (cancel_goal) {
          (void)action_client_->async_cancel_goal(goal_handle);
        }
      };
    options.result_callback =
      [this, execution_id](const GoalHandle::WrappedResult & result) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (execution_id != execution_id_) {
          return;
        }
        if (result.code == rclcpp_action::ResultCode::SUCCEEDED &&
          result.result && !result.result->path.poses.empty())
        {
          result_path_ = result.result->path;
          phase_ = Phase::SUCCEEDED;
        } else if (result.code == rclcpp_action::ResultCode::CANCELED) {
          phase_ = Phase::CANCELED;
        } else {
          phase_ = cancel_requested_ ? Phase::CANCELED : Phase::FAILED;
        }
      };

    try {
      (void)action_client_->async_send_goal(goal, options);
    } catch (const std::exception & ex) {
      const auto node = node_.lock();
      if (node) {
        RCLCPP_ERROR(node->get_logger(), "发送规划请求失败: %s", ex.what());
      }
      std::lock_guard<std::mutex> lock(mutex_);
      if (execution_id == execution_id_) {
        phase_ = Phase::FAILED;
      }
    }
  }

  rclcpp::Node::WeakPtr node_;
  std::string name_;
  std::string action_name_{"compute_path_to_pose"};
  rclcpp_action::Client<ComputePathToPose>::SharedPtr action_client_;
  double server_timeout_{1.0};

  std::mutex mutex_;
  Phase phase_{Phase::NOT_STARTED};
  GoalHandle::SharedPtr goal_handle_;
  nav_msgs::msg::Path result_path_;
  std::chrono::steady_clock::time_point entered_at_;
  uint64_t execution_id_{0};
  bool cancel_requested_{false};
};

}  // namespace state_machine

PLUGINLIB_EXPORT_CLASS(state_machine::PlanningState, state_machine::State)
