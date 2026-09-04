#include <algorithm>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>

#include "nav2_msgs/action/follow_path.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "state_machine/state.hpp"
#include "std_msgs/msg/bool.hpp"

namespace state_machine
{

class FollowPathState : public State
{
public:
  using FollowPath = nav2_msgs::action::FollowPath;
  using GoalHandle = rclcpp_action::ClientGoalHandle<FollowPath>;

  void configure(
    const rclcpp::Node::WeakPtr & parent,
    const std::string & name) override
  {
    node_ = parent;
    name_ = name;
    const auto node = node_.lock();
    if (!node) {
      throw std::runtime_error("FollowPathState 的父节点已经失效");
    }

    action_name_ = node->declare_parameter<std::string>(
      name_ + ".action_name", "follow_path");
    server_timeout_ = std::max(0.0, node->declare_parameter<double>(
      name_ + ".server_timeout", 1.0));
    action_client_ = rclcpp_action::create_client<FollowPath>(node, action_name_);
    collision_topic_ = node->declare_parameter<std::string>(
      name_ + ".collision_topic", "/controller_server/collision_failure");
    collision_sub_ = node->create_subscription<std_msgs::msg::Bool>(
      collision_topic_, rclcpp::QoS(1).reliable(),
      [this](const std_msgs::msg::Bool::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        collision_failure_ = msg && msg->data;
      });
  }

  PortDefinitions providedPorts() const override
  {
    return {
      inputPort(keys::Path),
      inputPort(keys::ControllerId),
      inputPort(keys::GoalCheckerId),
      outputPort(keys::DistanceRemaining),
      outputPort(keys::CurrentSpeed),
      outputPort(keys::ObstacleBlocked)
    };
  }

  void onEnter() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ++execution_id_;
    phase_ = Phase::NOT_STARTED;
    cancel_requested_ = false;
    goal_handle_.reset();
    has_feedback_ = false;
    distance_remaining_ = 0.0F;
    current_speed_ = 0.0F;
    collision_failure_ = false;
    failed_at_ = std::chrono::steady_clock::time_point{};
    entered_at_ = std::chrono::steady_clock::now();
  }

  StateResult onTick(StatePorts & ports) override
  {
    Phase phase;
    bool has_feedback = false;
    float distance_remaining = 0.0F;
    float current_speed = 0.0F;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      phase = phase_;
      has_feedback = has_feedback_;
      distance_remaining = distance_remaining_;
      current_speed = current_speed_;
    }

    if (has_feedback) {
      ports.setOutput(keys::DistanceRemaining, distance_remaining);
      ports.setOutput(keys::CurrentSpeed, current_speed);
    }
    if (phase == Phase::SUCCEEDED) {
      return StateResult::SUCCEEDED;
    }
    if (phase == Phase::FAILED) {
      bool collision_failure = false;
      std::chrono::steady_clock::time_point failed_at;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        collision_failure = collision_failure_;
        failed_at = failed_at_;
      }
      // Controller result and collision reason arrive through different ROS
      // channels, so briefly wait for the reason callback before classifying.
      if (!collision_failure && failed_at != std::chrono::steady_clock::time_point{} &&
        std::chrono::duration<double>(
          std::chrono::steady_clock::now() - failed_at).count() < 0.2)
      {
        return StateResult::RUNNING;
      }
      ports.setOutput(keys::ObstacleBlocked, collision_failure);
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
          RCLCPP_ERROR(node->get_logger(), "等待控制 Action Server 超时: %.3f s", elapsed);
        }
        std::lock_guard<std::mutex> lock(mutex_);
        phase_ = Phase::FAILED;
        return StateResult::FAILED;
      }
      return StateResult::RUNNING;
    }

    FollowPath::Goal action_goal;
    action_goal.path = ports.getInput(keys::Path);
    action_goal.controller_id = ports.getInput(keys::ControllerId);
    action_goal.goal_checker_id = ports.getInput(keys::GoalCheckerId);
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

  void sendGoal(const FollowPath::Goal & goal)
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

    typename rclcpp_action::Client<FollowPath>::SendGoalOptions options;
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
    options.feedback_callback =
      [this, execution_id](
      GoalHandle::SharedPtr,
      const std::shared_ptr<const FollowPath::Feedback> feedback) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (execution_id != execution_id_ || !feedback) {
          return;
        }
        distance_remaining_ = feedback->distance_to_goal;
        current_speed_ = feedback->speed;
        has_feedback_ = true;
      };
    options.result_callback =
      [this, execution_id](const GoalHandle::WrappedResult & result) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (execution_id != execution_id_) {
          return;
        }
        if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
          phase_ = Phase::SUCCEEDED;
        } else if (result.code == rclcpp_action::ResultCode::CANCELED) {
          phase_ = Phase::CANCELED;
        } else {
          phase_ = cancel_requested_ ? Phase::CANCELED : Phase::FAILED;
          if (phase_ == Phase::FAILED) {
            failed_at_ = std::chrono::steady_clock::now();
          }
        }
      };

    try {
      (void)action_client_->async_send_goal(goal, options);
    } catch (const std::exception & ex) {
      const auto node = node_.lock();
      if (node) {
        RCLCPP_ERROR(node->get_logger(), "发送路径跟踪请求失败: %s", ex.what());
      }
      std::lock_guard<std::mutex> lock(mutex_);
      if (execution_id == execution_id_) {
        phase_ = Phase::FAILED;
      }
    }
  }

  rclcpp::Node::WeakPtr node_;
  std::string name_;
  std::string action_name_{"follow_path"};
  rclcpp_action::Client<FollowPath>::SharedPtr action_client_;
  double server_timeout_{1.0};
  std::string collision_topic_{"/controller_server/collision_failure"};
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr collision_sub_;

  std::mutex mutex_;
  Phase phase_{Phase::NOT_STARTED};
  GoalHandle::SharedPtr goal_handle_;
  std::chrono::steady_clock::time_point entered_at_;
  uint64_t execution_id_{0};
  bool cancel_requested_{false};
  bool has_feedback_{false};
  float distance_remaining_{0.0F};
  float current_speed_{0.0F};
  bool collision_failure_{false};
  std::chrono::steady_clock::time_point failed_at_;
};

}  // namespace state_machine

PLUGINLIB_EXPORT_CLASS(state_machine::FollowPathState, state_machine::State)
