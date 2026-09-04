#include <algorithm>
#include <chrono>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "state_machine/state.hpp"

namespace state_machine
{

class ObstacleWaitingState : public State
{
public:
  void configure(
    const rclcpp::Node::WeakPtr & parent,
    const std::string & name) override
  {
    node_ = parent;
    name_ = name;
    const auto node = node_.lock();
    if (!node) {
      throw std::runtime_error("ObstacleWaitingState 的父节点已经失效");
    }

    cmd_vel_topic_ = node->declare_parameter<std::string>(
      name_ + ".cmd_vel_topic", "/cmd_vel");
    retry_interval_ = std::max(0.0, node->declare_parameter<double>(
      name_ + ".retry_interval", 0.5));
    replan_timeout_ = std::max(0.0, node->declare_parameter<double>(
      name_ + ".replan_timeout", 10.0));
    clear_confirmation_time_ = std::max(0.0, node->declare_parameter<double>(
      name_ + ".clear_confirmation_time", 1.0));
    cmd_vel_pub_ = node->create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic_, 1);
  }

  PortDefinitions providedPorts() const override
  {
    return {outputPort(keys::ReplanRequested)};
  }

  void onEnter() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto now = std::chrono::steady_clock::now();
    const bool followed_safely = last_exit_time_ != std::chrono::steady_clock::time_point{} &&
      std::chrono::duration<double>(now - last_exit_time_).count() >= clear_confirmation_time_;
    if (!episode_active_ || followed_safely) {
      blocked_since_ = now;
      episode_active_ = true;
    }
    entered_at_ = now;
    canceled_ = false;
    publishStop();

    const auto node = node_.lock();
    if (node) {
      RCLCPP_WARN(
        node->get_logger(),
        "路径被阻挡，停车等待；%.1f s 后重试原路径，持续 %.1f s 后重新规划",
        retry_interval_, replan_timeout_);
    }
  }

  StateResult onTick(StatePorts & ports) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    publishStop();
    if (canceled_) {
      return StateResult::CANCELED;
    }

    const auto now = std::chrono::steady_clock::now();
    const double blocked_duration = std::chrono::duration<double>(
      now - blocked_since_).count();
    if (blocked_duration >= replan_timeout_) {
      ports.setOutput(keys::ReplanRequested, true);
      episode_active_ = false;
      const auto node = node_.lock();
      if (node) {
        RCLCPP_WARN(
          node->get_logger(), "路径连续阻挡 %.3f s，开始重新规划", blocked_duration);
      }
      return StateResult::SUCCEEDED;
    }

    const double waiting_duration = std::chrono::duration<double>(now - entered_at_).count();
    if (waiting_duration >= retry_interval_) {
      ports.setOutput(keys::ReplanRequested, false);
      const auto node = node_.lock();
      if (node) {
        RCLCPP_INFO(
          node->get_logger(), "等待 %.3f s 后重试原路径，累计阻挡 %.3f s",
          waiting_duration, blocked_duration);
      }
      return StateResult::SUCCEEDED;
    }
    return StateResult::RUNNING;
  }

  void onExit() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    publishStop();
    last_exit_time_ = std::chrono::steady_clock::now();
  }

  void cancel() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    canceled_ = true;
    publishStop();
  }

private:
  void publishStop()
  {
    if (cmd_vel_pub_) {
      cmd_vel_pub_->publish(geometry_msgs::msg::Twist{});
    }
  }

  rclcpp::Node::WeakPtr node_;
  std::string name_;
  std::string cmd_vel_topic_{"/cmd_vel"};
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  double retry_interval_{0.5};
  double replan_timeout_{10.0};
  double clear_confirmation_time_{1.0};

  std::mutex mutex_;
  bool canceled_{false};
  bool episode_active_{false};
  std::chrono::steady_clock::time_point entered_at_;
  std::chrono::steady_clock::time_point blocked_since_;
  std::chrono::steady_clock::time_point last_exit_time_;
};

}  // namespace state_machine

PLUGINLIB_EXPORT_CLASS(state_machine::ObstacleWaitingState, state_machine::State)
