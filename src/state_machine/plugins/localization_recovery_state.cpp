#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "state_machine/state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "tf2/utils.h"

namespace state_machine
{

class LocalizationRecoveryState : public State
{
public:
  void configure(const rclcpp::Node::WeakPtr & parent, const std::string & name) override
  {
    node_ = parent;
    name_ = name;
    const auto node = node_.lock();
    if (!node) {throw std::runtime_error("LocalizationRecoveryState 的父节点已经失效");}
    cmd_vel_topic_ = node->declare_parameter<std::string>(name_ + ".cmd_vel_topic", "/cmd_vel");
    odom_topic_ = node->declare_parameter<std::string>(name_ + ".odom_topic", "/odom");
    scan_topic_ = node->declare_parameter<std::string>(name_ + ".scan_topic", "/scan");
    localization_status_topic_ = node->declare_parameter<std::string>(
      name_ + ".localization_status_topic", "/navigator/localization_error");
    motion_speed_ = std::max(0.0, node->declare_parameter<double>(name_ + ".motion_speed", 0.05));
    retreat_distance_ = std::max(0.0, node->declare_parameter<double>(name_ + ".retreat_distance", 0.30));
    round_trips_ = std::max<int64_t>(1, node->declare_parameter<int64_t>(name_ + ".round_trips", 2));
    obstacle_stop_distance_ = std::max(0.0, node->declare_parameter<double>(
      name_ + ".obstacle_stop_distance", 0.30));
    scan_sector_half_angle_ = std::max(0.0, node->declare_parameter<double>(
      name_ + ".scan_sector_half_angle", 0.35));
    rear_angle_center_ = node->declare_parameter<double>(name_ + ".rear_angle_center", M_PI);
    scan_timeout_ = std::max(0.0, node->declare_parameter<double>(name_ + ".scan_timeout", 0.3));
    recovery_timeout_ = std::max(0.0, node->declare_parameter<double>(
      name_ + ".recovery_timeout", 40.0));
    waypoint_tolerance_ = std::max(0.005, node->declare_parameter<double>(
      name_ + ".waypoint_tolerance", 0.04));
    heading_gain_ = std::max(0.0, node->declare_parameter<double>(name_ + ".heading_gain", 1.5));
    max_angular_speed_ = std::max(0.0, node->declare_parameter<double>(
      name_ + ".max_angular_speed", 0.30));

    cmd_vel_pub_ = node->create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic_, 1);
    odom_sub_ = node->create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, rclcpp::SensorDataQoS(),
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
        if (!msg) {return;}
        std::lock_guard<std::mutex> lock(mutex_);
        odom_x_ = msg->pose.pose.position.x;
        odom_y_ = msg->pose.pose.position.y;
        odom_yaw_ = tf2::getYaw(msg->pose.pose.orientation);
        has_odom_ = true;
      });
    scan_sub_ = node->create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic_, rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::LaserScan::SharedPtr msg) {scanCallback(msg);});
    localization_status_sub_ = node->create_subscription<std_msgs::msg::Bool>(
      localization_status_topic_, rclcpp::QoS(1).transient_local().reliable(),
      [this](const std_msgs::msg::Bool::SharedPtr msg) {
        if (!msg) {return;}
        std::lock_guard<std::mutex> lock(mutex_);
        localization_error_ = msg->data;
        has_localization_status_ = true;
      });
  }

  PortDefinitions providedPorts() const override {return {inputPort(keys::OdomHistory)};}

  void onEnter() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    canceled_ = false;
    initialized_ = false;
    movement_started_ = false;
    completed_round_trips_ = 0;
    phase_ = MotionPhase::REVERSE;
    entered_at_ = std::chrono::steady_clock::now();
  }

  StateResult onTick(StatePorts & ports) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (canceled_) {publishStop(); return StateResult::CANCELED;}
    const auto now = std::chrono::steady_clock::now();
    if (recovery_timeout_ > 0.0 &&
      std::chrono::duration<double>(now - entered_at_).count() >= recovery_timeout_)
    {
      publishStop(); logError("定位恢复往返运动超时"); return StateResult::FAILED;
    }
    if (!initialized_) {
      if (!initializeTrajectory(ports.getInput(keys::OdomHistory))) {
        publishStop(); logError("历史 odom 轨迹不足，无法执行轨迹恢复");
        return StateResult::FAILED;
      }
      initialized_ = true;
    }
    if (!has_odom_) {publishStop(); return StateResult::RUNNING;}
    if (movement_started_ && has_localization_status_ && !localization_error_) {
      publishStop(); logInfo("激光-地图匹配恢复正常，结束恢复运动并继续原路径");
      return StateResult::SUCCEEDED;
    }

    const bool scan_fresh = last_scan_time_ != std::chrono::steady_clock::time_point{} &&
      (scan_timeout_ <= 0.0 || std::chrono::duration<double>(now - last_scan_time_).count() <= scan_timeout_);
    const double obstacle_range = phase_ == MotionPhase::REVERSE ? rear_min_range_ : front_min_range_;
    const std::size_t valid_samples = phase_ == MotionPhase::REVERSE ?
      rear_valid_samples_ : front_valid_samples_;
    if (!scan_fresh || valid_samples == 0) {
      publishStop(); logWarn("恢复动作等待有效的运动方向激光数据"); return StateResult::RUNNING;
    }
    if (obstacle_range <= obstacle_stop_distance_) {
      publishStop(); logError("恢复轨迹方向障碍距离不足，停止恢复"); return StateResult::FAILED;
    }

    if (advanceWaypointIfReached()) {
      publishStop();
      if (completed_round_trips_ >= round_trips_) {
        if (has_localization_status_ && !localization_error_) {return StateResult::SUCCEEDED;}
        logError("完成历史轨迹往返后定位仍未恢复");
        return StateResult::FAILED;
      }
    }

    const auto & target = trajectory_[target_index_].pose.position;
    const double direction = std::atan2(target.y - odom_y_, target.x - odom_x_);
    const double desired_yaw = phase_ == MotionPhase::REVERSE ? normalizeAngle(direction + M_PI) : direction;
    const double heading_error = normalizeAngle(desired_yaw - odom_yaw_);
    geometry_msgs::msg::Twist command;
    command.linear.x = (phase_ == MotionPhase::REVERSE ? -1.0 : 1.0) *
      motion_speed_ * std::max(0.0, std::cos(heading_error));
    command.angular.z = std::clamp(
      heading_gain_ * heading_error, -max_angular_speed_, max_angular_speed_);
    cmd_vel_pub_->publish(command);
    movement_started_ = true;
    return StateResult::RUNNING;
  }

  void onExit() override {publishStop();}
  void cancel() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    canceled_ = true;
    publishStop();
  }

private:
  enum class MotionPhase {REVERSE, FORWARD};
  static double normalizeAngle(double angle) {return std::atan2(std::sin(angle), std::cos(angle));}

  bool initializeTrajectory(const nav_msgs::msg::Path & history)
  {
    if (history.poses.size() < 2) {return false;}
    std::size_t first = history.poses.size() - 1;
    double distance = 0.0;
    while (first > 0 && distance < retreat_distance_) {
      const auto & current = history.poses[first].pose.position;
      const auto & previous = history.poses[first - 1].pose.position;
      distance += std::hypot(current.x - previous.x, current.y - previous.y);
      --first;
    }
    trajectory_.assign(history.poses.begin() + first, history.poses.end());
    if (trajectory_.size() < 2) {return false;}
    target_index_ = trajectory_.size() - 2;
    const auto node = node_.lock();
    if (node) {
      RCLCPP_INFO(
        node->get_logger(), "定位恢复使用 %.3f m 历史轨迹，执行 %ld 次往返，速度 %.3f m/s",
        distance, static_cast<long>(round_trips_), motion_speed_);
    }
    return true;
  }

  bool advanceWaypointIfReached()
  {
    const auto & target = trajectory_[target_index_].pose.position;
    if (std::hypot(target.x - odom_x_, target.y - odom_y_) > waypoint_tolerance_) {return false;}
    if (phase_ == MotionPhase::REVERSE) {
      if (target_index_ > 0) {--target_index_; return false;}
      phase_ = MotionPhase::FORWARD;
      target_index_ = 1;
      logInfo("到达历史轨迹回退点，开始沿原轨迹前进");
      return true;
    }
    if (target_index_ + 1 < trajectory_.size()) {++target_index_; return false;}
    ++completed_round_trips_;
    if (completed_round_trips_ < round_trips_) {
      phase_ = MotionPhase::REVERSE;
      target_index_ = trajectory_.size() - 2;
      logInfo("完成一次往返，开始下一次历史轨迹回退");
    }
    return true;
  }

  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr & msg)
  {
    if (!msg) {return;}
    double front = std::numeric_limits<double>::infinity();
    double rear = std::numeric_limits<double>::infinity();
    std::size_t front_count = 0;
    std::size_t rear_count = 0;
    for (std::size_t i = 0; i < msg->ranges.size(); ++i) {
      const double range = msg->ranges[i];
      if (!std::isfinite(range) || range < msg->range_min || range > msg->range_max) {continue;}
      const double angle = msg->angle_min + static_cast<double>(i) * msg->angle_increment;
      if (std::fabs(normalizeAngle(angle)) <= scan_sector_half_angle_) {
        front = std::min(front, range); ++front_count;
      }
      if (std::fabs(normalizeAngle(angle - rear_angle_center_)) <= scan_sector_half_angle_) {
        rear = std::min(rear, range); ++rear_count;
      }
    }
    std::lock_guard<std::mutex> lock(mutex_);
    front_min_range_ = front;
    rear_min_range_ = rear;
    front_valid_samples_ = front_count;
    rear_valid_samples_ = rear_count;
    last_scan_time_ = std::chrono::steady_clock::now();
  }

  void publishStop() const {if (cmd_vel_pub_) {cmd_vel_pub_->publish(geometry_msgs::msg::Twist{});}}
  void logInfo(const char * text) const {const auto n = node_.lock(); if (n) {RCLCPP_INFO(n->get_logger(), "%s", text);}}
  void logError(const char * text) const {const auto n = node_.lock(); if (n) {RCLCPP_ERROR(n->get_logger(), "%s", text);}}
  void logWarn(const char * text) const
  {
    const auto n = node_.lock();
    if (n) {RCLCPP_WARN_THROTTLE(n->get_logger(), *n->get_clock(), 1000, "%s", text);}
  }

  rclcpp::Node::WeakPtr node_;
  std::string name_, cmd_vel_topic_{"/cmd_vel"}, odom_topic_{"/odom"}, scan_topic_{"/scan"};
  std::string localization_status_topic_{"/navigator/localization_error"};
  double motion_speed_{0.05}, retreat_distance_{0.30};
  int64_t round_trips_{2};
  double obstacle_stop_distance_{0.30}, scan_sector_half_angle_{0.35}, rear_angle_center_{M_PI};
  double scan_timeout_{0.3}, recovery_timeout_{40.0}, waypoint_tolerance_{0.04};
  double heading_gain_{1.5}, max_angular_speed_{0.30};
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr localization_status_sub_;
  mutable std::mutex mutex_;
  std::vector<geometry_msgs::msg::PoseStamped> trajectory_;
  std::size_t target_index_{0};
  MotionPhase phase_{MotionPhase::REVERSE};
  int64_t completed_round_trips_{0};
  bool canceled_{false}, initialized_{false}, movement_started_{false}, has_odom_{false};
  bool has_localization_status_{false}, localization_error_{true};
  double odom_x_{0.0}, odom_y_{0.0}, odom_yaw_{0.0};
  double front_min_range_{std::numeric_limits<double>::infinity()};
  double rear_min_range_{std::numeric_limits<double>::infinity()};
  std::size_t front_valid_samples_{0}, rear_valid_samples_{0};
  std::chrono::steady_clock::time_point entered_at_, last_scan_time_;
};

}  // namespace state_machine

PLUGINLIB_EXPORT_CLASS(state_machine::LocalizationRecoveryState, state_machine::State)
