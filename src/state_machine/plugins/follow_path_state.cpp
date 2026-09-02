#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>

#include "nav2_msgs/action/follow_path.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "state_machine/state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "tf2/exceptions.h"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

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
    server_timeout_ = node->declare_parameter<double>(
      name_ + ".server_timeout", 1.0);
    server_timeout_ = std::max(0.0, server_timeout_);
    action_client_ = rclcpp_action::create_client<FollowPath>(node, action_name_);
    collision_topic_ = node->declare_parameter<std::string>(
      name_ + ".collision_topic", "/controller_server/collision_failure");
    odom_topic_ = node->declare_parameter<std::string>(name_ + ".odom_topic", "/odom");
    turn_rate_threshold_ = std::max(0.0, node->declare_parameter<double>(
      name_ + ".turn_rate_threshold", 0.08));
    turn_window_ = std::max(0.0, node->declare_parameter<double>(
      name_ + ".turn_window", 2.0));
    tf_position_jump_threshold_ = std::max(0.0, node->declare_parameter<double>(
      name_ + ".tf_position_jump_threshold", 0.06));
    tf_yaw_jump_threshold_ = std::max(0.0, node->declare_parameter<double>(
      name_ + ".tf_yaw_jump_threshold", 0.05235987755982989));
    map_topic_ = node->declare_parameter<std::string>(name_ + ".map_topic", "/map");
    scan_topic_ = node->declare_parameter<std::string>(name_ + ".scan_topic", "/scan");
    bad_match_ratio_ = std::clamp(node->declare_parameter<double>(
      name_ + ".bad_match_ratio", 0.75), 0.0, 1.0);
    good_match_ratio_ = std::clamp(node->declare_parameter<double>(
      name_ + ".good_match_ratio", 0.75), bad_match_ratio_, 1.0);
    bad_confirmation_scans_ = std::max<int64_t>(1, node->declare_parameter<int64_t>(
      name_ + ".bad_confirmation_scans", 1));
    good_confirmation_scans_ = std::max<int64_t>(1, node->declare_parameter<int64_t>(
      name_ + ".good_confirmation_scans", 2));
    min_recovery_history_distance_ = std::max(0.0, node->declare_parameter<double>(
      name_ + ".min_recovery_history_distance", 0.05));
    match_search_radius_ = std::max(0.0, node->declare_parameter<double>(
      name_ + ".match_search_radius", 0.10));
    min_scan_endpoints_ = std::max<int64_t>(1, node->declare_parameter<int64_t>(
      name_ + ".min_scan_endpoints", 20));
    scan_stride_ = std::max<int64_t>(1, node->declare_parameter<int64_t>(
      name_ + ".scan_stride", 3));
    map_frame_ = node->declare_parameter<std::string>(name_ + ".map_frame", "map");
    odom_frame_ = node->declare_parameter<std::string>(name_ + ".odom_frame", "odom");
    base_frame_ = node->declare_parameter<std::string>(
      name_ + ".base_frame", "base_footprint");
    localization_status_topic_ = node->declare_parameter<std::string>(
      name_ + ".localization_status_topic", "/navigator/localization_error");
    localization_status_pub_ = node->create_publisher<std_msgs::msg::Bool>(
      localization_status_topic_, rclcpp::QoS(1).transient_local().reliable());
    collision_sub_ = node->create_subscription<std_msgs::msg::Bool>(
      collision_topic_, rclcpp::QoS(1).reliable(),
      [this](const std_msgs::msg::Bool::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        collision_failure_ = msg && msg->data;
      });
    odom_sub_ = node->create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, rclcpp::SensorDataQoS(),
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
        if (msg && std::fabs(msg->twist.twist.angular.z) >= turn_rate_threshold_) {
          std::lock_guard<std::mutex> lock(mutex_);
          last_turn_time_ = std::chrono::steady_clock::now();
        }
      });
    map_sub_ = node->create_subscription<nav_msgs::msg::OccupancyGrid>(
      map_topic_, rclcpp::QoS(1).transient_local().reliable(),
      [this](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(map_mutex_);
        map_ = msg;
      });
    scan_sub_ = node->create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic_, rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::LaserScan::SharedPtr msg) {
        evaluateScanMapMatch(msg);
      });
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, node, false);
  }

  PortDefinitions providedPorts() const override
  {
    return {
      inputPort(keys::Path),
      inputPort(keys::ControllerId),
      inputPort(keys::GoalCheckerId),
      outputPort(keys::DistanceRemaining),
      outputPort(keys::CurrentSpeed),
      outputPort(keys::RecoveryRequested),
      outputPort(keys::OdomHistory)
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
    has_last_localization_sample_ = false;
    odom_history_ = nav_msgs::msg::Path{};
    odom_history_.header.frame_id = odom_frame_;
    last_turn_time_ = std::chrono::steady_clock::time_point{};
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
      bool collision_failure;
      bool recent_turn;
      bool localization_error;
      double match_ratio;
      std::chrono::steady_clock::time_point failed_at;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        collision_failure = collision_failure_;
        recent_turn = last_turn_time_ != std::chrono::steady_clock::time_point{} &&
          std::chrono::duration<double>(
          std::chrono::steady_clock::now() - last_turn_time_).count() <= turn_window_;
        localization_error = localization_error_;
        match_ratio = last_match_ratio_;
        failed_at = failed_at_;
      }
      // The failure reason and Action result use different ROS channels. Give the
      // reason callback a short window to arrive before classifying the failure.
      if (!collision_failure && failed_at != std::chrono::steady_clock::time_point{} &&
        std::chrono::duration<double>(
          std::chrono::steady_clock::now() - failed_at).count() < 0.2)
      {
        return StateResult::RUNNING;
      }
      double history_distance = 0.0;
      for (std::size_t i = 1; i < odom_history_.poses.size(); ++i) {
        const auto & previous = odom_history_.poses[i - 1].pose.position;
        const auto & current = odom_history_.poses[i].pose.position;
        history_distance += std::hypot(current.x - previous.x, current.y - previous.y);
      }
      const bool has_recovery_history = history_distance >= min_recovery_history_distance_;
      const bool recover = collision_failure && localization_error && has_recovery_history;
      ports.setOutput(keys::RecoveryRequested, recover);
      ports.setOutput(keys::OdomHistory, odom_history_);
      const auto node = node_.lock();
      if (node && collision_failure) {
        RCLCPP_WARN(
          node->get_logger(),
          "碰撞失败判定: recent_turn=%s, localization_error=%s, "
          "scan_map_match=%.3f, history=%.3f m, recovery=%s",
          recent_turn ? "true" : "false", localization_error ? "true" : "false",
          match_ratio, history_distance, recover ? "true" : "false");
      }
      return StateResult::FAILED;
    }
    if (phase == Phase::CANCELED) {
      return StateResult::CANCELED;
    }
    if (phase != Phase::NOT_STARTED) {
      sampleMapToOdom();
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

  void sampleMapToOdom()
  {
    try {
      const auto map_to_base = tf_buffer_->lookupTransform(
        map_frame_, base_frame_, tf2::TimePointZero);
      const auto sample_time = tf2::TimePoint(
        std::chrono::seconds(map_to_base.header.stamp.sec) +
        std::chrono::nanoseconds(map_to_base.header.stamp.nanosec));
      const auto odom_to_base = tf_buffer_->lookupTransform(
        odom_frame_, base_frame_, sample_time);
      const double map_x = map_to_base.transform.translation.x;
      const double map_y = map_to_base.transform.translation.y;
      const double map_yaw = tf2::getYaw(map_to_base.transform.rotation);
      const double odom_x = odom_to_base.transform.translation.x;
      const double odom_y = odom_to_base.transform.translation.y;
      const double odom_yaw = tf2::getYaw(odom_to_base.transform.rotation);
      std::lock_guard<std::mutex> lock(mutex_);
      if (has_last_localization_sample_) {
        const double odom_dx = odom_x - last_odom_x_;
        const double odom_dy = odom_y - last_odom_y_;
        const double relative_x =
          std::cos(last_odom_yaw_) * odom_dx + std::sin(last_odom_yaw_) * odom_dy;
        const double relative_y =
          -std::sin(last_odom_yaw_) * odom_dx + std::cos(last_odom_yaw_) * odom_dy;
        const double odom_dyaw = std::atan2(
          std::sin(odom_yaw - last_odom_yaw_),
          std::cos(odom_yaw - last_odom_yaw_));
        const double predicted_map_x = last_map_x_ +
          std::cos(last_map_yaw_) * relative_x - std::sin(last_map_yaw_) * relative_y;
        const double predicted_map_y = last_map_y_ +
          std::sin(last_map_yaw_) * relative_x + std::cos(last_map_yaw_) * relative_y;
        const double predicted_map_yaw = last_map_yaw_ + odom_dyaw;
        const double position_jump = std::hypot(
          map_x - predicted_map_x, map_y - predicted_map_y);
        const double yaw_jump = std::fabs(std::atan2(
          std::sin(map_yaw - predicted_map_yaw),
          std::cos(map_yaw - predicted_map_yaw)));
        if (position_jump >= tf_position_jump_threshold_ ||
          yaw_jump >= tf_yaw_jump_threshold_)
        {
          const bool match_is_good = std::isfinite(last_match_ratio_) &&
            last_match_ratio_ > good_match_ratio_;
          const bool was_error = localization_error_;
          if (!match_is_good) {
            localization_error_ = true;
            good_match_count_ = 0;
            publishLocalizationStatus(true);
          }
          const auto node = node_.lock();
          if (node) {
            RCLCPP_WARN(
              node->get_logger(),
              "检测到定位创新量超限: position=%.3f m, yaw=%.3f rad, "
              "scan_map_match=%.3f, localization_error=%s",
              position_jump, yaw_jump, last_match_ratio_,
              match_is_good ? "匹配良好，不置位" : (was_error ? "保持" : "置位"));
          }
        }
      }
      last_map_x_ = map_x;
      last_map_y_ = map_y;
      last_map_yaw_ = map_yaw;
      last_odom_x_ = odom_x;
      last_odom_y_ = odom_y;
      last_odom_yaw_ = odom_yaw;
      has_last_localization_sample_ = true;
      appendOdomHistory(odom_x, odom_y, odom_yaw, odom_to_base.header.stamp);
    } catch (const tf2::TransformException &) {
      // A missing sample is not evidence of localization drift.
    }
  }

  void appendOdomHistory(
    double x, double y, double yaw, const builtin_interfaces::msg::Time & stamp)
  {
    if (!odom_history_.poses.empty()) {
      const auto & last = odom_history_.poses.back().pose.position;
      if (std::hypot(x - last.x, y - last.y) < 0.015) {return;}
    }
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = odom_frame_;
    pose.header.stamp = stamp;
    pose.pose.position.x = x;
    pose.pose.position.y = y;
    pose.pose.orientation.z = std::sin(yaw * 0.5);
    pose.pose.orientation.w = std::cos(yaw * 0.5);
    odom_history_.header.stamp = stamp;
    odom_history_.poses.push_back(pose);
  }

  void publishLocalizationStatus(bool error)
  {
    if (!localization_status_pub_) {return;}
    std_msgs::msg::Bool message;
    message.data = error;
    localization_status_pub_->publish(message);
  }

  void evaluateScanMapMatch(const sensor_msgs::msg::LaserScan::SharedPtr & scan)
  {
    if (!scan || scan->header.frame_id.empty()) {return;}
    nav_msgs::msg::OccupancyGrid::SharedPtr map;
    {
      std::lock_guard<std::mutex> lock(map_mutex_);
      map = map_;
    }
    if (!map || map->info.width == 0 || map->info.height == 0 ||
      map->info.resolution <= 0.0 || map->data.empty())
    {
      return;
    }

    try {
      const auto stamp = tf2::TimePoint(
        std::chrono::seconds(scan->header.stamp.sec) +
        std::chrono::nanoseconds(scan->header.stamp.nanosec));
      const auto transform = tf_buffer_->lookupTransform(
        map->header.frame_id, scan->header.frame_id, stamp);
      const double transform_yaw = tf2::getYaw(transform.transform.rotation);
      const double transform_cos = std::cos(transform_yaw);
      const double transform_sin = std::sin(transform_yaw);
      const double origin_yaw = tf2::getYaw(map->info.origin.orientation);
      const double origin_cos = std::cos(origin_yaw);
      const double origin_sin = std::sin(origin_yaw);
      const int search_cells = static_cast<int>(std::ceil(
        match_search_radius_ / map->info.resolution));
      std::size_t endpoints = 0;
      std::size_t matches = 0;

      for (std::size_t index = 0; index < scan->ranges.size();
        index += static_cast<std::size_t>(scan_stride_))
      {
        const double range = scan->ranges[index];
        if (!std::isfinite(range) || range < scan->range_min || range >= scan->range_max) {
          continue;
        }
        const double angle = scan->angle_min + index * scan->angle_increment;
        const double scan_x = range * std::cos(angle);
        const double scan_y = range * std::sin(angle);
        const double world_x = transform.transform.translation.x +
          transform_cos * scan_x - transform_sin * scan_y;
        const double world_y = transform.transform.translation.y +
          transform_sin * scan_x + transform_cos * scan_y;
        const double origin_dx = world_x - map->info.origin.position.x;
        const double origin_dy = world_y - map->info.origin.position.y;
        const int map_x = static_cast<int>(std::floor(
          (origin_cos * origin_dx + origin_sin * origin_dy) / map->info.resolution));
        const int map_y = static_cast<int>(std::floor(
          (-origin_sin * origin_dx + origin_cos * origin_dy) / map->info.resolution));
        if (map_x < 0 || map_y < 0 || map_x >= static_cast<int>(map->info.width) ||
          map_y >= static_cast<int>(map->info.height))
        {
          continue;
        }
        ++endpoints;
        bool matched = false;
        for (int dy = -search_cells; dy <= search_cells && !matched; ++dy) {
          for (int dx = -search_cells; dx <= search_cells; ++dx) {
            if (dx * dx + dy * dy > search_cells * search_cells) {continue;}
            const int cell_x = map_x + dx;
            const int cell_y = map_y + dy;
            if (cell_x < 0 || cell_y < 0 || cell_x >= static_cast<int>(map->info.width) ||
              cell_y >= static_cast<int>(map->info.height))
            {
              continue;
            }
            const auto cell_index = static_cast<std::size_t>(cell_y) * map->info.width + cell_x;
            if (map->data[cell_index] >= 65) {
              matched = true;
              break;
            }
          }
        }
        if (matched) {++matches;}
      }
      if (endpoints < static_cast<std::size_t>(min_scan_endpoints_)) {return;}
      updateLocalizationFromMatch(
        static_cast<double>(matches) / static_cast<double>(endpoints));
    } catch (const tf2::TransformException &) {
      // An unavailable scan transform must not change localization state.
    }
  }

  void updateLocalizationFromMatch(double ratio)
  {
    bool became_error = false;
    bool became_normal = false;
    bool localization_error = false;
    int64_t bad_count = 0;
    int64_t good_count = 0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      last_match_ratio_ = ratio;
      if (ratio < bad_match_ratio_) {
        ++bad_match_count_;
        good_match_count_ = 0;
        if (!localization_error_ && bad_match_count_ >= bad_confirmation_scans_) {
          localization_error_ = true;
          became_error = true;
        }
      } else if (ratio > good_match_ratio_) {
        ++good_match_count_;
        bad_match_count_ = 0;
        if (localization_error_ && good_match_count_ >= good_confirmation_scans_) {
          localization_error_ = false;
          became_normal = true;
        }
      } else {
        bad_match_count_ = 0;
        good_match_count_ = 0;
      }
      localization_error = localization_error_;
      bad_count = bad_match_count_;
      good_count = good_match_count_;
    }
    const auto node = node_.lock();
    if (node) {
      RCLCPP_INFO_THROTTLE(
        node->get_logger(), *node->get_clock(), 2000,
        "激光-地图匹配率: %.3f, localization_error=%s, bad_count=%ld, good_count=%ld",
        ratio, localization_error ? "true" : "false",
        static_cast<long>(bad_count), static_cast<long>(good_count));
    }
    if (node && became_error) {
      publishLocalizationStatus(true);
      RCLCPP_WARN(node->get_logger(), "激光-地图匹配持续异常: ratio=%.3f，定位状态置为异常", ratio);
    } else if (node && became_normal) {
      publishLocalizationStatus(false);
      RCLCPP_INFO(node->get_logger(), "激光-地图匹配已恢复: ratio=%.3f，定位状态恢复正常", ratio);
    }
  }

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
  std::string collision_topic_;
  std::string odom_topic_;
  std::string map_frame_{"map"};
  std::string odom_frame_{"odom"};
  std::string base_frame_{"base_footprint"};
  std::string map_topic_{"/map"};
  std::string scan_topic_{"/scan"};
  std::string localization_status_topic_{"/navigator/localization_error"};
  double turn_rate_threshold_{0.08};
  double turn_window_{2.0};
  double tf_position_jump_threshold_{0.06};
  double tf_yaw_jump_threshold_{0.05235987755982989};
  double bad_match_ratio_{0.75};
  double good_match_ratio_{0.75};
  int64_t bad_confirmation_scans_{1};
  int64_t good_confirmation_scans_{2};
  double min_recovery_history_distance_{0.05};
  double match_search_radius_{0.10};
  int64_t min_scan_endpoints_{20};
  int64_t scan_stride_{3};
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr collision_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr localization_status_pub_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  std::mutex mutex_;
  std::mutex map_mutex_;
  nav_msgs::msg::OccupancyGrid::SharedPtr map_;
  Phase phase_{Phase::NOT_STARTED};
  GoalHandle::SharedPtr goal_handle_;
  std::chrono::steady_clock::time_point entered_at_;
  uint64_t execution_id_{0};
  bool cancel_requested_{false};
  bool has_feedback_{false};
  float distance_remaining_{0.0F};
  float current_speed_{0.0F};
  bool collision_failure_{false};
  bool has_last_localization_sample_{false};
  double last_map_x_{0.0};
  double last_map_y_{0.0};
  double last_map_yaw_{0.0};
  double last_odom_x_{0.0};
  double last_odom_y_{0.0};
  double last_odom_yaw_{0.0};
  bool localization_error_{false};
  double last_match_ratio_{std::numeric_limits<double>::quiet_NaN()};
  int64_t bad_match_count_{0};
  int64_t good_match_count_{0};
  nav_msgs::msg::Path odom_history_;
  std::chrono::steady_clock::time_point last_turn_time_;
  std::chrono::steady_clock::time_point failed_at_;
};

}  // namespace state_machine

PLUGINLIB_EXPORT_CLASS(state_machine::FollowPathState, state_machine::State)
