#ifndef NAVIGATOR__NAVIGATOR_HPP_
#define NAVIGATOR__NAVIGATOR_HPP_

#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "state_machine/state_machine.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace navigator
{

class Navigator : public rclcpp::Node
{
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandleNavigateToPose = rclcpp_action::ServerGoalHandle<NavigateToPose>;

  explicit Navigator(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~Navigator() override;

  void initialize();

private:
  rclcpp_action::GoalResponse handleGoal(
    const rclcpp_action::GoalUUID & uuid,
    std::shared_ptr<const NavigateToPose::Goal> goal);
  rclcpp_action::CancelResponse handleCancel(
    const std::shared_ptr<GoalHandleNavigateToPose> goal_handle);
  void handleAccepted(
    const std::shared_ptr<GoalHandleNavigateToPose> goal_handle);
  void navigationTick();

  bool getCurrentPose(geometry_msgs::msg::PoseStamped & pose);
  void publishFeedback(
    const std::shared_ptr<GoalHandleNavigateToPose> & goal_handle);
  void finishNavigation(
    const std::shared_ptr<GoalHandleNavigateToPose> & goal_handle,
    state_machine::TaskStatus status);

  std::unique_ptr<state_machine::StateMachine> state_machine_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp_action::Server<NavigateToPose>::SharedPtr action_server_;
  rclcpp::TimerBase::SharedPtr navigation_timer_;

  mutable std::mutex navigation_mutex_;
  std::shared_ptr<GoalHandleNavigateToPose> active_goal_handle_;
  std::atomic_bool navigation_in_progress_{false};
  std::atomic_bool cancel_requested_{false};
  bool cancel_forwarded_{false};
  bool initialized_{false};
  std::chrono::steady_clock::time_point navigation_start_time_;

  double tick_frequency_{20.0};
  double transform_tolerance_{0.5};
  std::string global_frame_{"map"};
  std::string robot_base_frame_{"base_footprint"};
  std::string planner_id_{"GridBased"};
  std::string controller_id_{"FollowPath"};
  std::string goal_checker_id_;
};

}  // namespace navigator

#endif  // NAVIGATOR__NAVIGATOR_HPP_
