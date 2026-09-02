#ifndef CONTROLLER__CONTROLLER_SERVER_HPP_
#define CONTROLLER__CONTROLLER_SERVER_HPP_

#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include "controller/controller.hpp"
#include "costmap_2d/costmap_2d_ros.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav2_msgs/action/follow_path.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/bool.hpp"
#include "tf2_ros/buffer.h"
#include "visualization_msgs/msg/marker.hpp"

namespace controller
{

/**
 * @brief Hosts controller plugins and executes FollowPath actions.
 */
class ControllerServer : public rclcpp::Node
{
public:
  using FollowPath = nav2_msgs::action::FollowPath;
  using GoalHandleFollowPath = rclcpp_action::ServerGoalHandle<FollowPath>;
  using ControllerMap = std::unordered_map<std::string, Controller::Ptr>;

  explicit ControllerServer(
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~ControllerServer() override;

  void initialize();

  std::shared_ptr<costmap_2d::Costmap2DROS> getCostmapROS() const;

private:
  rclcpp_action::GoalResponse handleGoal(
    const rclcpp_action::GoalUUID & uuid,
    std::shared_ptr<const FollowPath::Goal> goal);
  rclcpp_action::CancelResponse handleCancel(
    const std::shared_ptr<GoalHandleFollowPath> goal_handle);
  void handleAccepted(
    const std::shared_ptr<GoalHandleFollowPath> goal_handle);
  void followPath(
    const std::shared_ptr<GoalHandleFollowPath> goal_handle);

  void loadControllerPlugins();
  std::string resolveControllerId(const std::string & requested_id) const;
  bool waitForCostmap(
    const std::shared_ptr<GoalHandleFollowPath> & goal_handle) const;
  bool waitForOdom(
    const std::shared_ptr<GoalHandleFollowPath> & goal_handle) const;
  bool getRobotPose(geometry_msgs::msg::PoseStamped & pose) const;
  bool transformPose(
    const geometry_msgs::msg::PoseStamped & input,
    const std::string & target_frame,
    geometry_msgs::msg::PoseStamped & output) const;
  bool isGoalReached(
    const geometry_msgs::msg::PoseStamped & robot_pose,
    const geometry_msgs::msg::PoseStamped & goal_pose,
    double & euclidean_distance_to_goal) const;
  double computeRemainingPathLength(
    const geometry_msgs::msg::PoseStamped & robot_pose,
    const nav_msgs::msg::Path & path) const;
  bool getCurrentVelocity(geometry_msgs::msg::Twist & velocity) const;
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
  void publishVelocity(
    const geometry_msgs::msg::TwistStamped & command,
    const std::string & debug_text);
  void publishZeroVelocity();
  void publishVelocityMarker(
    const geometry_msgs::msg::Twist & velocity,
    const std::string & debug_text = "");

  pluginlib::ClassLoader<Controller> controller_loader_;
  ControllerMap controllers_;
  std::vector<std::string> controller_ids_;
  std::vector<std::string> controller_types_;

  std::shared_ptr<costmap_2d::Costmap2DROS> costmap_ros_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  rclcpp_action::Server<FollowPath>::SharedPtr action_server_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr velocity_publisher_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr collision_failure_publisher_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr
    velocity_marker_publisher_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscriber_;

  mutable std::mutex odom_mutex_;
  geometry_msgs::msg::Twist current_velocity_;
  std::chrono::steady_clock::time_point last_odom_time_;
  bool has_odom_{false};

  std::thread control_thread_;
  mutable std::mutex control_thread_mutex_;
  std::atomic_bool control_in_progress_{false};
  bool initialized_{false};

  double controller_frequency_{20.0};
  double costmap_update_timeout_{1.0};
  double odom_wait_timeout_{1.0};
  double odom_timeout_{0.3};
  double odom_stale_abort_timeout_{1.0};
  double xy_goal_tolerance_{0.15};
  double yaw_goal_tolerance_{0.25};
  std::string odom_topic_{"/odom"};
  std::string collision_failure_topic_{"/controller_server/collision_failure"};
};

}  // namespace controller

#endif  // CONTROLLER__CONTROLLER_SERVER_HPP_
