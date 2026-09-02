#ifndef PLANNER__PLANNER_SERVER_HPP_
#define PLANNER__PLANNER_SERVER_HPP_

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include "costmap_2d/costmap_2d_ros.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/compute_path_to_pose.hpp"
#include "nav_msgs/msg/path.hpp"
#include "planner/global_planner.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "tf2_ros/buffer.h"
#include "visualization_msgs/msg/marker.hpp"

namespace planner
{

/**
 * @brief Hosts global planner plugins and serves ComputePathToPose requests.
 */
class PlannerServer : public rclcpp::Node
{
public:
  using ComputePathToPose = nav2_msgs::action::ComputePathToPose;
  using GoalHandleComputePathToPose =
    rclcpp_action::ServerGoalHandle<ComputePathToPose>;
  using PlannerMap = std::unordered_map<std::string, GlobalPlanner::Ptr>;

  explicit PlannerServer(
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~PlannerServer() override;

  /**
   * @brief Creates the global costmap, loads plugins and starts the action server.
   *
   * This is separate from the constructor because plugin configuration needs a
   * valid shared pointer to this node.
   */
  void initialize();

  nav_msgs::msg::Path getPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal,
    const std::string & planner_id);

  std::shared_ptr<costmap_2d::Costmap2DROS> getCostmapROS() const;

private:
  rclcpp_action::GoalResponse handleGoal(
    const rclcpp_action::GoalUUID & uuid,
    std::shared_ptr<const ComputePathToPose::Goal> goal);
  rclcpp_action::CancelResponse handleCancel(
    const std::shared_ptr<GoalHandleComputePathToPose> goal_handle);
  void handleAccepted(
    const std::shared_ptr<GoalHandleComputePathToPose> goal_handle);
  void computePlan(
    const std::shared_ptr<GoalHandleComputePathToPose> goal_handle);

  bool waitForCostmap(
    const std::shared_ptr<GoalHandleComputePathToPose> & goal_handle);
  bool getStartPose(
    const ComputePathToPose::Goal & goal,
    geometry_msgs::msg::PoseStamped & start);
  bool transformPoseToGlobalFrame(
    const geometry_msgs::msg::PoseStamped & input,
    geometry_msgs::msg::PoseStamped & output);
  std::string resolvePlannerId(const std::string & requested_id) const;
  void publishPlan(const nav_msgs::msg::Path & path);
  void loadPlannerPlugins();

  pluginlib::ClassLoader<GlobalPlanner> planner_loader_;
  PlannerMap planners_;
  std::vector<std::string> planner_ids_;
  std::vector<std::string> planner_types_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<costmap_2d::Costmap2DROS> costmap_ros_;

  rclcpp_action::Server<ComputePathToPose>::SharedPtr action_server_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr plan_publisher_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr plan_marker_publisher_;

  std::thread planning_thread_;
  mutable std::mutex planning_thread_mutex_;
  std::atomic_bool planning_in_progress_{false};
  bool initialized_{false};
  double costmap_update_timeout_{2.0};
  double expected_planner_frequency_{1.0};
};

}  // namespace planner

#endif  // PLANNER__PLANNER_SERVER_HPP_
