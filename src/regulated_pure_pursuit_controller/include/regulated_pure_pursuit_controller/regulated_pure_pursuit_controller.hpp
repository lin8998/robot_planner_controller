#ifndef REGULATED_PURE_PURSUIT_CONTROLLER__REGULATED_PURE_PURSUIT_CONTROLLER_HPP_
#define REGULATED_PURE_PURSUIT_CONTROLLER__REGULATED_PURE_PURSUIT_CONTROLLER_HPP_

#include <memory>
#include <string>
#include <vector>

#include "controller/controller.hpp"
#include "costmap_2d/costmap_2d.hpp"
#include "costmap_2d/costmap_2d_ros.hpp"
#include "costmap_2d/footprint_collision_checker.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"
#include "visualization_msgs/msg/marker.hpp"

namespace regulated_pure_pursuit_controller
{

struct PathProjection;

/**
 * @brief Regulated Pure Pursuit controller plugin.
 */
class RegulatedPurePursuitController : public controller::Controller
{
public:
  RegulatedPurePursuitController() = default;
  ~RegulatedPurePursuitController() override = default;

  void configure(
    const rclcpp::Node::WeakPtr & parent,
    const std::string & name,
    const std::shared_ptr<tf2_ros::Buffer> & tf,
    const std::shared_ptr<costmap_2d::Costmap2DROS> & costmap_ros) override;
  void cleanup() override;
  void activate() override;
  void deactivate() override;

  void setPlan(const nav_msgs::msg::Path & path) override;
  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity) override;
  std::string getDebugText() const override;
  void setSpeedLimit(double speed_limit, bool percentage) override;

private:
  struct TransformSnapshot
  {
    rclcpp::Time stamp{0, 0, RCL_ROS_TIME};
    geometry_msgs::msg::PoseStamped robot_in_plan;
    geometry_msgs::msg::PoseStamped robot_in_costmap;
    geometry_msgs::msg::TransformStamped plan_to_costmap;
    geometry_msgs::msg::TransformStamped costmap_to_plan;
    geometry_msgs::msg::TransformStamped costmap_to_base;
  };

  bool captureTransformSnapshot(
    const geometry_msgs::msg::PoseStamped & robot_pose,
    TransformSnapshot & snapshot) const;
  void captureCostmapSnapshot();
  bool transformPoseUsingSnapshot(
    const geometry_msgs::msg::PoseStamped & input,
    const geometry_msgs::msg::TransformStamped & transform,
    geometry_msgs::msg::PoseStamped & output) const;
  bool transformPlanPoseToBase(
    const geometry_msgs::msg::PoseStamped & input,
    const TransformSnapshot & snapshot,
    geometry_msgs::msg::PoseStamped & output) const;
  bool shouldRotateToGoalHeading(
    const geometry_msgs::msg::PoseStamped & goal_in_base);
  bool shouldRotateToPath(double lookahead_x, double lookahead_y);
  geometry_msgs::msg::Twist rotateToHeading(double heading_error) const;
  void publishLookaheadPoint(
    const geometry_msgs::msg::PoseStamped & lookahead_pose) const;
  bool isCollisionImminent(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & command,
    double carrot_distance) const;
  bool isPathBlockedAhead(
    const PathProjection & projection,
    const geometry_msgs::msg::TransformStamped & plan_to_costmap) const;
  bool isCollisionAtPose(
    double x,
    double y,
    double yaw,
    double & footprint_cost) const;

  rclcpp::Node::WeakPtr node_;
  std::string name_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<costmap_2d::Costmap2DROS> costmap_ros_;
  costmap_2d::Costmap2D * costmap_{nullptr};
  costmap_2d::Costmap2D costmap_snapshot_;
  mutable costmap_2d::FootprintCollisionChecker<costmap_2d::Costmap2D *>
    collision_checker_;
  costmap_2d::Footprint footprint_;
  double footprint_radius_{0.0};
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr
    lookahead_point_publisher_;

  nav_msgs::msg::Path plan_;
  std::vector<double> curvatures_;
  std::string debug_text_;
  int last_projection_segment_index_{0};
  bool rotating_to_path_{false};
  bool rotating_to_goal_heading_{false};

  double base_lookahead_{0.45};
  double min_lookahead_{0.3};
  double max_lookahead_{0.8};
  double velocity_gain_{1.8};
  double curvature_lookahead_gain_{0.1};
  double curvature_preview_distance_{0.5};
  double lateral_error_lookahead_gain_{2.5};
  double path_relocalize_distance_{0.3};
  double slow_down_distance_{0.6};
  double min_linear_speed_{0.03};
  double configured_max_linear_speed_{0.2};
  double max_linear_speed_{0.2};
  double curvature_speed_gain_{0.9};
  double lateral_error_slowdown_start_{0.02};
  double lateral_error_slowdown_end_{0.10};
  double max_angular_speed_{0.3};
  double rotate_max_angular_speed_{0.3};
  double yaw_align_threshold_{0.7853981633974483};
  double yaw_align_exit_threshold_{0.17453292519943295};
  double goal_dist_tolerance_{0.15};
  double goal_yaw_tolerance_{0.25};
  double goal_heading_escape_distance_{0.30};
  double yaw_gain_{0.5};
  double path_collision_check_distance_{0.6};
  double path_collision_sample_step_{0.05};
  double max_allowed_time_to_collision_up_to_carrot_{1.0};
  double transform_tolerance_{0.5};
  bool collision_check_enabled_{true};
};

}  // namespace regulated_pure_pursuit_controller

#endif  // REGULATED_PURE_PURSUIT_CONTROLLER__REGULATED_PURE_PURSUIT_CONTROLLER_HPP_
