#ifndef PLANNER__GLOBAL_PLANNER_HPP_
#define PLANNER__GLOBAL_PLANNER_HPP_

#include <memory>
#include <string>

#include "costmap_2d/costmap_2d_ros.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"

namespace planner
{

/**
 * @brief Global planner plugin interface.
 *
 * The interface follows nav2_core::GlobalPlanner while using a regular
 * rclcpp::Node instead of a lifecycle node.
 */
class GlobalPlanner
{
public:
  using Ptr = std::shared_ptr<GlobalPlanner>;

  virtual ~GlobalPlanner() = default;

  virtual void configure(
    const rclcpp::Node::WeakPtr & parent,
    const std::string & name,
    const std::shared_ptr<tf2_ros::Buffer> & tf,
    const std::shared_ptr<costmap_2d::Costmap2DROS> & costmap_ros) = 0;

  virtual void cleanup() = 0;
  virtual void activate() = 0;
  virtual void deactivate() = 0;

  virtual nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal) = 0;
};

}  // namespace planner

#endif  // PLANNER__GLOBAL_PLANNER_HPP_
