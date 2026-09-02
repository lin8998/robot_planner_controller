#ifndef CONTROLLER__CONTROLLER_HPP_
#define CONTROLLER__CONTROLLER_HPP_

#include <memory>
#include <string>

#include "costmap_2d/costmap_2d_ros.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"

namespace controller
{

/**
 * @brief Local controller plugin interface.
 *
 * The interface follows nav2_core::Controller while using a regular
 * rclcpp::Node and keeping the agreed two-argument velocity API.
 */
class Controller
{
public:
  using Ptr = std::shared_ptr<Controller>;

  virtual ~Controller() = default;

  virtual void configure(
    const rclcpp::Node::WeakPtr & parent,
    const std::string & name,
    const std::shared_ptr<tf2_ros::Buffer> & tf,
    const std::shared_ptr<costmap_2d::Costmap2DROS> & costmap_ros) = 0;

  virtual void cleanup() = 0;
  virtual void activate() = 0;
  virtual void deactivate() = 0;

  virtual void setPlan(const nav_msgs::msg::Path & path) = 0;

  virtual geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity) = 0;

  virtual std::string getDebugText() const {return "";}

  virtual void setSpeedLimit(double speed_limit, bool percentage) = 0;
};

}  // namespace controller

#endif  // CONTROLLER__CONTROLLER_HPP_
