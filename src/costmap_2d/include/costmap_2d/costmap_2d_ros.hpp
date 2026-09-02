#ifndef COSTMAP_2D__COSTMAP_2D_ROS_HPP_
#define COSTMAP_2D__COSTMAP_2D_ROS_HPP_

#include <atomic>
#include <memory>
#include <string>
#include <vector>

#include "costmap_2d/layer.hpp"
#include "costmap_2d/layered_costmap.hpp"
#include "nav2_msgs/msg/costmap.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/create_timer_ros.h"
#include "tf2_ros/transform_listener.h"

namespace costmap_2d
{

/**
 * @brief LayeredCostmap 的 ROS 封装，负责插件、TF、定时更新和地图发布。
 */
class Costmap2DROS : public rclcpp::Node
{
public:
  explicit Costmap2DROS(
    const std::string & name,
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  Costmap2D * getCostmap();
  LayeredCostmap * getLayeredCostmap();
  std::shared_ptr<tf2_ros::Buffer> getTfBuffer() const;
  const std::string & getGlobalFrameID() const;
  const std::string & getBaseFrameID() const;
  bool isCurrent() const;
  bool getRobotPose(double & robot_x, double & robot_y, double & robot_yaw);
  void updateMap();
  void publishCostmap();
  void resetLayers();

private:
  void declareAndLoadParameters();
  void loadPlugins();
  nav2_msgs::msg::Costmap makeRawCostmapMessage(const rclcpp::Time & stamp) const;
  nav_msgs::msg::OccupancyGrid makeOccupancyGridMessage(const rclcpp::Time & stamp) const;

  std::string costmap_name_;
  std::string global_frame_;
  std::string robot_base_frame_;
  std::string costmap_topic_;
  std::string occupancy_grid_topic_;
  bool rolling_window_{false};
  bool track_unknown_space_{false};
  double width_{0.0};
  double height_{0.0};
  double resolution_{0.05};
  double origin_x_{0.0};
  double origin_y_{0.0};
  double update_frequency_{1.0};
  double publish_frequency_{1.0};
  double transform_tolerance_{0.5};
  std::vector<std::string> plugin_names_;

  pluginlib::ClassLoader<Layer> plugin_loader_;
  std::unique_ptr<LayeredCostmap> layered_costmap_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<nav2_msgs::msg::Costmap>::SharedPtr raw_costmap_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr occupancy_grid_pub_;
  rclcpp::TimerBase::SharedPtr update_timer_;
  rclcpp::TimerBase::SharedPtr publish_timer_;
  rclcpp::Time map_load_time_{0, 0, RCL_ROS_TIME};
  std::atomic_bool current_{false};
};

}  // namespace costmap_2d

#endif  // COSTMAP_2D__COSTMAP_2D_ROS_HPP_
