#ifndef COSTMAP_2D__OBSTACLE_LAYER_HPP_
#define COSTMAP_2D__OBSTACLE_LAYER_HPP_

#include <memory>
#include <mutex>
#include <string>

#include "costmap_2d/layer.hpp"
#include "laser_geometry/laser_geometry.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2_ros/message_filter.h"

namespace costmap_2d
{

class ObstacleLayer : public Layer
{
public:
  ObstacleLayer() = default;

  void reset() override;
  bool isClearable() const override;
  void updateBounds(
    double robot_x,
    double robot_y,
    double robot_yaw,
    double * min_x,
    double * min_y,
    double * max_x,
    double * max_y) override;
  void updateCosts(
    Costmap2D & master_grid,
    int min_i,
    int min_j,
    int max_i,
    int max_j) override;

protected:
  void onInitialize() override;

private:
  using LaserScanMessageFilter = tf2_ros::MessageFilter<sensor_msgs::msg::LaserScan>;

  void scanCallback(const sensor_msgs::msg::LaserScan::ConstSharedPtr msg);
  void laserScanReadyCallback(const sensor_msgs::msg::LaserScan::ConstSharedPtr msg);
  void raytraceLine(
    Costmap2D & master_grid,
    int x0,
    int y0,
    int x1,
    int y1) const;

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  std::unique_ptr<LaserScanMessageFilter> scan_filter_;
  laser_geometry::LaserProjection laser_projector_;
  sensor_msgs::msg::PointCloud2::SharedPtr latest_cloud_;
  mutable std::mutex observation_mutex_;
  rclcpp::Time last_scan_received_{0, 0, RCL_ROS_TIME};
  double sensor_origin_x_{0.0};
  double sensor_origin_y_{0.0};
  std::string scan_topic_{"/scan"};
  int filter_queue_size_{10};
  double obstacle_min_range_{0.0};
  double obstacle_max_range_{3.0};
  double raytrace_min_range_{0.0};
  double raytrace_max_range_{3.0};
  double observation_timeout_{0.5};
  double transform_tolerance_{0.1};
};

}  // namespace costmap_2d

#endif  // COSTMAP_2D__OBSTACLE_LAYER_HPP_
