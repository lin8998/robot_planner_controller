#include "costmap_2d/obstacle_layer.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>

#include "costmap_2d/cost_values.hpp"
#include "costmap_2d/costmap_2d.hpp"
#include "costmap_2d/layered_costmap.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

namespace costmap_2d
{

void ObstacleLayer::onInitialize()
{
  node_->declare_parameter(getFullName("enabled"), true);
  node_->declare_parameter(getFullName("scan_topic"), scan_topic_);
  node_->declare_parameter(getFullName("filter_queue_size"), filter_queue_size_);
  node_->declare_parameter(getFullName("obstacle_min_range"), obstacle_min_range_);
  node_->declare_parameter(getFullName("obstacle_max_range"), obstacle_max_range_);
  node_->declare_parameter(getFullName("raytrace_min_range"), raytrace_min_range_);
  node_->declare_parameter(getFullName("raytrace_max_range"), raytrace_max_range_);
  node_->declare_parameter(getFullName("observation_timeout"), observation_timeout_);
  node_->declare_parameter(getFullName("transform_tolerance"), transform_tolerance_);

  node_->get_parameter(getFullName("enabled"), enabled_);
  node_->get_parameter(getFullName("scan_topic"), scan_topic_);
  node_->get_parameter(getFullName("filter_queue_size"), filter_queue_size_);
  node_->get_parameter(getFullName("obstacle_min_range"), obstacle_min_range_);
  node_->get_parameter(getFullName("obstacle_max_range"), obstacle_max_range_);
  node_->get_parameter(getFullName("raytrace_min_range"), raytrace_min_range_);
  node_->get_parameter(getFullName("raytrace_max_range"), raytrace_max_range_);
  node_->get_parameter(getFullName("observation_timeout"), observation_timeout_);
  node_->get_parameter(getFullName("transform_tolerance"), transform_tolerance_);

  obstacle_min_range_ = std::max(0.0, obstacle_min_range_);
  obstacle_max_range_ = std::max(obstacle_min_range_, obstacle_max_range_);
  filter_queue_size_ = std::max(1, filter_queue_size_);
  raytrace_min_range_ = std::max(0.0, raytrace_min_range_);
  raytrace_max_range_ = std::max(raytrace_min_range_, raytrace_max_range_);
  observation_timeout_ = std::max(0.0, observation_timeout_);
  transform_tolerance_ = std::max(0.0, transform_tolerance_);

  const double filter_timeout =
    observation_timeout_ > 0.0 ? observation_timeout_ : 1.0;
  const auto filter_timeout_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(filter_timeout));
  scan_filter_ = std::make_unique<LaserScanMessageFilter>(
    *tf_buffer_,
    layered_costmap_->getGlobalFrameID(),
    static_cast<uint32_t>(filter_queue_size_),
    node_->get_node_logging_interface(),
    node_->get_node_clock_interface(),
    filter_timeout_ns);
  scan_filter_->setTolerance(rclcpp::Duration::from_seconds(transform_tolerance_));
  scan_filter_->registerCallback(
    std::bind(
      &ObstacleLayer::laserScanReadyCallback,
      this,
      std::placeholders::_1));

  scan_sub_ = node_->create_subscription<sensor_msgs::msg::LaserScan>(
    scan_topic_,
    rclcpp::SensorDataQoS(),
    std::bind(&ObstacleLayer::scanCallback, this, std::placeholders::_1));
}

void ObstacleLayer::reset()
{
  scan_filter_->clear();
  std::lock_guard<std::mutex> lock(observation_mutex_);
  latest_cloud_.reset();
  last_scan_received_ = rclcpp::Time(0, 0, node_->get_clock()->get_clock_type());
  sensor_origin_x_ = 0.0;
  sensor_origin_y_ = 0.0;
  current_ = false;
}

bool ObstacleLayer::isClearable() const
{
  return true;
}

void ObstacleLayer::updateBounds(
  double robot_x,
  double robot_y,
  double robot_yaw,
  double * min_x,
  double * min_y,
  double * max_x,
  double * max_y)
{
  (void)robot_x;
  (void)robot_y;
  (void)robot_yaw;

  const Costmap2D * master = layered_costmap_->getCostmap();
  *min_x = std::min(*min_x, master->getOriginX());
  *min_y = std::min(*min_y, master->getOriginY());
  *max_x = std::max(*max_x, master->getOriginX() + master->getSizeInMetersX());
  *max_y = std::max(*max_y, master->getOriginY() + master->getSizeInMetersY());
}

void ObstacleLayer::updateCosts(
  Costmap2D & master_grid,
  int min_i,
  int min_j,
  int max_i,
  int max_j)
{
  (void)min_i;
  (void)min_j;
  (void)max_i;
  (void)max_j;

  sensor_msgs::msg::PointCloud2::SharedPtr cloud;
  rclcpp::Time received_time(0, 0, node_->get_clock()->get_clock_type());
  double sensor_origin_x = 0.0;
  double sensor_origin_y = 0.0;
  {
    std::lock_guard<std::mutex> lock(observation_mutex_);
    cloud = latest_cloud_;
    received_time = last_scan_received_;
    sensor_origin_x = sensor_origin_x_;
    sensor_origin_y = sensor_origin_y_;
  }

  if (!cloud) {
    current_ = false;
    return;
  }

  const double scan_age = (node_->now() - received_time).seconds();
  const rclcpp::Time cloud_stamp(
    cloud->header.stamp,
    node_->get_clock()->get_clock_type());
  const double cloud_age = (node_->now() - cloud_stamp).seconds();
  const double allowed_future_offset = transform_tolerance_;
  if (observation_timeout_ > 0.0 &&
    (scan_age < -allowed_future_offset || scan_age > observation_timeout_ ||
    cloud_age < -allowed_future_offset || cloud_age > observation_timeout_))
  {
    current_ = false;
    RCLCPP_WARN_THROTTLE(
      logger_, *node_->get_clock(), 2000,
      "ObstacleLayer 观测已超时: scan=%.3f s, cloud=%.3f s",
      scan_age, cloud_age);
    return;
  }

  if (cloud->header.frame_id != layered_costmap_->getGlobalFrameID()) {
    current_ = false;
    RCLCPP_ERROR(
      logger_, "ObstacleLayer 收到的 PointCloud2 frame 为 %s，期望 %s",
      cloud->header.frame_id.c_str(),
      layered_costmap_->getGlobalFrameID().c_str());
    return;
  }

  unsigned int sensor_mx = 0;
  unsigned int sensor_my = 0;
  if (!master_grid.worldToMap(
      sensor_origin_x, sensor_origin_y, sensor_mx, sensor_my))
  {
    current_ = false;
    RCLCPP_WARN_THROTTLE(
      logger_, *node_->get_clock(), 2000,
      "ObstacleLayer 的激光原点不在 %s 范围内",
      layered_costmap_->getGlobalFrameID().c_str());
    return;
  }

  try {
    sensor_msgs::PointCloud2ConstIterator<float> iter_x(*cloud, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iter_y(*cloud, "y");
    for (; iter_x != iter_x.end(); ++iter_x, ++iter_y) {
      const double point_x = *iter_x;
      const double point_y = *iter_y;
      if (!std::isfinite(point_x) || !std::isfinite(point_y)) {
        continue;
      }

      const double range =
        std::hypot(point_x - sensor_origin_x, point_y - sensor_origin_y);
      if (range >= raytrace_min_range_ && range <= raytrace_max_range_) {
        int clear_mx = 0;
        int clear_my = 0;
        master_grid.worldToMapEnforceBounds(point_x, point_y, clear_mx, clear_my);
        raytraceLine(
          master_grid,
          static_cast<int>(sensor_mx),
          static_cast<int>(sensor_my),
          clear_mx,
          clear_my);
      }

      if (range >= obstacle_min_range_ && range <= obstacle_max_range_) {
        unsigned int obstacle_mx = 0;
        unsigned int obstacle_my = 0;
        if (master_grid.worldToMap(point_x, point_y, obstacle_mx, obstacle_my)) {
          master_grid.setCost(obstacle_mx, obstacle_my, LETHAL_OBSTACLE);
        }
      }
    }
  } catch (const std::runtime_error & ex) {
    current_ = false;
    RCLCPP_ERROR(logger_, "ObstacleLayer 无法读取 PointCloud2: %s", ex.what());
    return;
  }

  current_ = true;
}

void ObstacleLayer::scanCallback(const sensor_msgs::msg::LaserScan::ConstSharedPtr msg)
{
  {
    std::lock_guard<std::mutex> lock(observation_mutex_);
    last_scan_received_ = node_->now();
  }

  const double scan_duration =
    msg->ranges.empty() ? 0.0 :
    std::fabs(msg->time_increment) * (msg->ranges.size() - 1);
  scan_filter_->setTolerance(
    rclcpp::Duration::from_seconds(
      std::max(transform_tolerance_, scan_duration)));
  scan_filter_->add(msg);
}

void ObstacleLayer::laserScanReadyCallback(
  const sensor_msgs::msg::LaserScan::ConstSharedPtr msg)
{
  auto cloud = std::make_shared<sensor_msgs::msg::PointCloud2>();
  geometry_msgs::msg::TransformStamped sensor_transform;
  try {
    laser_projector_.transformLaserScanToPointCloud(
      layered_costmap_->getGlobalFrameID(),
      *msg,
      *cloud,
      *tf_buffer_,
      raytrace_max_range_);
    sensor_transform = tf_buffer_->lookupTransform(
      layered_costmap_->getGlobalFrameID(),
      msg->header.frame_id,
      rclcpp::Time(msg->header.stamp));
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(
      logger_, *node_->get_clock(), 2000,
      "ObstacleLayer 生成 PointCloud2 失败: %s", ex.what());
    return;
  }

  std::lock_guard<std::mutex> lock(observation_mutex_);
  if (latest_cloud_ &&
    rclcpp::Time(latest_cloud_->header.stamp) >= rclcpp::Time(cloud->header.stamp))
  {
    return;
  }
  latest_cloud_ = cloud;
  sensor_origin_x_ = sensor_transform.transform.translation.x;
  sensor_origin_y_ = sensor_transform.transform.translation.y;
}

void ObstacleLayer::raytraceLine(
  Costmap2D & master_grid,
  int x0,
  int y0,
  int x1,
  int y1) const
{
  const int dx = std::abs(x1 - x0);
  const int sx = x0 < x1 ? 1 : -1;
  const int dy = -std::abs(y1 - y0);
  const int sy = y0 < y1 ? 1 : -1;
  int error = dx + dy;

  while (true) {
    const unsigned char old_cost = master_grid.getCost(x0, y0);
    // 激光 clearing 不允许清掉 StaticLayer 已经写入的真实障碍。
    if (old_cost != LETHAL_OBSTACLE) {
      master_grid.setCost(x0, y0, FREE_SPACE);
    }
    if (x0 == x1 && y0 == y1) {
      break;
    }

    const int doubled_error = 2 * error;
    if (doubled_error >= dy) {
      error += dy;
      x0 += sx;
    }
    if (doubled_error <= dx) {
      error += dx;
      y0 += sy;
    }
  }
}

}  // namespace costmap_2d

PLUGINLIB_EXPORT_CLASS(costmap_2d::ObstacleLayer, costmap_2d::Layer)
