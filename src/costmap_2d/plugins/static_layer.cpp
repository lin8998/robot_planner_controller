#include "costmap_2d/static_layer.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <mutex>

#include "costmap_2d/cost_values.hpp"
#include "costmap_2d/layered_costmap.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2/utils.h"

namespace costmap_2d
{

void StaticLayer::onInitialize()
{
  node_->declare_parameter(getFullName("enabled"), true);
  node_->declare_parameter(getFullName("map_topic"), map_topic_);
  node_->declare_parameter(getFullName("lethal_threshold"), lethal_threshold_);
  node_->declare_parameter(
    getFullName("track_unknown_space"),
    layered_costmap_->isTrackingUnknown());

  node_->get_parameter(getFullName("enabled"), enabled_);
  node_->get_parameter(getFullName("map_topic"), map_topic_);
  node_->get_parameter(getFullName("lethal_threshold"), lethal_threshold_);
  node_->get_parameter(getFullName("track_unknown_space"), track_unknown_space_);
  lethal_threshold_ = std::clamp(lethal_threshold_, 1, 100);

  map_sub_ = node_->create_subscription<nav_msgs::msg::OccupancyGrid>(
    map_topic_,
    rclcpp::QoS(1).reliable().transient_local(),
    std::bind(&StaticLayer::mapCallback, this, std::placeholders::_1));
}

void StaticLayer::reset()
{
  std::lock_guard<std::mutex> lock(map_mutex_);
  current_ = map_received_;
}

bool StaticLayer::isClearable() const
{
  return false;
}

void StaticLayer::matchSize()
{
  // 静态图保存原始 /map 尺寸，updateCosts() 会按世界坐标写入 master map。
}

void StaticLayer::updateBounds(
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

  std::lock_guard<std::mutex> lock(map_mutex_);
  if (!enabled_ || !map_received_) {
    current_ = false;
    return;
  }

  *min_x = std::min(*min_x, static_map_.getOriginX());
  *min_y = std::min(*min_y, static_map_.getOriginY());
  *max_x = std::max(
    *max_x, static_map_.getOriginX() + static_map_.getSizeInMetersX());
  *max_y = std::max(
    *max_y, static_map_.getOriginY() + static_map_.getSizeInMetersY());
}

void StaticLayer::updateCosts(
  Costmap2D & master_grid,
  int min_i,
  int min_j,
  int max_i,
  int max_j)
{
  std::lock_guard<std::mutex> lock(map_mutex_);
  if (!enabled_ || !map_received_) {
    current_ = false;
    return;
  }

  const int start_x = std::max(0, min_i);
  const int start_y = std::max(0, min_j);
  const int end_x = std::min(max_i, static_cast<int>(master_grid.getSizeInCellsX()));
  const int end_y = std::min(max_j, static_cast<int>(master_grid.getSizeInCellsY()));

  for (int my = start_y; my < end_y; ++my) {
    for (int mx = start_x; mx < end_x; ++mx) {
      double wx = 0.0;
      double wy = 0.0;
      master_grid.mapToWorld(mx, my, wx, wy);

      unsigned int static_mx = 0;
      unsigned int static_my = 0;
      if (static_map_.worldToMap(wx, wy, static_mx, static_my)) {
        master_grid.setCost(mx, my, static_map_.getCost(static_mx, static_my));
      }
    }
  }
  current_ = true;
}

void StaticLayer::mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
  const size_t expected_size =
    static_cast<size_t>(msg->info.width) * msg->info.height;
  if (msg->info.width == 0 || msg->info.height == 0 || msg->info.resolution <= 0.0 ||
    msg->data.size() != expected_size)
  {
    RCLCPP_ERROR(logger_, "收到的静态地图尺寸或数据长度非法");
    return;
  }

  const double origin_yaw = tf2::getYaw(msg->info.origin.orientation);
  if (std::fabs(origin_yaw) > 1e-6) {
    RCLCPP_WARN(
      logger_, "静态地图原点包含旋转 %.3f rad，当前 Costmap2D 按轴对齐地图处理",
      origin_yaw);
  }

  {
    std::lock_guard<std::mutex> lock(map_mutex_);
    static_map_.resizeMap(
      msg->info.width,
      msg->info.height,
      msg->info.resolution,
      msg->info.origin.position.x,
      msg->info.origin.position.y,
      track_unknown_space_ ? NO_INFORMATION : FREE_SPACE);

    for (size_t index = 0; index < msg->data.size(); ++index) {
      static_map_.setCost(index, interpretValue(msg->data[index]));
    }
    map_received_ = true;
    current_ = true;
  }

  if (!layered_costmap_->isRolling()) {
    layered_costmap_->resizeMap(
      msg->info.width,
      msg->info.height,
      msg->info.resolution,
      msg->info.origin.position.x,
      msg->info.origin.position.y);
  }

  RCLCPP_INFO(
    logger_, "StaticLayer 已加载地图: %u x %u, resolution=%.3f",
    msg->info.width, msg->info.height, msg->info.resolution);
}

unsigned char StaticLayer::interpretValue(int8_t value) const
{
  if (value < 0) {
    return track_unknown_space_ ? NO_INFORMATION : FREE_SPACE;
  }
  if (value >= lethal_threshold_) {
    return LETHAL_OBSTACLE;
  }
  if (value == 0) {
    return FREE_SPACE;
  }

  const double scaled_cost =
    static_cast<double>(value) / lethal_threshold_ * MAX_NON_OBSTACLE;
  return static_cast<unsigned char>(
    std::clamp(scaled_cost, 1.0, static_cast<double>(MAX_NON_OBSTACLE)));
}

}  // namespace costmap_2d

PLUGINLIB_EXPORT_CLASS(costmap_2d::StaticLayer, costmap_2d::Layer)
