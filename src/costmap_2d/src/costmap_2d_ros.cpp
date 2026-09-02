#include "costmap_2d/costmap_2d_ros.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <mutex>
#include <stdexcept>
#include <unordered_map>

#include "costmap_2d/cost_values.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2/utils.h"

namespace costmap_2d
{

Costmap2DROS::Costmap2DROS(
  const std::string & name,
  const rclcpp::NodeOptions & options)
: Node(name, options),
  costmap_name_(name),
  plugin_loader_("costmap_2d", "costmap_2d::Layer")
{
  declareAndLoadParameters();

  layered_costmap_ = std::make_unique<LayeredCostmap>(
    global_frame_, rolling_window_, track_unknown_space_);
  const unsigned int size_x =
    static_cast<unsigned int>(std::max(1.0, std::ceil(width_ / resolution_)));
  const unsigned int size_y =
    static_cast<unsigned int>(std::max(1.0, std::ceil(height_ / resolution_)));
  layered_costmap_->resizeMap(
    size_x, size_y, resolution_, origin_x_, origin_y_);

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
  tf_buffer_->setCreateTimerInterface(
    std::make_shared<tf2_ros::CreateTimerROS>(
      get_node_base_interface(), get_node_timers_interface()));
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(
    *tf_buffer_, this, true);

  loadPlugins();

  const auto map_qos = rclcpp::QoS(1).reliable().transient_local();
  raw_costmap_pub_ =
    create_publisher<nav2_msgs::msg::Costmap>(costmap_topic_, map_qos);
  occupancy_grid_pub_ =
    create_publisher<nav_msgs::msg::OccupancyGrid>(occupancy_grid_topic_, map_qos);

  if (update_frequency_ > 0.0) {
    const auto update_period = std::chrono::duration<double>(1.0 / update_frequency_);
    update_timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(update_period),
      std::bind(&Costmap2DROS::updateMap, this));
  }
  if (publish_frequency_ > 0.0) {
    const auto publish_period = std::chrono::duration<double>(1.0 / publish_frequency_);
    publish_timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(publish_period),
      std::bind(&Costmap2DROS::publishCostmap, this));
  }

  map_load_time_ = now();
  RCLCPP_INFO(
    get_logger(),
    "%s 已启动: frame=%s, rolling=%s, update=%.1f Hz, publish=%.1f Hz",
    costmap_name_.c_str(),
    global_frame_.c_str(),
    rolling_window_ ? "true" : "false",
    update_frequency_,
    publish_frequency_);
}

Costmap2D * Costmap2DROS::getCostmap()
{
  return layered_costmap_->getCostmap();
}

LayeredCostmap * Costmap2DROS::getLayeredCostmap()
{
  return layered_costmap_.get();
}

std::shared_ptr<tf2_ros::Buffer> Costmap2DROS::getTfBuffer() const
{
  return tf_buffer_;
}

const std::string & Costmap2DROS::getGlobalFrameID() const
{
  return global_frame_;
}

const std::string & Costmap2DROS::getBaseFrameID() const
{
  return robot_base_frame_;
}

bool Costmap2DROS::isCurrent() const
{
  return current_ && layered_costmap_ && layered_costmap_->isCurrent();
}

bool Costmap2DROS::getRobotPose(double & robot_x, double & robot_y, double & robot_yaw)
{
  try {
    const auto transform = tf_buffer_->lookupTransform(
      global_frame_,
      robot_base_frame_,
      tf2::TimePointZero);

    const rclcpp::Time transform_stamp(
      transform.header.stamp,
      get_clock()->get_clock_type());
    const double transform_age = (now() - transform_stamp).seconds();
    if (transform_tolerance_ > 0.0 &&
      std::fabs(transform_age) > transform_tolerance_)
    {
      if (transform_age > 0.0) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "%s 的机器人 TF 已超时: %.3f s", costmap_name_.c_str(), transform_age);
      } else {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "%s 的机器人 TF 超前当前时钟过多: %.3f s",
          costmap_name_.c_str(), -transform_age);
      }
      return false;
    }

    robot_x = transform.transform.translation.x;
    robot_y = transform.transform.translation.y;
    robot_yaw = tf2::getYaw(transform.transform.rotation);
    return true;
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "%s 无法查询 %s 到 %s 的 TF: %s",
      costmap_name_.c_str(),
      robot_base_frame_.c_str(),
      global_frame_.c_str(),
      ex.what());
    return false;
  }
}

void Costmap2DROS::updateMap()
{
  double robot_x = 0.0;
  double robot_y = 0.0;
  double robot_yaw = 0.0;
  if (!getRobotPose(robot_x, robot_y, robot_yaw)) {
    current_ = false;
    return;
  }

  layered_costmap_->updateMap(robot_x, robot_y, robot_yaw);
  current_ = layered_costmap_->isCurrent();
}

void Costmap2DROS::publishCostmap()
{
  if (!current_ || !layered_costmap_->isInitialized()) {
    return;
  }

  Costmap2D * master = layered_costmap_->getCostmap();
  std::lock_guard<std::recursive_mutex> lock(master->getMutex());
  const rclcpp::Time stamp = now();
  raw_costmap_pub_->publish(makeRawCostmapMessage(stamp));
  occupancy_grid_pub_->publish(makeOccupancyGridMessage(stamp));
}

void Costmap2DROS::resetLayers()
{
  layered_costmap_->resetLayers();
  current_ = false;
}

void Costmap2DROS::declareAndLoadParameters()
{
  const bool is_local = costmap_name_ == "local_costmap";
  const std::vector<std::string> default_plugins = is_local ?
    std::vector<std::string>{"obstacle_layer", "inflation_layer"} :
  std::vector<std::string>{"static_layer", "obstacle_layer", "inflation_layer"};

  declare_parameter("global_frame", is_local ? "odom" : "map");
  declare_parameter("robot_base_frame", "base_footprint");
  declare_parameter("rolling_window", is_local);
  declare_parameter("track_unknown_space", !is_local);
  declare_parameter("width", is_local ? 3.0 : 10.0);
  declare_parameter("height", is_local ? 3.0 : 10.0);
  declare_parameter("resolution", 0.05);
  declare_parameter("origin_x", is_local ? -1.5 : 0.0);
  declare_parameter("origin_y", is_local ? -1.5 : 0.0);
  declare_parameter("update_frequency", is_local ? 5.0 : 1.0);
  declare_parameter("publish_frequency", is_local ? 2.0 : 1.0);
  declare_parameter("transform_tolerance", 0.5);
  declare_parameter("plugins", default_plugins);
  declare_parameter(
    "costmap_topic",
    std::string("/") + costmap_name_);
  declare_parameter(
    "occupancy_grid_topic",
    std::string("/") + costmap_name_ + "_grid");

  get_parameter("global_frame", global_frame_);
  get_parameter("robot_base_frame", robot_base_frame_);
  get_parameter("rolling_window", rolling_window_);
  get_parameter("track_unknown_space", track_unknown_space_);
  get_parameter("width", width_);
  get_parameter("height", height_);
  get_parameter("resolution", resolution_);
  get_parameter("origin_x", origin_x_);
  get_parameter("origin_y", origin_y_);
  get_parameter("update_frequency", update_frequency_);
  get_parameter("publish_frequency", publish_frequency_);
  get_parameter("transform_tolerance", transform_tolerance_);
  get_parameter("plugins", plugin_names_);
  get_parameter("costmap_topic", costmap_topic_);
  get_parameter("occupancy_grid_topic", occupancy_grid_topic_);

  width_ = std::max(resolution_, width_);
  height_ = std::max(resolution_, height_);
  resolution_ = std::max(1e-6, resolution_);
  update_frequency_ = std::max(0.0, update_frequency_);
  publish_frequency_ = std::max(0.0, publish_frequency_);
  transform_tolerance_ = std::max(0.0, transform_tolerance_);
}

void Costmap2DROS::loadPlugins()
{
  const std::unordered_map<std::string, std::string> default_plugin_types = {
    {"static_layer", "costmap_2d::StaticLayer"},
    {"obstacle_layer", "costmap_2d::ObstacleLayer"},
    {"inflation_layer", "costmap_2d::InflationLayer"}
  };

  for (const auto & plugin_name : plugin_names_) {
    const std::string type_parameter = plugin_name + ".plugin";
    const auto default_type = default_plugin_types.find(plugin_name);
    const std::string fallback_type =
      default_type == default_plugin_types.end() ? "" : default_type->second;
    declare_parameter(type_parameter, fallback_type);

    std::string plugin_type;
    get_parameter(type_parameter, plugin_type);
    if (plugin_type.empty()) {
      throw std::runtime_error(
              "图层 " + plugin_name + " 没有配置 plugin 类型");
    }

    try {
      auto plugin = plugin_loader_.createSharedInstance(plugin_type);
      plugin->initialize(
        layered_costmap_.get(), plugin_name, tf_buffer_, this);
      layered_costmap_->addPlugin(plugin);
      RCLCPP_INFO(
        get_logger(), "%s 已加载图层 %s (%s)",
        costmap_name_.c_str(), plugin_name.c_str(), plugin_type.c_str());
    } catch (const pluginlib::PluginlibException & ex) {
      throw std::runtime_error(
              "无法加载图层 " + plugin_name + " (" + plugin_type + "): " + ex.what());
    }
  }
}

nav2_msgs::msg::Costmap Costmap2DROS::makeRawCostmapMessage(
  const rclcpp::Time & stamp) const
{
  const Costmap2D * master = layered_costmap_->getCostmap();
  nav2_msgs::msg::Costmap message;
  message.header.stamp = stamp;
  message.header.frame_id = global_frame_;
  message.metadata.map_load_time = map_load_time_;
  message.metadata.update_time = stamp;
  message.metadata.layer = costmap_name_;
  message.metadata.resolution = master->getResolution();
  message.metadata.size_x = master->getSizeInCellsX();
  message.metadata.size_y = master->getSizeInCellsY();
  message.metadata.origin.position.x = master->getOriginX();
  message.metadata.origin.position.y = master->getOriginY();
  message.metadata.origin.orientation.w = 1.0;

  const size_t map_size =
    static_cast<size_t>(master->getSizeInCellsX()) * master->getSizeInCellsY();
  const unsigned char * data = master->getCharMap();
  message.data.assign(data, data + map_size);
  return message;
}

nav_msgs::msg::OccupancyGrid Costmap2DROS::makeOccupancyGridMessage(
  const rclcpp::Time & stamp) const
{
  const Costmap2D * master = layered_costmap_->getCostmap();
  nav_msgs::msg::OccupancyGrid message;
  message.header.stamp = stamp;
  message.header.frame_id = global_frame_;
  message.info.map_load_time = map_load_time_;
  message.info.resolution = master->getResolution();
  message.info.width = master->getSizeInCellsX();
  message.info.height = master->getSizeInCellsY();
  message.info.origin.position.x = master->getOriginX();
  message.info.origin.position.y = master->getOriginY();
  message.info.origin.orientation.w = 1.0;

  const size_t map_size =
    static_cast<size_t>(master->getSizeInCellsX()) * master->getSizeInCellsY();
  message.data.resize(map_size);
  for (size_t index = 0; index < map_size; ++index) {
    const unsigned char cost = master->getCost(index);
    if (cost == NO_INFORMATION) {
      message.data[index] = -1;
    } else if (cost == LETHAL_OBSTACLE) {
      message.data[index] = 100;
    } else if (cost == INSCRIBED_INFLATED_OBSTACLE) {
      message.data[index] = 99;
    } else if (cost == FREE_SPACE) {
      message.data[index] = 0;
    } else {
      message.data[index] = static_cast<int8_t>(
        1 + std::lround(
          static_cast<double>(cost) / MAX_NON_OBSTACLE * 97.0));
    }
  }
  return message;
}

}  // namespace costmap_2d
