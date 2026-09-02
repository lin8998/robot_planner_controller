#include "costmap_2d/layered_costmap.hpp"

#include <cmath>
#include <limits>
#include <mutex>

#include "costmap_2d/layer.hpp"

namespace costmap_2d
{

LayeredCostmap::LayeredCostmap(
  const std::string & global_frame,
  bool rolling_window,
  bool track_unknown_space)
: global_frame_(global_frame),
  rolling_window_(rolling_window),
  track_unknown_space_(track_unknown_space)
{
}

void LayeredCostmap::addPlugin(const std::shared_ptr<Layer> & plugin)
{
  plugins_.push_back(plugin);
}

void LayeredCostmap::updateMap(double robot_x, double robot_y, double robot_yaw)
{
  std::lock_guard<std::recursive_mutex> lock(master_costmap_.getMutex());
  if (master_costmap_.getSizeInCellsX() == 0 || master_costmap_.getSizeInCellsY() == 0) {
    initialized_ = false;
    current_ = false;
    return;
  }

  if (rolling_window_) {
    const double resolution = master_costmap_.getResolution();
    const double desired_origin_x = robot_x - 0.5 * master_costmap_.getSizeInMetersX();
    const double desired_origin_y = robot_y - 0.5 * master_costmap_.getSizeInMetersY();
    const double aligned_origin_x = std::floor(desired_origin_x / resolution) * resolution;
    const double aligned_origin_y = std::floor(desired_origin_y / resolution) * resolution;
    master_costmap_.setOrigin(aligned_origin_x, aligned_origin_y);
  }

  // 每轮从未膨胀的默认地图重新合成，避免旧动态障碍和旧膨胀代价残留。
  master_costmap_.resetMap();

  double min_x = std::numeric_limits<double>::infinity();
  double min_y = std::numeric_limits<double>::infinity();
  double max_x = -std::numeric_limits<double>::infinity();
  double max_y = -std::numeric_limits<double>::infinity();
  for (const auto & plugin : plugins_) {
    if (plugin->isEnabled()) {
      plugin->updateBounds(
        robot_x, robot_y, robot_yaw, &min_x, &min_y, &max_x, &max_y);
    }
  }

  const int max_i = static_cast<int>(master_costmap_.getSizeInCellsX());
  const int max_j = static_cast<int>(master_costmap_.getSizeInCellsY());
  for (const auto & plugin : plugins_) {
    if (plugin->isEnabled()) {
      plugin->updateCosts(master_costmap_, 0, 0, max_i, max_j);
    }
  }

  current_ = true;
  for (const auto & plugin : plugins_) {
    if (plugin->isEnabled() && !plugin->isCurrent()) {
      current_ = false;
      break;
    }
  }
  initialized_ = true;
}

void LayeredCostmap::resizeMap(
  unsigned int size_x,
  unsigned int size_y,
  double resolution,
  double origin_x,
  double origin_y)
{
  std::lock_guard<std::recursive_mutex> lock(master_costmap_.getMutex());
  const unsigned char default_value =
    track_unknown_space_ ? NO_INFORMATION : FREE_SPACE;
  master_costmap_.resizeMap(
    size_x, size_y, resolution, origin_x, origin_y, default_value);
  for (const auto & plugin : plugins_) {
    plugin->matchSize();
  }
}

void LayeredCostmap::resetLayers()
{
  std::lock_guard<std::recursive_mutex> lock(master_costmap_.getMutex());
  master_costmap_.resetMap();
  for (const auto & plugin : plugins_) {
    plugin->reset();
  }
  current_ = false;
  initialized_ = false;
}

Costmap2D * LayeredCostmap::getCostmap()
{
  return &master_costmap_;
}

const Costmap2D * LayeredCostmap::getCostmap() const
{
  return &master_costmap_;
}

std::vector<std::shared_ptr<Layer>> * LayeredCostmap::getPlugins()
{
  return &plugins_;
}

const std::string & LayeredCostmap::getGlobalFrameID() const
{
  return global_frame_;
}

bool LayeredCostmap::isRolling() const
{
  return rolling_window_;
}

bool LayeredCostmap::isTrackingUnknown() const
{
  return track_unknown_space_;
}

bool LayeredCostmap::isCurrent() const
{
  return current_;
}

bool LayeredCostmap::isInitialized() const
{
  return initialized_;
}

}  // namespace costmap_2d
