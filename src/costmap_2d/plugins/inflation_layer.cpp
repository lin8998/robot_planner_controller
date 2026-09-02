#include "costmap_2d/inflation_layer.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include "costmap_2d/cost_values.hpp"
#include "costmap_2d/costmap_2d.hpp"
#include "costmap_2d/layered_costmap.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace costmap_2d
{

void InflationLayer::onInitialize()
{
  node_->declare_parameter(getFullName("enabled"), true);
  node_->declare_parameter(getFullName("robot_radius"), robot_radius_);
  node_->declare_parameter(getFullName("safety_margin"), safety_margin_);
  node_->declare_parameter(getFullName("inflation_radius"), inflation_radius_);
  node_->declare_parameter(getFullName("cost_scaling_factor"), cost_scaling_factor_);
  node_->declare_parameter(getFullName("inflate_unknown"), inflate_unknown_);

  node_->get_parameter(getFullName("enabled"), enabled_);
  node_->get_parameter(getFullName("robot_radius"), robot_radius_);
  node_->get_parameter(getFullName("safety_margin"), safety_margin_);
  node_->get_parameter(getFullName("inflation_radius"), inflation_radius_);
  node_->get_parameter(getFullName("cost_scaling_factor"), cost_scaling_factor_);
  node_->get_parameter(getFullName("inflate_unknown"), inflate_unknown_);

  robot_radius_ = std::max(0.0, robot_radius_);
  safety_margin_ = std::max(0.0, safety_margin_);
  inflation_radius_ = std::max(inflation_radius_, robot_radius_ + safety_margin_);
  cost_scaling_factor_ = std::max(0.0, cost_scaling_factor_);
  current_ = true;
}

void InflationLayer::reset()
{
  current_ = true;
}

bool InflationLayer::isClearable() const
{
  return false;
}

void InflationLayer::updateBounds(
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

void InflationLayer::updateCosts(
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

  const int width = static_cast<int>(master_grid.getSizeInCellsX());
  const int height = static_cast<int>(master_grid.getSizeInCellsY());
  const double resolution = master_grid.getResolution();
  if (width <= 0 || height <= 0 || resolution <= 0.0) {
    current_ = false;
    return;
  }

  const size_t map_size = static_cast<size_t>(width) * height;
  const unsigned char * master_data = master_grid.getCharMap();
  const std::vector<unsigned char> source_map(master_data, master_data + map_size);
  const double inscribed_distance = robot_radius_ + safety_margin_;
  const int cell_radius = static_cast<int>(std::ceil(inflation_radius_ / resolution));

  for (int source_index = 0; source_index < width * height; ++source_index) {
    const unsigned char source_cost = source_map[source_index];
    const bool is_source =
      source_cost == LETHAL_OBSTACLE ||
      (inflate_unknown_ && source_cost == NO_INFORMATION);
    if (!is_source) {
      continue;
    }

    const int source_x = source_index % width;
    const int source_y = source_index / width;
    for (int dy = -cell_radius; dy <= cell_radius; ++dy) {
      for (int dx = -cell_radius; dx <= cell_radius; ++dx) {
        const int target_x = source_x + dx;
        const int target_y = source_y + dy;
        if (target_x < 0 || target_x >= width || target_y < 0 || target_y >= height) {
          continue;
        }

        const double distance = std::hypot(dx, dy) * resolution;
        if (distance > inflation_radius_) {
          continue;
        }

        const unsigned int target_index =
          master_grid.getIndex(target_x, target_y);
        const unsigned char old_cost = master_grid.getCost(target_index);
        if (old_cost == LETHAL_OBSTACLE || old_cost == NO_INFORMATION) {
          continue;
        }

        if (distance <= inscribed_distance) {
          master_grid.setCost(target_index, INSCRIBED_INFLATED_OBSTACLE);
          continue;
        }

        const double distance_from_inscribed = distance - inscribed_distance;
        const double scaled_cost =
          MAX_NON_OBSTACLE * std::exp(-cost_scaling_factor_ * distance_from_inscribed);
        const auto inflation_cost = static_cast<unsigned char>(
          std::clamp(
            scaled_cost,
            1.0,
            static_cast<double>(MAX_NON_OBSTACLE)));
        if (inflation_cost > old_cost) {
          master_grid.setCost(target_index, inflation_cost);
        }
      }
    }
  }
  current_ = true;
}

}  // namespace costmap_2d

PLUGINLIB_EXPORT_CLASS(costmap_2d::InflationLayer, costmap_2d::Layer)
