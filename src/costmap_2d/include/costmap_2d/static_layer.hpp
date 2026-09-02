#ifndef COSTMAP_2D__STATIC_LAYER_HPP_
#define COSTMAP_2D__STATIC_LAYER_HPP_

#include <memory>
#include <mutex>
#include <string>

#include "costmap_2d/costmap_2d.hpp"
#include "costmap_2d/layer.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"

namespace costmap_2d
{

class StaticLayer : public Layer
{
public:
  StaticLayer() = default;

  void reset() override;
  bool isClearable() const override;
  void matchSize() override;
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
  void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
  unsigned char interpretValue(int8_t value) const;

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  Costmap2D static_map_;
  mutable std::mutex map_mutex_;
  std::string map_topic_{"/map"};
  int lethal_threshold_{65};
  bool track_unknown_space_{true};
  bool map_received_{false};
};

}  // namespace costmap_2d

#endif  // COSTMAP_2D__STATIC_LAYER_HPP_
