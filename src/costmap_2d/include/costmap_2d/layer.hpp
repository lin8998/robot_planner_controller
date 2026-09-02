#ifndef COSTMAP_2D__LAYER_HPP_
#define COSTMAP_2D__LAYER_HPP_

#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"

namespace costmap_2d
{

class Costmap2D;
class LayeredCostmap;

/**
 * @brief 所有代价地图图层插件的统一接口。
 */
class Layer
{
public:
  Layer() = default;
  virtual ~Layer() = default;

  void initialize(
    LayeredCostmap * parent,
    const std::string & name,
    const std::shared_ptr<tf2_ros::Buffer> & tf_buffer,
    rclcpp::Node * node);

  virtual void reset() = 0;
  virtual bool isClearable() const = 0;
  virtual void matchSize() {}

  virtual void updateBounds(
    double robot_x,
    double robot_y,
    double robot_yaw,
    double * min_x,
    double * min_y,
    double * max_x,
    double * max_y) = 0;

  virtual void updateCosts(
    Costmap2D & master_grid,
    int min_i,
    int min_j,
    int max_i,
    int max_j) = 0;

  bool isCurrent() const;
  bool isEnabled() const;
  const std::string & getName() const;

protected:
  virtual void onInitialize() = 0;
  std::string getFullName(const std::string & parameter_name) const;

  LayeredCostmap * layered_costmap_{nullptr};
  std::string name_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  rclcpp::Node * node_{nullptr};
  rclcpp::Logger logger_{rclcpp::get_logger("costmap_2d")};
  bool current_{false};
  bool enabled_{true};
};

}  // namespace costmap_2d

#endif  // COSTMAP_2D__LAYER_HPP_
