#ifndef COSTMAP_2D__INFLATION_LAYER_HPP_
#define COSTMAP_2D__INFLATION_LAYER_HPP_

#include "costmap_2d/layer.hpp"

namespace costmap_2d
{

class InflationLayer : public Layer
{
public:
  InflationLayer() = default;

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
  double robot_radius_{0.25};
  double safety_margin_{0.02};
  double inflation_radius_{0.5};
  double cost_scaling_factor_{10.0};
  bool inflate_unknown_{true};
};

}  // namespace costmap_2d

#endif  // COSTMAP_2D__INFLATION_LAYER_HPP_
