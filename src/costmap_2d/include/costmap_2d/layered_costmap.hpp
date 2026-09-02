#ifndef COSTMAP_2D__LAYERED_COSTMAP_HPP_
#define COSTMAP_2D__LAYERED_COSTMAP_HPP_

#include <memory>
#include <string>
#include <vector>

#include "costmap_2d/costmap_2d.hpp"

namespace costmap_2d
{

class Layer;

/**
 * @brief 管理图层插件，并把各图层合成为一张 master costmap。
 */
class LayeredCostmap
{
public:
  LayeredCostmap(
    const std::string & global_frame,
    bool rolling_window,
    bool track_unknown_space);

  void addPlugin(const std::shared_ptr<Layer> & plugin);
  void updateMap(double robot_x, double robot_y, double robot_yaw);
  void resizeMap(
    unsigned int size_x,
    unsigned int size_y,
    double resolution,
    double origin_x,
    double origin_y);
  void resetLayers();

  Costmap2D * getCostmap();
  const Costmap2D * getCostmap() const;
  std::vector<std::shared_ptr<Layer>> * getPlugins();
  const std::string & getGlobalFrameID() const;
  bool isRolling() const;
  bool isTrackingUnknown() const;
  bool isCurrent() const;
  bool isInitialized() const;

private:
  std::string global_frame_;
  bool rolling_window_{false};
  bool track_unknown_space_{false};
  bool current_{false};
  bool initialized_{false};
  Costmap2D master_costmap_;
  std::vector<std::shared_ptr<Layer>> plugins_;
};

}  // namespace costmap_2d

#endif  // COSTMAP_2D__LAYERED_COSTMAP_HPP_
