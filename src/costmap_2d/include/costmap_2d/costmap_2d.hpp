#ifndef COSTMAP_2D__COSTMAP_2D_HPP_
#define COSTMAP_2D__COSTMAP_2D_HPP_

#include <mutex>
#include <vector>

#include "costmap_2d/cost_values.hpp"

namespace costmap_2d
{

/**
 * @brief 保存二维代价地图数据，并提供世界坐标与栅格坐标转换。
 */
class Costmap2D
{
public:
  Costmap2D();

  Costmap2D(
    unsigned int size_x,
    unsigned int size_y,
    double resolution,
    double origin_x,
    double origin_y,
    unsigned char default_value = FREE_SPACE);

  void resizeMap(
    unsigned int size_x,
    unsigned int size_y,
    double resolution,
    double origin_x,
    double origin_y,
    unsigned char default_value);

  void resetMap();
  void setOrigin(double origin_x, double origin_y);

  unsigned char getCost(unsigned int mx, unsigned int my) const;
  unsigned char getCost(unsigned int index) const;
  void setCost(unsigned int mx, unsigned int my, unsigned char cost);
  void setCost(unsigned int index, unsigned char cost);

  bool worldToMap(double wx, double wy, unsigned int & mx, unsigned int & my) const;
  void worldToMapNoBounds(double wx, double wy, int & mx, int & my) const;
  void worldToMapEnforceBounds(double wx, double wy, int & mx, int & my) const;
  void mapToWorld(unsigned int mx, unsigned int my, double & wx, double & wy) const;

  unsigned int getIndex(unsigned int mx, unsigned int my) const;
  unsigned char * getCharMap();
  const unsigned char * getCharMap() const;

  unsigned int getSizeInCellsX() const;
  unsigned int getSizeInCellsY() const;
  double getSizeInMetersX() const;
  double getSizeInMetersY() const;
  double getResolution() const;
  double getOriginX() const;
  double getOriginY() const;
  unsigned char getDefaultValue() const;
  std::recursive_mutex & getMutex() const;

private:
  unsigned int size_x_{0};
  unsigned int size_y_{0};
  double resolution_{0.0};
  double origin_x_{0.0};
  double origin_y_{0.0};
  unsigned char default_value_{FREE_SPACE};
  std::vector<unsigned char> costmap_;
  mutable std::recursive_mutex mutex_;
};

}  // namespace costmap_2d

#endif  // COSTMAP_2D__COSTMAP_2D_HPP_
