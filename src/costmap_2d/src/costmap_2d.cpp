#include "costmap_2d/costmap_2d.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace costmap_2d
{

Costmap2D::Costmap2D() = default;

Costmap2D::Costmap2D(
  unsigned int size_x,
  unsigned int size_y,
  double resolution,
  double origin_x,
  double origin_y,
  unsigned char default_value)
{
  resizeMap(size_x, size_y, resolution, origin_x, origin_y, default_value);
}

void Costmap2D::resizeMap(
  unsigned int size_x,
  unsigned int size_y,
  double resolution,
  double origin_x,
  double origin_y,
  unsigned char default_value)
{
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  size_x_ = size_x;
  size_y_ = size_y;
  resolution_ = resolution;
  origin_x_ = origin_x;
  origin_y_ = origin_y;
  default_value_ = default_value;
  costmap_.assign(static_cast<size_t>(size_x_) * size_y_, default_value_);
}

void Costmap2D::resetMap()
{
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  std::fill(costmap_.begin(), costmap_.end(), default_value_);
}

void Costmap2D::setOrigin(double origin_x, double origin_y)
{
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  origin_x_ = origin_x;
  origin_y_ = origin_y;
}

unsigned char Costmap2D::getCost(unsigned int mx, unsigned int my) const
{
  if (mx >= size_x_ || my >= size_y_) {
    return NO_INFORMATION;
  }
  return costmap_[getIndex(mx, my)];
}

unsigned char Costmap2D::getCost(unsigned int index) const
{
  if (index >= costmap_.size()) {
    return NO_INFORMATION;
  }
  return costmap_[index];
}

void Costmap2D::setCost(unsigned int mx, unsigned int my, unsigned char cost)
{
  if (mx < size_x_ && my < size_y_) {
    costmap_[getIndex(mx, my)] = cost;
  }
}

void Costmap2D::setCost(unsigned int index, unsigned char cost)
{
  if (index < costmap_.size()) {
    costmap_[index] = cost;
  }
}

bool Costmap2D::worldToMap(double wx, double wy, unsigned int & mx, unsigned int & my) const
{
  if (resolution_ <= 0.0 || wx < origin_x_ || wy < origin_y_) {
    return false;
  }

  const auto map_x = static_cast<unsigned int>((wx - origin_x_) / resolution_);
  const auto map_y = static_cast<unsigned int>((wy - origin_y_) / resolution_);
  if (map_x >= size_x_ || map_y >= size_y_) {
    return false;
  }

  mx = map_x;
  my = map_y;
  return true;
}

void Costmap2D::worldToMapNoBounds(double wx, double wy, int & mx, int & my) const
{
  if (resolution_ <= 0.0) {
    mx = 0;
    my = 0;
    return;
  }
  mx = static_cast<int>(std::floor((wx - origin_x_) / resolution_));
  my = static_cast<int>(std::floor((wy - origin_y_) / resolution_));
}

void Costmap2D::worldToMapEnforceBounds(double wx, double wy, int & mx, int & my) const
{
  if (size_x_ == 0 || size_y_ == 0 || resolution_ <= 0.0) {
    mx = 0;
    my = 0;
    return;
  }

  worldToMapNoBounds(wx, wy, mx, my);
  mx = std::clamp(mx, 0, static_cast<int>(size_x_) - 1);
  my = std::clamp(my, 0, static_cast<int>(size_y_) - 1);
}

void Costmap2D::mapToWorld(unsigned int mx, unsigned int my, double & wx, double & wy) const
{
  wx = origin_x_ + (static_cast<double>(mx) + 0.5) * resolution_;
  wy = origin_y_ + (static_cast<double>(my) + 0.5) * resolution_;
}

unsigned int Costmap2D::getIndex(unsigned int mx, unsigned int my) const
{
  return my * size_x_ + mx;
}

unsigned char * Costmap2D::getCharMap()
{
  return costmap_.data();
}

const unsigned char * Costmap2D::getCharMap() const
{
  return costmap_.data();
}

unsigned int Costmap2D::getSizeInCellsX() const
{
  return size_x_;
}

unsigned int Costmap2D::getSizeInCellsY() const
{
  return size_y_;
}

double Costmap2D::getSizeInMetersX() const
{
  return size_x_ * resolution_;
}

double Costmap2D::getSizeInMetersY() const
{
  return size_y_ * resolution_;
}

double Costmap2D::getResolution() const
{
  return resolution_;
}

double Costmap2D::getOriginX() const
{
  return origin_x_;
}

double Costmap2D::getOriginY() const
{
  return origin_y_;
}

unsigned char Costmap2D::getDefaultValue() const
{
  return default_value_;
}

std::recursive_mutex & Costmap2D::getMutex() const
{
  return mutex_;
}

}  // namespace costmap_2d
