#ifndef COSTMAP_2D__COSTMAP_2D_HPP_
#define COSTMAP_2D__COSTMAP_2D_HPP_
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "costmap_2d/cost_values.hpp"
namespace costmap_2d
{
// 保留工程接口，复用 Nav2 的字节栅格存储、rolling 重叠拷贝和射线/多边形栅格化。
// get/set 单格接口不自动加锁，批量读写需在外层地图锁或私有快照上完成。
class Costmap2D : public nav2_costmap_2d::Costmap2D
{
public:
  using Base = nav2_costmap_2d::Costmap2D;
  using Base::Base;
  using Base::getCost;
  using Base::setCost;
  using Base::resetMap;
  /**
   * 功能：构造兼容 Nav2 存储的二维代价栅格对象。
   * 形参：无。
   * 返回值：无（构造函数）。
   */
  Costmap2D() = default;
  /**
   * 功能：重建栅格尺寸并设置初始化默认值，旧栅格不保留。
   * 形参：sx：[输入] x 方向栅格数。
   *       sy：[输入] y 方向栅格数。
   *       resolution：[输入] 每个栅格的边长，单位 m。
   *       ox：[输入] 原点 x，单位 m；observe 中表示雷达原点。
   *       oy：[输入] 原点 y，单位 m；observe 中表示雷达原点。
   *       value：[输入] 原始代价值 0..255；resizeMap 中作为新栅格默认值。
   * 返回值：无（void）；原栅格历史不保留。
   */
  void resizeMap(
    unsigned int sx, unsigned int sy, double resolution,
    double ox, double oy, unsigned char value);
  /**
   * 功能：将整图恢复为默认值，保持几何尺寸不变；局部 resetMap(x0,y0,xn,yn) 沿用 Base 的半开区间接口。
   * 形参：无。
   * 返回值：无（void）。
   */
  void resetMap();
  /**
   * 功能：提供工程的一维索引代价读取接口，调用者负责并发保护；二维接口沿用 Base。
   * 形参：index：[输入] 一维栅格索引，通常为 y*宽度+x。
   * 返回值：索引合法返回对应字节代价，越界返回 NO_INFORMATION（255）。
   */
  unsigned char getCost(unsigned int index) const;
  /**
   * 功能：按一维索引写入栅格；越界写入忽略，调用者负责持锁。
   * 形参：index：[输入] 一维栅格索引，通常为 y*宽度+x。
   *       value：[输入] 原始代价值 0..255；resizeMap 中作为新栅格默认值。
   * 返回值：无（void）。
   */
  void setCost(unsigned int index, unsigned char value);
  /**
   * 功能：取得底层连续字节数组，不提供副本或自动加锁，数组生命周期跟随地图对象。
   * 形参：无。
   * 返回值：原始可写栅格指针，生命周期与地图对象一致。
   */
  unsigned char * getCharMap() const;
  /**
   * 功能：取得底层递归地图锁，用于保护完整读写事务。
   * 形参：无。
   * 返回值：std::recursive_mutex 引用。
   */
  std::recursive_mutex & getMutex() const;
};
}  // namespace costmap_2d
#endif
