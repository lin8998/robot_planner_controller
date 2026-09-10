#include "costmap_2d/costmap_2d.hpp"
namespace costmap_2d
{
/**
 * 功能：适配工程 resize 接口：先设置默认值，再由原生 Nav2 重建并初始化栅格。
 * 形参：sx：[输入] x 方向栅格数。
 *       sy：[输入] y 方向栅格数。
 *       resolution：[输入] 每个栅格的边长，单位 m。
 *       ox：[输入] 原点 x，单位 m；observe 中表示雷达原点。
 *       oy：[输入] 原点 y，单位 m；observe 中表示雷达原点。
 *       value：[输入] 原始代价值 0..255；resizeMap 中作为新栅格默认值。
 * 返回值：无（void）；原栅格历史不保留。
 */
void Costmap2D::resizeMap(
  unsigned int sx, unsigned int sy, double resolution,
  double ox, double oy, unsigned char value)
{
  std::lock_guard<std::recursive_mutex> lock(getMutex());
  setDefaultValue(value);
  Base::resizeMap(sx, sy, resolution, ox, oy);
}
/**
 * 功能：将整图恢复为默认值，不改变尺寸、分辨率和原点；不同于 rolling 的重叠区域保留搬移。
 * 形参：无。
 * 返回值：无（void）。
 */
void Costmap2D::resetMap()
{
  std::lock_guard<std::recursive_mutex> lock(getMutex());
  resetMaps();
}
/**
 * 功能：按一维索引读取原始代价，越界返回 UNKNOWN 而非 FREE；调用者负责读锁。
 * 形参：index：[输入] 一维栅格索引，通常为 y*宽度+x。
 * 返回值：索引合法返回对应字节代价，越界返回 NO_INFORMATION（255）。
 */
unsigned char Costmap2D::getCost(unsigned int index) const
{
  return index < size_x_ * size_y_ ? costmap_[index] : NO_INFORMATION;
}
/**
 * 功能：按一维索引写入栅格，忽略越界写入；不逐格自动加锁，由上层保护完整更新事务。
 * 形参：index：[输入] 一维栅格索引，通常为 y*宽度+x。
 *       value：[输入] 原始代价值 0..255；resizeMap 中作为新栅格默认值。
 * 返回值：无（void）。
 */
void Costmap2D::setCost(unsigned int index, unsigned char value)
{
  // 忽略越界写入，避免损坏相邻内存。
  if (index < size_x_ * size_y_) {costmap_[index] = value;}
}
/**
 * 功能：暴露底层连续数组以兼容工程接口；const 方法仍返回可写指针，不提供副本或并发保护。
 * 形参：无。
 * 返回值：原始可写栅格指针，生命周期与地图对象一致。
 */
unsigned char * Costmap2D::getCharMap() const {return costmap_;}
/**
 * 功能：取得原生递归地图锁，保护完整读写事务，并允许已持锁流程调用内部再次加锁的辅助函数。
 * 形参：无。
 * 返回值：std::recursive_mutex 引用。
 */
std::recursive_mutex & Costmap2D::getMutex() const
{
  return *const_cast<Costmap2D *>(this)->Base::getMutex();
}
}  // namespace costmap_2d
