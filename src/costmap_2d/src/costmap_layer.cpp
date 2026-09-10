#include "costmap_2d/costmap_layer.hpp"
#include "costmap_2d/layered_costmap.hpp"
#include <algorithm>
namespace costmap_2d
{
/**
 * 功能：为本层独立栅格分配与 master 相同的几何尺寸和默认值。
 * 形参：无。
 * 返回值：无（void）。
 */
void CostmapLayer::matchSize()
{
  auto * master = layered_costmap_->getCostmap();
  // 跟踪未知时初始为 255，否则为 0；不是默认初始化成致命障碍 254。
  resizeMap(
    master->getSizeInCellsX(), master->getSizeInCellsY(),
    master->getResolution(), master->getOriginX(), master->getOriginY(),
    layered_costmap_->isTrackingUnknown() ? NO_INFORMATION : FREE_SPACE);
}
/**
 * 功能：将世界坐标位置并入共享更新矩形；必须上报清除位置，不能只报告新增障碍。
 * 形参：x：[输入] 本地图坐标系中的位置，单位 m。
 *       y：[输入] 本地图坐标系中的位置，单位 m。
 *       x0：[输入/输出] 世界坐标更新矩形边界，单位 m。
 *       y0：[输入/输出] 世界坐标更新矩形边界，单位 m。
 *       xn：[输入/输出] 世界坐标更新矩形边界，单位 m。
 *       yn：[输入/输出] 世界坐标更新矩形边界，单位 m。
 * 返回值：无（void）；经指针输出扩展后的 bounds。
 */
void CostmapLayer::touch(
  double x, double y, double * x0, double * y0,
  double * xn, double * yn)
{
  *x0 = std::min(*x0, x); *y0 = std::min(*y0, y);
  *xn = std::max(*xn, x); *yn = std::max(*yn, y);
}
/**
 * 功能：将选中区域设为 UNKNOWN，让下次合成回退到其他层或默认值；内部判定不含边界，invert=true 清内部之外。
 * 形参：x0：[输入] 清除矩形栅格边界；内部判定使用严格大于/小于，不含边界。
 *       y0：[输入] 清除矩形栅格边界；内部判定使用严格大于/小于，不含边界。
 *       xn：[输入] 清除矩形栅格边界；内部判定使用严格大于/小于，不含边界。
 *       yn：[输入] 清除矩形栅格边界；内部判定使用严格大于/小于，不含边界。
 *       invert：[输入] false 清内部，true 保留内部并清外部。
 * 返回值：无（void）。
 */
void CostmapLayer::clearArea(int x0, int y0, int xn, int yn, bool invert)
{
  current_ = false;
  for (int y = 0; y < static_cast<int>(getSizeInCellsY()); ++y) {
    for (int x = 0; x < static_cast<int>(getSizeInCellsX()); ++x) {
      const bool inside = (x > x0) && (x < xn) && (y > y0) && (y < yn);
      // 普通请求清内部；反向请求保留内部、清外部（包括边界）。
      if (inside != invert) {setCost(x, y, NO_INFORMATION);}
    }
  }
}
/**
 * 功能：在半开栅格范围内完全覆盖 master，包括本层 UNKNOWN。
 * 形参：m：[输入/输出] 待写入的合成主地图；调用者负责持有地图更新锁。
 *       x0：[输入] 更新矩形栅格边界，下界包含、上界不包含。
 *       y0：[输入] 更新矩形栅格边界，下界包含、上界不包含。
 *       xn：[输入] 更新矩形栅格边界，下界包含、上界不包含。
 *       yn：[输入] 更新矩形栅格边界，下界包含、上界不包含。
 * 返回值：无（void）。
 */
void CostmapLayer::updateWithTrueOverwrite(Costmap2D & m, int x0, int y0, int xn, int yn)
{
  for (int y = y0; y < yn; ++y) {
    for (int x = x0; x < xn; ++x) {
      m.setCost(x, y, getCost(x, y));
    }
  }
}
/**
 * 功能：按 combination_method=0 将本层已知值覆盖到 master，跳过 UNKNOWN；本层 FREE 也可覆盖 master 障碍。
 * 形参：m：[输入/输出] 待写入的合成主地图；调用者负责持有地图更新锁。
 *       x0：[输入] 更新矩形栅格边界，下界包含、上界不包含。
 *       y0：[输入] 更新矩形栅格边界，下界包含、上界不包含。
 *       xn：[输入] 更新矩形栅格边界，下界包含、上界不包含。
 *       yn：[输入] 更新矩形栅格边界，下界包含、上界不包含。
 * 返回值：无（void）。
 */
void CostmapLayer::updateWithOverwrite(Costmap2D & m, int x0, int y0, int xn, int yn)
{
  for (int y = y0; y < yn; ++y) {
    for (int x = x0; x < xn; ++x) {
      auto value = getCost(x, y);
      // 本层未知表示没有覆盖依据，保留前面图层写入的 master 值。
      if (value != NO_INFORMATION) {m.setCost(x, y, value);}
    }
  }
}
/**
 * 功能：按 combination_method=1 执行未知值感知的 Max 合成，保留已知值中更保守的代价。
 * 形参：m：[输入/输出] 待写入的合成主地图；调用者负责持有地图更新锁。
 *       x0：[输入] 更新矩形栅格边界，下界包含、上界不包含。
 *       y0：[输入] 更新矩形栅格边界，下界包含、上界不包含。
 *       xn：[输入] 更新矩形栅格边界，下界包含、上界不包含。
 *       yn：[输入] 更新矩形栅格边界，下界包含、上界不包含。
 * 返回值：无（void）。
 */
void CostmapLayer::updateWithMax(Costmap2D & m, int x0, int y0, int xn, int yn)
{
  for (int y = y0; y < yn; ++y) {
    for (int x = x0; x < xn; ++x) {
      auto value = getCost(x, y);
      auto old = m.getCost(x, y);
      // 源层未知不写入；目标未知可被源层已知值替换，其他情况只提高代价。
      // 因此障碍层清为 0 不会擦掉静态层的 254，而不是直接 std::max(255,value)。
      if (value != NO_INFORMATION && (old == NO_INFORMATION || value > old)) {
        m.setCost(x, y, value);
      }
    }
  }
}
}  // namespace costmap_2d
