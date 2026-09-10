#ifndef COSTMAP_2D__COSTMAP_LAYER_HPP_
#define COSTMAP_2D__COSTMAP_LAYER_HPP_
#include "costmap_2d/layer.hpp"
#include "costmap_2d/costmap_2d.hpp"
namespace costmap_2d
{
// 带独立历史栅格的图层基类；本层不是 master，只有 updateWith* 才向 master 合成。
class CostmapLayer : public Layer, public Costmap2D
{
public:
  /**
   * 功能：为本层独立栅格分配与 master 相同的几何尺寸和未知默认值。
   * 形参：无。
   * 返回值：无（void）。
   */
  void matchSize() override;
  /**
   * 功能：将指定区域或其外部设为 UNKNOWN，等待重新合成；严格内部判断不包含矩形边界。
   * 形参：x0：[输入] 清除矩形栅格边界；内部判定使用严格大于/小于，不含边界。
   *       y0：[输入] 清除矩形栅格边界；内部判定使用严格大于/小于，不含边界。
   *       xn：[输入] 清除矩形栅格边界；内部判定使用严格大于/小于，不含边界。
   *       yn：[输入] 清除矩形栅格边界；内部判定使用严格大于/小于，不含边界。
   *       invert：[输入] false 清内部，true 保留内部并清外部。
   * 返回值：无（void）。
   */
  void clearArea(int x0, int y0, int xn, int yn, bool invert);
  /**
   * 功能：在半开范围 [x0,xn)×[y0,yn) 内将本层已知值覆盖到 master，跳过本层 UNKNOWN。
   * 形参：master：[输入/输出] 待写入的合成主地图；调用者负责持有地图更新锁。
   *       x0：[输入] 更新矩形栅格边界，下界包含、上界不包含。
   *       y0：[输入] 更新矩形栅格边界，下界包含、上界不包含。
   *       xn：[输入] 更新矩形栅格边界，下界包含、上界不包含。
   *       yn：[输入] 更新矩形栅格边界，下界包含、上界不包含。
   * 返回值：无（void）。
   */
  void updateWithOverwrite(Costmap2D & master, int x0, int y0, int xn, int yn);
  /**
   * 功能：以未知值感知的 Max 策略合成，保留较高已知代价。
   * 形参：master：[输入/输出] 待写入的合成主地图；调用者负责持有地图更新锁。
   *       x0：[输入] 更新矩形栅格边界，下界包含、上界不包含。
   *       y0：[输入] 更新矩形栅格边界，下界包含、上界不包含。
   *       xn：[输入] 更新矩形栅格边界，下界包含、上界不包含。
   *       yn：[输入] 更新矩形栅格边界，下界包含、上界不包含。
   * 返回值：无（void）。
   */
  void updateWithMax(Costmap2D & master, int x0, int y0, int xn, int yn);
  /**
   * 功能：将本层所有值覆盖到 master，包括 UNKNOWN。
   * 形参：master：[输入/输出] 待写入的合成主地图；调用者负责持有地图更新锁。
   *       x0：[输入] 更新矩形栅格边界，下界包含、上界不包含。
   *       y0：[输入] 更新矩形栅格边界，下界包含、上界不包含。
   *       xn：[输入] 更新矩形栅格边界，下界包含、上界不包含。
   *       yn：[输入] 更新矩形栅格边界，下界包含、上界不包含。
   * 返回值：无（void）。
   */
  void updateWithTrueOverwrite(Costmap2D & master, int x0, int y0, int xn, int yn);

protected:
  /**
   * 功能：将一个世界坐标位置并入更新矩形，新增和清除位置均须上报。
   * 形参：x：[输入] 本地图坐标系中的位置，单位 m。
   *       y：[输入] 本地图坐标系中的位置，单位 m。
   *       min_x：[输入/输出] 世界坐标更新矩形边界，单位 m；保留上游范围并向外扩展。
   *       min_y：[输入/输出] 世界坐标更新矩形边界，单位 m；保留上游范围并向外扩展。
   *       max_x：[输入/输出] 世界坐标更新矩形边界，单位 m；保留上游范围并向外扩展。
   *       max_y：[输入/输出] 世界坐标更新矩形边界，单位 m；保留上游范围并向外扩展。
   * 返回值：无（void）；经指针输出扩展后的 bounds。
   */
  static void touch(
    double x, double y, double * min_x, double * min_y,
    double * max_x, double * max_y);
};
}  // namespace costmap_2d
#endif
