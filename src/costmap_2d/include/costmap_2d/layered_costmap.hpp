#ifndef COSTMAP_2D__LAYERED_COSTMAP_HPP_
#define COSTMAP_2D__LAYERED_COSTMAP_HPP_

#include <memory>
#include <atomic>
#include <string>
#include <vector>

#include "costmap_2d/costmap_2d.hpp"
#include "geometry_msgs/msg/point.hpp"

namespace costmap_2d
{

class Layer;

/**
 * @brief 管理图层插件，并把各图层合成为一张 master costmap。
 */
class LayeredCostmap
{
public:
  /**
   * 功能：构造图层容器，设置地图坐标系、滚动窗口和未知空间策略。
   * 形参：global_frame：[输入] 本地图固定坐标系名称。
   *       rolling_window：[输入] 是否启用随机器人平移的窗口。
   *       track_unknown_space：[输入] 是否将未知默认值设为 255，否则默认空闲 0。
   * 返回值：无（构造函数）。
   */
  LayeredCostmap(
    const std::string & global_frame,
    bool rolling_window,
    bool track_unknown_space);

  /**
   * 功能：按调用顺序向容器添加图层，该顺序决定后续合成次序。
   * 形参：plugin：[输入] 待加入容器的图层共享指针。
   * 返回值：无（void）。
   */
  void addPlugin(const std::shared_ptr<Layer> & plugin);
  /**
   * 功能：在 master 锁内完成窗口搬移、bounds 收集和图层合成，刷新有效性；输入位姿使用本 costmap frame。
   * 形参：robot_x：[输入] 机器人在本 costmap 坐标系中的 x，单位 m。
   *       robot_y：[输入] 机器人在本 costmap 坐标系中的 y，单位 m。
   *       robot_yaw：[输入] 机器人在本 costmap 坐标系中的 yaw，单位 rad。
   * 返回值：无（void）。
   */
  void updateMap(double robot_x, double robot_y, double robot_yaw);
  /**
   * 功能：重建栅格几何尺寸；容器版本同时通知图层同步并安排全图重算。
   * 形参：size_x：[输入] x 方向栅格数。
   *       size_y：[输入] y 方向栅格数。
   *       resolution：[输入] 每个栅格的边长，单位 m。
   *       origin_x：[输入] 地图原点 x，位于本地图坐标系，单位 m。
   *       origin_y：[输入] 地图原点 y，位于本地图坐标系，单位 m。
   * 返回值：无（void）；原栅格历史不保留。
   */
  void resizeMap(
    unsigned int size_x,
    unsigned int size_y,
    double resolution,
    double origin_x,
    double origin_y);
  /**
   * 功能：请求各层执行清图语义，下一周期重新合成 master。
   * 形参：无。
   * 返回值：无（void）。
   */
  void resetLayers();
  /**
   * 功能：按机器人中心正方形区域清除可清除图层，安排 master 重建。
   * 形参：x：[输入] 本地图坐标系中的位置，单位 m。
   *       y：[输入] 本地图坐标系中的位置，单位 m。
   *       distance：[输入] 以机器人为中心的清除正方形边长，单位 m。
   *       invert：[输入] false 清内部，true 保留内部并清外部。
   * 返回值：无（void）。
   */
  void clearRegion(double x, double y, double distance, bool invert);
  /**
   * 功能：保存已 padding 的模型，按机器人坐标系原点计算内切半径并通知图层缓存失效；该原点不一定是车身几何中心。
   * 形参：footprint：[输入] 机器人坐标系下已 padding 的多边形轮廓。
   * 返回值：无（void）。
   */
  void setFootprint(const std::vector<geometry_msgs::msg::Point> & footprint);
  /**
   * 功能：取得容器保存的已 padding 轮廓，调用者负责并发读保护。
   * 形参：无。
   * 返回值：内部轮廓的常量引用，不是独立副本。
   */
  const std::vector<geometry_msgs::msg::Point> & getFootprint() const;
  /**
   * 功能：取得机器人坐标系原点到轮廓边界的最小距离，不是外接半径。
   * 形参：无。
   * 返回值：内切半径，单位 m。
   */
  double getInscribedRadius() const;

  /**
   * 功能：取得当前绑定或持有的地图对象，不隐含加锁或复制。
   * 形参：无。
   * 返回值：地图指针/绑定对象；默认未绑定的检查器可返回空指针。
   */
  Costmap2D * getCostmap();
  /**
   * 功能：取得当前绑定或持有的地图对象，不隐含加锁或复制。
   * 形参：无。
   * 返回值：地图指针/绑定对象；默认未绑定的检查器可返回空指针。
   */
  const Costmap2D * getCostmap() const;
  /**
   * 功能：取得按合成顺序排列的插件集合。
   * 形参：无。
   * 返回值：插件 vector 的指针，不复制容器。
   */
  std::vector<std::shared_ptr<Layer>> * getPlugins();
  /**
   * 功能：取得本 costmap 的固定参考坐标系名称。
   * 形参：无。
   * 返回值：坐标系字符串常量引用，例如 map 或 odom。
   */
  const std::string & getGlobalFrameID() const;
  /**
   * 功能：查询是否使用随机器人平移的滚动窗口。
   * 形参：无。
   * 返回值：启用 rolling 返回 true，否则返回 false。
   */
  bool isRolling() const;
  /**
   * 功能：查询是否将未知区域与空闲区域区分。
   * 形参：无。
   * 返回值：跟踪未知返回 true，否则返回 false。
   */
  bool isTrackingUnknown() const;
  /**
   * 功能：读取上一次维护的有效性状态，不在 getter 中重新计算观测 age。
   * 形参：无。
   * 返回值：true 表示当前记录的有效条件满足，false 表示未满足。
   */
  bool isCurrent() const;
  /**
   * 功能：查询是否完成过有效尺寸下的更新流程。
   * 形参：无。
   * 返回值：已初始化返回 true，否则返回 false；不等同于 current。
   */
  bool isInitialized() const;

private:
  std::string global_frame_;
  bool rolling_window_{false};
  bool track_unknown_space_{false};
  std::atomic_bool current_{false};
  std::atomic_bool initialized_{false};
  // 最终合成图，不是任一图层的历史存储；只在 bounds 内重置并重建。
  Costmap2D master_costmap_;
  std::vector<geometry_msgs::msg::Point> footprint_;
  // 原点到轮廓边的最小距离：圆完全在模型内；最大距离是外接半径，不能混称。
  // 二维点式规划若需包住车身，应配置保守圆形模型，而不是改变内切半径定义。
  double inscribed_radius_{0.0};
  bool full_update_{true};
  std::vector<std::shared_ptr<Layer>> plugins_;
};

}  // namespace costmap_2d

#endif  // COSTMAP_2D__LAYERED_COSTMAP_HPP_
