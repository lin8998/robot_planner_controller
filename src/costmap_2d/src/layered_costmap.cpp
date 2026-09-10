#include "costmap_2d/layered_costmap.hpp"

#include <cmath>
#include <limits>
#include <mutex>

#include "costmap_2d/layer.hpp"
#include "costmap_2d/costmap_layer.hpp"
#include "nav2_costmap_2d/footprint.hpp"

namespace costmap_2d
{

/**
 * 功能：构造 global/local 共用的图层容器，通过坐标系、rolling 和未知策略区分行为。
 * 形参：global_frame：[输入] 本地图固定坐标系名称。
 *       rolling_window：[输入] 是否启用随机器人平移的窗口。
 *       track_unknown_space：[输入] 是否将未知默认值设为 255，否则默认空闲 0。
 * 返回值：无（构造函数）。
 */
LayeredCostmap::LayeredCostmap(
  const std::string & global_frame,
  bool rolling_window,
  bool track_unknown_space)
: global_frame_(global_frame),
  rolling_window_(rolling_window),
  track_unknown_space_(track_unknown_space)
{
}

/**
 * 功能：按配置顺序添加图层，该顺序决定合成次序，通常为静态 → 障碍 → 膨胀。
 * 形参：plugin：[输入] 待加入容器的图层共享指针。
 * 返回值：无（void）。
 */
void LayeredCostmap::addPlugin(const std::shared_ptr<Layer> & plugin)
{
  plugins_.push_back(plugin);
}

/**
 * 功能：在 master 锁内完成窗口搬移 → bounds 收集 → 局部 master 重置 →
 *       按序合成，并刷新有效性；遵守同一锁约定的读者看到完整周期，传感器回调另用观测锁缓存数据。
 * 形参：robot_x：[输入] 机器人在本 costmap 坐标系中的 x，单位 m。
 *       robot_y：[输入] 机器人在本 costmap 坐标系中的 y，单位 m。
 *       robot_yaw：[输入] 机器人在本 costmap 坐标系中的 yaw，单位 rad。
 * 返回值：无（void）。
 */
void LayeredCostmap::updateMap(double robot_x, double robot_y, double robot_yaw)
{
  std::lock_guard<std::recursive_mutex> lock(master_costmap_.getMutex());
  // 无栅格可写时不能声称地图已初始化或有效。
  if (master_costmap_.getSizeInCellsX() == 0 || master_costmap_.getSizeInCellsY() == 0) {
    initialized_ = false;
    current_ = false;
    return;
  }

  const double previous_x = master_costmap_.getOriginX();
  const double previous_y = master_costmap_.getOriginY();
  // 仅 rolling 地图随机器人平移；updateOrigin 按整格搬移并保留重叠区域，
  // 不使用 yaw 旋转栅格轴。非 rolling 地图维持静态地图的原点。
  if (rolling_window_) {
    master_costmap_.updateOrigin(
      robot_x - master_costmap_.getSizeInMetersX() / 2.0,
      robot_y - master_costmap_.getSizeInMetersY() / 2.0);
  }

  // 正负无穷构造“尚无更新”的空范围，各层只能扩展这个世界坐标矩形。
  double min_x = std::numeric_limits<double>::infinity();
  double min_y = std::numeric_limits<double>::infinity();
  double max_x = -std::numeric_limits<double>::infinity();
  double max_y = -std::numeric_limits<double>::infinity();
  // 初始化、resize、清图或 footprint 改变后，不再只更新局部范围。
  if (full_update_) {
    min_x = master_costmap_.getOriginX();
    min_y = master_costmap_.getOriginY();
    max_x = min_x + master_costmap_.getSizeInCellsX() * master_costmap_.getResolution();
    max_y = min_y + master_costmap_.getSizeInCellsY() * master_costmap_.getResolution();
  } else {
    // 常规周期先纳入 rolling 新露出的条带，旧重叠区不因搬移而全部重置。
    // 若两轴同时移动，两条带的外包矩形可能覆盖整图，这是矩形 bounds 的代价。
    const double ox = master_costmap_.getOriginX(), oy = master_costmap_.getOriginY();
    const double width = master_costmap_.getSizeInCellsX() * master_costmap_.getResolution();
    const double height = master_costmap_.getSizeInCellsY() * master_costmap_.getResolution();
    // x 原点变化时，右移纳入右条带，左移纳入左条带；大位移限制在新地图内。
    if (ox != previous_x) {
      min_x = ox > previous_x ? std::max(ox, previous_x + width) : ox;
      max_x = ox > previous_x ? ox + width : std::min(ox + width, previous_x);
      min_y = oy; max_y = oy + height;
    }
    // y 方向同理，并与 x 条带求外包矩形；不是只保留最后一次 touch 的范围。
    if (oy != previous_y) {
      min_x = std::min(min_x, ox); max_x = std::max(max_x, ox + width);
      min_y = std::min(min_y, oy > previous_y ? std::max(oy, previous_y + height) : oy);
      max_y = std::max(max_y, oy > previous_y ? oy + height : std::min(oy + height, previous_y));
    }
  }
  // updateBounds 不只是查询：静态层消费地图缓存，障碍层更新自己的历史栅格，
  // 膨胀层最后扩展前面各层的范围；此时还没有把这些层合成到 master。
  for (const auto & plugin : plugins_) {
    // 禁用图层既不更新内部观测结果，也不参与本次合成范围。
    if (plugin->isEnabled()) {
      plugin->updateBounds(robot_x, robot_y, robot_yaw, &min_x, &min_y, &max_x, &max_y);
    }
  }
  // 没有任何有效 bounds 时跳过栅格重算，但仍在下方刷新各层 current 汇总。
  if (min_x <= max_x && min_y <= max_y) {
    int x0, y0, xn, yn;
    master_costmap_.worldToMapEnforceBounds(min_x, min_y, x0, y0);
    master_costmap_.worldToMapEnforceBounds(max_x, max_y, xn, yn);
    // 世界坐标边界裁剪到地图后，将最大索引转为半开区间上界，包含边界格。
    xn = std::min(xn + 1, static_cast<int>(master_costmap_.getSizeInCellsX()));
    yn = std::min(yn + 1, static_cast<int>(master_costmap_.getSizeInCellsY()));
    // 只重置 master 的待重算区域；各层的静态数据/障碍历史不随之清空。
    master_costmap_.resetMap(x0, y0, xn, yn);
    for (const auto & plugin : plugins_) {
      // 合成阶段同样跳过禁用层，确保与 updateBounds 的层集合一致。
      if (plugin->isEnabled()) {
        plugin->updateCosts(master_costmap_, x0, y0, xn, yn);
      }
    }
  }
  full_update_ = false;

  // current 表示本周期启用层的数据条件满足，不表示定位准确或不存在旧障碍。
  current_ = true;
  for (const auto & plugin : plugins_) {
    // 任一启用层不新鲜就使整张图失效；禁用层不影响有效性。
    if (plugin->isEnabled() && !plugin->isCurrent()) {
      current_ = false;
      break;
    }
  }
  initialized_ = true;
}

/**
 * 功能：重建 master 几何尺寸并通知各层同步，安排全图重算；旧栅格历史不保留。
 * 形参：size_x：[输入] x 方向栅格数。
 *       size_y：[输入] y 方向栅格数。
 *       resolution：[输入] 每个栅格的边长，单位 m。
 *       origin_x：[输入] 地图原点 x，位于本地图坐标系，单位 m。
 *       origin_y：[输入] 地图原点 y，位于本地图坐标系，单位 m。
 * 返回值：无（void）；原栅格历史不保留。
 */
void LayeredCostmap::resizeMap(
  unsigned int size_x,
  unsigned int size_y,
  double resolution,
  double origin_x,
  double origin_y)
{
  std::lock_guard<std::recursive_mutex> lock(master_costmap_.getMutex());
  // track_unknown=true 使用 255，否则使用 0；rolling 新区域也沿用此默认值。
  const unsigned char default_value =
    track_unknown_space_ ? NO_INFORMATION : FREE_SPACE;
  master_costmap_.resizeMap(
    size_x, size_y, resolution, origin_x, origin_y, default_value);
  full_update_ = true;
  for (const auto & plugin : plugins_) {
    plugin->matchSize();
  }
}

/**
 * 功能：请求全图清除：重置 master 并调用各层 reset，等待下周期重建；静态源地图保留。
 * 形参：无。
 * 返回值：无（void）。
 */
void LayeredCostmap::resetLayers()
{
  std::lock_guard<std::recursive_mutex> lock(master_costmap_.getMutex());
  master_costmap_.resetMap();
  full_update_ = true;
  for (const auto & plugin : plugins_) {
    plugin->reset();
  }
  current_ = false;
  initialized_ = false;
}

/**
 * 功能：保存已 padding 轮廓，计算内切半径并通知图层缓存失效；此处不再添加 padding。
 * 形参：footprint：[输入] 机器人坐标系下已 padding 的多边形轮廓。
 * 返回值：无（void）。
 */
void LayeredCostmap::setFootprint(const std::vector<geometry_msgs::msg::Point> & footprint)
{
  std::lock_guard<std::recursive_mutex> lock(master_costmap_.getMutex());
  footprint_ = footprint;
  double circumscribed_radius;
  // 基准是 footprint 所在机器人坐标系的原点，不一定是车身几何中心。
  // 原点到各边的最小距离是内切半径（中心进入该距离内必碰）；最大距离是
  // 外接半径（与朝向无关的包围圆）。二者不能互换，global 的保守圆形模型
  // 应在配置时按真实车身外接范围选取，而 local 保留真实多边形内切半径。
  nav2_costmap_2d::calculateMinAndMaxDistances(
    footprint_, inscribed_radius_, circumscribed_radius);
  full_update_ = true;
  for (const auto & plugin : plugins_) {
    plugin->onFootprintChanged();
  }
}
/**
 * 功能：按机器人中心正方形区域清除可清除图层，invert 决定清内部还是保留内部，随后重建 master；不直接擦掉静态墙。
 * 形参：x：[输入] 本地图坐标系中的位置，单位 m。
 *       y：[输入] 本地图坐标系中的位置，单位 m。
 *       distance：[输入] 以机器人为中心的清除正方形边长，单位 m。
 *       invert：[输入] false 清内部，true 保留内部并清外部。
 * 返回值：无（void）。
 */
void LayeredCostmap::clearRegion(double x, double y, double distance, bool invert)
{
  std::lock_guard<std::recursive_mutex> lock(master_costmap_.getMutex());
  for (const auto & plugin : plugins_) {
    // 静态层和膨胀层不是可清除的障碍历史层，跳过。
    if (!plugin->isClearable()) {continue;}
    auto layer = std::dynamic_pointer_cast<CostmapLayer>(plugin);
    // 仅带独立栅格的 CostmapLayer 支持按索引清除，其他插件保持不动。
    if (!layer) {continue;}
    int x0, y0, xn, yn;
    layer->worldToMapEnforceBounds(x - distance / 2, y - distance / 2, x0, y0);
    layer->worldToMapEnforceBounds(x + distance / 2, y + distance / 2, xn, yn);
    layer->clearArea(x0, y0, xn, yn, invert);
  }
  full_update_ = true;
  current_ = false;
}
/**
 * 功能：取得容器内已 padding 轮廓的引用；并发读者须外层持锁，或通过 Costmap2DROS 获取副本。
 * 形参：无。
 * 返回值：内部轮廓的常量引用，不是独立副本。
 */
const std::vector<geometry_msgs::msg::Point> & LayeredCostmap::getFootprint() const
{
  return footprint_;
}
/**
 * 功能：取得本地图机器人坐标系原点到轮廓边界的最小距离；不是外接半径，global/local 可因模型不同而不同。
 * 形参：无。
 * 返回值：内切半径，单位 m。
 */
double LayeredCostmap::getInscribedRadius() const {return inscribed_radius_;}

/**
 * 功能：取得实时 master 指针，不隐含加锁或复制；跨周期计算优先由调用方复制快照。
 * 形参：无。
 * 返回值：地图指针/绑定对象；默认未绑定的检查器可返回空指针。
 */
Costmap2D * LayeredCostmap::getCostmap()
{
  return &master_costmap_;
}

/**
 * 功能：取得实时 master 的只读指针，不隐含加锁或复制；const 限制调用者写入，但不阻止更新线程修改地图。
 * 形参：无。
 * 返回值：地图指针/绑定对象；默认未绑定的检查器可返回空指针。
 */
const Costmap2D * LayeredCostmap::getCostmap() const
{
  return &master_costmap_;
}

/**
 * 功能：取得按合成顺序排列的插件集合，供上层管理和测试使用。
 * 形参：无。
 * 返回值：插件 vector 的指针，不复制容器。
 */
std::vector<std::shared_ptr<Layer>> * LayeredCostmap::getPlugins()
{
  return &plugins_;
}

/**
 * 功能：取得本 costmap 的固定参考坐标系名称；这里的 global 不限定为 map，local 实例通常返回 odom。
 * 形参：无。
 * 返回值：坐标系字符串常量引用，例如 map 或 odom。
 */
const std::string & LayeredCostmap::getGlobalFrameID() const
{
  return global_frame_;
}

/**
 * 功能：查询是否启用跟随机器人平移的滚动窗口。
 * 形参：无。
 * 返回值：启用 rolling 返回 true，否则返回 false。
 */
bool LayeredCostmap::isRolling() const
{
  return rolling_window_;
}

/**
 * 功能：查询是否将未观测或新建区域与空闲区域区分。
 * 形参：无。
 * 返回值：跟踪未知返回 true，否则返回 false。
 */
bool LayeredCostmap::isTrackingUnknown() const
{
  return track_unknown_space_;
}

/**
 * 功能：读取上一次地图更新汇总的图层有效性，不在 getter 中重新检测传感器时间。
 * 形参：无。
 * 返回值：true 表示当前记录的有效条件满足，false 表示未满足。
 */
bool LayeredCostmap::isCurrent() const
{
  return current_;
}

/**
 * 功能：查询是否至少完成一次有效尺寸下的更新流程，不等同于所有观测都新鲜。
 * 形参：无。
 * 返回值：已初始化返回 true，否则返回 false；不等同于 current。
 */
bool LayeredCostmap::isInitialized() const
{
  return initialized_;
}

}  // namespace costmap_2d
