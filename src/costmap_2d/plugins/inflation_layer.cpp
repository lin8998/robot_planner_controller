#include "costmap_2d/inflation_layer.hpp"
#include <algorithm>
#include <cmath>
#include <queue>
#include <stdexcept>
#include "costmap_2d/layered_costmap.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace costmap_2d
{
/**
 * 功能：加载膨胀参数并初始化缓存；半径决定影响范围，衰减系数决定范围内的软代价梯度。
 * 形参：无。
 * 返回值：无（void）；由 initialize 调用。
 */
void InflationLayer::onInitialize()
{
  enabled_ = node_->declare_parameter(getFullName("enabled"), true);
  inflation_radius_ = node_->declare_parameter(getFullName("inflation_radius"), 0.55);
  cost_scaling_factor_ = node_->declare_parameter(getFullName("cost_scaling_factor"), 10.0);
  inflate_unknown_ = node_->declare_parameter(getFullName("inflate_unknown"), false);
  inflate_around_unknown_ = node_->declare_parameter(getFullName("inflate_around_unknown"), false);
  // 非有限值或负值无法生成有效距离缓存，初始化时直接拒绝。
  if (!std::isfinite(inflation_radius_) || inflation_radius_ < 0.0 ||
    !std::isfinite(cost_scaling_factor_) || cost_scaling_factor_ < 0.0)
  {
    throw std::invalid_argument("膨胀半径和缩放系数必须是非负有限值");
  }
  matchSize();
  current_ = true;
}
/**
 * 功能：请求下一周期重新推导整图膨胀；膨胀不是独立障碍历史，本操作不清除障碍源。
 * 形参：无。
 * 返回值：无（void）。
 */
void InflationLayer::reset() {need_reinflation_ = true; current_ = true;}
/**
 * 功能：声明膨胀层不支持区域清除：应清除障碍源，再重算派生代价。
 * 形参：无。
 * 返回值：可清除返回 true，否则返回 false。
 */
bool InflationLayer::isClearable() const {return false;}
/**
 * 功能：在尺寸、分辨率或 footprint 改变后重建膨胀缓存，并安排一次全图重算。
 * 形参：无。
 * 返回值：无（void）。
 */
void InflationLayer::matchSize()
{
  const auto * map = layered_costmap_->getCostmap();
  resolution_ = map->getResolution();
  inscribed_radius_ = layered_costmap_->getInscribedRadius();
  // 米换算为格数时向上取整，与 Nav2 的离散膨胀范围语义一致。
  cell_radius_ = static_cast<int>(std::ceil(inflation_radius_ / resolution_));
  seen_.assign(static_cast<size_t>(map->getSizeInCellsX()) * map->getSizeInCellsY(), false);
  computeCaches();
  need_reinflation_ = true;
}
/**
 * 功能：响应轮廓变化并刷新内切半径相关代价缓存，即使栅格尺寸未变也需刷新。
 * 形参：无。
 * 返回值：无（void）。
 */
void InflationLayer::onFootprintChanged() {matchSize();}
/**
 * 功能：根据到源点的格单位距离计算致命、内切或指数衰减代价；仅计算物理距离时乘分辨率。
 * 形参：distance：[输入] 到障碍源的欧氏距离，单位格，不是 m。
 * 返回值：字节代价：源点 254、内切区 253、外侧 0..252。
 */
unsigned char InflationLayer::computeCost(double distance) const
{
  // 源格保留致命障碍代价；启用未知源膨胀时，该源格也遵循这条规则。
  if (distance == 0.0) {return LETHAL_OBSTACLE;}
  // 253 约束的是机器人中心落入内切区域，不表示新增了一堵真实墙。
  if (distance * resolution_ <= inscribed_radius_) {return INSCRIBED_INFLATED_OBSTACLE;}
  // 内切圆外使用指数衰减；系数越大衰减越快，转换为字节时截断小数。
  return static_cast<unsigned char>(MAX_NON_OBSTACLE *
         std::exp(-cost_scaling_factor_ * (distance * resolution_ - inscribed_radius_)));
}
/**
 * 功能：利用距离对称性重建第一象限偏移的距离/代价缓存，供膨胀传播复用。
 * 形参：无。
 * 返回值：无（void）。
 */
void InflationLayer::computeCaches()
{
  cache_length_ = cell_radius_ + 2;
  distances_.resize(static_cast<size_t>(cache_length_) * cache_length_);
  costs_.resize(distances_.size());
  for (int x = 0; x < cache_length_; ++x) {
    for (int y = 0; y < cache_length_; ++y) {
      const size_t index = x * cache_length_ + y;
      distances_[index] = std::hypot(x, y);
      costs_[index] = computeCost(distances_[index]);
    }
  }
}
/**
 * 功能：保存膨胀前的上游 bounds，选择全图重算或前后范围并集向外扩展半径；本阶段不向 master 写膨胀。
 * 形参：第 1 个未命名 double：兼容图层接口的机器人位姿分量，本实现不使用。
 *       第 2 个未命名 double：兼容图层接口的机器人位姿分量，本实现不使用。
 *       第 3 个未命名 double：兼容图层接口的机器人位姿分量，本实现不使用。
 *       min_x：[输入/输出] 世界坐标更新矩形边界，单位 m；保留上游范围并向外扩展。
 *       min_y：[输入/输出] 世界坐标更新矩形边界，单位 m；保留上游范围并向外扩展。
 *       max_x：[输入/输出] 世界坐标更新矩形边界，单位 m；保留上游范围并向外扩展。
 *       max_y：[输入/输出] 世界坐标更新矩形边界，单位 m；保留上游范围并向外扩展。
 * 返回值：无（void）；通过 bounds 指针返回范围。
 */
void InflationLayer::updateBounds(
  double, double, double,
  double * min_x, double * min_y, double * max_x, double * max_y)
{
  // 保存的是“膨胀之前”的上游范围，避免把已经扩大的范围逐周期累加。
  const double old_min_x = last_min_x_, old_min_y = last_min_y_;
  const double old_max_x = last_max_x_, old_max_y = last_max_y_;
  last_min_x_ = *min_x; last_min_y_ = *min_y;
  last_max_x_ = *max_x; last_max_y_ = *max_y;
  // 初始化、清图或模型变化会使旧缓存/旧代价失效，需要重算整个 master。
  if (need_reinflation_) {
    const auto * map = layered_costmap_->getCostmap();
    *min_x = map->getOriginX(); *min_y = map->getOriginY();
    *max_x = *min_x + map->getSizeInCellsX() * resolution_;
    *max_y = *min_y + map->getSizeInCellsY() * resolution_;
    need_reinflation_ = false;
  } else {
    // 常规增量更新沿用 Nav2：合并前后两次原始范围，再向外扩展半径。
    // 若上游已完整上报新增和清除位置，本次范围扩展本就足够；合并旧范围
    // 是保守的额外重算，不会自行删除障碍层内尚未被清除的历史障碍。
    *min_x = std::min(*min_x, old_min_x) - inflation_radius_;
    *min_y = std::min(*min_y, old_min_y) - inflation_radius_;
    *max_x = std::max(*max_x, old_max_x) + inflation_radius_;
    *max_y = std::max(*max_y, old_max_y) + inflation_radius_;
  }
}
/**
 * 功能：在 master 的写入范围已重置并完成静态/障碍合成后，从障碍源按距离传播膨胀。可从更大邻域读取源，只写入 [x0,xn)×[y0,yn)。
 * 形参：master：[输入/输出] 待写入的合成主地图；调用者负责持有地图更新锁。
 *       x0：[输入] 更新矩形栅格边界，下界包含、上界不包含。
 *       y0：[输入] 更新矩形栅格边界，下界包含、上界不包含。
 *       xn：[输入] 更新矩形栅格边界，下界包含、上界不包含。
 *       yn：[输入] 更新矩形栅格边界，下界包含、上界不包含。
 * 返回值：无（void）。
 */
void InflationLayer::updateCosts(Costmap2D & master, int x0, int y0, int xn, int yn)
{
  // 半径为零时不添加派生代价，已有障碍由前面的图层保留。
  if (cell_radius_ == 0) {return;}
  const int width = master.getSizeInCellsX(), height = master.getSizeInCellsY();
  std::fill(seen_.begin(), seen_.end(), false);
  // 队列项保留原障碍源 (sx,sy)，使用到源的欧氏距离而非累计走格距离。
  struct Cell {double distance; int x; int y; int sx; int sy;};
  /**
   * 功能：为优先队列定义按障碍源距离从近到远取出的顺序。
   * 形参：a、b：[输入] 两个待比较队列项，distance 单位为格。
   * 返回值：a 比 b 更远时返回 true，使近距离项位于队首。
   */
  const auto farther = [](const Cell & a, const Cell & b) {return a.distance > b.distance;};
  std::priority_queue<Cell, std::vector<Cell>, decltype(farther)> queue(farther);
  // 写入 bounds 外的近邻障碍也能影响内部，所以搜索源的范围再扩展一圈。
  for (int y = std::max(0, y0 - cell_radius_); y < std::min(height, yn + cell_radius_); ++y) {
    for (int x = std::max(0, x0 - cell_radius_); x < std::min(width, xn + cell_radius_); ++x) {
      const auto cost = master.getCost(x, y);
      // 只从致命障碍（或配置允许的未知格）传播，不从旧的普通膨胀值传播。
      if (cost == LETHAL_OBSTACLE || (inflate_around_unknown_ && cost == NO_INFORMATION)) {
        queue.push({0.0, x, y, x, y});
      }
    }
  }
  /**
   * 功能：检查邻格边界、处理状态、缓存下标及源点距离，符合圆形传播范围时才入队。
   * 形参：x、y：[输入] 候选栅格；sx、sy：[输入] 障碍源栅格，均为格索引。
   * 返回值：无（void）；越界、已处理或超出膨胀范围时不入队。
   */
  const auto enqueue = [&](int x, int y, int sx, int sy) {
      // 越界或已完成的格子不再入队；短路求值避免越界读取 seen_。
      if (x < 0 || y < 0 || x >= width || y >= height ||
        seen_[master.getIndex(x, y)]) {return;}
      const int dx = std::abs(x - sx), dy = std::abs(y - sy);
      // 任一轴超出半径都不可能处于传播圆内，同时防止缓存索引越界。
      if (dx > cell_radius_ || dy > cell_radius_) {return;}
      const double distance = distances_[dx * cache_length_ + dy];
      // 正方形缓存中的角落不一定属于圆形膨胀区，需要再比较欧氏距离。
      if (distance <= cell_radius_) {queue.push({distance, x, y, sx, sy});}
    };
  while (!queue.empty()) {
    const Cell cell = queue.top();
    queue.pop();
    const auto index = master.getIndex(cell.x, cell.y);
    // 多个源可能把同一格入队；按距离优先处理后，后续重复项直接跳过。
    if (seen_[index]) {continue;}
    seen_[index] = true;
    const auto cost =
      costs_[std::abs(cell.x - cell.sx) * cache_length_ + std::abs(cell.y - cell.sy)];
    // 可以通过 bounds 外的格子传播，但只允许写入本周期授权重算的范围。
    if (cell.x >= x0 && cell.x < xn && cell.y >= y0 && cell.y < yn) {
      const auto old = master.getCost(index);
      // 未知格不能直接按数值 Max 处理（255 会压住所有代价）。
      // inflate_unknown=true 接受正代价；false 仍允许 253/254 覆盖未知。
      if (old == NO_INFORMATION &&
        (inflate_unknown_ ? cost > FREE_SPACE : cost >= INSCRIBED_INFLATED_OBSTACLE))
      {
        master.setCost(index, cost);
      } else { // 普通格保留较大代价；不满足覆盖条件的未知格继续保持 255。
        master.setCost(index, std::max(old, cost));}
    }
    // 四邻域负责传播，距离仍按源点欧氏距离计算，因此代价轮廓不是菱形。
    enqueue(cell.x - 1, cell.y, cell.sx, cell.sy);
    enqueue(cell.x + 1, cell.y, cell.sx, cell.sy);
    enqueue(cell.x, cell.y - 1, cell.sx, cell.sy);
    enqueue(cell.x, cell.y + 1, cell.sx, cell.sy);
  }
}
}  // namespace costmap_2d
PLUGINLIB_EXPORT_CLASS(costmap_2d::InflationLayer, costmap_2d::Layer)
