#include "costmap_2d/static_layer.hpp"

#include <algorithm>
#include <cmath>
#include "costmap_2d/cost_values.hpp"
#include "costmap_2d/layered_costmap.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2/utils.h"

namespace costmap_2d
{
/**
 * 功能：订阅完整静态地图与可选增量，并长期保存一份未膨胀的静态代价源栅格。
 * 形参：无。
 * 返回值：无（void）；由 initialize 调用。
 */
void StaticLayer::onInitialize()
{
  enabled_ = node_->declare_parameter(getFullName("enabled"), true);
  map_topic_ = node_->declare_parameter(getFullName("map_topic"), std::string("/map"));
  subscribe_to_updates_ = node_->declare_parameter(getFullName("subscribe_to_updates"), false);
  first_map_only_ = node_->declare_parameter(getFullName("first_map_only"), false);
  const bool transient =
    node_->declare_parameter(getFullName("map_subscribe_transient_local"), true);
  // 这些参数属于 costmap 根命名空间；独立测试初始化图层时才需要补声明，
  // 正常 Costmap2DROS 已经声明，重复声明会抛异常。
  if (!node_->has_parameter("trinary_costmap")) {node_->declare_parameter("trinary_costmap", true);}
  // 缺省静态合成策略为覆盖；已有根参数时保留节点加载的配置。
  if (!node_->has_parameter("use_maximum")) {node_->declare_parameter("use_maximum", false);}
  // 独立图层使用时补充占据阈值声明，正常节点不重复声明。
  if (!node_->has_parameter("lethal_cost_threshold")) {
    node_->declare_parameter("lethal_cost_threshold", 100);
  }
  // 独立图层使用时补充未知编码声明，不能改变已有未知策略。
  if (!node_->has_parameter("unknown_cost_value")) {
    node_->declare_parameter("unknown_cost_value", 255);
  }
  trinary_costmap_ = node_->get_parameter("trinary_costmap").as_bool();
  use_maximum_ = node_->get_parameter("use_maximum").as_bool();
  lethal_threshold_ = std::clamp(
    static_cast<int>(node_->get_parameter("lethal_cost_threshold").as_int()), 1, 100);
  unknown_cost_value_ = static_cast<unsigned char>(
    node_->get_parameter("unknown_cost_value").as_int());
  track_unknown_space_ = layered_costmap_->isTrackingUnknown();
  auto qos = rclcpp::QoS(1).reliable();
  // 开启 transient_local 可在订阅晚于 map_server 发布时取得其保留地图。
  if (transient) {qos.transient_local();}
  map_sub_ = node_->create_subscription<nav_msgs::msg::OccupancyGrid>(
    map_topic_, qos, std::bind(&StaticLayer::mapCallback, this, std::placeholders::_1));
  // 只有配置增量更新才订阅 /map_updates；普通 /map 完整消息仍独立处理。
  if (subscribe_to_updates_) {
    update_sub_ = node_->create_subscription<map_msgs::msg::OccupancyGridUpdate>(
      map_topic_ + "_updates", rclcpp::QoS(10).reliable(),
      std::bind(&StaticLayer::incomingUpdate, this, std::placeholders::_1));
  }
}
/**
 * 功能：清图时保留 static_map_，标记需要重新合成并暂置非 current，不删除静态墙。
 * 形参：无。
 * 返回值：无（void）。
 */
void StaticLayer::reset()
{
  dirty_ = true;
  current_ = false;
}
/**
 * 功能：声明静态层不参与区域清除，保留作为环境基准的静态源地图。
 * 形参：无。
 * 返回值：可清除返回 true，否则返回 false。
 */
bool StaticLayer::isClearable() const {return false;}
/**
 * 功能：master 尺寸变化后标记需要重新采样/合成，静态源图仍保留自身几何数据。
 * 形参：无。
 * 返回值：无（void）。
 */
void StaticLayer::matchSize() {dirty_ = true;}

/**
 * 功能：校验并暂存完整静态地图，等待更新线程应用；回调不 resize master，避免打断正在进行的合成。
 * 形参：msg：[输入] 完整静态 OccupancyGrid 地图消息。
 * 返回值：无（void）；非法消息记录日志并忽略。
 */
void StaticLayer::mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(map_mutex_);
  // first_map_only 同时考虑已应用与尚待应用的地图，保证只接收第一张完整图。
  if (first_map_only_ && (map_received_ || pending_map_)) {return;}
  // 尺寸、分辨率、数据长度和 frame 必须合法，才能安全地按行展开栅格。
  if (msg->info.width == 0 || msg->info.height == 0 ||
    !std::isfinite(msg->info.resolution) || msg->info.resolution <= 0.0 ||
    msg->data.size() != static_cast<size_t>(msg->info.width) * msg->info.height ||
    msg->header.frame_id.empty())
  {
    RCLCPP_ERROR(logger_, "静态地图尺寸、frame 或数据非法");
    return;
  }
  // 当前二维栅格按坐标轴对齐，不支持带 yaw 的地图原点；显式拒绝以免错位采样。
  if (std::fabs(tf2::getYaw(msg->info.origin.orientation)) > 1e-6) {
    RCLCPP_ERROR(logger_, "静态地图 origin 旋转不受支持，请使用轴对齐地图");
    return;
  }
  // 新完整图替换旧待处理图；此前排队的增量属于旧基图，不能再套用到新图上。
  pending_map_ = msg;
  pending_updates_.clear();
}
/**
 * 功能：缓存依赖基图的静态增量，等待 updateBounds 按接收顺序校验并应用；回调不直接写 static_map_。
 * 形参：msg：[输入] 静态地图矩形增量消息。
 * 返回值：无（void）。
 */
void StaticLayer::incomingUpdate(const map_msgs::msg::OccupancyGridUpdate::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(map_mutex_);
  pending_updates_.push_back(msg);
}
/**
 * 功能：在调用者持有 master 锁时消费完整/增量地图缓存，准备采样 TF，并报告本次静态更新范围。
 * 形参：第 1 个未命名 double：兼容图层接口的机器人位姿分量，本实现不使用。
 *       第 2 个未命名 double：兼容图层接口的机器人位姿分量，本实现不使用。
 *       第 3 个未命名 double：兼容图层接口的机器人位姿分量，本实现不使用。
 *       min_x：[输入/输出] 世界坐标更新矩形边界，单位 m；保留上游范围并向外扩展。
 *       min_y：[输入/输出] 世界坐标更新矩形边界，单位 m；保留上游范围并向外扩展。
 *       max_x：[输入/输出] 世界坐标更新矩形边界，单位 m；保留上游范围并向外扩展。
 *       max_y：[输入/输出] 世界坐标更新矩形边界，单位 m；保留上游范围并向外扩展。
 * 返回值：无（void）；通过 bounds 指针返回范围。
 */
void StaticLayer::updateBounds(
  double, double, double,
  double * min_x, double * min_y, double * max_x, double * max_y)
{
  // 锁顺序为 master → map_mutex；回调只拿 map_mutex，不反向申请 master，
  // 从而避免收集 bounds 与合成之间发生异步 resize，也避免相反锁序死锁。
  std::lock_guard<std::mutex> lock(map_mutex_);
  // 完整图到达时重建静态源栅格，并按当前三值/连续代价策略转换所有输入值。
  if (pending_map_) {
    const auto msg = pending_map_;
    pending_map_.reset();
    map_frame_ = msg->header.frame_id;
    static_map_.resizeMap(
      msg->info.width, msg->info.height, msg->info.resolution,
      msg->info.origin.position.x, msg->info.origin.position.y,
      track_unknown_space_ ? NO_INFORMATION : FREE_SPACE);
    for (size_t i = 0; i < msg->data.size(); ++i) {
      static_map_.setCost(i, interpretValue(msg->data[i]));
    }
    map_received_ = true;
    dirty_ = true;
    // 固定 global 地图跟随 /map 的尺寸和原点；rolling 地图保持自己的窗口尺寸。
    if (!layered_costmap_->isRolling()) {
      auto * master = layered_costmap_->getCostmap();
      // 仅几何属性改变才 resize 所有图层，避免每次完整图消息都清空障碍历史。
      if (master->getSizeInCellsX() != msg->info.width ||
        master->getSizeInCellsY() != msg->info.height ||
        master->getResolution() != msg->info.resolution ||
        master->getOriginX() != msg->info.origin.position.x ||
        master->getOriginY() != msg->info.origin.position.y)
      {
        layered_costmap_->resizeMap(
          msg->info.width, msg->info.height, msg->info.resolution,
          msg->info.origin.position.x, msg->info.origin.position.y);
      }
    }
  }
  // 增量只更新静态源图中的指定矩形，不重新加载整张地图。
  for (const auto & msg : pending_updates_) {
    // 没有基图、越界、长度不符或 frame 不匹配的增量不能安全应用。
    if (!map_received_ || msg->x < 0 || msg->y < 0 ||
      static_cast<uint64_t>(msg->x) + msg->width > static_map_.getSizeInCellsX() ||
      static_cast<uint64_t>(msg->y) + msg->height > static_map_.getSizeInCellsY() ||
      msg->data.size() != static_cast<size_t>(msg->width) * msg->height ||
      (!msg->header.frame_id.empty() && msg->header.frame_id != map_frame_))
    {
      RCLCPP_WARN(logger_, "忽略越界或 frame 不匹配的静态地图增量");
      continue;
    }
    for (unsigned int y = 0; y < msg->height; ++y) {
      for (unsigned int x = 0; x < msg->width; ++x) {
        static_map_.setCost(msg->x + x, msg->y + y, interpretValue(msg->data[y * msg->width + x]));
      }
    }
    double x0, y0, xn, yn;
    static_map_.mapToWorld(msg->x, msg->y, x0, y0);
    static_map_.mapToWorld(msg->x + msg->width, msg->y + msg->height, xn, yn);
    // 固定地图可直接上报静态格的世界范围；rolling 模式在后面统一采样整个窗口。
    if (!layered_costmap_->isRolling()) {
      *min_x = std::min(*min_x, x0); *min_y = std::min(*min_y, y0);
      *max_x = std::max(*max_x, xn); *max_y = std::max(*max_y, yn);
    }
  }
  pending_updates_.clear();
  // 尚无完整基图时不提供静态代价，并将本层标为非 current。
  if (!map_received_) {current_ = false; return;}
  global_to_map_ = geometry_msgs::msg::TransformStamped{};
  global_to_map_.transform.rotation.w = 1.0;
  // 相同 frame 采用单位变换；只有不同 frame 才需要建立 master → 静态源图变换。
  if (map_frame_ != layered_costmap_->getGlobalFrameID()) {
    // 当前实现只支持 rolling 静态层跨 frame 采样，固定地图要求 frame 一致。
    if (!layered_costmap_->isRolling()) {
      current_ = false;
      RCLCPP_ERROR_THROTTLE(
        logger_, *node_->get_clock(), 2000,
        "非 rolling 静态地图 frame 必须与 costmap 一致");
      return;
    }
    try {
      global_to_map_ = tf_buffer_->lookupTransform(
        map_frame_, layered_costmap_->getGlobalFrameID(), tf2::TimePointZero);
    } catch (const tf2::TransformException & ex) {
      // 没有采样变换不能凭旧 TF 合成静态地图；本周期报告无效。
      current_ = false;
      RCLCPP_WARN_THROTTLE(logger_, *node_->get_clock(), 2000, "StaticLayer TF: %s", ex.what());
      return;
    }
  }
  // 完整图/清图使静态层 dirty；rolling 即使源图没变，也因窗口/TF 变化重采样。
  if (dirty_ || layered_costmap_->isRolling()) {
    const auto * master = layered_costmap_->getCostmap();
    *min_x = std::min(*min_x, master->getOriginX());
    *min_y = std::min(*min_y, master->getOriginY());
    *max_x = std::max(
      *max_x,
      master->getOriginX() + master->getSizeInCellsX() * master->getResolution());
    *max_y = std::max(
      *max_y,
      master->getOriginY() + master->getSizeInCellsY() * master->getResolution());
    dirty_ = false;
  }
  current_ = true;
}
/**
 * 功能：将静态源图采样并合成到 master 的指定半开更新区间，不改写静态源栅格本身。
 * 形参：master：[输入/输出] 待写入的合成主地图；调用者负责持有地图更新锁。
 *       x0：[输入] 更新矩形栅格边界，下界包含、上界不包含。
 *       y0：[输入] 更新矩形栅格边界，下界包含、上界不包含。
 *       xn：[输入] 更新矩形栅格边界，下界包含、上界不包含。
 *       yn：[输入] 更新矩形栅格边界，下界包含、上界不包含。
 * 返回值：无（void）。
 */
void StaticLayer::updateCosts(Costmap2D & master, int x0, int y0, int xn, int yn)
{
  // 尚未收到地图或本周期 TF 无效时不写静态代价。
  if (!current_ || !map_received_) {return;}
  tf2::Transform transform;
  tf2::fromMsg(global_to_map_.transform, transform);
  for (int y = y0; y < yn; ++y) {
    for (int x = x0; x < xn; ++x) {
      double wx, wy;
      // 使用 master 格子中心查源图；不同分辨率/frame 时也不直接复用栅格索引。
      master.mapToWorld(x, y, wx, wy);
      const auto point = transform * tf2::Vector3(wx, wy, 0.0);
      unsigned int mx, my;
      // 超出静态源图的区域保留 master 当前值，不能虚构为空闲。
      if (!static_map_.worldToMap(point.x(), point.y(), mx, my)) {continue;}
      const auto value = static_map_.getCost(mx, my);
      const auto old = master.getCost(x, y);
      // 默认直接覆盖，包括 UNKNOWN；Max 模式再区分 Nav2 的 rolling/固定分支。
      if (!use_maximum_) {master.setCost(x, y, value);} else if (layered_costmap_->isRolling()) {
        // rolling 静态层采用数值最大值，保持本地 Nav2 源码的该分支语义。
        master.setCost(x, y, std::max(old, value));
      } else if (value != NO_INFORMATION && (old == NO_INFORMATION || value > old)) {
        // 非 rolling 的 Max 跳过源图未知值；已知值可替换 master 未知或较低代价。
        master.setCost(x, y, value);
      }
    }
  }
}
/**
 * 功能：将 OccupancyGrid 的 -1/0..100 编码转换为三值或连续 costmap 代价（255/0..254），不直接混用数值。
 * 形参：value：[输入] OccupancyGrid 原始占据编码，通常 -1 或 0..100。
 * 返回值：转换后的字节代价：0..254 或 UNKNOWN（255）。
 */
unsigned char StaticLayer::interpretValue(int8_t value) const
{
  const auto raw = static_cast<unsigned char>(value);
  // 先识别 -1 转无符号后的 255；是否保留未知由 track_unknown_space 决定。
  if (raw == unknown_cost_value_) {return track_unknown_space_ ? NO_INFORMATION : FREE_SPACE;}
  // 达到占据阈值就是致命障碍，不受 trinary 开关影响。
  if (raw >= lethal_threshold_) {return LETHAL_OBSTACLE;}
  // 三值模式将其余所有已知低占据值归为 FREE，不保留概率梯度。
  if (trinary_costmap_) {return FREE_SPACE;}
  // 非三值模式才将低于阈值的占据值按比例缩放，保留连续代价信息。
  return static_cast<unsigned char>(static_cast<double>(raw) / lethal_threshold_ * LETHAL_OBSTACLE);
}
}  // namespace costmap_2d
PLUGINLIB_EXPORT_CLASS(costmap_2d::StaticLayer, costmap_2d::Layer)
