#include "costmap_2d/obstacle_layer.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <stdexcept>
#include "costmap_2d/layered_costmap.hpp"
#include "nav2_costmap_2d/footprint.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

namespace costmap_2d
{
/**
 * 功能：建立独立障碍栅格和激光观测入口；回调只缓存观测，地图周期才执行清除/标记。
 * 形参：无。
 * 返回值：无（void）；由 initialize 调用。
 */
void ObstacleLayer::onInitialize()
{
  enabled_ = node_->declare_parameter(getFullName("enabled"), true);
  scan_topic_ = node_->declare_parameter(getFullName("scan_topic"), std::string("/scan"));
  filter_queue_size_ = node_->declare_parameter(getFullName("filter_queue_size"), 10);
  obstacle_min_range_ = node_->declare_parameter(getFullName("obstacle_min_range"), 0.0);
  obstacle_max_range_ = node_->declare_parameter(getFullName("obstacle_max_range"), 3.0);
  raytrace_min_range_ = node_->declare_parameter(getFullName("raytrace_min_range"), 0.0);
  raytrace_max_range_ = node_->declare_parameter(getFullName("raytrace_max_range"), 3.0);
  observation_timeout_ = node_->declare_parameter(getFullName("expected_update_rate"), 0.0);
  observation_persistence_ = node_->declare_parameter(getFullName("observation_persistence"), 0.0);
  transform_tolerance_ = node_->declare_parameter(getFullName("transform_tolerance"), 0.1);
  combination_method_ = node_->declare_parameter(getFullName("combination_method"), 1);
  footprint_clearing_enabled_ = node_->declare_parameter(
    getFullName(
      "footprint_clearing_enabled"), true);
  clearing_ = node_->declare_parameter(getFullName("clearing"), true);
  marking_ = node_->declare_parameter(getFullName("marking"), true);
  inf_is_valid_ = node_->declare_parameter(getFullName("inf_is_valid"), false);
  min_obstacle_height_ = node_->declare_parameter(getFullName("min_obstacle_height"), 0.0);
  max_obstacle_height_ = node_->declare_parameter(getFullName("max_obstacle_height"), 2.0);
  // 本工程只实现已知值覆盖与 Max 两种合成，不能静默接受其他枚举值。
  if (combination_method_ < 0 || combination_method_ > 1) {
    throw std::invalid_argument("combination_method 只支持 0 (Overwrite) 或 1 (Max)");
  }
  // 距离和持续时间必须能参与比较/格数换算；先逐项检查，再检查 min/max 顺序。
  for (double value : {obstacle_min_range_, obstacle_max_range_, raytrace_min_range_,
      raytrace_max_range_, observation_timeout_, observation_persistence_, transform_tolerance_})
  {
    // 非有限值或负值会破坏射线边界与观测时效判断，拒绝启动。
    if (!std::isfinite(value) || value < 0.0) {
      throw std::invalid_argument("ObstacleLayer 距离和时间参数必须为非负有限值");
    }
  }
  // 高度允许负值，但上下界必须有限且有序；距离窗口也不能倒置。
  if (obstacle_min_range_ > obstacle_max_range_ || raytrace_min_range_ > raytrace_max_range_ ||
    !std::isfinite(min_obstacle_height_) || !std::isfinite(max_obstacle_height_) ||
    min_obstacle_height_ > max_obstacle_height_)
  {
    throw std::invalid_argument("ObstacleLayer min 参数不能大于 max");
  }
  matchSize();
  // 两张 costmap 各自等待到目标 frame 的 TF；global 转 map，local 转 odom。
  // MessageFilter 等待变换可用，避免扫描一到达就因 TF 稍晚而直接丢弃。
  scan_filter_ = std::make_unique<LaserScanMessageFilter>(
    *tf_buffer_, layered_costmap_->getGlobalFrameID(),
    static_cast<uint32_t>(std::max(1, filter_queue_size_)),
    node_->get_node_logging_interface(), node_->get_node_clock_interface(),
    std::chrono::seconds(1));
  scan_filter_->setTolerance(rclcpp::Duration::from_seconds(transform_tolerance_));
  scan_filter_->registerCallback(
    std::bind(&ObstacleLayer::laserScanReadyCallback, this, std::placeholders::_1));
  scan_sub_ = node_->create_subscription<sensor_msgs::msg::LaserScan>(
    scan_topic_, rclcpp::SensorDataQoS(),
    std::bind(&ObstacleLayer::scanCallback, this, std::placeholders::_1));
}
/**
 * 功能：与 master 对齐尺寸、分辨率和默认值，重建独立障碍栅格后请求全范围合成。
 * 形参：无。
 * 返回值：无（void）。
 */
void ObstacleLayer::matchSize()
{
  CostmapLayer::matchSize();
  dirty_ = true;
}
/**
 * 功能：重置障碍栅格历史但保留观测缓存，下一周期仍可重新标记真实存在的障碍。
 * 形参：无。
 * 返回值：无（void）。
 */
void ObstacleLayer::reset()
{
  resetMap();
  dirty_ = true;
  current_ = false;
  // Like Nav2, resetting the grid does not erase the sensor observations.
  // Real obstacles can be marked again on the next update.
}
/**
 * 功能：声明障碍层支持清图服务按区域移除历史记录。
 * 形参：无。
 * 返回值：可清除返回 true，否则返回 false。
 */
bool ObstacleLayer::isClearable() const {return true;}

/**
 * 功能：在 master 更新事务内搬移本层窗口并检查观测时效，先清后标、清除轮廓内部，完整上报 bounds；不清空整层，未受观测影响的历史格继续保留。
 * 形参：robot_x：[输入] 机器人在本 costmap 坐标系中的 x，单位 m。
 *       robot_y：[输入] 机器人在本 costmap 坐标系中的 y，单位 m。
 *       robot_yaw：[输入] 机器人在本 costmap 坐标系中的 yaw，单位 rad。
 *       min_x：[输入/输出] 世界坐标更新矩形边界，单位 m；保留上游范围并向外扩展。
 *       min_y：[输入/输出] 世界坐标更新矩形边界，单位 m；保留上游范围并向外扩展。
 *       max_x：[输入/输出] 世界坐标更新矩形边界，单位 m；保留上游范围并向外扩展。
 *       max_y：[输入/输出] 世界坐标更新矩形边界，单位 m；保留上游范围并向外扩展。
 * 返回值：无（void）；通过 bounds 指针返回范围。
 */
void ObstacleLayer::updateBounds(
  double robot_x, double robot_y, double robot_yaw,
  double * min_x, double * min_y, double * max_x, double * max_y)
{
  // 只有 rolling 实例搬移历史栅格，重叠区域保留，新条带使用本层默认值。
  if (layered_costmap_->isRolling()) {
    // 与 master 使用同一未取整的目标原点，避免对已取整原点再次截断而错一格。
    updateOrigin(
      robot_x - getSizeInMetersX() / 2.0,
      robot_y - getSizeInMetersY() / 2.0);
  }
  // resize/reset 后旧合成结果整体失效；普通传感器周期不走全范围 dirty 分支。
  if (dirty_) {
    touch(getOriginX(), getOriginY(), min_x, min_y, max_x, max_y);
    touch(
      getOriginX() + getSizeInCellsX() * getResolution(),
      getOriginY() + getSizeInCellsY() * getResolution(), min_x, min_y, max_x, max_y);
    dirty_ = false;
  }
  // 短暂锁住观测队列并复制 shared_ptr；耗时射线处理不占用回调的观测锁。
  std::deque<Observation> observations;
  {
    std::lock_guard<std::mutex> lock(observation_mutex_);
    // 正值表示保留一段时间的扫描，消费前淘汰过期扫描；0 表示只保留最新帧，
    // 不是障碍栅格 TTL，也不是每周期删除已标记的障碍。
    if (observation_persistence_ > 0.0) {
      while (!observations_.empty() &&
        (node_->now() - rclcpp::Time(
          observations_.back().cloud->header.stamp,
          node_->get_clock()->get_clock_type())).seconds() > observation_persistence_)
      {
        observations_.pop_back();
      }
    }
    observations = observations_;
    // expected_update_rate 是最长接收间隔（秒），不是 Hz；0 关闭时效检查。
    // 用成功转换后的接收时间检查新鲜度，负 age（时钟回退）也暂判无效。
    const double age = (node_->now() - last_scan_received_).seconds();
    current_ = observation_timeout_ == 0.0 ||
      (last_scan_received_.nanoseconds() != 0 && age >= 0.0 && age <= observation_timeout_);
    // 过期时报告非 current，但不直接删除历史；下方仍处理已有缓存观测。
    if (!current_) {
      RCLCPP_WARN_THROTTLE(
        logger_, *node_->get_clock(), 2000,
        "ObstacleLayer 等待新观测: age=%.3f s, expected_update_rate=%.3f s",
        age, observation_timeout_);
    }
  }
  // 必须先处理全部 clearing，再处理全部 marking，避免后面的射线
  // 把同周期另一帧刚标记的障碍端点清掉；清除只写本层，不擦静态地图。
  try {
    // 可独立关闭射线清除，此时旧障碍只能由其他清除机制移除。
    if (clearing_) {
      for (const auto & obs : observations) {
        clearObservation(obs, min_x, min_y, max_x, max_y);
      }
    }
    // 可独立关闭端点标记，实现只清除而不新增障碍的观测层。
    if (marking_) {
      for (const auto & obs : observations) {
        sensor_msgs::PointCloud2ConstIterator<float> x(*obs.cloud, "x"), y(*obs.cloud, "y"), z(
          *obs.cloud, "z");
        for (; x != x.end(); ++x, ++y, ++z) {
          // 无效坐标与高度区间外的返回点不参与障碍标记。
          if (!std::isfinite(*x) || !std::isfinite(*y) || !std::isfinite(*z) ||
            *z < min_obstacle_height_ || *z > max_obstacle_height_) {continue;}
          // 距离相对于扫描时的雷达原点，而不是当前机器人位置。
          const double distance = std::sqrt(
            std::pow(*x - obs.origin.x, 2) + std::pow(*y - obs.origin.y, 2) +
            std::pow(*z - obs.origin.z, 2));
          // 标记区间为 [min,max)，远处返回点仍可能用于清除前面的射线。
          if (distance >= obstacle_max_range_ || distance < obstacle_min_range_) {continue;}
          unsigned int mx, my;
          // 只有落在本层有效窗口内的端点才落格；窗口外观测不会扩充地图尺寸。
          if (worldToMap(*x, *y, mx, my)) {
            setCost(mx, my, LETHAL_OBSTACLE);
            touch(*x, *y, min_x, min_y, max_x, max_y);
          }
        }
      }
    }
  } catch (const std::runtime_error & ex) {
    // 点云字段等运行时错误使本层失效，不能让控制端把部分处理结果当新鲜地图。
    current_ = false;
    RCLCPP_ERROR(logger_, "ObstacleLayer 观测处理失败: %s", ex.what());
  }
  // 可选清理当前车身占据区域；这是最后一步，会覆盖本层车身内的标记点。
  // 使用本地图的已 padding 模型，global 圆形与 local 多边形可以不同。
  if (footprint_clearing_enabled_) {
    std::vector<geometry_msgs::msg::Point> oriented;
    nav2_costmap_2d::transformFootprint(
      robot_x, robot_y, robot_yaw,
      layered_costmap_->getFootprint(), oriented);
    setConvexPolygonCost(oriented, FREE_SPACE);
    for (const auto & p : oriented) {
      touch(p.x, p.y, min_x, min_y, max_x, max_y);
    }
  }
}
/**
 * 功能：在指定半开范围内将本层历史栅格合成进已重置的 master，不再处理原始激光。
 * 形参：master：[输入/输出] 待写入的合成主地图；调用者负责持有地图更新锁。
 *       x0：[输入] 更新矩形栅格边界，下界包含、上界不包含。
 *       y0：[输入] 更新矩形栅格边界，下界包含、上界不包含。
 *       xn：[输入] 更新矩形栅格边界，下界包含、上界不包含。
 *       yn：[输入] 更新矩形栅格边界，下界包含、上界不包含。
 * 返回值：无（void）。
 */
void ObstacleLayer::updateCosts(Costmap2D & master, int x0, int y0, int xn, int yn)
{
  // 0：本层已知值覆盖；1：Max 保留静态墙等较高代价，未知值按专门规则处理。
  if (combination_method_ == 0) {updateWithOverwrite(master, x0, y0, xn, yn);} else {
    updateWithMax(master, x0, y0, xn, yn);
  }
}

/**
 * 功能：沿单帧观测的有效射线清除本层栅格，并逐个把清除位置纳入本次 bounds。
 * 形参：obs：[输入] 已转换到 costmap frame 的点云及扫描时雷达原点。
 *       min_x：[输入/输出] 世界坐标更新矩形边界，单位 m；保留上游范围并向外扩展。
 *       min_y：[输入/输出] 世界坐标更新矩形边界，单位 m；保留上游范围并向外扩展。
 *       max_x：[输入/输出] 世界坐标更新矩形边界，单位 m；保留上游范围并向外扩展。
 *       max_y：[输入/输出] 世界坐标更新矩形边界，单位 m；保留上游范围并向外扩展。
 * 返回值：无（void）。
 */
void ObstacleLayer::clearObservation(
  const Observation & obs,
  double * min_x, double * min_y, double * max_x, double * max_y)
{
  unsigned int x0, y0;
  // 雷达原点必须在窗口内，才能以有效栅格索引开始 raytrace。
  if (!worldToMap(obs.origin.x, obs.origin.y, x0, y0)) {return;}
  const double ox = obs.origin.x, oy = obs.origin.y;
  const double right = getOriginX() + getSizeInCellsX() * getResolution();
  const double top = getOriginY() + getSizeInCellsY() * getResolution();
  // 地图右/上边界是开区间；向内退一小段，避免浮点舍入后端点仍被判为越界。
  const double epsilon = std::min(0.001, getResolution() * 0.5);
  touch(ox, oy, min_x, min_y, max_x, max_y);
  sensor_msgs::PointCloud2ConstIterator<float> px(*obs.cloud, "x"), py(*obs.cloud, "y");
  sensor_msgs::PointCloud2ConstIterator<float> pz(*obs.cloud, "z");
  for (; px != px.end(); ++px, ++py, ++pz) {
    // 与 marking 使用相同的有限性/高度过滤，过滤掉的点也不能拿来清障。
    if (!std::isfinite(*px) || !std::isfinite(*py) || !std::isfinite(*pz) ||
      *pz < min_obstacle_height_ || *pz > max_obstacle_height_) {continue;}
    const double dx = *px - ox, dy = *py - oy;
    // 用统一比例 t 裁剪线段；分别 clamp x/y 会改变射线方向，误清未观测区域。
    double t = 1.0;
    // 射线向左才检查左边界；dx=0 无需裁剪此轴，也避免除零。
    if (dx < 0.0) {t = std::min(t, (getOriginX() - ox) / dx);}
    // 射线向右才检查右侧开边界。
    if (dx > 0.0) {t = std::min(t, (right - epsilon - ox) / dx);}
    // 射线向下才检查下边界；dy=0 时跳过此轴。
    if (dy < 0.0) {t = std::min(t, (getOriginY() - oy) / dy);}
    // 射线向上才检查上侧开边界。
    if (dy > 0.0) {t = std::min(t, (top - epsilon - oy) / dy);}
    const double wx = ox + t * dx, wy = oy + t * dy;
    unsigned int x1, y1;
    // 裁剪后仍无法转换的异常端点跳过，不能把越界索引传入射线工具。
    if (!worldToMap(wx, wy, x1, y1)) {continue;}
    /**
     * 功能：射线回调将经过格设为 FREE 并扩展 bounds，包括旧障碍删除位置；本次范围扩展半径已能覆盖其旧膨胀，合并上一周期范围只是额外保守重算。
     * 形参：index：[输入] 本层有效的一维栅格索引；通过引用捕获访问 bounds。
     * 返回值：无（void）；修改本层栅格和本次 bounds，不直接修改 master。
     */
    const auto marker = [&](unsigned int index) {
        setCost(index, FREE_SPACE);
        double x, y;
        mapToWorld(index % getSizeInCellsX(), index / getSizeInCellsX(), x, y);
        touch(x, y, min_x, min_y, max_x, max_y);
      };
    // 原生 Bresenham 射线按格数限制 min/max 距离，经过格设为 FREE_SPACE。
    raytraceLine(
      marker, x0, y0, x1, y1,
      cellDistance(raytrace_max_range_), cellDistance(raytrace_min_range_));
  }
}
/**
 * 功能：将扫描交给 TF MessageFilter，不在订阅回调内直接改图或查询 latest TF。
 * 形参：msg：[输入] 带采样时间戳和雷达坐标系的 LaserScan 消息。
 * 返回值：无（void）。
 */
void ObstacleLayer::scanCallback(const sensor_msgs::msg::LaserScan::ConstSharedPtr msg)
{
  scan_filter_->add(msg);
}
/**
 * 功能：TF 就绪后按扫描时间投影到 costmap frame，缓存点云和同一帧的雷达原点。
 * 形参：msg：[输入] 带采样时间戳和雷达坐标系的 LaserScan 消息。
 * 返回值：无（void）；TF 失败或正常时间线中的旧帧不更新缓存。
 */
void ObstacleLayer::laserScanReadyCallback(const sensor_msgs::msg::LaserScan::ConstSharedPtr msg)
{
  auto cloud = std::make_shared<sensor_msgs::msg::PointCloud2>();
  geometry_msgs::msg::TransformStamped sensor_transform;
  try {
    auto scan = *msg;
    // 雷达用 +inf 表示无返回时，可将其视作接近最大量程的清除观测。
    if (inf_is_valid_) {
      for (auto & range : scan.ranges) {
        // 只替换正无穷；NaN、负无穷不伪造为有效返回，交由投影器过滤。
        if (std::isinf(range) && range > 0.0) {range = scan.range_max - 0.0001f;}
      }
    }
    // 投影不按 raytrace_max_range 截短点云：更远的返回仍可清除前面一段射线，
    // 能否 marking 则由更新阶段的 obstacle_max_range 单独判断。
    laser_projector_.transformLaserScanToPointCloud(
      layered_costmap_->getGlobalFrameID(), scan, *cloud, *tf_buffer_);
    sensor_transform = tf_buffer_->lookupTransform(
      layered_costmap_->getGlobalFrameID(), msg->header.frame_id, rclcpp::Time(msg->header.stamp));
  } catch (const tf2::TransformException & ex) {
    // 扫描变换失败时不更新接收时间，否则会把没有成功投影的数据误判为新鲜。
    RCLCPP_WARN_THROTTLE(logger_, *node_->get_clock(), 2000, "ObstacleLayer TF: %s", ex.what());
    return;
  }
  // cloud 已在目标 frame；缓存点云和匹配的雷达原点，后续无需再次变换。
  Observation observation;
  observation.cloud = cloud;
  observation.origin.x = sensor_transform.transform.translation.x;
  observation.origin.y = sensor_transform.transform.translation.y;
  observation.origin.z = sensor_transform.transform.translation.z;
  observation.received = node_->now();
  std::lock_guard<std::mutex> lock(observation_mutex_);
  // 正常时间前进时丢弃乱序/重复扫描，不能让旧帧覆盖最新观测。
  if (!observations_.empty() &&
    rclcpp::Time(cloud->header.stamp) <= rclcpp::Time(observations_.front().cloud->header.stamp))
  {
    // 接收时间没有回退说明只是扫描乱序；若 ROS 时钟本身回退，则清掉旧时间线。
    if (observation.received >= observations_.front().received) {return;}
    observations_.clear();
  }
  // 零缓存时长只保留当前最新扫描；此处清的是观测队列，不是障碍历史栅格。
  if (observation_persistence_ == 0.0) {observations_.clear();}
  observations_.push_front(observation);
  last_scan_received_ = observation.received;
  // 正缓存时长保留多帧，并在入队时也淘汰过期帧以限制内存占用。
  if (observation_persistence_ > 0.0) {
    while (!observations_.empty() &&
      (observation.received - rclcpp::Time(
        observations_.back().cloud->header.stamp,
        node_->get_clock()->get_clock_type())).seconds() > observation_persistence_)
    {
      observations_.pop_back();
    }
  }
}
}  // namespace costmap_2d
PLUGINLIB_EXPORT_CLASS(costmap_2d::ObstacleLayer, costmap_2d::Layer)
