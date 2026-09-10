#include "costmap_2d/costmap_2d_ros.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <mutex>
#include <stdexcept>
#include <unordered_map>

#include "costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/footprint.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2/utils.h"

namespace costmap_2d
{

/**
 * 功能：创建可由规划/控制服务器内嵌的 ROS 节点，装配参数、图层、TF、服务和定时器；先建立地图及 footprint，再初始化插件以保证尺寸和模型一致。
 * 形参：name：[输入] 节点或图层实例名，用于 ROS 命名与参数前缀。
 *       options：[输入] ROS 节点选项，可携带参数文件、重映射和参数覆盖。
 * 返回值：无（构造函数；配置非法时抛异常）。
 */
Costmap2DROS::Costmap2DROS(
  const std::string & name,
  const rclcpp::NodeOptions & options)
: Node(name, options),
  costmap_name_(name),
  plugin_loader_("costmap_2d", "costmap_2d::Layer")
{
  declareAndLoadParameters();

  // 构造初始地图；非 rolling 的 global 后续可由 /map 覆盖尺寸和原点。
  layered_costmap_ = std::make_unique<LayeredCostmap>(
    global_frame_, rolling_window_, track_unknown_space_);
  const unsigned int size_x =
    static_cast<unsigned int>(std::max(1.0, std::ceil(width_ / resolution_)));
  const unsigned int size_y =
    static_cast<unsigned int>(std::max(1.0, std::ceil(height_ / resolution_)));
  layered_costmap_->resizeMap(
    size_x, size_y, resolution_, origin_x_, origin_y_);
  setRobotFootprint(unpadded_footprint_);

  // 共享本节点的 ROS 时钟；独立 TF 监听线程让等待变换时仍可接收 /tf。
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
  tf_buffer_->setCreateTimerInterface(
    std::make_shared<tf2_ros::CreateTimerROS>(
      get_node_base_interface(), get_node_timers_interface()));
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(
    *tf_buffer_, this, true);

  loadPlugins();
  // 外部动态 footprint 消息约定在机器人坐标系，输入未 padding；统一校验后
  // 由 setRobotFootprint 添加一次 padding，驱动膨胀缓存失效与全图重算。
  footprint_sub_ = create_subscription<geometry_msgs::msg::Polygon>(
    costmap_name_ + "/footprint", rclcpp::QoS(1),
    /**
     * 功能：接收动态机器人轮廓，将 Point32 转为 Point 后校验并应用。
     * 形参：msg：[输入] 机器人坐标系下未 padding 的 Polygon；捕获 this 访问节点。
     * 返回值：无（void）；非法轮廓记录错误并保留旧模型。
     */
    [this](geometry_msgs::msg::Polygon::ConstSharedPtr msg) {
      std::vector<geometry_msgs::msg::Point> points;
      for (const auto & p : msg->points) {
        geometry_msgs::msg::Point point;
        point.x = p.x; point.y = p.y;
        points.push_back(point);
      }
      try {
        setRobotFootprint(points);
      } catch (const std::exception & ex) {
        // 非法新轮廓不替换旧轮廓，避免运行中把车身模型变成无效形状。
        RCLCPP_ERROR(get_logger(), "拒绝无效 footprint: %s", ex.what());
      }
    });
  footprint_pub_ = create_publisher<geometry_msgs::msg::PolygonStamped>(
    costmap_name_ + "/published_footprint", rclcpp::QoS(1));
  // 清图服务只安排重建，不等待下一次地图更新完成；调用者仍需检查 current。
  clear_service_ = create_service<nav2_msgs::srv::ClearEntireCostmap>(
    costmap_name_ + "/clear_entirely_" + costmap_name_,
    /**
     * 功能：处理整图清除服务，请求各图层 reset 并等待下个更新周期重建。
     * 形参：未命名 Request：[输入] 空请求；未命名 Response：[输出] 空响应。
     * 返回值：无（void）；捕获 this 调用节点清图入口。
     */
    [this](const std::shared_ptr<nav2_msgs::srv::ClearEntireCostmap::Request>,
    std::shared_ptr<nav2_msgs::srv::ClearEntireCostmap::Response>) {resetLayers();});
  clear_around_service_ = create_service<nav2_msgs::srv::ClearCostmapAroundRobot>(
    costmap_name_ + "/clear_around_" + costmap_name_,
    /**
     * 功能：清除机器人周围指定正方形区域的可清除图层。
     * 形参：request：[输入] reset_distance 为边长，单位 m；未命名 Response 为输出空响应。
     * 返回值：无（void）；捕获 this，以 invert=false 调用清图入口。
     */
    [this](const std::shared_ptr<nav2_msgs::srv::ClearCostmapAroundRobot::Request> request,
    std::shared_ptr<nav2_msgs::srv::ClearCostmapAroundRobot::Response>) {
      clearRegion(request->reset_distance, false);
    });
  clear_except_service_ = create_service<nav2_msgs::srv::ClearCostmapExceptRegion>(
    costmap_name_ + "/clear_except_" + costmap_name_,
    /**
     * 功能：保留机器人附近正方形内部，清除可清除图层的其余区域。
     * 形参：request：[输入] reset_distance 为保留区域边长，单位 m；未命名 Response 为输出空响应。
     * 返回值：无（void）；捕获 this，以 invert=true 调用清图入口。
     */
    [this](const std::shared_ptr<nav2_msgs::srv::ClearCostmapExceptRegion::Request> request,
    std::shared_ptr<nav2_msgs::srv::ClearCostmapExceptRegion::Response>) {
      clearRegion(request->reset_distance, true);
    });

  // 同时发布原始 0..255 代价和便于 RViz 显示的 OccupancyGrid，晚订阅者可取最后一帧。
  const auto map_qos = rclcpp::QoS(1).reliable().transient_local();
  raw_costmap_pub_ =
    create_publisher<nav2_msgs::msg::Costmap>(costmap_topic_, map_qos);
  occupancy_grid_pub_ =
    create_publisher<nav_msgs::msg::OccupancyGrid>(occupancy_grid_topic_, map_qos);

  // 更新和发布各用一个 wall timer；频率为 0 时不创建对应定时器。
  // 调度周期按墙钟走，观测/TF 新鲜度及消息时间戳仍使用节点 ROS 时钟。
  if (update_frequency_ > 0.0) {
    const auto update_period = std::chrono::duration<double>(1.0 / update_frequency_);
    update_timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(update_period),
      std::bind(&Costmap2DROS::updateMap, this));
  }
  // 发布频率不决定内部地图更新频率；发布只读当前完成的 master。
  if (publish_frequency_ > 0.0) {
    const auto publish_period = std::chrono::duration<double>(1.0 / publish_frequency_);
    publish_timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(publish_period),
      std::bind(&Costmap2DROS::publishCostmap, this));
  }

  map_load_time_ = now();
  RCLCPP_INFO(
    get_logger(), "footprint: %zu 个顶点, padding=%.3f m, inscribed_radius=%.3f m",
    unpadded_footprint_.size(), footprint_padding_, layered_costmap_->getInscribedRadius());
  RCLCPP_INFO(
    get_logger(),
    "%s 已启动: frame=%s, rolling=%s, update=%.1f Hz, publish=%.1f Hz",
    costmap_name_.c_str(),
    global_frame_.c_str(),
    rolling_window_ ? "true" : "false",
    update_frequency_,
    publish_frequency_);
}

/**
 * 功能：返回实时 master 指针，不隐含加锁或复制；调用者须持锁，或使用 getCostmapSnapshot。
 * 形参：无。
 * 返回值：地图指针/绑定对象；默认未绑定的检查器可返回空指针。
 */
Costmap2D * Costmap2DROS::getCostmap()
{
  return layered_costmap_->getCostmap();
}

/**
 * 功能：取得节点持有的图层容器供配置、检查和测试使用，不隐含更新或加锁。
 * 形参：无。
 * 返回值：LayeredCostmap 指针，生命周期由节点管理。
 */
LayeredCostmap * Costmap2DROS::getLayeredCostmap()
{
  return layered_costmap_.get();
}

/**
 * 功能：取得共享 TF Buffer，供图层及规划/控制插件复用，避免重复建立 TF 监听链。
 * 形参：无。
 * 返回值：TF Buffer 的共享指针。
 */
std::shared_ptr<tf2_ros::Buffer> Costmap2DROS::getTfBuffer() const
{
  return tf_buffer_;
}

/**
 * 功能：取得本 costmap 的固定参考坐标系；local 实例通常为 odom，而不是 map。
 * 形参：无。
 * 返回值：坐标系字符串常量引用，例如 map 或 odom。
 */
const std::string & Costmap2DROS::getGlobalFrameID() const
{
  return global_frame_;
}

/**
 * 功能：取得轮廓和机器人位置所依附的底盘参考坐标系名称。
 * 形参：无。
 * 返回值：机器人坐标系字符串常量引用。
 */
const std::string & Costmap2DROS::getBaseFrameID() const
{
  return robot_base_frame_;
}

/**
 * 功能：汇总节点上次 TF 更新状态与图层有效性状态，不在 getter 中重新测量传感器 age。
 * 形参：无。
 * 返回值：true 表示当前记录的有效条件满足，false 表示未满足。
 */
bool Costmap2DROS::isCurrent() const
{
  return current_ && layered_costmap_ && layered_costmap_->isCurrent();
}

/**
 * 功能：查询并检查底盘在本 costmap frame 下的最新 TF，输出位姿供窗口搬移和 footprint clearing 使用。
 * 形参：robot_x：[输出] 机器人在本 costmap 坐标系中的 x，单位 m。
 *       robot_y：[输出] 机器人在本 costmap 坐标系中的 y，单位 m。
 *       robot_yaw：[输出] 机器人在本 costmap 坐标系中的 yaw，单位 rad。
 * 返回值：成功且未超时返回 true，TF 缺失或过期返回 false；失败时不使用输出位姿。
 */
bool Costmap2DROS::getRobotPose(double & robot_x, double & robot_y, double & robot_yaw)
{
  try {
    // TimePointZero 请求 TF 链的最新可用变换，不等于强制查询 now()。
    const auto transform = tf_buffer_->lookupTransform(
      global_frame_,
      robot_base_frame_,
      tf2::TimePointZero);

    const rclcpp::Time transform_stamp(
      transform.header.stamp,
      get_clock()->get_clock_type());
    const double transform_age = (now() - transform_stamp).seconds();
    // 只拒绝落后当前 ROS 时间的过期 TF；AMCL 可能前移变换时间戳，因此
    // 不对 age 取绝对值。tolerance=0 表示关闭此新鲜度门限。
    if (transform_tolerance_ > 0.0 &&
      transform_age > transform_tolerance_)
    {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "%s 的机器人 TF 已超时: %.3f s", costmap_name_.c_str(), transform_age);
      return false;
    }

    robot_x = transform.transform.translation.x;
    robot_y = transform.transform.translation.y;
    robot_yaw = tf2::getYaw(transform.transform.rotation);
    return true;
  } catch (const tf2::TransformException & ex) {
    // TF 缺失/链不连通时不沿用上次位置，通知本周期更新失败。
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "%s 无法查询 %s 到 %s 的 TF: %s",
      costmap_name_.c_str(),
      robot_base_frame_.c_str(),
      global_frame_.c_str(),
      ex.what());
    return false;
  }
}

/**
 * 功能：更新定时器入口：先获取机器人位姿，再在 LayeredCostmap 的锁内合成更新范围并刷新有效性。
 * 形参：无。
 * 返回值：无（void）。
 */
void Costmap2DROS::updateMap()
{
  double robot_x = 0.0;
  double robot_y = 0.0;
  double robot_yaw = 0.0;
  // 没有有效机器人位姿就不能移动窗口或清理车身区域，保留旧图但标记失效。
  if (!getRobotPose(robot_x, robot_y, robot_yaw)) {
    current_ = false;
    return;
  }

  layered_costmap_->updateMap(robot_x, robot_y, robot_yaw);
  current_ = layered_costmap_->isCurrent();
  // 发布本周期按位姿变换的轮廓；这不是碰撞时的预测 footprint Marker。
  geometry_msgs::msg::PolygonStamped oriented;
  oriented.header.frame_id = global_frame_;
  oriented.header.stamp = now();
  nav2_costmap_2d::transformFootprint(
    robot_x, robot_y, robot_yaw, getRobotFootprint(), oriented);
  footprint_pub_->publish(oriented);
}

/**
 * 功能：仅在地图有效且已初始化时，持锁发布整张原始代价图和显示图；不是 bounds 增量，元数据与栅格来自一致的地图状态。
 * 形参：无。
 * 返回值：无（void）；条件不满足时不发布。
 */
void Costmap2DROS::publishCostmap()
{
  // 未完成初始化或上次更新无效时，不将旧图重新盖上新时间戳发布。
  if (!current_ || !layered_costmap_->isInitialized()) {
    return;
  }

  Costmap2D * master = layered_costmap_->getCostmap();
  std::lock_guard<std::recursive_mutex> lock(master->getMutex());
  const rclcpp::Time stamp = now();
  raw_costmap_pub_->publish(makeRawCostmapMessage(stamp));
  occupancy_grid_pub_->publish(makeOccupancyGridMessage(stamp));
}

/**
 * 功能：完整清图入口：让各层执行 reset 语义，等待下一更新周期重建 master 并刷新 current。
 * 形参：无。
 * 返回值：无（void）。
 */
void Costmap2DROS::resetLayers()
{
  layered_costmap_->resetLayers();
  current_ = false;
}

/**
 * 功能：校验围住原点的未 padding 凸轮廓，添加一次 padding 后原子替换两种模型并通知图层。
 * 形参：footprint：[输入] 机器人坐标系下未 padding 的凸多边形，须包围原点。
 * 返回值：无（void）；非法轮廓抛异常且不替换旧模型。
 */
void Costmap2DROS::setRobotFootprint(
  const std::vector<geometry_msgs::msg::Point> & footprint)
{
  // 少于三个顶点不能组成用于清除与碰撞检查的面。
  if (footprint.size() < 3) {throw std::invalid_argument("footprint 至少需要三个顶点");}
  double orientation = 0.0;
  for (size_t i = 0; i < footprint.size(); ++i) {
    const auto & a = footprint[i];
    const auto & b = footprint[(i + 1) % footprint.size()];
    // 拒绝非有限坐标和零长度边，避免几何计算与栅格化出现未定义方向。
    if (!std::isfinite(a.x) || !std::isfinite(a.y) ||
      std::hypot(b.x - a.x, b.y - a.y) < 1e-9)
    {
      throw std::invalid_argument("footprint 含非有限坐标或重复顶点");
    }
    // 原点必须位于每条有向边的同一侧；支持顺/逆时针，但原点不能落在边上。
    const double origin_cross = (b.x - a.x) * -a.y - (b.y - a.y) * -a.x;
    if (std::fabs(origin_cross) < 1e-9 ||
      (orientation != 0.0 && origin_cross * orientation < 0.0))
    {
      throw std::invalid_argument("footprint 必须包围机器人原点");
    }
    orientation = origin_cross;
    for (const auto & p : footprint) {
      const double cross = (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);
      // 任一顶点在某条边的外侧说明非凸或顶点顺序错误，不能交给凸多边形工具。
      if (cross * orientation < -1e-12) {
        throw std::invalid_argument("footprint 必须是按边界顺序排列的凸多边形");
      }
    }
  }
  // 所有校验通过后再拿地图锁提交；padding 仅在此处执行一次。
  std::lock_guard<std::recursive_mutex> lock(layered_costmap_->getCostmap()->getMutex());
  unpadded_footprint_ = footprint;
  auto padded = footprint;
  nav2_costmap_2d::padFootprint(padded, footprint_padding_);
  layered_costmap_->setFootprint(padded);
}
/**
 * 功能：将机器人中心和正方形边长转换为区域清图请求，仅清除可清除图层并安排 master 重建。
 * 形参：distance：[输入] 以机器人为中心的清除正方形边长，单位 m。
 *       invert：[输入] false 清内部，true 保留内部并清外部。
 * 返回值：无（void）。
 */
void Costmap2DROS::clearRegion(double distance, bool invert)
{
  // 非法范围不能默认为全图清除，直接拒绝。
  if (!std::isfinite(distance) || distance < 0.0) {
    RCLCPP_ERROR(get_logger(), "清图 reset_distance 必须为非负有限数");
    return;
  }
  double x, y, yaw;
  // 缺少中心位姿时不能定位清除区域，保持地图不变。
  if (!getRobotPose(x, y, yaw)) {return;}
  layered_costmap_->clearRegion(x, y, distance, invert);
  current_ = false;
}

/**
 * 功能：在地图锁内复制已 padding 的机器人轮廓，返回释放锁后可独立使用的几何副本。
 * 形参：无。
 * 返回值：本地图配置轮廓的独立副本，位于机器人坐标系。
 */
std::vector<geometry_msgs::msg::Point> Costmap2DROS::getRobotFootprint() const
{
  std::lock_guard<std::recursive_mutex> lock(layered_costmap_->getCostmap()->getMutex());
  return layered_costmap_->getFootprint();
}

/**
 * 功能：在单次短锁内深拷贝几何、默认值、栅格和同版 footprint，供耗时计算使用私有副本；不包含 TF，也不自动验证 current，调用者须单独检查。
 * 形参：destination：[输出] 调用者私有地图，接收完整快照，不能是实时 master。
 *       footprint：[输出] 与快照同版的已 padding 轮廓，位于机器人坐标系。
 * 返回值：无（void）；通过形参输出，目标与 master 相同时抛异常。
 */
void Costmap2DROS::getCostmapSnapshot(
  Costmap2D & destination,
  std::vector<geometry_msgs::msg::Point> & footprint) const
{
  auto * source = layered_costmap_->getCostmap();
  // 禁止把实时地图本身当目标，否则调用者并没有获得独立快照。
  if (&destination == source) {
    throw std::invalid_argument("地图快照不能使用主地图作为目标");
  }
  std::lock_guard<std::recursive_mutex> lock(source->getMutex());
  // Nav2 赋值拷贝几何和栅格，但不拷贝 default_value_，所以显式补齐默认值。
  destination = *source;
  destination.setDefaultValue(source->getDefaultValue());
  footprint = layered_costmap_->getFootprint();
}

/**
 * 功能：声明读取启动参数，解析机器人模型并校验基础范围；global/local 共用实现，YAML 可覆盖按实例名选择的默认值。
 * 形参：无。
 * 返回值：无（void）；非法模型配置抛异常。
 */
void Costmap2DROS::declareAndLoadParameters()
{
  // local 默认没有静态层、使用 odom 和 rolling；其他名称采用 global 默认组合。
  const bool is_local = costmap_name_ == "local_costmap";
  const std::vector<std::string> default_plugins = is_local ?
    std::vector<std::string>{"obstacle_layer", "inflation_layer"} :
  std::vector<std::string>{"static_layer", "obstacle_layer", "inflation_layer"};

  declare_parameter("global_frame", is_local ? "odom" : "map");
  declare_parameter("robot_base_frame", "base_footprint");
  declare_parameter("rolling_window", is_local);
  declare_parameter("track_unknown_space", !is_local);
  declare_parameter("width", is_local ? 3.0 : 10.0);
  declare_parameter("height", is_local ? 3.0 : 10.0);
  declare_parameter("resolution", 0.05);
  declare_parameter("origin_x", is_local ? -1.5 : 0.0);
  declare_parameter("origin_y", is_local ? -1.5 : 0.0);
  declare_parameter("update_frequency", is_local ? 5.0 : 1.0);
  declare_parameter("publish_frequency", is_local ? 2.0 : 1.0);
  declare_parameter("transform_tolerance", 0.5);
  declare_parameter("footprint", std::string("[]"));
  declare_parameter("footprint_padding", 0.01);
  declare_parameter("robot_radius", 0.1);
  declare_parameter("trinary_costmap", true);
  declare_parameter("lethal_cost_threshold", 100);
  declare_parameter("unknown_cost_value", 255);
  declare_parameter("use_maximum", false);
  declare_parameter("plugins", default_plugins);
  declare_parameter(
    "costmap_topic",
    std::string("/") + costmap_name_);
  declare_parameter(
    "occupancy_grid_topic",
    std::string("/") + costmap_name_ + "_grid");

  get_parameter("global_frame", global_frame_);
  get_parameter("robot_base_frame", robot_base_frame_);
  get_parameter("rolling_window", rolling_window_);
  get_parameter("track_unknown_space", track_unknown_space_);
  get_parameter("width", width_);
  get_parameter("height", height_);
  get_parameter("resolution", resolution_);
  get_parameter("origin_x", origin_x_);
  get_parameter("origin_y", origin_y_);
  get_parameter("update_frequency", update_frequency_);
  get_parameter("publish_frequency", publish_frequency_);
  get_parameter("transform_tolerance", transform_tolerance_);
  get_parameter("footprint_padding", footprint_padding_);
  const auto footprint = get_parameter("footprint").as_string();
  // padding 是向外的保守余量，不接受负值或非有限值。
  if (!std::isfinite(footprint_padding_) || footprint_padding_ < 0.0) {
    throw std::invalid_argument("footprint_padding 必须是非负有限数");
  }
  // 空 footprint 才使用 robot_radius；Nav2 工具生成 16 边形近似圆，
  // 其内切半径略小于输入 radius，选择保守半径时必须考虑这一离散差异。
  if (footprint.empty() || footprint == "[]") {
    const double radius = get_parameter("robot_radius").as_double();
    // 圆形模型必须具有正的有限半径。
    if (!std::isfinite(radius) || radius <= 0.0) {
      throw std::invalid_argument("robot_radius 必须为正");
    }
    unpadded_footprint_ = nav2_costmap_2d::makeFootprintFromRadius(radius);
  } else if (!nav2_costmap_2d::makeFootprintFromString(footprint, unpadded_footprint_)) {
    // 非空多边形优先于 radius；解析失败不能悄悄退回一个不同尺寸的圆。
    throw std::invalid_argument("无法解析 footprint，应为字符串 [[x,y], ...]");
  }
  get_parameter("plugins", plugin_names_);
  get_parameter("costmap_topic", costmap_topic_);
  get_parameter("occupancy_grid_topic", occupancy_grid_topic_);

  // 基础范围钳制：地图至少一格，分辨率避免为零；负频率按关闭定时器处理。
  width_ = std::max(resolution_, width_);
  height_ = std::max(resolution_, height_);
  resolution_ = std::max(1e-6, resolution_);
  update_frequency_ = std::max(0.0, update_frequency_);
  publish_frequency_ = std::max(0.0, publish_frequency_);
  transform_tolerance_ = std::max(0.0, transform_tolerance_);
}

/**
 * 功能：按 YAML plugins 顺序通过 pluginlib 创建并初始化图层；类型可配置覆盖，常用三层提供默认类型映射。
 * 形参：无。
 * 返回值：无（void）；类型缺失或加载失败时抛异常。
 */
void Costmap2DROS::loadPlugins()
{
  const std::unordered_map<std::string, std::string> default_plugin_types = {
    {"static_layer", "costmap_2d::StaticLayer"},
    {"obstacle_layer", "costmap_2d::ObstacleLayer"},
    {"inflation_layer", "costmap_2d::InflationLayer"}
  };

  for (const auto & plugin_name : plugin_names_) {
    const std::string type_parameter = plugin_name + ".plugin";
    const auto default_type = default_plugin_types.find(plugin_name);
    // 自定义名称没有默认类型，必须显式配置 <name>.plugin。
    const std::string fallback_type =
      default_type == default_plugin_types.end() ? "" : default_type->second;
    declare_parameter(type_parameter, fallback_type);

    std::string plugin_type;
    get_parameter(type_parameter, plugin_type);
    // 缺少类型时立即报错，不能跳过图层后仍假装配置完整。
    if (plugin_type.empty()) {
      throw std::runtime_error(
              "图层 " + plugin_name + " 没有配置 plugin 类型");
    }

    try {
      auto plugin = plugin_loader_.createSharedInstance(plugin_type);
      plugin->initialize(
        layered_costmap_.get(), plugin_name, tf_buffer_, this);
      layered_costmap_->addPlugin(plugin);
      RCLCPP_INFO(
        get_logger(), "%s 已加载图层 %s (%s)",
        costmap_name_.c_str(), plugin_name.c_str(), plugin_type.c_str());
    } catch (const pluginlib::PluginlibException & ex) {
      // 在插件加载错误中补充实例名与类型，方便定位配置或动态库问题。
      throw std::runtime_error(
              "无法加载图层 " + plugin_name + " (" + plugin_type + "): " + ex.what());
    }
  }
}

/**
 * 功能：在调用者持有 master 锁时完整复制 0..255 原始代价，不经过 RViz 显示缩放。
 * 形参：stamp：[输入] 写入输出消息的 ROS 时间戳。
 * 返回值：nav2_msgs::msg::Costmap 消息值。
 */
nav2_msgs::msg::Costmap Costmap2DROS::makeRawCostmapMessage(
  const rclcpp::Time & stamp) const
{
  const Costmap2D * master = layered_costmap_->getCostmap();
  nav2_msgs::msg::Costmap message;
  message.header.stamp = stamp;
  message.header.frame_id = global_frame_;
  message.metadata.map_load_time = map_load_time_;
  message.metadata.update_time = stamp;
  message.metadata.layer = costmap_name_;
  message.metadata.resolution = master->getResolution();
  message.metadata.size_x = master->getSizeInCellsX();
  message.metadata.size_y = master->getSizeInCellsY();
  message.metadata.origin.position.x = master->getOriginX();
  message.metadata.origin.position.y = master->getOriginY();
  message.metadata.origin.orientation.w = 1.0;

  const size_t map_size =
    static_cast<size_t>(master->getSizeInCellsX()) * master->getSizeInCellsY();
  const unsigned char * data = master->getCharMap();
  message.data.assign(data, data + map_size);
  return message;
}

/**
 * 功能：在调用者持有 master 锁时，将整图映射为 RViz 的 -1/0..100 显示值；规划/控制不能把显示值 99/100 当作内部阈值
 *       253/254。
 * 形参：stamp：[输入] 写入输出消息的 ROS 时间戳。
 * 返回值：nav_msgs::msg::OccupancyGrid 消息值，数据范围为 -1、0..100。
 */
nav_msgs::msg::OccupancyGrid Costmap2DROS::makeOccupancyGridMessage(
  const rclcpp::Time & stamp) const
{
  const Costmap2D * master = layered_costmap_->getCostmap();
  nav_msgs::msg::OccupancyGrid message;
  message.header.stamp = stamp;
  message.header.frame_id = global_frame_;
  message.info.map_load_time = map_load_time_;
  message.info.resolution = master->getResolution();
  message.info.width = master->getSizeInCellsX();
  message.info.height = master->getSizeInCellsY();
  message.info.origin.position.x = master->getOriginX();
  message.info.origin.position.y = master->getOriginY();
  message.info.origin.orientation.w = 1.0;

  const size_t map_size =
    static_cast<size_t>(master->getSizeInCellsX()) * master->getSizeInCellsY();
  message.data.resize(map_size);
  for (size_t index = 0; index < map_size; ++index) {
    const unsigned char cost = master->getCost(index);
    // 未知仍发布为 OccupancyGrid 约定的 -1。
    if (cost == NO_INFORMATION) {
      message.data[index] = -1;
    } else if (cost == LETHAL_OBSTACLE) {
      // 真实致命障碍使用显示值 100。
      message.data[index] = 100;
    } else if (cost == INSCRIBED_INFLATED_OBSTACLE) {
      // 内切膨胀单独映射到 99，与致命障碍保持可区分。
      message.data[index] = 99;
    } else if (cost == FREE_SPACE) {
      // 确认空闲保持 0，不掺入软代价缩放。
      message.data[index] = 0;
    } else {
      // 普通软代价压缩到 1..98，仅服务于显示，不反向修改 master。
      message.data[index] = static_cast<int8_t>(
        1 + std::lround(
          static_cast<double>(cost) / MAX_NON_OBSTACLE * 97.0));
    }
  }
  return message;
}

}  // namespace costmap_2d
