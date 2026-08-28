#include "robot_planner_controller/controller_node.hpp"

using namespace std::chrono_literals;

namespace robot_planner_controller
{

namespace
{

double normalizeScanAngle(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

bool isAngleInSector(double angle, double bound_a, double bound_b)
{
  const double normalized_angle = normalizeScanAngle(angle);
  const double normalized_bound_a = normalizeScanAngle(bound_a);
  const double normalized_bound_b = normalizeScanAngle(bound_b);
  if (normalized_bound_a <= normalized_bound_b) {
    return normalized_angle >= normalized_bound_a && normalized_angle <= normalized_bound_b;
  }
  return normalized_angle >= normalized_bound_a || normalized_angle <= normalized_bound_b;
}

bool hasValidGridStorage(const nav_msgs::msg::OccupancyGrid & map)
{
  if (map.info.width == 0 || map.info.height == 0 || map.info.resolution <= 0.0) {
    return false;
  }

  const size_t expected_size =
    static_cast<size_t>(map.info.width) * static_cast<size_t>(map.info.height);
  return map.data.size() == expected_size;
}

double pointToGridCellRectDistance(
  const nav_msgs::msg::OccupancyGrid & map,
  int gx,
  int gy,
  double point_x,
  double point_y,
  double & nearest_x,
  double & nearest_y)
{
  const double min_x = map.info.origin.position.x + gx * map.info.resolution;
  const double min_y = map.info.origin.position.y + gy * map.info.resolution;
  const double max_x = min_x + map.info.resolution;
  const double max_y = min_y + map.info.resolution;

  nearest_x = std::clamp(point_x, min_x, max_x);//如果机器人在这个栅格左边，最近点 x 就是 min_x
  nearest_y = std::clamp(point_y, min_y, max_y);
  return std::hypot(point_x - nearest_x, point_y - nearest_y);
}

}  // namespace

/**
 * @brief 初始化控制节点、参数、订阅发布器、TF 和主循环定时器。
 *
 * @param options ROS2 节点构造选项。
 * @param transform_provider TF 查询接口，单元测试时可传入 fake provider。
 * @param enable_ros_interfaces 是否创建真实 ROS 订阅、发布、TF listener 和定时器。
 * @return 无。
 */
ControllerNode::ControllerNode(
  const rclcpp::NodeOptions & options,
  std::shared_ptr<TransformProvider> transform_provider,
  bool enable_ros_interfaces)
: Node("robot_planner_controller_node", options)
{
  initial_heading_aligned_ = false;
  state_ = NavState::IDLE;
  last_state_ = NavState::IDLE;
  wait_obstacle_reason_ = WaitObstacleReason::NONE;
  has_map_ = false;
  has_goal_ = false;
  has_location_ = false;
  last_near_point_index_ = 0;//上次全局路径上离机器人最近的点序号
  horizon_error_ = 0;
  path_replan_ = false;

  xy_goal_tolerance_ = this->declare_parameter<double>("controller.xy_goal_tolerance", 0.15);
  slow_down_distance_ = this->declare_parameter<double>("controller.slow_down_distance", 0.6);
  min_linear_speed_ = this->declare_parameter<double>("controller.min_linear_speed", 0.03);
  max_linear_speed_ = this->declare_parameter<double>("controller.max_linear_speed", 0.11);
  static_collision_margin_ = this->declare_parameter<double>("controller.static_collision_margin", 0.5);
  static_stop_margin_ = this->declare_parameter<double>("controller.static_stop_margin", 0.25);
  static_stop_forward_angle_ =
    this->declare_parameter<double>("controller.static_stop_forward_angle", 0.785);
  static_stop_forward_angle_ = std::clamp(static_stop_forward_angle_, 0.0, 1.57);
  if (static_stop_margin_ > static_collision_margin_) {
    RCLCPP_WARN(
      this->get_logger(),
      "static_stop_margin %.2f > static_collision_margin %.2f, clamp to soft margin",
      static_stop_margin_,
      static_collision_margin_);
    static_stop_margin_ = static_collision_margin_;
  }
  dynamic_collision_margin_ = this->declare_parameter<double>("controller.dynamic_collision_margin", 0.5);
  dynamic_path_clearance_ = this->declare_parameter<double>("controller.dynamic_path_clearance", 0.3);
  dynamic_detect_range_ = this->declare_parameter<double>("controller.dynamic_detect_range", 1.2);
  dynamic_static_localization_tolerance_ =
    this->declare_parameter<double>("controller.dynamic_static_localization_tolerance", 0.15);
  dynamic_static_laser_tolerance_ =
    this->declare_parameter<double>("controller.dynamic_static_laser_tolerance", 0.02);
  dynamic_static_filter_margin_ =
    this->declare_parameter<double>("controller.dynamic_static_filter_margin", 0.05);
  dynamic_obstacle_timeout_ =
    this->declare_parameter<double>("controller.dynamic_obstacle_timeout", 0.5);
  dynamic_obstacle_timeout_ = std::max(0.0, dynamic_obstacle_timeout_);
  dynamic_tf_timeout_ =
    this->declare_parameter<double>("controller.dynamic_tf_timeout", 0.5);
  dynamic_tf_timeout_ = std::max(0.0, dynamic_tf_timeout_);
  odom_timeout_ =
    this->declare_parameter<double>("controller.odom_timeout", 0.1);
  odom_timeout_ = std::max(0.0, odom_timeout_);
  scan_timeout_ =
    this->declare_parameter<double>("controller.scan_timeout", 0.5);
  scan_timeout_ = std::max(0.0, scan_timeout_);
  path_relocalize_distance_ =
    this->declare_parameter<double>("controller.path_relocalize_distance", 0.3);
  path_relocalize_distance_ = std::max(0.0, path_relocalize_distance_);
  gain_ = this->declare_parameter<double>("controller.gain", 1.5);
  yaw_align_threshold_ =
    this->declare_parameter<double>("controller.yaw_align_threshold", 0.7853981633974483);
  k_yaw_ = this->declare_parameter<double>("controller.k_yaw", 0.5);
  base_ld_ = this->declare_parameter<double>("controller.base_ld", 0.45);
  min_ld_ = this->declare_parameter<double>("controller.min_ld", 0.3);
  max_ld_ = this->declare_parameter<double>("controller.max_ld", 0.8);
  k_v_ = this->declare_parameter<double>("controller.k_v", 1.8);
  k_c_ = this->declare_parameter<double>("controller.k_c", 0.08);
  obstacle_scan_angle_left_ = this->declare_parameter<double>("controller.obstacle_scan_angle_left", -1.047);
  obstacle_scan_angle_right_ = this->declare_parameter<double>("controller.obstacle_scan_angle_right", 1.047);
  max_horizon_error_ = this->declare_parameter<double>("controller.max_horizon_error", 0.22);
  max_dynamic_scan_dist_ = this->declare_parameter<double>("controller.max_dynamic_scan_dist", 2.0);
  min_dynamic_scan_dist_ = this->declare_parameter<double>("controller.min_dynamic_scan_dist", 0.3);

  robot_radius_ = this->declare_parameter<double>("planner.robot_radius", 0.22);
  safety_margin_ = this->declare_parameter<double>("planner.safety_margin", 0.05);
  sampling_distance_ = this->declare_parameter<double>("planner.sampling_distance", 0.1);
  inflation_radius_ = this->declare_parameter<double>("planner.inflation_radius", 0.7);
  k_ = this->declare_parameter<double>("planner.k", 10);

  obstacle_scan_angle_left_ = normalizeScanAngle(obstacle_scan_angle_left_);
  obstacle_scan_angle_right_ = normalizeScanAngle(obstacle_scan_angle_right_);
  min_front_sector_dynamic_obstacle_dist_ = std::numeric_limits<double>::infinity();
  min_surrounding_dynamic_obstacle_dist_ = std::numeric_limits<double>::infinity();
  min_front_dynamic_obstacle_path_dist_ = std::numeric_limits<double>::infinity();
  has_dynamic_obstacle_observation_ = false;
  wait_dynamic_scan_after_replan_ = false;
  last_dynamic_obstacle_update_time_ = std::chrono::steady_clock::now();
  has_odom_msg_ = false;
  has_scan_msg_ = false;
  last_odom_update_time_ = std::chrono::steady_clock::now();
  last_scan_update_time_ = std::chrono::steady_clock::now();
  wait_obstacle_start_ = false;
  wait_obstacle_steady_start_time_ = std::chrono::steady_clock::now();
  path_file_ = this->declare_parameter<std::string>("controller.path_file", "");

  if (enable_ros_interfaces || !transform_provider) {
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  }
  if (enable_ros_interfaces && tf_buffer_) {
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  }
  if (transform_provider) {
    transform_provider_ = transform_provider;
  } else if (tf_buffer_) {
    transform_provider_ = std::make_shared<Tf2TransformProvider>(*tf_buffer_);
  }

  if (enable_ros_interfaces) {
    rcl_jump_threshold_t clock_jump_threshold{};
    clock_jump_threshold.on_clock_change = true;
    clock_jump_threshold.min_forward.nanoseconds = 0;
    clock_jump_threshold.min_backward.nanoseconds = -1;
    clock_jump_callback_handle_ = this->get_clock()->create_jump_callback(
      rclcpp::JumpHandler::pre_callback_t{},
      [this](const rcl_time_jump_t & time_jump) {
        resetOnClockJump(time_jump);
      },
      clock_jump_threshold);

    occupancy_grid_map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
        "/map",
        rclcpp::QoS(1).transient_local(),
        std::bind(&ControllerNode::map_callback, this, std::placeholders::_1));

    laser_scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan",
        1,
        std::bind(&ControllerNode::laser_scan_callback, this, std::placeholders::_1));

    goal_pos_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
        "/goal_pose",
        1,
        std::bind(&ControllerNode::goal_pos_callback, this, std::placeholders::_1));

    robot_odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/odom",
        1,
        std::bind(&ControllerNode::robot_odom_callback, this, std::placeholders::_1));

    global_path_pub_ = this->create_publisher<nav_msgs::msg::Path>(
      "/path", rclcpp::QoS(1).transient_local());
    global_path_smooth_pub_ = this->create_publisher<nav_msgs::msg::Path>(
      "/smooth_path", rclcpp::QoS(1).transient_local());
    inflated_map_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
      "/inflated_map", rclcpp::QoS(1).transient_local());
    dynamic_obstacle_map_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
      "/dynamic_obstacle_map",
      rclcpp::QoS(1).transient_local());
    cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 1);//发布控制指令
    global_path_marker_pub_ = this->create_publisher<visualization_msgs::msg::Marker>(
      "/global_path_marker", rclcpp::QoS(1).transient_local());
    global_path_smooth_marker_pub_ = this->create_publisher<visualization_msgs::msg::Marker>(
      "/global_path_smooth_marker", rclcpp::QoS(1).transient_local());
    look_ahead_point_pub_ =
      this->create_publisher<visualization_msgs::msg::Marker>("/lookahead_point_marker", 1);
    cmd_vel_marker_pub_ =
      this->create_publisher<visualization_msgs::msg::Marker>("/cmd_marker", 1);
  }

  //ReadPathFile();//读取路径文件

  if (enable_ros_interfaces) {
    timer_ = this->create_wall_timer(50ms, std::bind(&ControllerNode::timer_callback, this));
  }
}

/**
 * @brief 控制节点析构函数。
 *
 * @param 无。
 * @return 无。
 */
ControllerNode::~ControllerNode()
{
}

/**
 * @brief 将导航状态枚举转换为日志和 RViz marker 中显示的字符串。
 *
 * @param state 待转换的导航状态。
 * @return const char* 状态名称字符串。
 */
const char * ControllerNode::navStateName(NavState state) const
{
  switch(state)
  {
    case NavState::IDLE:
      return "IDLE";
    case NavState::PLAN_PATH:
      return "PLAN_PATH";
    case NavState::ALIGN_HEADING:
      return "ALIGN_HEADING";
    case NavState::FOLLOW_PATH:
      return "FOLLOW_PATH";
    case NavState::RECOVERY:
      return "RECOVERY";
    case NavState::WAIT_OBSTACLE:
      return "WAIT_OBSTACLE";
    case NavState::RECOVERY_TO_PATH:
      return "RECOVERY_TO_PATH";
    case NavState::REPLAN_PATH:
      return "REPLAN_PATH";
    default:
      return "UNKNOWN";
  }
}

/**
 * @brief 切换导航状态，并为 RECOVERY_TO_PATH 和 WAIT_OBSTACLE 记录一次进入/退出原因。
 *
 * @param next_state 即将进入的状态。
 * @param reason 本次状态切换原因。
 * @return 无。
 */
void ControllerNode::transitionState(NavState next_state, const char * reason)
{
  if (state_ == next_state) {
    return;
  }

  const NavState previous_state = state_;
  const char * transition_reason = reason == nullptr ? "未指定" : reason;
  if (previous_state == NavState::RECOVERY_TO_PATH ||
    previous_state == NavState::WAIT_OBSTACLE)
  {
    RCLCPP_INFO(
      this->get_logger(),
      "退出%s,下一状态%s,原因:%s",
      navStateName(previous_state),
      navStateName(next_state),
      transition_reason);
  }

  if (next_state == NavState::RECOVERY_TO_PATH || next_state == NavState::WAIT_OBSTACLE) {
    RCLCPP_INFO(
      this->get_logger(),
      "进入%s,来源状态%s,原因:%s",
      navStateName(next_state),
      navStateName(previous_state),
      transition_reason);
  }

  state_ = next_state;
}

/**
 * @brief 路径运动前的动态障碍处理，FOLLOW_PATH 和 RECOVERY_TO_PATH 共用。
 *
 * @param current_state 当前运动状态，用于等待结束后恢复。
 * @return bool 已经切换到等待并发布零速返回 true，否则返回 false。
 */
bool ControllerNode::handleDynamicObstacleForPathMotion(NavState current_state)
{
  if(min_front_sector_dynamic_obstacle_dist_ < dynamic_collision_margin_)
  {
    if(std::fabs(min_front_dynamic_obstacle_path_dist_) <= dynamic_path_clearance_)
    {
      // 动态障碍同时离机器人和前方路径都近，先等待，超时后再进入动态重规划。
      last_state_ = current_state;
      wait_obstacle_reason_ = WaitObstacleReason::DYNAMIC_PATH_BLOCKED;
      transitionState(
        NavState::WAIT_OBSTACLE,
        "前方动态障碍同时靠近机器人和路径,停车等待后重规划");
      publish_zero_cmd();
      return true;
    }
    else//如果机器人离动态障碍物很近，但是障碍物离路径远
    {
      const double dynamic_hard_stop_margin = robot_radius_ + safety_margin_;
      if (min_front_sector_dynamic_obstacle_dist_ < dynamic_hard_stop_margin) {
        // 即使动态障碍不在前方路径上，距离车体外切圆过近时也必须硬停。
        last_state_ = current_state;
        wait_obstacle_reason_ = WaitObstacleReason::DYNAMIC_PROXIMITY;
        transitionState(
          NavState::WAIT_OBSTACLE,
          "前方动态障碍离路径较远但进入机器人外切圆硬安全范围");
        publish_zero_cmd();
        return true;
      }
    }
  }

  return false;
}

/**
 * @brief 清空动态障碍物检测状态，等待下一帧激光重新更新。
 *
 * @param 无。
 * @return 无。
 */
void ControllerNode::clearDynamicObstacleState()
{
  min_front_sector_dynamic_obstacle_dist_ = std::numeric_limits<double>::infinity();
  min_surrounding_dynamic_obstacle_dist_ = std::numeric_limits<double>::infinity();
  min_front_dynamic_obstacle_path_dist_ = std::numeric_limits<double>::infinity();
  dynamic_obstacle_map_ = nav_msgs::msg::OccupancyGrid{};
  has_dynamic_obstacle_observation_ = false;
}

/**
 * @brief 动态障碍检测结果超时后置为无效，避免旧 scan 继续影响状态机。
 *
 * @param 无。
 * @return 无。
 */
void ControllerNode::expireDynamicObstacleIfStale()
{
  if (!has_dynamic_obstacle_observation_ || dynamic_obstacle_timeout_ <= 0.0) {
    return;
  }

  const double age = std::chrono::duration<double>(
    std::chrono::steady_clock::now() - last_dynamic_obstacle_update_time_).count();
  if (age > dynamic_obstacle_timeout_) {
    clearDynamicObstacleState();
  }
}

/**
 * @brief 处理 ROS 时间跳变，清理依赖时间连续性的状态。
 *
 * @param time_jump ROS clock 跳变信息。
 * @return 无。
 */
void ControllerNode::resetOnClockJump(const rcl_time_jump_t & time_jump)
{
  const bool jumped_backward = time_jump.delta.nanoseconds < 0;
  const bool clock_changed =
    time_jump.clock_change == RCL_ROS_TIME_ACTIVATED ||
    time_jump.clock_change == RCL_ROS_TIME_DEACTIVATED;

  if (!jumped_backward && !clock_changed) {
    return;
  }

  RCLCPP_WARN(
    this->get_logger(),
    "Detected ROS time jump, reset controller time state and TF buffer");

  if (tf_buffer_) {
    tf_buffer_->clear();
  }

  wait_obstacle_start_ = false;
  wait_obstacle_steady_start_time_ = std::chrono::steady_clock::now();
  clearDynamicObstacleState();
  wait_dynamic_scan_after_replan_ = false;
  has_odom_msg_ = false;
  has_scan_msg_ = false;
  last_odom_update_time_ = std::chrono::steady_clock::now();
  last_scan_update_time_ = std::chrono::steady_clock::now();
  has_location_ = false;
  initial_heading_aligned_ = false;
  last_near_point_index_ = 0;
  path_replan_ = false;
  transitionState(NavState::IDLE, "ROS时钟跳变,重置状态机");
  last_state_ = NavState::IDLE;
  wait_obstacle_reason_ = WaitObstacleReason::NONE;
}

/**
 * @brief 将激光雷达检测到的动态障碍物加入地图并生成动态障碍膨胀地图。
 *
 * @param[in,out] map 静态地图模板，动态障碍基于该地图叠加。
 * @param scan 激光雷达扫描数据。
 * @param min_range 动态障碍检测最小距离，单位 m。
 * @param max_range 动态障碍检测最大距离，单位 m。
 * @return 无。
 */
void ControllerNode::dynamic_obstacle_add_to_map(nav_msgs::msg::OccupancyGrid & map, const sensor_msgs::msg::LaserScan & scan, double min_range, double max_range)//动态障碍添加进static map
{
  if(false == has_map_)
  {
    return;
  }
  if(false == has_location_)
  {
    return;
  }
  if (!hasValidGridStorage(map) || !hasValidGridStorage(inflated_map_) ||
    inflated_map_.data.size() != map.data.size() ||
    static_distance_map_.size() != map.data.size())
  {
    RCLCPP_INFO(this->get_logger(), "dynamic obstacle map input is invalid");
    clearDynamicObstacleState();
    return;
  }

  // 机器人前方扇区内最近的动态障碍物距离，用于路径运动判断。
  min_front_sector_dynamic_obstacle_dist_ = std::numeric_limits<double>::infinity();
  // 机器人 360 度最近的动态障碍物距离，用于原地旋转判断。
  min_surrounding_dynamic_obstacle_dist_ = std::numeric_limits<double>::infinity();
  // 前方扇区内动态障碍物到前方路径的最近距离。
  min_front_dynamic_obstacle_path_dist_ = std::numeric_limits<double>::infinity();
  nav_msgs::msg::OccupancyGrid dynamic_obstacle_map = map;//制作动态障碍物栅格地图
  const int width = static_cast<int>(map.info.width);
  const int height = static_cast<int>(map.info.height);

  geometry_msgs::msg::PoseStamped obstacle_map;//障碍物在map坐标系中位置
  geometry_msgs::msg::PoseStamped obstacle_base_footprint;//障碍物在机器人坐标系中位置
  geometry_msgs::msg::TransformStamped t_map;
  geometry_msgs::msg::TransformStamped t_base_footprint;
  std::string transform_error;
  if (!transform_provider_->lookupTransform(
      "map", scan.header.frame_id, tf2::TimePointZero, t_map, transform_error))
  {
    RCLCPP_INFO(
      this->get_logger(), "Could not transform base_scan to map: %s", transform_error.c_str());
    clearDynamicObstacleState();
    return;
  }
  if (!IsCurrentData(t_map, dynamic_tf_timeout_, "map->base_scan TF")) {
    clearDynamicObstacleState();
    return;
  }
  if (!transform_provider_->lookupTransform(
      "base_footprint", scan.header.frame_id, tf2::TimePointZero, t_base_footprint,
      transform_error))
  {
    RCLCPP_INFO(
      this->get_logger(),
      "Could not transform base_scan to base_footprint: %s",
      transform_error.c_str());
    clearDynamicObstacleState();
    return;
  }

  for(size_t i=0; i<scan.ranges.size(); i++)//遍历激光雷达的扫描结果
  {
    if (!std::isfinite(scan.ranges[i])) {
      continue;//无效值丢弃
    }

    if((scan.ranges[i]<std::max(min_range,static_cast<double>(scan.range_min)))||
        (scan.ranges[i]>std::min(max_range,static_cast<double>(scan.range_max))))
    {
      continue;//只处理 min_range~max_range 范围内的有效激光点
    }

    const double scan_angle = scan.angle_min + scan.angle_increment*i;
    geometry_msgs::msg::PoseStamped obstacle_base_scan;
    obstacle_base_scan.header.frame_id = scan.header.frame_id;
    obstacle_base_scan.pose.position.x = scan.ranges[i]*std::cos(scan_angle);
    obstacle_base_scan.pose.position.y = scan.ranges[i]*std::sin(scan_angle);
    // Look up for the transformation between target_frame and turtle2 frames
    // and send velocity commands for turtle2 to reach target_frame

    tf2::doTransform(obstacle_base_scan, obstacle_map, t_map);//把障碍物转换到map坐标系下
    tf2::doTransform(
      obstacle_base_scan,
      obstacle_base_footprint,
      t_base_footprint);//把障碍物转换到机器人坐标系下

    int obstacle_grid_x = static_cast<int>(
        std::floor((obstacle_map.pose.position.x - map.info.origin.position.x) / map.info.resolution));
    int obstacle_grid_y = static_cast<int>(
        std::floor((obstacle_map.pose.position.y - map.info.origin.position.y) / map.info.resolution));

    //判断是否越界
    if((obstacle_grid_x<0)||(obstacle_grid_x>=width)
        ||(obstacle_grid_y<0)||(obstacle_grid_y>=height))
    {
      //RCLCPP_INFO(
      //this->get_logger(), "obstacle pose over map");
      continue;
    }

    int index = obstacle_grid_x + obstacle_grid_y * width;
    if (index < 0 || index >= static_cast<int>(inflated_map_.data.size())) {
      continue;
    }
    const size_t static_index = static_cast<size_t>(index);
    const int8_t static_value = map.data[static_index];
    bool near_static_obstacle = static_value > 50 || static_value == -1;

    // 原始地图没有直接命中时，容忍定位、激光测量和额外配置误差。
    if (!near_static_obstacle && static_index < static_distance_map_.size()) {
      const double static_filter_distance =
        std::max(0.0, dynamic_static_localization_tolerance_) +
        std::max(0.0, dynamic_static_laser_tolerance_) +
        std::max(0.0, dynamic_static_filter_margin_);
      const double static_distance = static_distance_map_[static_index] * map.info.resolution;
      near_static_obstacle =
        std::isfinite(static_distance) && static_distance <= static_filter_distance;
    }
    if (near_static_obstacle)//认为是静态障碍物
    {
      continue;//不用加入动态地图
    }
    dynamic_obstacle_map.data[index] = 100;//栅格设置为障碍物

    const double obstacle_base_x = obstacle_base_footprint.pose.position.x;
    const double obstacle_base_y = obstacle_base_footprint.pose.position.y;
    const double obstacle_base_angle = std::atan2(obstacle_base_y, obstacle_base_x);
    const double obstacle_base_distance = std::hypot(obstacle_base_x, obstacle_base_y);
    min_surrounding_dynamic_obstacle_dist_ =
      std::min(min_surrounding_dynamic_obstacle_dist_, obstacle_base_distance);

    // 判断是否在机器人前方角度区域，用于路径运动时的动态障碍停车判断。
    if (!isAngleInSector(
        obstacle_base_angle, obstacle_scan_angle_left_, obstacle_scan_angle_right_))
    {
      continue;
    }

    //判断这个障碍物点离路径的最短距离
    double dynamic_obstacle_path_dist = compute_dynamic_obstacle_path_dist(global_path_.poses,
                                      last_near_point_index_,
                                      obstacle_map.pose.position.x,
                                      obstacle_map.pose.position.y,
                                      dynamic_detect_range_);
    min_front_dynamic_obstacle_path_dist_ = std::min(
      min_front_dynamic_obstacle_path_dist_,
      dynamic_obstacle_path_dist);

    min_front_sector_dynamic_obstacle_dist_ =
      std::min(min_front_sector_dynamic_obstacle_dist_, obstacle_base_distance);
  }
  //重新计算膨胀地图
  dynamic_obstacle_map_ = robot_planner_controller::compute_inflated_map(
                            dynamic_obstacle_map, robot_radius_, safety_margin_, inflation_radius_, k_);
  has_dynamic_obstacle_observation_ = true;
  wait_dynamic_scan_after_replan_ = false;
  last_dynamic_obstacle_update_time_ = std::chrono::steady_clock::now();
  if (dynamic_obstacle_map_pub_) {
    dynamic_obstacle_map_pub_->publish(dynamic_obstacle_map_);
  }
}

/**
 * @brief 周期性状态机入口，根据当前 NavState 分发到对应处理函数。
 *
 * @param 无。
 * @return 无。
 */
void ControllerNode::timer_callback()
{
  const bool pose_valid = updateRobotPoseFromTf();
  expireDynamicObstacleIfStale();
  if (!isMotionDataFresh(pose_valid)) {
    publish_zero_cmd();
    return;
  }

  switch(state_)
  {
    case NavState::IDLE:
      handleIdle();
      break;

    case NavState::PLAN_PATH:
      handlePlan();
      break;

    case NavState::ALIGN_HEADING:
      handleAlign();
      break;

    case NavState::FOLLOW_PATH:
      handleFollow();
      break;

    case NavState::RECOVERY:
      handleRecovery();
      break;

    case NavState::WAIT_OBSTACLE:
      handleWaitObstacle();
      break;

    case NavState::RECOVERY_TO_PATH:
      handleRecoveryToPath();
      break;

    case NavState::REPLAN_PATH:
      handleReplanPath();
      break;

    default:
      break;
  }
}

/**
 * @brief 空闲状态处理，等待地图、定位和目标点就绪。
 *
 * @param 无。
 * @return 无。
 */
void ControllerNode::handleIdle()
{
  if(!has_map_)
  {
      RCLCPP_WARN(this->get_logger(), "Map not received yet");
      return;
  }
  if(!has_location_)
  {
      RCLCPP_WARN(this->get_logger(), "location not received yet");
      return;
  }
  if(has_goal_)
  {
      state_ = NavState::PLAN_PATH;
  }
}

/**
 * @brief 在指定规划地图上进行路径规划，并处理起终点合法性。
 *
 * @param planning_map 当前用于 A* 的规划地图，可以是静态膨胀地图或动态障碍膨胀地图。
 * @param[out] origin_path 输出原始 A* 路径。
 * @param[out] smooth_path 输出平滑后的跟踪路径。
 * @return PlanResult 规划结果：成功、输入非法或规划失败。
 */
ControllerNode::PlanResult ControllerNode::make_path_on_map(
  const nav_msgs::msg::OccupancyGrid & planning_map,
  nav_msgs::msg::Path & origin_path,
  nav_msgs::msg::Path & smooth_path)
{
  int width = planning_map.info.width;
  int height = planning_map.info.height;

  if (!hasValidGridStorage(planning_map))
  {
    RCLCPP_INFO(this->get_logger(), "planning map is invalid");
    return PlanResult::INVALID_INPUT;
  }

  //机器人位置转换为栅格坐标
  int robot_grid_x = static_cast<int>(
      std::floor((robot_x_ - planning_map.info.origin.position.x) / planning_map.info.resolution));
  int robot_grid_y = static_cast<int>(
      std::floor((robot_y_ - planning_map.info.origin.position.y) / planning_map.info.resolution));

  //终点转换为栅格坐标
  int goal_grid_x = static_cast<int>(
      std::floor((goal_x_ - planning_map.info.origin.position.x) / planning_map.info.resolution));
  int goal_grid_y = static_cast<int>(
      std::floor((goal_y_ - planning_map.info.origin.position.y) / planning_map.info.resolution));

  //判断是否越界
  if((robot_grid_x<0)||(robot_grid_x>=width)
      ||(robot_grid_y<0)||(robot_grid_y>=height))
  {
    RCLCPP_INFO(
    this->get_logger(), "Could not transform robot_pos to grid map");
    return PlanResult::INVALID_INPUT;
  }

  //判断是否越界
  if((goal_grid_x<0)||(goal_grid_x>=width)
      ||(goal_grid_y<0)||(goal_grid_y>=height))
  {
    RCLCPP_INFO(
    this->get_logger(), "Could not transform goal_pos to grid map");
    return PlanResult::INVALID_INPUT;
  }

  auto is_static_blocked = [](int8_t value) {
    return value > 50 || value == -1;
  };

  auto static_cell_value = [this](double x, double y, int8_t & value) {
    if (!hasValidGridStorage(map_))
    {
      return false;
    }

    const int static_width = static_cast<int>(map_.info.width);
    const int static_height = static_cast<int>(map_.info.height);
    const int static_grid_x = static_cast<int>(
      std::floor((x - map_.info.origin.position.x) / map_.info.resolution));
    const int static_grid_y = static_cast<int>(
      std::floor((y - map_.info.origin.position.y) / map_.info.resolution));

    if (static_grid_x < 0 || static_grid_x >= static_width ||
      static_grid_y < 0 || static_grid_y >= static_height)
    {
      return false;
    }

    value = map_.data[static_grid_y * static_width + static_grid_x];
    return true;
  };

  int8_t static_start_value = 0;
  if (static_cell_value(robot_x_, robot_y_, static_start_value) &&
    is_static_blocked(static_start_value))
  {
    // 起点真的落在原始静态障碍或未知区时，不尝试移动起点，避免从墙体内部规划。
    RCLCPP_INFO(
      this->get_logger(),
      "A*起点落在原始静态障碍或未知栅格(value=%d),放弃规划",
      static_cast<int>(static_start_value));
    return PlanResult::INVALID_INPUT;
  }

  if (planner_.a_star_algorithm(
      planning_map,
      sampling_distance_,
      AStarPlanner::GridCell{robot_grid_x, robot_grid_y},
      AStarPlanner::GridCell{goal_grid_x, goal_grid_y},
      origin_path,
      smooth_path))
  {
    return PlanResult::SUCCESS;
  }

  return PlanResult::FAILED;
}

/**
 * @brief 接收一条规划成功的路径，发布路径并重置跟踪相关状态。
 *
 * @param[in,out] origin_path 原始 A* 路径，函数内会更新时间戳并发布。
 * @param[in,out] smooth_path 平滑路径，函数内会更新时间戳并设置为全局跟踪路径。
 * @return 无。
 */
void ControllerNode::accept_planned_path(
  nav_msgs::msg::Path & origin_path,
  nav_msgs::msg::Path & smooth_path)
{
  origin_path.header.stamp = this->now();
  if (global_path_pub_) {
    global_path_pub_->publish(origin_path);
  }
  path_maker_pub(origin_path, "global_path");

  smooth_path.header.stamp = this->now();
  if (global_path_smooth_pub_) {
    global_path_smooth_pub_->publish(smooth_path);
  }
  path_maker_pub(smooth_path, "global_path_smooth");

  global_path_ = smooth_path;
  last_near_point_index_ = 0;
  initial_heading_aligned_ = false;
  wait_obstacle_start_ = false;
  wait_obstacle_reason_ = WaitObstacleReason::NONE;

  curvatures_ = compute_path_curvatures(global_path_.poses);//计算路径点曲率

  if (smooth_path.poses.size() < 2) {
    publish_zero_cmd();
    has_goal_ = false;
    state_ = NavState::IDLE;
    return;
  }
  state_ = NavState::ALIGN_HEADING;
}

/**
 * @brief 普通全局规划状态处理，使用静态膨胀地图规划路径。
 *
 * @param 无。
 * @return 无。
 */
void ControllerNode::handlePlan()
{
  nav_msgs::msg::Path origin_path,smooth_path;
  PlanResult result = make_path_on_map(inflated_map_, origin_path, smooth_path);

  if (result == PlanResult::SUCCESS) {
    accept_planned_path(origin_path, smooth_path);
    path_replan_ = false;
    return;
  }

  if (result == PlanResult::FAILED) {
    RCLCPP_INFO(
      this->get_logger(), "Path planning failed");
    has_goal_ = false;
    state_ = NavState::IDLE;
    return;
  }

  if (result == PlanResult::INVALID_INPUT) {
    RCLCPP_INFO(
      this->get_logger(), "Path planning input invalid");
    publish_zero_cmd();
    has_goal_ = false;
    state_ = NavState::IDLE;
  }
}

/**
 * @brief 初始航向对齐状态处理，使机器人朝向路径起始方向。
 *
 * @param 无。
 * @return 无。
 */
void ControllerNode::handleAlign()
{
  if (global_path_.poses.size() < 2) {
    publish_zero_cmd();
    return;
  }

  if (wait_dynamic_scan_after_replan_) {
    RCLCPP_INFO_THROTTLE(
      this->get_logger(),
      *this->get_clock(),
      1000,
      "[%s] 等待重规划后的下一帧scan确认动态障碍,发布零速",
      navStateName(state_));
    publish_zero_cmd();
    return;
  }

  // 原地旋转可能扫到侧后方障碍，因此 ALIGN_HEADING 使用 360 度静态硬停车检查。
  const auto static_stop_result = checkStaticObstacle(static_stop_margin_);
  if(false == static_stop_result.is_safe)//有硬碰撞风险
  {
    logStaticObstacleResult(static_stop_result, static_stop_margin_, "原地对齐硬停车,发布零速");
    wait_obstacle_start_ = false;
    wait_obstacle_reason_ = WaitObstacleReason::NONE;
    state_ = NavState::RECOVERY;
    publish_zero_cmd();
    return;
  }

  const double dynamic_rotation_stop_margin = robot_radius_ + safety_margin_;
  if (min_surrounding_dynamic_obstacle_dist_ < dynamic_rotation_stop_margin) {
    last_state_ = NavState::ALIGN_HEADING;
    wait_obstacle_reason_ = WaitObstacleReason::DYNAMIC_ROTATION_COLLISION;
    transitionState(NavState::WAIT_OBSTACLE, "原地对齐时360度动态障碍距离过近");
    publish_zero_cmd();
    return;
  }

  double look_ahead_x = 0.0;
  double look_ahead_y = 0.0;
  if (find_look_ahead_point_trans_robot_axixs(look_ahead_x, look_ahead_y))
  {
    const double yaw_error = std::atan2(look_ahead_y, look_ahead_x);
    if (shouldRotateToPath(look_ahead_x, look_ahead_y)) {
      geometry_msgs::msg::Twist cmd = rotateToHeading(yaw_error, 0.3);
      if (cmd_vel_pub_) {
        cmd_vel_pub_->publish(cmd);
      }
      publish_veloctiy_value_marker(cmd);
      return;
    }

    // 航向误差进入阈值后再开始路径跟踪，避免起步时横向误差过大。
    initial_heading_aligned_ = true;
    state_ = NavState::FOLLOW_PATH;
  } else {
    publish_zero_cmd();
  }
}

/**
 * @brief 正常路径跟踪状态处理，包含静态/动态障碍检查和速度计算。
 *
 * @param 无。
 * @return 无。
 */
void ControllerNode::handleFollow()
{
  if (wait_dynamic_scan_after_replan_) {
    RCLCPP_INFO_THROTTLE(
      this->get_logger(),
      *this->get_clock(),
      1000,
      "[%s] 等待重规划后的下一帧scan确认动态障碍,发布零速",
      navStateName(state_));
    publish_zero_cmd();
    return;
  }

  horizon_error_ = compute_lateral_error(
    global_path_.poses,
    robot_x_,
    robot_y_,
    last_near_point_index_,
    std::max(2.0, 4.0 * base_ld_),
    path_relocalize_distance_);

  double dist_to_goal = std::hypot(
                                  robot_x_ - goal_x_,
                                  robot_y_ - goal_y_);

  //计算终点停车
  if (dist_to_goal < xy_goal_tolerance_) {
    has_goal_ = false;
    transitionState(NavState::IDLE, "到达终点");
    publish_zero_cmd();
    RCLCPP_INFO(
      this->get_logger(),
      "[%s] 到达终点,终点距离 %.2f<%.2f,进入IDLE状态",
      navStateName(state_),
      dist_to_goal,
      xy_goal_tolerance_);
    return;
  }

  // FOLLOW_PATH 只对机器人前方静态障碍做硬停车，侧向过近交给软安全和纠偏处理。
  const auto static_stop_result = checkStaticForwardObstacle(static_stop_margin_);
  if(false == static_stop_result.is_safe)
  {
    logStaticObstacleResult(static_stop_result, static_stop_margin_, "前方硬停车,发布零速");
    wait_obstacle_start_ = false;
    wait_obstacle_reason_ = WaitObstacleReason::NONE;
    transitionState(NavState::RECOVERY, "前方静态障碍进入硬停车范围");
    publish_zero_cmd();
    return;
  }

  // 360 度软安全距离用于发现机器人整体离墙过近，并切入回路径纠偏状态。
  const auto static_soft_result = checkStaticObstacle(static_collision_margin_);
  if(false == static_soft_result.is_safe)
  {
    transitionState(
      NavState::RECOVERY_TO_PATH,
      "机器人进入360度静态障碍软碰撞预警范围");
    publish_zero_cmd();
    return;
  }

  const double dynamic_hard_stop_margin = robot_radius_ + safety_margin_;
  if (min_surrounding_dynamic_obstacle_dist_ < dynamic_hard_stop_margin) {
    last_state_ = NavState::FOLLOW_PATH;
    wait_obstacle_reason_ = WaitObstacleReason::DYNAMIC_SURROUNDING_PROXIMITY;
    transitionState(
      NavState::WAIT_OBSTACLE,
      "360度动态障碍进入机器人外切圆硬安全范围");
    publish_zero_cmd();
    return;
  }

  if (handleDynamicObstacleForPathMotion(NavState::FOLLOW_PATH)) {
    return;
  }

  compute_velocity_cmd();//计算速度控制命令
}

/**
 * @brief 普通恢复状态处理，目前保留为状态入口。
 *
 * @param 无。
 * @return 无。
 */
void ControllerNode::handleRecovery()
{
}

/**
 * @brief 动态障碍等待状态处理，根据等待原因决定退出或重规划。
 *
 * @param 无。
 * @return 无。
 */
void ControllerNode::handleWaitObstacle()
{
  publish_zero_cmd();

  if (wait_obstacle_reason_ == WaitObstacleReason::DYNAMIC_SURROUNDING_PROXIMITY) {
    const double dynamic_hard_stop_margin = robot_radius_ + safety_margin_;
    if (min_surrounding_dynamic_obstacle_dist_ >= dynamic_hard_stop_margin) {
      wait_obstacle_start_ = false;
      wait_obstacle_reason_ = WaitObstacleReason::NONE;
      transitionState(last_state_, "360度动态障碍已离开机器人外切圆硬安全范围");
    }
    return;
  }

  if (wait_obstacle_reason_ == WaitObstacleReason::DYNAMIC_ROTATION_COLLISION) {
    const double dynamic_rotation_stop_margin = robot_radius_ + safety_margin_;
    if (min_surrounding_dynamic_obstacle_dist_ >= dynamic_rotation_stop_margin) {
      wait_obstacle_start_ = false;
      wait_obstacle_reason_ = WaitObstacleReason::NONE;
      transitionState(last_state_, "影响原地旋转的动态障碍已离开硬安全范围");
    }
    return;
  }

  if (wait_obstacle_reason_ == WaitObstacleReason::DYNAMIC_PROXIMITY) {
    const double dynamic_hard_stop_margin = robot_radius_ + safety_margin_;
    if (min_front_sector_dynamic_obstacle_dist_ >= dynamic_hard_stop_margin) {
      wait_obstacle_start_ = false;
      wait_obstacle_reason_ = WaitObstacleReason::NONE;
      transitionState(last_state_, "动态障碍已离开机器人外切圆硬安全范围");
      return;
    }

    if (std::fabs(min_front_dynamic_obstacle_path_dist_) > dynamic_path_clearance_) {
      // 仅因距离车体过近而等待时不启动超时重规划，等待动态障碍离开。
      wait_obstacle_start_ = false;
      return;
    }

    wait_obstacle_reason_ = WaitObstacleReason::DYNAMIC_PATH_BLOCKED;
    wait_obstacle_start_ = false;
    RCLCPP_INFO(
      this->get_logger(),
      "WAIT_OBSTACLE原因变更:动态障碍由距离过近变为阻塞前方路径");
  }

  if (wait_obstacle_reason_ != WaitObstacleReason::DYNAMIC_PATH_BLOCKED) {
    return;
  }

  if (min_front_sector_dynamic_obstacle_dist_ >= dynamic_collision_margin_) {
    wait_obstacle_start_ = false;
    wait_obstacle_reason_ = WaitObstacleReason::NONE;
    transitionState(last_state_, "前方动态障碍已离开预警范围");
    return;
  }

  if (std::fabs(min_front_dynamic_obstacle_path_dist_) > dynamic_path_clearance_) {
    // 障碍离开路径但仍靠近机器人后，改为纯等待，不再执行超时重规划。
    wait_obstacle_start_ = false;
    wait_obstacle_reason_ = WaitObstacleReason::DYNAMIC_PROXIMITY;
    RCLCPP_INFO(
      this->get_logger(),
      "WAIT_OBSTACLE原因变更:动态障碍已离开路径但仍位于外切圆硬安全范围内");
    return;
  }

  // 动态障碍等待第一次进入时记录开始时间，超过阈值后尝试使用动态障碍地图重规划。
  const auto steady_now = std::chrono::steady_clock::now();
  if(false == wait_obstacle_start_)
  {
    wait_obstacle_steady_start_time_ = steady_now;
  }
  wait_obstacle_start_ = true;
  if (std::chrono::duration<double>(
      steady_now - wait_obstacle_steady_start_time_).count() > 10.0)
  {
    // 已经过了10秒
    wait_obstacle_start_ = false;
    wait_obstacle_reason_ = WaitObstacleReason::DYNAMIC_PATH_BLOCKED;
    transitionState(NavState::REPLAN_PATH, "前方动态障碍阻塞路径超过10秒");
    initial_heading_aligned_ = false;
    return;
  }
}

/**
 * @brief 回到路径状态处理，用小速度和角速度把机器人从横向偏差中拉回路径。
 *
 * @param 无。
 * @return 无。
 */
void ControllerNode::handleRecoveryToPath()
{
  if (wait_dynamic_scan_after_replan_) {
    RCLCPP_INFO_THROTTLE(
      this->get_logger(),
      *this->get_clock(),
      1000,
      "[%s] 等待重规划后的下一帧scan确认动态障碍,发布零速",
      navStateName(state_));
    publish_zero_cmd();
    return;
  }

  horizon_error_ = compute_lateral_error(
    global_path_.poses,
    robot_x_,
    robot_y_,
    last_near_point_index_,
    std::max(2.0, 4.0 * base_ld_),
    path_relocalize_distance_);

  double dist_to_goal = std::hypot(
                                  robot_x_ - goal_x_,
                                  robot_y_ - goal_y_);

  //计算终点停车
  if (dist_to_goal < xy_goal_tolerance_) {
    has_goal_ = false;
    transitionState(NavState::IDLE, "到达终点");
    publish_zero_cmd();
    RCLCPP_INFO(
      this->get_logger(),
      "[%s] 到达终点,终点距离 %.2f<%.2f,进入IDLE状态",
      navStateName(state_),
      dist_to_goal,
      xy_goal_tolerance_);
    return;
  }

  // RECOVERY_TO_PATH 前进纠偏时也只用前方硬停车，避免侧向窄通道频繁误停。
  const auto static_stop_result = checkStaticForwardObstacle(static_stop_margin_);
  if(false == static_stop_result.is_safe)
  {
    wait_obstacle_start_ = false;
    wait_obstacle_reason_ = WaitObstacleReason::NONE;
    transitionState(NavState::RECOVERY, "前方静态障碍进入硬停车范围");
    publish_zero_cmd();
    return;
  }

  const auto static_soft_result = checkStaticObstacle(static_collision_margin_);
  const bool static_soft_safe = static_soft_result.is_safe;

  double look_ahead_x=0,look_ahead_y=0;
  if(true == find_look_ahead_point_trans_robot_axixs(look_ahead_x, look_ahead_y))//寻找前视点并转换到机器人坐标系下
  {
    double yaw_error = std::atan2(look_ahead_y, look_ahead_x);
    const bool heading_ready =
      std::fabs(yaw_error) <= yaw_align_threshold_ && look_ahead_x > 0.0;
    // 只有静态软安全、横向误差和朝向都恢复后，才重新进入 FOLLOW_PATH。
    if(static_soft_safe && max_horizon_error_ >= std::fabs(horizon_error_) && heading_ready)
    {
      if (handleDynamicObstacleForPathMotion(NavState::RECOVERY_TO_PATH)) {
        return;
      }
      transitionState(
        NavState::FOLLOW_PATH,
        "静态软安全距离、横向误差和航向均已恢复");
      return;
    }
    geometry_msgs::msg::Twist cmd = rotateToHeading(yaw_error, 0.6);
    const bool rotate_in_place =
      shouldRotateToPath(look_ahead_x, look_ahead_y) || look_ahead_x <= 0.0;
    // 偏航误差过大时先原地调整方向，避免横向偏差恢复时固定向前顶到墙体。
    if (rotate_in_place) {
      const auto rotate_stop_result = checkStaticObstacle(static_stop_margin_);
      if(false == rotate_stop_result.is_safe)
      {
        wait_obstacle_start_ = false;
        wait_obstacle_reason_ = WaitObstacleReason::NONE;
        transitionState(NavState::RECOVERY, "原地转向时静态障碍进入硬停车范围");
        publish_zero_cmd();
        return;
      }
      const double dynamic_rotation_stop_margin = robot_radius_ + safety_margin_;
      if (min_surrounding_dynamic_obstacle_dist_ < dynamic_rotation_stop_margin) {
        last_state_ = NavState::RECOVERY_TO_PATH;
        wait_obstacle_reason_ = WaitObstacleReason::DYNAMIC_ROTATION_COLLISION;
        transitionState(
          NavState::WAIT_OBSTACLE,
          "RECOVERY_TO_PATH原地转向时360度动态障碍距离过近");
        publish_zero_cmd();
        return;
      }
      cmd.linear.x = 0.0;
    } else {
      if (handleDynamicObstacleForPathMotion(NavState::RECOVERY_TO_PATH)) {
        return;
      }
      cmd.linear.x = 0.03;
    }
    if (cmd_vel_pub_) {
      cmd_vel_pub_->publish(cmd);
    }
    publish_veloctiy_value_marker(cmd);
  }
  else {
    publish_zero_cmd();
  }
}

/**
 * @brief 动态障碍重规划状态处理，使用动态障碍膨胀地图重新规划路径。
 *
 * @param 无。
 * @return 无。
 */
void ControllerNode::handleReplanPath()
{
  if (!hasValidGridStorage(dynamic_obstacle_map_)) {
    wait_obstacle_reason_ = WaitObstacleReason::DYNAMIC_PATH_BLOCKED;
    transitionState(NavState::WAIT_OBSTACLE, "动态重规划地图无效,返回等待动态障碍");
    return;
  }

  nav_msgs::msg::Path origin_path, smooth_path;
  PlanResult result = make_path_on_map(dynamic_obstacle_map_, origin_path, smooth_path);

  if (result == PlanResult::INVALID_INPUT) {
    // 动态地图还不可用于规划时回到等待，等待下一帧激光更新地图。
    wait_obstacle_reason_ = WaitObstacleReason::DYNAMIC_PATH_BLOCKED;
    transitionState(NavState::WAIT_OBSTACLE, "动态重规划输入无效,返回等待动态障碍");
    return;
  }

  if (result == PlanResult::SUCCESS) {
    // 重规划成功后先等待下一帧 scan 确认动态障碍状态，避免把旧障碍直接当成消失。
    accept_planned_path(origin_path, smooth_path);
    path_replan_ = true;
    wait_dynamic_scan_after_replan_ = true;
    return;
  }

  wait_obstacle_reason_ = WaitObstacleReason::DYNAMIC_PATH_BLOCKED;
  transitionState(NavState::WAIT_OBSTACLE, "动态重规划失败,返回等待动态障碍");
}

/**
 * @brief 静态地图回调，保存原始地图、更新静态距离地图和静态膨胀地图。
 *
 * @param msg 接收到的 OccupancyGrid 静态地图。
 * @return 无。
 */
void ControllerNode::map_callback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
  map_ = *msg;

  // 距离地图用于快速计算机器人中心到最近静态障碍物的真实距离。
  static_distance_map_ = compute_distance_map_to_obstacle(map_);
  inflated_map_ = robot_planner_controller::compute_inflated_map(
    map_, robot_radius_, safety_margin_, inflation_radius_, k_);
  if (inflated_map_pub_) {
    inflated_map_pub_->publish(inflated_map_);
  }

  has_map_ = true;
}

/**
 * @brief 激光雷达回调，更新动态障碍地图和最近动态障碍距离。
 *
 * @param msg 接收到的 LaserScan 数据。
 * @return 无。
 */
void ControllerNode::laser_scan_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
  has_scan_msg_ = true;
  last_scan_update_time_ = std::chrono::steady_clock::now();
  dynamic_obstacle_add_to_map(map_, *msg,
    min_dynamic_scan_dist_, max_dynamic_scan_dist_);
}

/**
 * @brief 目标点回调，记录目标点并切换到规划状态。
 *
 * @param msg RViz 或其他节点发布的目标点。
 * @return 无。
 */
void ControllerNode::goal_pos_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  goal_x_ = msg->pose.position.x;
  goal_y_ = msg->pose.position.y;
  has_goal_ = true;
  path_replan_ = false;
  wait_dynamic_scan_after_replan_ = false;

  if(!has_map_)
  {
      RCLCPP_WARN(this->get_logger(), "Map not received yet");
      return;
  }
  if(!has_location_)
  {
      RCLCPP_WARN(this->get_logger(), "location not received yet");
      return;
  }

  last_near_point_index_ = 0;//上次全局路径上离机器人最近的点序号
  transitionState(NavState::PLAN_PATH, "收到新的导航目标");
  publish_zero_cmd();
}

/**
 * @brief 里程计回调，只保存 odom 消息中的速度等信息。
 *
 * @param msg 接收到的 odom 消息。
 * @return 无。
 */
void ControllerNode::robot_odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  has_odom_msg_ = true;
  last_odom_update_time_ = std::chrono::steady_clock::now();
  robot_pos_ = *msg;//机器人位姿信息
}

/**
 * @brief 检查运动依赖的 odom、scan、TF 和动态障碍观测是否都有效。
 *
 * @param pose_valid 本周期 TF 更新机器人位姿是否成功。
 * @return bool 全部数据新鲜可用返回 true，否则返回 false。
 */
bool ControllerNode::isMotionDataFresh(bool pose_valid)
{
  const auto steady_now = std::chrono::steady_clock::now();
  auto check_topic_fresh = [&](
      bool has_msg,
      const std::chrono::steady_clock::time_point & last_time,
      double timeout,
      const char * topic_name) {
      if (timeout <= 0.0) {
        return true;
      }
      if (!has_msg) {
        RCLCPP_WARN_THROTTLE(
          this->get_logger(),
          *this->get_clock(),
          1000,
          "%s has never been received, device fault, publish zero cmd",
          topic_name);
        return false;
      }

      const double age = std::chrono::duration<double>(steady_now - last_time).count();
      if (age > timeout) {
        RCLCPP_WARN_THROTTLE(
          this->get_logger(),
          *this->get_clock(),
          1000,
          "%s timeout %.3fs > %.3fs, device fault, publish zero cmd",
          topic_name,
          age,
          timeout);
        return false;
      }
      return true;
    };

  if (!check_topic_fresh(has_odom_msg_, last_odom_update_time_, odom_timeout_, "/odom")) {
    return false;
  }

  if (!check_topic_fresh(has_scan_msg_, last_scan_update_time_, scan_timeout_, "/scan")) {
    return false;
  }

  if (!pose_valid) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(),
      *this->get_clock(),
      1000,
      "location TF not valid, device fault, publish zero cmd");
    return false;
  }

  if (!has_dynamic_obstacle_observation_) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(),
      *this->get_clock(),
      1000,
      "dynamic obstacle observation not valid, device fault, publish zero cmd");
    return false;
  }

  return true;
}

/**
 * @brief 通过 TF 更新机器人在 map 坐标系下的位置和航向。
 *
 * @param 无。
 * @return bool 成功获取 map->base_footprint 时返回 true，否则返回 false。
 */
bool ControllerNode::updateRobotPoseFromTf()
{
  geometry_msgs::msg::TransformStamped t;
  std::string transform_error;
  if (transform_provider_->lookupTransform(
      "map", "base_footprint", tf2::TimePointZero, t, transform_error))
  {
    if (!IsCurrentData(t, dynamic_tf_timeout_, "map->base_footprint TF")) {
      has_location_ = false;
      return false;
    }

    // 控制和碰撞检查统一使用 map 坐标系下的机器人位姿。
    robot_x_ = t.transform.translation.x;//map坐标系下机器人位置
    robot_y_ = t.transform.translation.y;
    robot_yaw_ = tf2::getYaw(t.transform.rotation);
    has_location_ = true;
    return true;
  }

  has_location_ = false;
  RCLCPP_INFO_THROTTLE(
    this->get_logger(),
    *this->get_clock(),
    1000,
    "Could not transform base_footprint to map: %s",
    transform_error.c_str());
  return false;
}

/**
 * @brief 判断动态数据时间戳是否接近当前 ROS 时间。
 *
 * @param transform 已查询到的动态 TF。
 * @param timeout 允许的最大时间差，单位 s。
 * @param data_name 日志中显示的数据名称。
 * @return bool 时间戳有效且未超时时返回 true，否则返回 false。
 */
bool ControllerNode::IsCurrentData(
  const geometry_msgs::msg::TransformStamped & transform,
  double timeout,
  const char * data_name)
{
  if (timeout <= 0.0) {
    return true;
  }

  const rclcpp::Time now = this->now();
  const rclcpp::Time stamp_time(transform.header.stamp, now.get_clock_type());
  if (stamp_time.nanoseconds() == 0) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(),
      *this->get_clock(),
      1000,
      "%s stamp is zero, treat as stale dynamic data",
      data_name);
    return false;
  }

  const double age = (now - stamp_time).seconds();
  const double abs_age = std::fabs(age);
  if (!std::isfinite(age) || abs_age > timeout) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(),
      *this->get_clock(),
      1000,
      "%s is stale, age %.3fs, allowed time difference %.3fs",
      data_name,
      age,
      timeout);
    return false;
  }

  return true;
}

/**
 * @brief 将路径点发布为 RViz 中可见的球形 marker 列表。
 *
 * @param path 待显示的路径。
 * @param str 路径类型，"global_path" 发布红色原始路径，否则发布蓝色平滑路径。
 * @return 无。
 */
void ControllerNode::path_maker_pub(nav_msgs::msg::Path path, std::string str)//发布路径点
{
  visualization_msgs::msg::Marker marker;
  marker.header.frame_id = "map";
  marker.header.stamp = this->now();

  marker.id = 0;
  marker.type = visualization_msgs::msg::Marker::SPHERE_LIST;
  marker.action = visualization_msgs::msg::Marker::ADD;

  marker.pose.orientation.w = 1.0;

  marker.scale.x = 0.08;
  marker.scale.y = 0.08;
  marker.scale.z = 0.08;

  marker.color.a = 1.0;

  marker.points.clear();

  for (const auto & pose_stamped : path.poses) {
    geometry_msgs::msg::Point p;
    p.x = pose_stamped.pose.position.x;
    p.y = pose_stamped.pose.position.y;
    p.z = 0.05;
    marker.points.push_back(p);
  }
  if("global_path" == str)
  {
    marker.ns = "global_path_points";
    marker.color.r = 1.0;
    marker.color.g = 0.0;
    marker.color.b = 0.0;
    if (global_path_marker_pub_) {
      global_path_marker_pub_->publish(marker);
    }
  }
  else
  {
    marker.ns = "global_path_smooth_points";
    marker.color.r = 0.0;
    marker.color.g = 0.0;
    marker.color.b = 1.0;
    if (global_path_smooth_marker_pub_) {
      global_path_smooth_marker_pub_->publish(marker);
    }
  }
}

/**
 * @brief 发布零速度指令，并同步更新速度/状态调试 marker。
 *
 * @param 无。
 * @return 无。
 */
void ControllerNode::publish_zero_cmd()//发布零速
{
  geometry_msgs::msg::Twist cmd{};
  if (cmd_vel_pub_) {
    cmd_vel_pub_->publish(cmd);
  }
  publish_veloctiy_value_marker(cmd);
}

/**
 * @brief 从固定 yaml 文件读取预设路径，并更新全局路径和目标点。
 *
 * @param 无。
 * @return 无。
 */
void ControllerNode::ReadPathFile()//读取路径文件
{
  if (path_file_.empty()) {
    RCLCPP_WARN(this->get_logger(), "controller.path_file is empty, skip reading path file");
    return;
  }

  YAML::Node pathFile;
  try {
    pathFile = YAML::LoadFile(path_file_);
  } catch (const YAML::Exception & e) {
    RCLCPP_WARN(this->get_logger(), "Failed to read path file %s: %s", path_file_.c_str(), e.what());
    return;
  }

  if (!pathFile["path"] || !pathFile["path"].IsSequence()) {
    RCLCPP_WARN(this->get_logger(), "Path file %s has no valid path sequence", path_file_.c_str());
    return;
  }

  global_path_.header.stamp = this->now();
  global_path_.header.frame_id = "map";
  global_path_.poses.clear();

  geometry_msgs::msg::PoseStamped pathPoint;
  for(const auto & point : pathFile["path"])
  {
    if (!point["x"] || !point["y"]) {
      RCLCPP_WARN(this->get_logger(), "Skip invalid path point in %s", path_file_.c_str());
      continue;
    }
    pathPoint.pose.position.x = point["x"].as<double>();
    pathPoint.pose.position.y = point["y"].as<double>();
    global_path_.poses.push_back(pathPoint);
  }

  if (global_path_.poses.empty()) {
    RCLCPP_WARN(this->get_logger(), "Path file %s contains no usable path point", path_file_.c_str());
    return;
  }

  const auto & goal_pose = global_path_.poses.back();
  goal_x_ = goal_pose.pose.position.x;
  goal_y_ = goal_pose.pose.position.y;
  curvatures_ = compute_path_curvatures(global_path_.poses);
}

/**
 * @brief 根据当前路径、前视点、曲率和横向误差计算速度控制指令。
 *
 * @param 无。
 * @return 无。
 */
void ControllerNode::compute_velocity_cmd()//计算速度控制命令
{
  if (global_path_.poses.size() < 2) {
    publish_zero_cmd();
    return;
  }

  double dist_to_goal = std::hypot(
                                  robot_x_ - goal_x_,
                                  robot_y_ - goal_y_);

  double v = apply_goal_slowdown(
    dist_to_goal, slow_down_distance_, min_linear_speed_, max_linear_speed_);

  if(max_horizon_error_ < std::fabs(horizon_error_))//横向偏差过大
  {
    transitionState(NavState::RECOVERY_TO_PATH, "路径横向偏差超过允许阈值");
    publish_zero_cmd();
    return;
  }

  geometry_msgs::msg::Twist cmd;
  double look_ahead_pos_x = 0;
  double look_ahead_pos_y = 0;
  if(true == find_look_ahead_point_trans_robot_axixs(look_ahead_pos_x, look_ahead_pos_y))
  {
    const double yaw_error = std::atan2(look_ahead_pos_y, look_ahead_pos_x);
    if (shouldRotateToPath(look_ahead_pos_x, look_ahead_pos_y)) {
      RCLCPP_INFO_THROTTLE(
        this->get_logger(),
        *this->get_clock(),
        1000,
        "[%s] 前视点航向误差 %.2f>%.2f,原地旋转对齐",
        navStateName(state_),
        std::fabs(yaw_error),
        yaw_align_threshold_);
      cmd = rotateToHeading(yaw_error, 0.3);
      if (cmd_vel_pub_) {
        cmd_vel_pub_->publish(cmd);
      }
      publish_veloctiy_value_marker(cmd);
      return;
    }

    if ((last_near_point_index_ >= 0) &&
      (last_near_point_index_ < static_cast<int>(global_path_.poses.size())) &&
      (last_near_point_index_ < static_cast<int>(curvatures_.size())))
    {
      // 弯道处按当前最近路径点曲率降低线速度，减少窄通道转弯外飘。
      v = apply_curvature_speed_limit(
        v, max_linear_speed_, gain_, curvatures_[last_near_point_index_]);
    }

    cmd = compute_pure_pursuit_twist(look_ahead_pos_x, look_ahead_pos_y, v, 0.3);
  }
  else
  {
    publish_zero_cmd();
    return;
  }

  if (cmd_vel_pub_) {
    cmd_vel_pub_->publish(cmd);
  }
  publish_veloctiy_value_marker(cmd);
}

/**
 * @brief 判断机器人是否需要先原地旋转对齐前视点方向。
 *
 * @param look_ahead_x base_footprint 坐标系下前视点 x 坐标。
 * @param look_ahead_y base_footprint 坐标系下前视点 y 坐标。
 * @return true 表示航向误差超过阈值，需要先原地旋转；false 表示可以直接跟踪路径。
 */
bool ControllerNode::shouldRotateToPath(double look_ahead_x, double look_ahead_y) const
{
  const double heading_error = std::atan2(look_ahead_y, look_ahead_x);
  return std::fabs(heading_error) > yaw_align_threshold_;
}

/**
 * @brief 根据航向误差生成原地旋转速度。
 *
 * @param heading_error 机器人当前朝向到目标方向的角度误差，单位 rad。
 * @param max_angular_speed 原地旋转最大角速度，单位 rad/s。
 * @return geometry_msgs::msg::Twist 线速度为 0 的旋转速度指令。
 */
geometry_msgs::msg::Twist ControllerNode::rotateToHeading(
  double heading_error,
  double max_angular_speed) const
{
  geometry_msgs::msg::Twist cmd;
  cmd.linear.x = 0.0;
  cmd.angular.z = std::clamp(k_yaw_ * heading_error, -max_angular_speed, max_angular_speed);
  return cmd;
}

/**
 * @brief 做 360 度静态障碍距离检查。
 *
 * @param static_margin 静态障碍安全距离阈值，单位 m。
 * @return CollisionCheckResult 静态障碍检查结果。
 */
CollisionCheckResult ControllerNode::checkStaticObstacle(double static_margin)
{
  return check_collision(
    inflated_map_,
    static_distance_map_,
    robot_x_,
    robot_y_,
    static_margin,
    dynamic_collision_margin_,
    min_front_sector_dynamic_obstacle_dist_);
}

/**
 * @brief 只检查机器人前方扇区内是否存在静态硬停车障碍。
 *
 * @param static_margin 前方静态障碍停车距离阈值，单位 m。
 * @return CollisionCheckResult 前方静态障碍检查结果。
 */
CollisionCheckResult ControllerNode::checkStaticForwardObstacle(double static_margin)
{
  CollisionCheckResult result;

  if (!hasValidGridStorage(map_))
  {
    result.message = "map_为空或分辨率非法,发布零速";
    return result;
  }

  const int width = static_cast<int>(map_.info.width);
  const int height = static_cast<int>(map_.info.height);
  const double resolution = map_.info.resolution;

  const int robot_grid_x = static_cast<int>(
    std::floor((robot_x_ - map_.info.origin.position.x) / resolution));
  const int robot_grid_y = static_cast<int>(
    std::floor((robot_y_ - map_.info.origin.position.y) / resolution));

  if (robot_grid_x < 0 || robot_grid_x >= width || robot_grid_y < 0 || robot_grid_y >= height) {
    result.message = "机器人位置转换为栅格坐标越界，发布零速";
    return result;
  }

  const int search_cells = static_cast<int>(std::ceil(static_margin / resolution)) + 1;
  const double cos_yaw = std::cos(robot_yaw_);
  const double sin_yaw = std::sin(robot_yaw_);
  double min_forward_static_distance = std::numeric_limits<double>::infinity();

  // 只遍历机器人周围 static_margin 半径内的地图栅格，降低每周期检查开销。
  for (int gy = robot_grid_y - search_cells; gy <= robot_grid_y + search_cells; ++gy) {
    if (gy < 0 || gy >= height) {
      continue;
    }
    for (int gx = robot_grid_x - search_cells; gx <= robot_grid_x + search_cells; ++gx) {
      if (gx < 0 || gx >= width) {
        continue;
      }

      const int index = gy * width + gx;
      if (map_.data[index] != -1 && map_.data[index] <= 50) {
        continue;
      }

      double nearest_x = 0.0;
      double nearest_y = 0.0;
      const double rect_distance = pointToGridCellRectDistance(
        map_, gx, gy, robot_x_, robot_y_, nearest_x, nearest_y);
      if (rect_distance > static_margin) {
        continue;
      }
      if (rect_distance <= 1e-9) {
        min_forward_static_distance = 0.0;
        continue;
      }

      const double dx = nearest_x - robot_x_;
      const double dy = nearest_y - robot_y_;
      const double forward = cos_yaw * dx + sin_yaw * dy;
      const double lateral = -sin_yaw * dx + cos_yaw * dy;

      // forward<=0 表示障碍物在机器人后方，不属于前方硬停车范围。
      if (forward <= 0.0) {
        continue;
      }

      const double angle = std::atan2(std::fabs(lateral), forward);
      // 通过角度阈值把侧面墙体排除在前方硬停车之外。
      if (angle > static_stop_forward_angle_) {
        continue;
      }

      min_forward_static_distance = std::min(min_forward_static_distance, rect_distance);
    }
  }

  if (std::isfinite(min_forward_static_distance)) {
    result.static_obstacle_distance = min_forward_static_distance;
    result.message = "前方静态障碍间距小于停车距离,发布零速";
    return result;
  }

  result.is_safe = true;
  return result;
}

/**
 * @brief 输出静态障碍检查结果日志，统一带上当前导航状态。
 *
 * @param result 静态障碍检查结果。
 * @param static_margin 本次检查使用的静态安全距离阈值，单位 m。
 * @param action 当前检查失败后采取的动作描述。
 * @return 无。
 */
void ControllerNode::logStaticObstacleResult(
  const CollisionCheckResult & result,
  double static_margin,
  const char * action)
{
  if (!result.is_safe) {
    if (result.static_obstacle_distance > 0.0) {
      RCLCPP_INFO(
        this->get_logger(),
        "[%s] 与静态障碍间距 %.2f<%.2f,%s",
        navStateName(state_),
        result.static_obstacle_distance,
        static_margin,
        action);
    } else {
      RCLCPP_INFO(
        this->get_logger(),
        "[%s] %s",
        navStateName(state_),
        result.message.c_str());
    }
  }
}

/**
 * @brief 静态软安全距离检查兼容接口。
 *
 * @param 无。
 * @return bool 静态障碍距离安全返回 true，否则返回 false。
 */
bool ControllerNode::collision_check()
{
  const auto result = checkStaticObstacle(static_collision_margin_);
  logStaticObstacleResult(result, static_collision_margin_, "发布零速");

  return result.is_safe;
}

/**
 * @brief 静态硬停车检查兼容接口。
 *
 * @param 无。
 * @return bool 前方静态硬停车距离安全返回 true，否则返回 false。
 */
bool ControllerNode::static_stop_check()
{
  const auto result = checkStaticForwardObstacle(static_stop_margin_);
  logStaticObstacleResult(result, static_stop_margin_, "前方硬停车,发布零速");

  return result.is_safe;
}

/**
 * @brief 在 RViz 中发布当前速度、横向误差和状态文本 marker。
 *
 * @param cmd 当前发布的速度指令。
 * @return 无。
 */
void ControllerNode::publish_veloctiy_value_marker(geometry_msgs::msg::Twist cmd)
{
  visualization_msgs::msg::Marker text;

  text.header.frame_id = "base_footprint";
  text.header.stamp = this->now();

  text.ns = "debug_text";
  text.id = 0;

  text.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
  text.action = visualization_msgs::msg::Marker::ADD;

  text.pose.position.x = 0.0;
  text.pose.position.y = 0.0;
  text.pose.position.z = 0.5;   // 显示在机器人上方50cm
  text.pose.orientation.w = 1.0;

  text.scale.z = 0.15;          // 字体高度(米)

  text.color.a = 1.0;
  text.color.r = 0.0;
  text.color.g = 0.0;
  text.color.b = 1.0;

  std::stringstream ss;

  std::string str = navStateName(state_);

  ss << std::fixed << std::setprecision(2)
    << "v=" << cmd.linear.x
    << "\nw=" << cmd.angular.z * 180 / 3.1415
    << "\ne=" << horizon_error_
    << "\ns=" << str;

  text.text = ss.str();

  if (cmd_vel_marker_pub_) {
    cmd_vel_marker_pub_->publish(text);
  }
}

/**
 * @brief 寻找前视点，并将前视点从 map 坐标系转换到机器人坐标系。
 *
 * @param[out] x 前视点在 base_footprint 坐标系下的 x 坐标，单位 m。
 * @param[out] y 前视点在 base_footprint 坐标系下的 y 坐标，单位 m。
 * @return bool 成功找到并转换前视点返回 true，否则返回 false。
 */
bool ControllerNode::find_look_ahead_point_trans_robot_axixs(double &x, double &y)//寻找前视点并转换到机器人坐标系下
{
  geometry_msgs::msg::TransformStamped t;
  int look_ahead_point_index = 0;//前视点在路径中的序号

  int nearest_index = 0;
  const double search_length = std::max(2.0, 4.0 * base_ld_);
  if(true == find_nearest_path_index(
      global_path_.poses,
      robot_x_,
      robot_y_,
      last_near_point_index_,
      search_length,
      nearest_index,
      path_relocalize_distance_))
  {
    last_near_point_index_ = nearest_index;
    look_ahead_dist_ = compute_adaptive_look_ahead_distance(
      global_path_.poses,
      curvatures_,
      last_near_point_index_,
      robot_pos_.twist.twist.linear.x,
      base_ld_,
      min_ld_,
      max_ld_,
      k_v_,
      k_c_);
    look_ahead_point_index = find_look_ahead_point_index(
      global_path_.poses, nearest_index, look_ahead_dist_);

    std::string transform_error;
    if (transform_provider_->lookupTransform(
        "base_footprint", "map", tf2::TimePointZero, t, transform_error))
    {
      if (!IsCurrentData(t, dynamic_tf_timeout_, "base_footprint->map TF")) {
        return false;
      }

      // 获取前视点在 base_footprint 下的坐标。

      geometry_msgs::msg::PoseStamped point_map = global_path_.poses[look_ahead_point_index];//前视点
      point_map.header.frame_id = "map";

      geometry_msgs::msg::PoseStamped point_base;
      tf2::doTransform(point_map, point_base, t);

      x = point_base.pose.position.x;//机器人坐标系下前视点坐标
      y = point_base.pose.position.y;

      look_ahead_point_pub(global_path_.poses[look_ahead_point_index].pose.position.x,
                            global_path_.poses[look_ahead_point_index].pose.position.y);

      return true;
    } else {
      RCLCPP_INFO(
        this->get_logger(), "Could not transform map to base_footprint: %s",
        transform_error.c_str());
      return false;
    }
  }
  return false;
}

/**
 * @brief 发布当前前视点 marker，便于在 RViz 中观察 Pure Pursuit 目标点。
 *
 * @param x 前视点在 map 坐标系下的 x 坐标，单位 m。
 * @param y 前视点在 map 坐标系下的 y 坐标，单位 m。
 * @return 无。
 */
void ControllerNode::look_ahead_point_pub(double x, double y)
{
  visualization_msgs::msg::Marker marker;
  marker.header.frame_id = "map";
  marker.header.stamp = this->now();
  marker.ns = "pure_pursuit";
  marker.id = 0;
  marker.type = visualization_msgs::msg::Marker::SPHERE;
  marker.action = visualization_msgs::msg::Marker::ADD;

  marker.pose.position.x = x;
  marker.pose.position.y = y;
  marker.pose.position.z = 0.1;

  marker.scale.x = 0.08;
  marker.scale.y = 0.08;
  marker.scale.z = 0.08;

  marker.color.r = 1.0;
  marker.color.g = 0.0;
  marker.color.b = 0.0;
  marker.color.a = 1.0;
  if (look_ahead_point_pub_) {
    look_ahead_point_pub_->publish(marker);
  }
}

}  // namespace robot_planner_controller
