#include "robot_planner_controller/controller_node.hpp"

using namespace std::chrono_literals;

namespace robot_planner_controller
{

ControllerNode::ControllerNode(const rclcpp::NodeOptions & options)
: Node("robot_planner_controller_node", options)
{
  initial_heading_aligned_ = false;
  state_ = NavState::IDLE;
  last_state_ = NavState::IDLE;
  has_map_ = false;
  has_goal_ = false;
  has_location_ = false;
  last_near_point_index_ = 0;//上次全局路径上离机器人最近的点序号
  horizon_error_ = 0;

  look_ahead_dist_ = this->declare_parameter<double>("controller.look_ahead_dist", 0.35);
  xy_goal_tolerance_ = this->declare_parameter<double>("controller.xy_goal_tolerance", 0.15);
  slow_down_distance_ = this->declare_parameter<double>("controller.slow_down_distance", 0.6);
  min_linear_speed_ = this->declare_parameter<double>("controller.min_linear_speed", 0.03);
  max_linear_speed_ = this->declare_parameter<double>("controller.max_linear_speed", 0.11);
  collision_margin_ = this->declare_parameter<double>("controller.collision_margin", 0.5);
  gain_ = this->declare_parameter<double>("controller.gain", 1.5);
  yaw_align_threshold_ = this->declare_parameter<double>("controller.yaw_align_threshold", 0.5);
  k_yaw_ = this->declare_parameter<double>("controller.k_yaw", 0.5);
  base_ld_ = this->declare_parameter<double>("controller.base_ld", 0.45);
  min_ld_ = this->declare_parameter<double>("controller.min_ld", 0.3);
  max_ld_ = this->declare_parameter<double>("controller.max_ld", 0.8);
  k_v_ = this->declare_parameter<double>("controller.k_v", 1.8);
  k_c_ = this->declare_parameter<double>("controller.k_c", 0.08);

  robot_radius_ = this->declare_parameter<double>("planner.robot_radius", 0.22);
  safety_margin_ = this->declare_parameter<double>("planner.safety_margin", 0.05);
  sampling_distance_ = this->declare_parameter<double>("planner.sampling_distance", 0.1);
  inflation_radius_ = this->declare_parameter<double>("planner.inflation_radius", 0.7);
  k_ = this->declare_parameter<double>("planner.k", 10);

  obstacle_scan_angle_left_ = this->declare_parameter<double>("controller.obstacle_scan_angle_left", -1.047);
  obstacle_scan_angle_right_ = this->declare_parameter<double>("controller.obstacle_scan_angle_right", 1.047);

  max_horizon_error_ = this->declare_parameter<double>("controller.max_horizon_error", 0.22);

  obstacle_scan_angle_left_ += 2*3.1415926;//负值变成正值
  min_obstacle_dist_ = std::numeric_limits<double>::infinity();

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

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

  global_path_pub_ = this->create_publisher<nav_msgs::msg::Path>("/path", rclcpp::QoS(1).transient_local());
  global_path_smooth_pub_ = this->create_publisher<nav_msgs::msg::Path>("/smooth_path", rclcpp::QoS(1).transient_local()); 
  inflated_map_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>("/inflated_map", rclcpp::QoS(1).transient_local());
  cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 1);//发布控制指令
  global_path_marker_pub_ = this->create_publisher<visualization_msgs::msg::Marker>("/global_path_marker", rclcpp::QoS(1).transient_local());
  global_path_smooth_marker_pub_ = this->create_publisher<visualization_msgs::msg::Marker>("/global_path_smooth_marker", rclcpp::QoS(1).transient_local());
  look_ahead_point_pub_ = this->create_publisher<visualization_msgs::msg::Marker>("/lookahead_point_marker", 1);
  cmd_vel_marker_pub_ = this->create_publisher<visualization_msgs::msg::Marker>("/cmd_marker", 1);

  //ReadPathFile();//读取路径文件

  timer_ = this->create_wall_timer(50ms, std::bind(&ControllerNode::timer_callback, this));
}

ControllerNode::~ControllerNode()
{
}

void ControllerNode::timer_callback()
{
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

    default:
      break;
  }
}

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

void ControllerNode::handlePlan()
{
  int width = inflated_map_.info.width;
  int height = inflated_map_.info.height;

  //机器人位置转换为栅格坐标
  int robot_grid_x = static_cast<int>(
      std::floor((robot_x_ - inflated_map_.info.origin.position.x) / inflated_map_.info.resolution));
  int robot_grid_y = static_cast<int>(
      std::floor((robot_y_ - inflated_map_.info.origin.position.y) / inflated_map_.info.resolution));

  //终点转换为栅格坐标
  int goal_grid_x = static_cast<int>(
      std::floor((goal_x_ - inflated_map_.info.origin.position.x) / inflated_map_.info.resolution));
  int goal_grid_y = static_cast<int>(
      std::floor((goal_y_ - inflated_map_.info.origin.position.y) / inflated_map_.info.resolution));

  //判断是否越界
  if((robot_grid_x<0)||(robot_grid_x>=width)
      ||(robot_grid_y<0)||(robot_grid_y>=height))
  {
    RCLCPP_INFO(
    this->get_logger(), "Could not transform robot_pos to grid map");
    return;
  }

  //判断是否越界
  if((goal_grid_x<0)||(goal_grid_x>=width)
      ||(goal_grid_y<0)||(goal_grid_y>=height))
  {
    RCLCPP_INFO(
    this->get_logger(), "Could not transform goal_pos to grid map");
    return;
  }

  //规划路径
  nav_msgs::msg::Path origin_path,smooth_path;
  if(true == planner_.a_star_algorithm(inflated_map_, sampling_distance_, AStarPlanner::GridCell{robot_grid_x, robot_grid_y}, 
                              AStarPlanner::GridCell{goal_grid_x,goal_grid_y}, origin_path, smooth_path))
  {
    origin_path.header.stamp = this->now();
    global_path_pub_->publish(origin_path);
    path_maker_pub(origin_path, "global_path");

    smooth_path.header.stamp = this->now();
    global_path_smooth_pub_->publish(smooth_path);
    path_maker_pub(smooth_path, "global_path_smooth");

    global_path_ = smooth_path;
    last_near_point_index_ = 0;
    initial_heading_aligned_ = false;

    curvatures_ = compute_path_curvatures(global_path_.poses);//计算路径点曲率

    if (smooth_path.poses.size() < 2) {
      publish_zero_cmd();
      has_goal_ = false;
      state_ = NavState::IDLE;
      return;
    }
    state_ = NavState::ALIGN_HEADING;
  }
  else
  {
    RCLCPP_INFO(
      this->get_logger(), "Path planning failed");
    has_goal_ = false;
    state_ = NavState::IDLE;
  }
}

void ControllerNode::handleAlign()
{
  if(false == collision_check())
  {
    last_state_ = NavState::ALIGN_HEADING;
    state_ = NavState::WAIT_OBSTACLE;
    publish_zero_cmd();
    return;
  }

  auto normalize_angle = [](double angle)->double{
    return std::atan2(std::sin(angle), std::cos(angle));};
  double path_heading;

  size_t a_idx, b_idx;
  int idx = 0;
  const double search_length = std::max(2.0, 4.0 * look_ahead_dist_);
  if(true == find_nearest_path_index(
      global_path_.poses, robot_x_, robot_y_, last_near_point_index_, search_length, idx))//寻找最近点坐标，更新idx
  {
    last_near_point_index_ = idx;
    int path_size = static_cast<int>(global_path_.poses.size());

    if (idx + 3 < path_size) {
      a_idx = idx;
      b_idx = idx + 3;
    } else if (idx + 1 < path_size) {
      a_idx = idx;
      b_idx = idx + 1;
    } else if (1 < path_size){
      a_idx = idx - 1;
      b_idx = idx;
    }
    else
    {
      RCLCPP_INFO(
        this->get_logger(), "小于2个路径点，错误");
      return;
    }

    const auto & A = global_path_.poses[a_idx].pose.position;
    const auto & B = global_path_.poses[b_idx].pose.position;

    path_heading = std::atan2(B.y-A.y,B.x-A.x);
    double yaw_error = normalize_angle(path_heading - robot_yaw_);

    geometry_msgs::msg::Twist cmd;
    if (std::abs(yaw_error) > yaw_align_threshold_) {
        cmd.linear.x = 0.0;
        cmd.angular.z = k_yaw_ * yaw_error;
        cmd.angular.z = std::clamp(cmd.angular.z, -0.6, 0.6);
        cmd_vel_pub_->publish(cmd);
        publish_veloctiy_value_marker(cmd);
        return;
    }
    else
    {
      initial_heading_aligned_ = true;
      state_ = NavState::FOLLOW_PATH;
    }
  }
}

void ControllerNode::handleFollow()
{
  horizon_error_ = compute_lateral_error(
    global_path_.poses,
    robot_x_,
    robot_y_,
    last_near_point_index_,
    std::max(2.0, 4.0 * look_ahead_dist_));

  double dist_to_goal = std::hypot(
                                  robot_x_ - goal_x_,
                                  robot_y_ - goal_y_);

  //计算终点停车
  if (dist_to_goal < xy_goal_tolerance_) {
    publish_zero_cmd();
    has_goal_ = false;
    state_ = NavState::IDLE;//终点停车后回到IDLE状态，等待新的目标点
    return;
  }

  if(false == collision_check())
  {
    last_state_ = NavState::FOLLOW_PATH;
    state_ = NavState::WAIT_OBSTACLE;
    publish_zero_cmd();
    return;
  }

  compute_velocity_cmd();//计算速度控制命令
}

void ControllerNode::handleRecovery()
{

}

void ControllerNode::handleWaitObstacle()
{
  publish_zero_cmd();
  if(true == collision_check())
  {
    state_ = last_state_;
  }
}

void ControllerNode::handleRecoveryToPath()
{
  horizon_error_ = compute_lateral_error(
    global_path_.poses,
    robot_x_,
    robot_y_,
    last_near_point_index_,
    std::max(2.0, 4.0 * look_ahead_dist_));

  double dist_to_goal = std::hypot(
                                  robot_x_ - goal_x_,
                                  robot_y_ - goal_y_);

  //计算终点停车
  if (dist_to_goal < xy_goal_tolerance_) {
    publish_zero_cmd();
    has_goal_ = false;
    state_ = NavState::IDLE;//终点停车后回到IDLE状态，等待新的目标点
    return;
  }

  if(false == collision_check())
  {
    last_state_ = NavState::RECOVERY_TO_PATH;
    state_ = NavState::WAIT_OBSTACLE;
    publish_zero_cmd();
    return;
  }

  double look_ahead_x=0,look_ahead_y=0;
  if(true == find_look_ahead_point_trans_robot_axixs(look_ahead_x, look_ahead_y))//寻找前视点并转换到机器人坐标系下
  {
    double yaw_error = std::atan2(look_ahead_y, look_ahead_x);
    if(max_horizon_error_ >= std::fabs(horizon_error_))
    {
      state_ = NavState::FOLLOW_PATH;
      return;
    }
    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = 0.03;
    cmd.angular.z = k_yaw_ * yaw_error;
    cmd.angular.z = std::clamp(cmd.angular.z, -0.6, 0.6);
    cmd_vel_pub_->publish(cmd);
    publish_veloctiy_value_marker(cmd); 
  }
  else {
    publish_zero_cmd();
  }
}

void ControllerNode::map_callback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
  map_ = *msg;
  has_map_ = true;

  static_distance_map_ = compute_distance_map_to_obstacle(map_);
  inflated_map_ = robot_planner_controller::compute_inflated_map(
    map_, robot_radius_, safety_margin_, inflation_radius_, k_);
  inflated_map_pub_->publish(inflated_map_);
}

void ControllerNode::laser_scan_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
  min_obstacle_dist_ = min_scan_distance_in_sector(
    *msg, obstacle_scan_angle_left_, obstacle_scan_angle_right_);
}

void ControllerNode::goal_pos_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  goal_x_ = msg->pose.position.x;
  goal_y_ = msg->pose.position.y;
  has_goal_ = true;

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

  publish_zero_cmd();
  last_near_point_index_ = 0;//上次全局路径上离机器人最近的点序号
  state_ = NavState::PLAN_PATH;
}

void ControllerNode::robot_odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  robot_pos_ = *msg;//机器人位姿信息 
  
  geometry_msgs::msg::TransformStamped t;
  // Look up for the transformation between target_frame and turtle2 frames
  // and send velocity commands for turtle2 to reach target_frame
  try {
    t = tf_buffer_->lookupTransform(
      "map", "base_footprint",
      tf2::TimePointZero);

    robot_x_ = t.transform.translation.x;//map坐标系下机器人位置
    robot_y_ = t.transform.translation.y;
    robot_yaw_ = tf2::getYaw(t.transform.rotation);
    has_location_ = true;
  } catch (const tf2::TransformException & ex) {
    RCLCPP_INFO(
      this->get_logger(), "Could not transform base_footprint to map: %s", ex.what());
  }
}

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
    global_path_marker_pub_->publish(marker);
  }
  else
  {
    marker.ns = "global_path_smooth_points";
    marker.color.r = 0.0;
    marker.color.g = 0.0;
    marker.color.b = 1.0;
    global_path_smooth_marker_pub_->publish(marker);
  }
}

void ControllerNode::publish_zero_cmd()//发布零速
{
  geometry_msgs::msg::Twist cmd{};
  cmd_vel_pub_->publish(cmd);
  publish_veloctiy_value_marker(cmd);
}

void ControllerNode::ReadPathFile()//读取路径文件
{
  YAML::Node pathFile = YAML::LoadFile("/home/lin/MyWorkSpace/PracticeProject/param/path.yaml");

  global_path_.header.stamp = this->now();
  global_path_.header.frame_id = "map";

  geometry_msgs::msg::PoseStamped pathPoint;
  for(const auto & point : pathFile["path"])
  {
    pathPoint.pose.position.x = point["x"].as<float>();
    pathPoint.pose.position.y = point["y"].as<float>();
    global_path_.poses.push_back(pathPoint);
  }

  const auto & goal_pose = global_path_.poses.back();
  goal_x_ = goal_pose.pose.position.x;
  goal_y_ = goal_pose.pose.position.y;
}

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
    state_ = NavState::RECOVERY_TO_PATH;
    publish_zero_cmd();
    return;
  }

  geometry_msgs::msg::Twist cmd;
  double look_ahead_pos_x = 0;
  double look_ahead_pos_y = 0;
  if(true == find_look_ahead_point_trans_robot_axixs(look_ahead_pos_x, look_ahead_pos_y))
  {
    if((last_near_point_index_>=0)&&(last_near_point_index_<static_cast<int>(global_path_.poses.size())))
    {
      v = apply_curvature_speed_limit(
        v, max_linear_speed_, gain_, curvatures_[last_near_point_index_]);
    }

    cmd = compute_pure_pursuit_twist(look_ahead_pos_x, look_ahead_pos_y, v, 0.6);
  }
  else
  {
    publish_zero_cmd();
    return;
  }

  cmd_vel_pub_->publish(cmd);
  publish_veloctiy_value_marker(cmd);
}

bool ControllerNode::collision_check()
{
  const auto result = check_collision(
    inflated_map_,
    static_distance_map_,
    robot_x_,
    robot_y_,
    collision_margin_,
    min_obstacle_dist_);

  if (!result.is_safe) {
    if (result.static_obstacle_distance > 0.0) {
      RCLCPP_INFO(
        this->get_logger(),
        "与障碍间距 %.2f小于%.2f,发布零速",
        result.static_obstacle_distance,
        collision_margin_);
    } else {
      RCLCPP_INFO(this->get_logger(), "%s", result.message.c_str());
    }
  }

  return result.is_safe;
}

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

  std::string str;

  switch(state_)
  {
    case NavState::IDLE:
      str = "IDLE";
      break;

    case NavState::PLAN_PATH:
      str = "PLAN_PATH";
      break;

    case NavState::ALIGN_HEADING:
      str = "ALIGH_HEADING";
      break;

    case NavState::FOLLOW_PATH:
      str = "FOLLOW_PATH";
      break;

    case NavState::RECOVERY:
      str = "RECOVERY";
      break;

    case NavState::WAIT_OBSTACLE:
      str = "WAIT_OBSTACLE";
      break;

    case NavState::RECOVERY_TO_PATH:
      str = "RECOVERY_TO_PATH";
      break;

    default:
      break;
  }

  ss << std::fixed << std::setprecision(2)
    << "v=" << cmd.linear.x
    << "\nw=" << cmd.angular.z * 180 / 3.1415
    << "\ne=" << horizon_error_
    << "\ns=" << str;

  text.text = ss.str();

  cmd_vel_marker_pub_->publish(text);
}

bool ControllerNode::find_look_ahead_point_trans_robot_axixs(double &x, double &y)//寻找前视点并转换到机器人坐标系下
{
  geometry_msgs::msg::TransformStamped t;
  int look_ahead_point_index = 0;//前视点在路径中的序号

  int nearest_index = 0;
  const double search_length = std::max(2.0, 4.0 * look_ahead_dist_);
  if(true == find_nearest_path_index(
      global_path_.poses, robot_x_, robot_y_, last_near_point_index_, search_length, nearest_index))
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

    try {
      t = tf_buffer_->lookupTransform(
        "base_footprint", "map",
        tf2::TimePointZero);//获取前视点在base_footprint下的坐标

      geometry_msgs::msg::PoseStamped point_map = global_path_.poses[look_ahead_point_index];//前视点
      point_map.header.frame_id = "map";

      geometry_msgs::msg::PoseStamped point_base;
      tf2::doTransform(point_map, point_base, t);

      x = point_base.pose.position.x;//机器人坐标系下前视点坐标
      y = point_base.pose.position.y;

      look_ahead_point_pub(global_path_.poses[look_ahead_point_index].pose.position.x, 
                            global_path_.poses[look_ahead_point_index].pose.position.y);
                
      return true;
    }
    catch (const tf2::TransformException & ex) {
      RCLCPP_INFO(
        this->get_logger(), "Could not transform map to base_footprint: %s",
        ex.what());
      return false;
    }
  }
  return false;
}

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
  look_ahead_point_pub_->publish(marker);
}

}  // namespace constant_speed_controller
