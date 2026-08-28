#ifndef ROBOT_PLANNER_CONTROLLER__CONTROLLER_NODE_HPP_
#define ROBOT_PLANNER_CONTROLLER__CONTROLLER_NODE_HPP_

#include <string>
#include <chrono>
#include <functional>
#include <cmath>
#include <algorithm>
#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include "tf2/utils.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "a_star_planner.hpp"
#include "collision_utils.hpp"
#include "path_tracking_utils.hpp"
#include "pure_pursuit_controller.hpp"
#include "transform_provider.hpp"
#include "yaml-cpp/yaml.h"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace robot_planner_controller
{

class ControllerNode : public rclcpp::Node
{
public:
  enum NavState
  {
    IDLE = 0,
    PLAN_PATH,
    ALIGN_HEADING,
    FOLLOW_PATH,
    RECOVERY,
    WAIT_OBSTACLE,
    RECOVERY_TO_PATH,
    REPLAN_PATH
  };

  enum class PlanResult
  {
    SUCCESS,
    INVALID_INPUT,
    FAILED
  };

  enum class WaitObstacleReason
  {
    NONE,
    DYNAMIC_PATH_BLOCKED,
    DYNAMIC_PROXIMITY,
    DYNAMIC_SURROUNDING_PROXIMITY,
    DYNAMIC_ROTATION_COLLISION
  };

  explicit ControllerNode(
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions(),
    std::shared_ptr<TransformProvider> transform_provider = nullptr,
    bool enable_ros_interfaces = true);
  ~ControllerNode();

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr occupancy_grid_map_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr laser_scan_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pos_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr robot_odom_sub_;//订阅机器人的里程计消息

  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr global_path_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr global_path_smooth_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr global_path_marker_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr global_path_smooth_marker_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr inflated_map_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr dynamic_obstacle_map_pub_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;//发布控制指令
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr look_ahead_point_pub_;//发布前视点
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr cmd_vel_marker_pub_;

  void path_maker_pub(nav_msgs::msg::Path path, std::string str);//发布路径点
  void look_ahead_point_pub(double x, double y);

  void publish_zero_cmd();//发布零速

  void laser_scan_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg);
  void map_callback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
  void goal_pos_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  void robot_odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg);
  bool updateRobotPoseFromTf();
  bool IsCurrentData(
    const geometry_msgs::msg::TransformStamped & transform,
    double timeout,
    const char * data_name);
  bool isMotionDataFresh(bool pose_valid);
  void timer_callback();

  void ReadPathFile();//读取路径文件
  void compute_velocity_cmd();//计算速度控制命令
  bool find_look_ahead_point_trans_robot_axixs(double &x, double &y);//寻找前视点并转换到机器人坐标系下
  bool shouldRotateToPath(double look_ahead_x, double look_ahead_y) const;
  geometry_msgs::msg::Twist rotateToHeading(double heading_error, double max_angular_speed) const;
  void publish_veloctiy_value_marker(geometry_msgs::msg::Twist cmd);//发布速度值marker
  bool collision_check();
  bool static_stop_check();
  CollisionCheckResult checkStaticObstacle(double static_margin);
  CollisionCheckResult checkStaticForwardObstacle(double static_margin);
  void logStaticObstacleResult(
    const CollisionCheckResult & result,
    double static_margin,
    const char * action);
  void dynamic_obstacle_add_to_map(nav_msgs::msg::OccupancyGrid & map, const sensor_msgs::msg::LaserScan & scan, double min_range, double max_range);//动态障碍添加进static map
  PlanResult make_path_on_map(
    const nav_msgs::msg::OccupancyGrid & planning_map,
    nav_msgs::msg::Path & origin_path,
    nav_msgs::msg::Path & smooth_path);
  void accept_planned_path(nav_msgs::msg::Path & origin_path, nav_msgs::msg::Path & smooth_path);

  void handleIdle();
  void handlePlan();
  void handleAlign();
  void handleFollow();
  void handleRecovery();
  void handleWaitObstacle();
  void handleRecoveryToPath();
  void handleReplanPath();
  void resetOnClockJump(const rcl_time_jump_t & time_jump);
  const char * navStateName(NavState state) const;
  void transitionState(NavState next_state, const char * reason);
  bool handleDynamicObstacleForPathMotion(NavState current_state);
  void clearDynamicObstacleState();
  void expireDynamicObstacleIfStale();

  double gain_;
  double xy_goal_tolerance_;
  double slow_down_distance_;
  double min_linear_speed_;
  double max_linear_speed_;
  double static_collision_margin_;
  double static_stop_margin_;
  double static_stop_forward_angle_;
  double dynamic_collision_margin_;
  double yaw_align_threshold_;
  double k_yaw_;
  double base_ld_;
  double min_ld_;
  double max_ld_;
  double k_v_;
  double k_c_;
  double dynamic_path_clearance_;
  double dynamic_detect_range_;
  double dynamic_static_localization_tolerance_;
  double dynamic_static_laser_tolerance_;
  double dynamic_static_filter_margin_;
  double dynamic_obstacle_timeout_;
  double dynamic_tf_timeout_;
  double odom_timeout_;
  double scan_timeout_;
  double path_relocalize_distance_;

  nav_msgs::msg::OccupancyGrid map_;
  nav_msgs::msg::OccupancyGrid inflated_map_;
  nav_msgs::msg::OccupancyGrid dynamic_obstacle_map_;

  double robot_radius_;
  double inflation_radius_;
  double safety_margin_;
  double sampling_distance_;
  double k_;

  double obstacle_scan_angle_left_;
  double obstacle_scan_angle_right_;

  double max_dynamic_scan_dist_;
  double min_dynamic_scan_dist_;

  double max_horizon_error_;

  double look_ahead_dist_;//前视距离

  int last_near_point_index_;//上次全局路径上离机器人最近的点序号
  double goal_x_;
  double goal_y_;
  double robot_x_;//map坐标系下机器人位置
  double robot_y_;
  double robot_yaw_;
  bool initial_heading_aligned_;
  std::string path_file_;
  std::vector<double> curvatures_;
  double horizon_error_;

  double min_front_sector_dynamic_obstacle_dist_;
  double min_surrounding_dynamic_obstacle_dist_;
  double min_front_dynamic_obstacle_path_dist_;
  bool has_dynamic_obstacle_observation_;
  bool wait_dynamic_scan_after_replan_;
  std::chrono::steady_clock::time_point last_dynamic_obstacle_update_time_;
  bool has_odom_msg_;
  bool has_scan_msg_;
  std::chrono::steady_clock::time_point last_odom_update_time_;
  std::chrono::steady_clock::time_point last_scan_update_time_;

  bool wait_obstacle_start_;
  std::chrono::steady_clock::time_point wait_obstacle_steady_start_time_;

  nav_msgs::msg::Path global_path_;//全局路径
  nav_msgs::msg::Odometry robot_pos_;//机器人位姿信息

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_{nullptr};
  std::shared_ptr<TransformProvider> transform_provider_{nullptr};

  std::vector<double> static_distance_map_;//距离地图
  std::vector<double> dynamic_distance_map_;

  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::JumpHandler::SharedPtr clock_jump_callback_handle_;
  NavState state_;
  NavState last_state_;
  WaitObstacleReason wait_obstacle_reason_;
  AStarPlanner planner_;

  bool has_map_;
  bool has_goal_;
  bool has_location_;
  bool path_replan_;

};

}  // namespace robot_planner_controller

#endif  // ROBOT_PLANNER_CONTROLLER__CONTROLLER_NODE_HPP_
