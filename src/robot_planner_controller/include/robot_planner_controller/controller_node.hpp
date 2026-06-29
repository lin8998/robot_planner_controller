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
#include "yaml-cpp/yaml.h"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace robot_planner_controller
{

class ControllerNode : public rclcpp::Node
{
  enum NavState
  {
    IDLE = 0,
    PLAN_PATH,
    ALIGN_HEADING,
    FOLLOW_PATH,
    RECOVERY,
    WAIT_OBSTACLE,
    RECOVERY_TO_PATH
  };
public:
  explicit ControllerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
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
  void timer_callback();

  void ReadPathFile();//读取路径文件
  void compute_velocity_cmd();//计算速度控制命令
  bool find_look_ahead_point_trans_robot_axixs(double &x, double &y);//寻找前视点并转换到机器人坐标系下
  void publish_veloctiy_value_marker(geometry_msgs::msg::Twist cmd);//发布速度值marker
  bool collision_check();

  void handleIdle();
  void handlePlan();
  void handleAlign();
  void handleFollow();
  void handleRecovery();
  void handleWaitObstacle();
  void handleRecoveryToPath();

  double gain_;
  double look_ahead_dist_;//前视距离
  double xy_goal_tolerance_;
  double slow_down_distance_;
  double min_linear_speed_;
  double max_linear_speed_;
  double collision_margin_;
  double yaw_align_threshold_;
  double k_yaw_;
  double base_ld_;
  double min_ld_;
  double max_ld_;
  double k_v_;
  double k_c_;
  
  nav_msgs::msg::OccupancyGrid map_;
  nav_msgs::msg::OccupancyGrid inflated_map_;
  nav_msgs::msg::OccupancyGrid local_map_;

  double robot_radius_;
  double inflation_radius_;
  double safety_margin_;
  double sampling_distance_;
  double k_;

  double obstacle_scan_angle_left_;
  double obstacle_scan_angle_right_;

  double max_horizon_error_;

  int last_near_point_index_;//上次全局路径上离机器人最近的点序号
  double goal_x_;
  double goal_y_;
  double robot_x_;//map坐标系下机器人位置
  double robot_y_;
  double robot_yaw_;
  bool initial_heading_aligned_;
  std::vector<double> curvatures_;
  double horizon_error_;

  double min_obstacle_dist_;
  
  nav_msgs::msg::Path global_path_;//全局路径
  nav_msgs::msg::Odometry robot_pos_;//机器人位姿信息

  std::shared_ptr<tf2_ros::TransformListener> tf_listener_{nullptr};
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;

  std::vector<double> static_distance_map_;//距离地图
  std::vector<double> dynamic_distance_map_;

  rclcpp::TimerBase::SharedPtr timer_;
  NavState state_;
  NavState last_state_;
  AStarPlanner planner_;

  bool has_map_;
  bool has_goal_;
  bool has_location_;

};

}  // namespace robot_planner_controller

#endif  // ROBOT_PLANNER_CONTROLLER__CONTROLLER_NODE_HPP_
