#ifndef COSTMAP_2D__COSTMAP_2D_ROS_HPP_
#define COSTMAP_2D__COSTMAP_2D_ROS_HPP_

#include <atomic>
#include <memory>
#include <string>
#include <vector>

#include "costmap_2d/layer.hpp"
#include "costmap_2d/layered_costmap.hpp"
#include "nav2_msgs/msg/costmap.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "geometry_msgs/msg/polygon.hpp"
#include "geometry_msgs/msg/polygon_stamped.hpp"
#include "nav2_msgs/srv/clear_entire_costmap.hpp"
#include "nav2_msgs/srv/clear_costmap_around_robot.hpp"
#include "nav2_msgs/srv/clear_costmap_except_region.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/create_timer_ros.h"
#include "tf2_ros/transform_listener.h"

namespace costmap_2d
{

/**
 * @brief LayeredCostmap 的 ROS 封装，负责插件、TF、定时更新和地图发布。
 */
class Costmap2DROS : public rclcpp::Node
{
public:
  /**
   * 功能：创建 costmap ROS 节点，加载参数、图层、TF、服务及定时器。
   * 形参：name：[输入] 节点或图层实例名，用于 ROS 命名与参数前缀。
   *       options：[输入] ROS 节点选项，可携带参数文件、重映射和参数覆盖。
   * 返回值：无（构造函数；配置非法时抛异常）。
   */
  explicit Costmap2DROS(
    const std::string & name,
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  /**
   * 功能：取得实时 master 指针，不隐含加锁或复制；长时间计算可使用 getCostmapSnapshot。
   * 形参：无。
   * 返回值：地图指针/绑定对象；默认未绑定的检查器可返回空指针。
   */
  Costmap2D * getCostmap();
  /**
   * 功能：取得节点持有的图层容器。
   * 形参：无。
   * 返回值：LayeredCostmap 指针，生命周期由节点管理。
   */
  LayeredCostmap * getLayeredCostmap();
  /**
   * 功能：取得供图层和规划/控制插件共享的 TF 缓冲区。
   * 形参：无。
   * 返回值：TF Buffer 的共享指针。
   */
  std::shared_ptr<tf2_ros::Buffer> getTfBuffer() const;
  /**
   * 功能：取得本 costmap 的固定参考坐标系名称。
   * 形参：无。
   * 返回值：坐标系字符串常量引用，例如 map 或 odom。
   */
  const std::string & getGlobalFrameID() const;
  /**
   * 功能：取得机器人底盘参考坐标系名称。
   * 形参：无。
   * 返回值：机器人坐标系字符串常量引用。
   */
  const std::string & getBaseFrameID() const;
  /**
   * 功能：读取上一次维护的有效性状态，不在 getter 中重新计算传感器 age。
   * 形参：无。
   * 返回值：true 表示当前记录的有效条件满足，false 表示未满足。
   */
  bool isCurrent() const;
  /**
   * 功能：查询底盘在本地图坐标系下的最新可用 TF，并检查落后时间。
   * 形参：robot_x：[输出] 机器人在本 costmap 坐标系中的 x，单位 m。
   *       robot_y：[输出] 机器人在本 costmap 坐标系中的 y，单位 m。
   *       robot_yaw：[输出] 机器人在本 costmap 坐标系中的 yaw，单位 rad。
   * 返回值：成功且未超时返回 true，TF 缺失或过期返回 false；失败时不使用输出位姿。
   */
  bool getRobotPose(double & robot_x, double & robot_y, double & robot_yaw);
  /**
   * 功能：执行一次地图更新，更新范围内合成各图层并刷新有效性状态。
   * 形参：无。
   * 返回值：无（void）。
   */
  void updateMap();
  /**
   * 功能：在地图有效且已初始化时，持锁发布完整原始代价图和显示图。
   * 形参：无。
   * 返回值：无（void）；条件不满足时不发布。
   */
  void publishCostmap();
  /**
   * 功能：请求各层执行清图语义，下一周期重新合成 master。
   * 形参：无。
   * 返回值：无（void）。
   */
  void resetLayers();
  /**
   * 功能：在地图锁内复制已 padding 的机器人轮廓。
   * 形参：无。
   * 返回值：本地图配置轮廓的独立副本，位于机器人坐标系。
   */
  std::vector<geometry_msgs::msg::Point> getRobotFootprint() const;
  /**
   * 功能：在同一次短锁内深拷贝尺寸、原点、默认值、栅格及已 padding 的同版轮廓；目标必须是私有地图，不同时快照 TF。
   * 形参：destination：[输出] 调用者私有地图，接收完整快照，不能是实时 master。
   *       footprint：[输出] 与快照同版的已 padding 轮廓，位于机器人坐标系。
   * 返回值：无（void）；通过形参输出，目标与 master 相同时抛异常。
   */
  void getCostmapSnapshot(
    Costmap2D & destination,
    std::vector<geometry_msgs::msg::Point> & footprint) const;

private:
  /**
   * 功能：声明并读取启动参数，解析机器人模型并校验基础范围。
   * 形参：无。
   * 返回值：无（void）；非法模型配置抛异常。
   */
  void declareAndLoadParameters();
  /**
   * 功能：按配置顺序通过 pluginlib 加载并初始化各图层。
   * 形参：无。
   * 返回值：无（void）；类型缺失或加载失败时抛异常。
   */
  void loadPlugins();
  /**
   * 功能：校验未 padding 的机器人凸轮廓，添加一次 padding 并更新图层模型。
   * 形参：footprint：[输入] 机器人坐标系下未 padding 的凸多边形，须包围原点。
   * 返回值：无（void）；非法轮廓抛异常且不替换旧模型。
   */
  void setRobotFootprint(const std::vector<geometry_msgs::msg::Point> & footprint);
  /**
   * 功能：按机器人中心正方形区域清除可清除图层，安排 master 重建。
   * 形参：distance：[输入] 以机器人为中心的清除正方形边长，单位 m。
   *       invert：[输入] false 清内部，true 保留内部并清外部。
   * 返回值：无（void）。
   */
  void clearRegion(double distance, bool invert);
  /**
   * 功能：在调用者持有 master 锁的条件下，构造完整 0..255 原始代价消息，不发布 bounds 增量。
   * 形参：stamp：[输入] 写入输出消息的 ROS 时间戳。
   * 返回值：nav2_msgs::msg::Costmap 消息值。
   */
  nav2_msgs::msg::Costmap makeRawCostmapMessage(const rclcpp::Time & stamp) const;
  /**
   * 功能：在调用者持有地图锁的条件下，将完整代价图映射为 RViz 显示值。
   * 形参：stamp：[输入] 写入输出消息的 ROS 时间戳。
   * 返回值：nav_msgs::msg::OccupancyGrid 消息值，数据范围为 -1、0..100。
   */
  nav_msgs::msg::OccupancyGrid makeOccupancyGridMessage(const rclcpp::Time & stamp) const;

  std::string costmap_name_;
  std::string global_frame_;
  std::string robot_base_frame_;
  std::string costmap_topic_;
  std::string occupancy_grid_topic_;
  bool rolling_window_{false};
  bool track_unknown_space_{false};
  double width_{0.0};
  double height_{0.0};
  double resolution_{0.05};
  double origin_x_{0.0};
  double origin_y_{0.0};
  double update_frequency_{1.0};
  double publish_frequency_{1.0};
  double transform_tolerance_{0.5};
  double footprint_padding_{0.01};
  // 保存输入模型用于重新计算，已 padding 轮廓保存在 LayeredCostmap 内。
  std::vector<geometry_msgs::msg::Point> unpadded_footprint_;
  std::vector<std::string> plugin_names_;

  pluginlib::ClassLoader<Layer> plugin_loader_;
  std::unique_ptr<LayeredCostmap> layered_costmap_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<nav2_msgs::msg::Costmap>::SharedPtr raw_costmap_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr occupancy_grid_pub_;
  // 两个独立 wall timer：内部更新频率与外部可视化发布频率可以不同。
  rclcpp::TimerBase::SharedPtr update_timer_;
  rclcpp::TimerBase::SharedPtr publish_timer_;
  rclcpp::Subscription<geometry_msgs::msg::Polygon>::SharedPtr footprint_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PolygonStamped>::SharedPtr footprint_pub_;
  rclcpp::Service<nav2_msgs::srv::ClearEntireCostmap>::SharedPtr clear_service_;
  rclcpp::Service<nav2_msgs::srv::ClearCostmapAroundRobot>::SharedPtr clear_around_service_;
  rclcpp::Service<nav2_msgs::srv::ClearCostmapExceptRegion>::SharedPtr clear_except_service_;
  rclcpp::Time map_load_time_{0, 0, RCL_ROS_TIME};
  std::atomic_bool current_{false};
};

}  // namespace costmap_2d

#endif  // COSTMAP_2D__COSTMAP_2D_ROS_HPP_
