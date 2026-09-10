#ifndef COSTMAP_2D__OBSTACLE_LAYER_HPP_
#define COSTMAP_2D__OBSTACLE_LAYER_HPP_

#include <memory>
#include <mutex>
#include <string>
#include <deque>

#include "costmap_2d/costmap_layer.hpp"
#include "laser_geometry/laser_geometry.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2_ros/message_filter.h"

namespace costmap_2d
{

// 自有障碍历史栅格：updateBounds 先清后标，updateCosts 才合成 master。
// 观测队列可过期，但未被射线/清图/窗口移除的历史障碍不会自动按时间删除。
class ObstacleLayer : public CostmapLayer
{
public:
  /**
   * 功能：构造障碍历史图层，观测入口与栅格稍后初始化。
   * 形参：无。
   * 返回值：无（构造函数）。
   */
  ObstacleLayer() = default;

  /**
   * 功能：重置障碍栅格但保留观测缓存，下一周期可重新标记障碍。
   * 形参：无。
   * 返回值：无（void）。
   */
  void reset() override;
  /**
   * 功能：查询本层是否支持区域清除历史栅格。
   * 形参：无。
   * 返回值：可清除返回 true，否则返回 false。
   */
  bool isClearable() const override;
  /**
   * 功能：在 master 尺寸或模型变化后同步本层栅格/缓存，并安排必要重算。
   * 形参：无。
   * 返回值：无（void）。
   */
  void matchSize() override;
  /**
   * 功能：搬移本层窗口、检查观测时效，先清后标并清除轮廓内部，扩展 bounds。
   * 形参：robot_x：[输入] 机器人在本 costmap 坐标系中的 x，单位 m。
   *       robot_y：[输入] 机器人在本 costmap 坐标系中的 y，单位 m。
   *       robot_yaw：[输入] 机器人在本 costmap 坐标系中的 yaw，单位 rad。
   *       min_x：[输入/输出] 世界坐标更新矩形边界，单位 m；保留上游范围并向外扩展。
   *       min_y：[输入/输出] 世界坐标更新矩形边界，单位 m；保留上游范围并向外扩展。
   *       max_x：[输入/输出] 世界坐标更新矩形边界，单位 m；保留上游范围并向外扩展。
   *       max_y：[输入/输出] 世界坐标更新矩形边界，单位 m；保留上游范围并向外扩展。
   * 返回值：无（void）；通过 bounds 指针返回范围。
   */
  void updateBounds(
    double robot_x,
    double robot_y,
    double robot_yaw,
    double * min_x,
    double * min_y,
    double * max_x,
    double * max_y) override;
  /**
   * 功能：在指定半开栅格范围内将本层结果合成到 master。
   * 形参：master_grid：[输入/输出] 待写入的合成主地图；调用者负责持有地图更新锁。
   *       min_i：[输入] 更新矩形栅格边界，下界包含、上界不包含。
   *       min_j：[输入] 更新矩形栅格边界，下界包含、上界不包含。
   *       max_i：[输入] 更新矩形栅格边界，下界包含、上界不包含。
   *       max_j：[输入] 更新矩形栅格边界，下界包含、上界不包含。
   * 返回值：无（void）。
   */
  void updateCosts(
    Costmap2D & master_grid,
    int min_i,
    int min_j,
    int max_i,
    int max_j) override;

protected:
  /**
   * 功能：初始化具体图层的参数、数据结构和所需 ROS 订阅。
   * 形参：无。
   * 返回值：无（void）；由 initialize 调用。
   */
  void onInitialize() override;

protected:
  using LaserScanMessageFilter = tf2_ros::MessageFilter<sensor_msgs::msg::LaserScan>;

  /**
   * 功能：将收到的扫描交给 TF MessageFilter，不直接修改栅格。
   * 形参：msg：[输入] 带采样时间戳和雷达坐标系的 LaserScan 消息。
   * 返回值：无（void）。
   */
  void scanCallback(const sensor_msgs::msg::LaserScan::ConstSharedPtr msg);
  /**
   * 功能：按扫描时间投影到 costmap frame，缓存点云和雷达原点。
   * 形参：msg：[输入] 带采样时间戳和雷达坐标系的 LaserScan 消息。
   * 返回值：无（void）；TF 失败或正常时间线中的旧帧不更新缓存。
   */
  void laserScanReadyCallback(const sensor_msgs::msg::LaserScan::ConstSharedPtr msg);
  // 一帧已经转换到本 costmap frame 的观测；origin 与 cloud 使用扫描时的 TF。
  struct Observation
  {
    sensor_msgs::msg::PointCloud2::SharedPtr cloud;
    geometry_msgs::msg::Point origin;
    // 成功转换后接收时刻，与 cloud 的采样时间戳分开，用于处理新鲜度/时钟回退。
    rclcpp::Time received{0, 0, RCL_ROS_TIME};
  };
  /**
   * 功能：按观测射线清除本层栅格，并上报所有清除位置的 bounds。
   * 形参：observation：[输入] 已转换到 costmap frame 的点云及扫描时雷达原点。
   *       min_x：[输入/输出] 世界坐标更新矩形边界，单位 m；保留上游范围并向外扩展。
   *       min_y：[输入/输出] 世界坐标更新矩形边界，单位 m；保留上游范围并向外扩展。
   *       max_x：[输入/输出] 世界坐标更新矩形边界，单位 m；保留上游范围并向外扩展。
   *       max_y：[输入/输出] 世界坐标更新矩形边界，单位 m；保留上游范围并向外扩展。
   * 返回值：无（void）。
   */
  void clearObservation(
    const Observation & observation,
    double * min_x, double * min_y, double * max_x, double * max_y);

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  std::unique_ptr<LaserScanMessageFilter> scan_filter_;
  laser_geometry::LaserProjection laser_projector_;
  // 最新帧在 front；回调和地图线程用 observation_mutex_ 交换观测快照。
  std::deque<Observation> observations_;
  mutable std::mutex observation_mutex_;
  rclcpp::Time last_scan_received_{0, 0, RCL_ROS_TIME};
  bool footprint_clearing_enabled_{true};
  bool marking_{true};
  bool clearing_{true};
  bool inf_is_valid_{false};
  bool dirty_{true};
  // 0=已知值覆盖，1=Max；选择影响与静态层的合成，不影响本层如何标记 254。
  int combination_method_{1};
  // 秒；0 只保留最新扫描，不代表清空障碍历史栅格。
  double observation_persistence_{0.0};
  double min_obstacle_height_{0.0};
  double max_obstacle_height_{2.0};
  std::string scan_topic_{"/scan"};
  int filter_queue_size_{10};
  double obstacle_min_range_{0.0};
  double obstacle_max_range_{3.0};
  double raytrace_min_range_{0.0};
  double raytrace_max_range_{3.0};
  // 对应 YAML expected_update_rate，含义是最大接收间隔（秒），不是频率。
  double observation_timeout_{0.5};
  // TF MessageFilter 等待的附加扫描时间裕量，不是机器人位姿的 age 门限。
  double transform_tolerance_{0.1};
};

}  // namespace costmap_2d

#endif  // COSTMAP_2D__OBSTACLE_LAYER_HPP_
