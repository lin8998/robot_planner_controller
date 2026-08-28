#ifndef ROBOT_PLANNER_CONTROLLER__TRANSFORM_PROVIDER_HPP_
#define ROBOT_PLANNER_CONTROLLER__TRANSFORM_PROVIDER_HPP_

#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2/exceptions.h"
#include "tf2/time.h"
#include "tf2_ros/buffer.h"

namespace robot_planner_controller
{

class TransformProvider
{
public:
  virtual ~TransformProvider() = default;

  /**
   * @brief 查询两个坐标系之间的 TF 变换。
   *
   * @param target_frame 目标坐标系。
   * @param source_frame 源坐标系。
   * @param time 查询时刻，tf2::TimePointZero 表示查询最新可用变换。
   * @param[out] transform_out 查询成功时输出的 TF 变换。
   * @param[out] error_msg 查询失败时输出错误信息。
   * @return bool 查询成功返回 true，失败返回 false。
   */
  virtual bool lookupTransform(
    const std::string & target_frame,
    const std::string & source_frame,
    const tf2::TimePoint & time,
    geometry_msgs::msg::TransformStamped & transform_out,
    std::string & error_msg) = 0;
};

class Tf2TransformProvider : public TransformProvider
{
public:
  explicit Tf2TransformProvider(tf2_ros::Buffer & tf_buffer)
  : tf_buffer_(tf_buffer)
  {
  }

  /**
   * @brief 用真实 tf2_ros::Buffer 查询坐标变换。
   *
   * @param target_frame 目标坐标系。
   * @param source_frame 源坐标系。
   * @param time 查询时刻。
   * @param[out] transform_out 查询成功时输出的 TF 变换。
   * @param[out] error_msg 查询失败时输出异常信息。
   * @return bool 查询成功返回 true，失败返回 false。
   */
  bool lookupTransform(
    const std::string & target_frame,
    const std::string & source_frame,
    const tf2::TimePoint & time,
    geometry_msgs::msg::TransformStamped & transform_out,
    std::string & error_msg) override
  {
    try {
      transform_out = tf_buffer_.lookupTransform(target_frame, source_frame, time);
      error_msg.clear();
      return true;
    } catch (const tf2::TransformException & ex) {
      error_msg = ex.what();
      return false;
    }
  }

private:
  tf2_ros::Buffer & tf_buffer_;
};

}  // namespace robot_planner_controller

#endif  // ROBOT_PLANNER_CONTROLLER__TRANSFORM_PROVIDER_HPP_
