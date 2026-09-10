#ifndef COSTMAP_2D__COST_VALUES_HPP_
#define COSTMAP_2D__COST_VALUES_HPP_

namespace costmap_2d
{

// UNKNOWN 是“无信息”而非比致命障碍更高的普通代价；图层合成必须特殊处理。
static constexpr unsigned char NO_INFORMATION = 255;
// 障碍源格；按实际 footprint 边界检查时，碰到该值即不可通行。
static constexpr unsigned char LETHAL_OBSTACLE = 254;
// 内切膨胀区约束机器人中心，不应把整个 footprint 边界碰到 253 等同真实碰撞。
static constexpr unsigned char INSCRIBED_INFLATED_OBSTACLE = 253;
// 1..252 为可通行的软代价，是否额外限制由具体规划器/控制器决定。
static constexpr unsigned char MAX_NON_OBSTACLE = 252;
// 空闲；track_unknown=false 时也作为新栅格默认值，并不等于一定有观测证明空闲。
static constexpr unsigned char FREE_SPACE = 0;

}  // namespace costmap_2d

#endif  // COSTMAP_2D__COST_VALUES_HPP_
