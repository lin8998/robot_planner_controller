#include "a_star_planner/a_star_planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <mutex>
#include <queue>
#include <stdexcept>
#include <utility>

#include "costmap_2d/cost_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/LinearMath/Quaternion.h"

namespace a_star_planner
{

void AStarPlanner::configure(
  const rclcpp::Node::WeakPtr & parent,
  const std::string & name,
  const std::shared_ptr<tf2_ros::Buffer> & tf,
  const std::shared_ptr<costmap_2d::Costmap2DROS> & costmap_ros)
{
  node_ = parent;
  name_ = name;
  tf_ = tf;
  costmap_ros_ = costmap_ros;
  costmap_ = costmap_ros_->getCostmap();

  const auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("AStarPlanner 的父节点已经失效");
  }

  sampling_distance_ = node->declare_parameter<double>(
    name_ + ".sampling_distance", 0.1);
  allow_unknown_ = node->declare_parameter<bool>(
    name_ + ".allow_unknown", false);
  line_of_sight_cost_threshold_ = node->declare_parameter<int>(
    name_ + ".line_of_sight_cost_threshold", 205);

  sampling_distance_ = std::max(0.0, sampling_distance_);
  line_of_sight_cost_threshold_ = std::clamp(
    line_of_sight_cost_threshold_,
    1,
    static_cast<int>(costmap_2d::INSCRIBED_INFLATED_OBSTACLE));

  RCLCPP_INFO(
    node->get_logger(),
    "%s 已配置: sampling_distance=%.3f, allow_unknown=%s, los_cost=%d",
    name_.c_str(), sampling_distance_,
    allow_unknown_ ? "true" : "false",
    line_of_sight_cost_threshold_);
}

void AStarPlanner::cleanup()
{
  costmap_ = nullptr;
  costmap_ros_.reset();
  tf_.reset();
}

void AStarPlanner::activate()
{
}

void AStarPlanner::deactivate()
{
}

nav_msgs::msg::Path AStarPlanner::createPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal)
{
  nav_msgs::msg::Path path;
  const auto node = node_.lock();
  if (!node || !costmap_ || !costmap_ros_) {
    throw std::runtime_error("AStarPlanner 尚未配置");
  }

  const std::string global_frame =
    costmap_ros_->getLayeredCostmap()->getGlobalFrameID();
  if (start.header.frame_id != global_frame ||
    goal.header.frame_id != global_frame)
  {
    throw std::runtime_error("A* 起点和终点必须位于 global costmap 坐标系");
  }

  std::unique_lock<std::recursive_mutex> lock(costmap_->getMutex());

  unsigned int start_x = 0;
  unsigned int start_y = 0;
  unsigned int goal_x = 0;
  unsigned int goal_y = 0;
  if (!costmap_->worldToMap(
      start.pose.position.x, start.pose.position.y, start_x, start_y))
  {
    throw std::runtime_error("A* 起点位于 global costmap 之外");
  }
  if (!costmap_->worldToMap(
      goal.pose.position.x, goal.pose.position.y, goal_x, goal_y))
  {
    throw std::runtime_error("A* 终点位于 global costmap 之外");
  }

  std::vector<unsigned int> path_indices;
  if (!search(
      GridCell{static_cast<int>(start_x), static_cast<int>(start_y)},
      GridCell{static_cast<int>(goal_x), static_cast<int>(goal_y)},
      path_indices))
  {
    throw std::runtime_error("A* 无法找到从起点到终点的可行路径");
  }

  path.header.frame_id = global_frame;
  path.header.stamp = node->now();
  path.poses.reserve(path_indices.size());
  const unsigned int width = costmap_->getSizeInCellsX();
  for (const unsigned int index : path_indices) {
    const unsigned int map_x = index % width;
    const unsigned int map_y = index / width;

    geometry_msgs::msg::PoseStamped pose;
    pose.header = path.header;
    costmap_->mapToWorld(
      map_x, map_y, pose.pose.position.x, pose.pose.position.y);
    pose.pose.orientation.w = 1.0;
    path.poses.push_back(pose);
  }

  if (path.poses.size() == 1) {
    path.poses.front() = start;
    path.poses.front().header = path.header;
    if (std::hypot(
        goal.pose.position.x - start.pose.position.x,
        goal.pose.position.y - start.pose.position.y) > 1e-6)
    {
      auto exact_goal = goal;
      exact_goal.header = path.header;
      path.poses.push_back(exact_goal);
    }
  } else {
    path.poses.front() = start;
    path.poses.front().header = path.header;
    path.poses.back() = goal;
    path.poses.back().header = path.header;
  }

  if (path.poses.size() >= 3) {
    path.poses = removeCollinearPoints(path.poses);
    path.poses = simplifyLineOfSight(path.poses);
  }
  path.poses = resamplePath(path.poses);
  setPathOrientations(path.poses, goal.pose.orientation);
  for (auto & pose : path.poses) {
    pose.header = path.header;
  }
  return path;
}

bool AStarPlanner::search(
  const GridCell & start,
  const GridCell & goal,
  std::vector<unsigned int> & path_indices) const
{
  path_indices.clear();
  const int width = static_cast<int>(costmap_->getSizeInCellsX());
  const int height = static_cast<int>(costmap_->getSizeInCellsY());
  if (width <= 0 || height <= 0) {
    return false;
  }

  const auto in_bounds = [width, height](int x, int y) {
      return x >= 0 && x < width && y >= 0 && y < height;
    };
  if (!in_bounds(start.x, start.y) || !in_bounds(goal.x, goal.y)) {
    return false;
  }

  const unsigned int start_index =
    costmap_->getIndex(start.x, start.y);
  const unsigned int goal_index =
    costmap_->getIndex(goal.x, goal.y);
  if (isBlocked(start_index) || isBlocked(goal_index)) {
    const auto node = node_.lock();
    if (node) {
      RCLCPP_ERROR(
        node->get_logger(),
        "A* 起点或终点不可通行: start=(%d,%d) cost=%u, goal=(%d,%d) cost=%u, "
        "blocked_threshold=%u",
        start.x, start.y, static_cast<unsigned int>(costmap_->getCost(start_index)),
        goal.x, goal.y, static_cast<unsigned int>(costmap_->getCost(goal_index)),
        static_cast<unsigned int>(costmap_2d::INSCRIBED_INFLATED_OBSTACLE));
    }
    return false;
  }

  const size_t map_size = static_cast<size_t>(width) * height;
  std::vector<bool> closed(map_size, false);
  std::vector<double> g_score(
    map_size, std::numeric_limits<double>::infinity());
  std::vector<int> parent(map_size, -1);
  std::priority_queue<
    SearchNode, std::vector<SearchNode>, CompareSearchNode> open;

  g_score[start_index] = 0.0;
  open.push(
    SearchNode{
      start_index,
      std::hypot(goal.x - start.x, goal.y - start.y)});

  static constexpr int directions[8][2] = {
    {-1, 0}, {1, 0}, {0, 1}, {0, -1},
    {-1, 1}, {1, 1}, {-1, -1}, {1, -1}
  };

  while (!open.empty()) {
    const SearchNode current = open.top();
    open.pop();

    if (closed[current.index]) {
      continue;
    }
    if (current.index == goal_index) {
      break;
    }
    closed[current.index] = true;

    const int current_x = current.index % width;
    const int current_y = current.index / width;
    for (const auto & direction : directions) {
      const int next_x = current_x + direction[0];
      const int next_y = current_y + direction[1];
      if (!in_bounds(next_x, next_y)) {
        continue;
      }

      const unsigned int next_index =
        costmap_->getIndex(next_x, next_y);
      if (isBlocked(next_index)) {
        continue;
      }

      const bool diagonal =
        direction[0] != 0 && direction[1] != 0;
      if (diagonal) {
        const unsigned int side_x =
          costmap_->getIndex(current_x + direction[0], current_y);
        const unsigned int side_y =
          costmap_->getIndex(current_x, current_y + direction[1]);
        if (isBlocked(side_x) || isBlocked(side_y)) {
          continue;
        }
      }

      const double movement_cost = diagonal ? std::sqrt(2.0) : 1.0;
      const double tentative_g =
        g_score[current.index] + movement_cost + traversalCost(next_index);
      if (closed[next_index] || tentative_g >= g_score[next_index]) {
        continue;
      }

      parent[next_index] = static_cast<int>(current.index);
      g_score[next_index] = tentative_g;
      const double heuristic = std::hypot(
        goal.x - next_x, goal.y - next_y);
      open.push(SearchNode{next_index, tentative_g + heuristic});
    }
  }

  if (start_index != goal_index && parent[goal_index] == -1) {
    return false;
  }

  int index = static_cast<int>(goal_index);
  while (index != static_cast<int>(start_index)) {
    path_indices.push_back(static_cast<unsigned int>(index));
    index = parent[index];
    if (index < 0) {
      path_indices.clear();
      return false;
    }
  }
  path_indices.push_back(start_index);
  std::reverse(path_indices.begin(), path_indices.end());
  return true;
}

bool AStarPlanner::isBlocked(unsigned int index) const
{
  const unsigned char cost = costmap_->getCost(index);
  if (cost == costmap_2d::NO_INFORMATION) {
    return !allow_unknown_;
  }
  return cost >= costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
}

double AStarPlanner::traversalCost(unsigned int index) const
{
  const unsigned char cost = costmap_->getCost(index);
  if (cost == costmap_2d::NO_INFORMATION) {
    return 0.0;
  }

  // Preserve the old planner's 0-100 occupancy-grid cost scale.
  return static_cast<double>(cost) /
         costmap_2d::MAX_NON_OBSTACLE * 100.0;
}

bool AStarPlanner::hasLineOfSight(
  int x0, int y0, int x1, int y1) const
{
  const int width = static_cast<int>(costmap_->getSizeInCellsX());
  const int height = static_cast<int>(costmap_->getSizeInCellsY());
  const int abs_dx = std::abs(x1 - x0);
  const int abs_dy = std::abs(y1 - y0);
  const int x_step = x1 >= x0 ? 1 : -1;
  const int y_step = y1 >= y0 ? 1 : -1;
  int error = 0;

  while (true) {
    if (x0 < 0 || x0 >= width || y0 < 0 || y0 >= height) {
      return false;
    }

    const unsigned char cost =
      costmap_->getCost(static_cast<unsigned int>(x0), static_cast<unsigned int>(y0));
    if ((cost == costmap_2d::NO_INFORMATION && !allow_unknown_) ||
      (cost != costmap_2d::NO_INFORMATION &&
      cost >= line_of_sight_cost_threshold_))
    {
      return false;
    }

    if (x0 == x1 && y0 == y1) {
      return true;
    }

    if (abs_dx >= abs_dy) {
      x0 += x_step;
      error += abs_dy;
      if (2 * error >= abs_dx) {
        y0 += y_step;
        error -= abs_dx;
      }
    } else {
      y0 += y_step;
      error += abs_dx;
      if (2 * error >= abs_dy) {
        x0 += x_step;
        error -= abs_dy;
      }
    }
  }
}

std::vector<geometry_msgs::msg::PoseStamped>
AStarPlanner::removeCollinearPoints(
  const std::vector<geometry_msgs::msg::PoseStamped> & poses) const
{
  if (poses.size() < 3) {
    return poses;
  }

  std::vector<geometry_msgs::msg::PoseStamped> result;
  result.reserve(poses.size());
  result.push_back(poses.front());
  for (size_t index = 1; index + 1 < poses.size(); ++index) {
    const auto & previous = poses[index - 1].pose.position;
    const auto & current = poses[index].pose.position;
    const auto & next = poses[index + 1].pose.position;
    const double cross =
      (current.x - previous.x) * (next.y - current.y) -
      (current.y - previous.y) * (next.x - current.x);
    if (std::abs(cross) >= 1e-6) {
      result.push_back(poses[index]);
    }
  }
  result.push_back(poses.back());
  return result;
}

std::vector<geometry_msgs::msg::PoseStamped>
AStarPlanner::simplifyLineOfSight(
  const std::vector<geometry_msgs::msg::PoseStamped> & poses) const
{
  if (poses.size() < 3) {
    return poses;
  }

  std::vector<geometry_msgs::msg::PoseStamped> result;
  result.push_back(poses.front());
  size_t anchor = 0;
  while (anchor + 1 < poses.size()) {
    size_t candidate = poses.size() - 1;
    for (; candidate > anchor + 1; --candidate) {
      unsigned int start_x = 0;
      unsigned int start_y = 0;
      unsigned int end_x = 0;
      unsigned int end_y = 0;
      if (costmap_->worldToMap(
          poses[anchor].pose.position.x,
          poses[anchor].pose.position.y,
          start_x,
          start_y) &&
        costmap_->worldToMap(
          poses[candidate].pose.position.x,
          poses[candidate].pose.position.y,
          end_x,
          end_y) &&
        hasLineOfSight(start_x, start_y, end_x, end_y))
      {
        break;
      }
    }

    result.push_back(poses[candidate]);
    anchor = candidate;
  }
  return result;
}

std::vector<geometry_msgs::msg::PoseStamped>
AStarPlanner::resamplePath(
  const std::vector<geometry_msgs::msg::PoseStamped> & poses) const
{
  if (poses.empty() || poses.size() == 1 || sampling_distance_ <= 1e-6) {
    return poses;
  }

  std::vector<double> cumulative_distance(poses.size(), 0.0);
  for (size_t index = 1; index < poses.size(); ++index) {
    const auto & previous = poses[index - 1].pose.position;
    const auto & current = poses[index].pose.position;
    cumulative_distance[index] =
      cumulative_distance[index - 1] +
      std::hypot(current.x - previous.x, current.y - previous.y);
  }

  std::vector<geometry_msgs::msg::PoseStamped> result;
  result.push_back(poses.front());
  const double total_length = cumulative_distance.back();
  if (total_length <= 1e-6) {
    return result;
  }

  size_t segment_index = 1;
  for (double target_distance = sampling_distance_;
    target_distance < total_length;
    target_distance += sampling_distance_)
  {
    while (segment_index + 1 < cumulative_distance.size() &&
      cumulative_distance[segment_index] < target_distance)
    {
      ++segment_index;
    }

    const double segment_start =
      cumulative_distance[segment_index - 1];
    const double segment_length =
      cumulative_distance[segment_index] - segment_start;
    if (segment_length <= 1e-6) {
      continue;
    }

    const auto & start = poses[segment_index - 1].pose.position;
    const auto & end = poses[segment_index].pose.position;
    const double ratio =
      (target_distance - segment_start) / segment_length;
    auto pose = poses[segment_index - 1];
    pose.pose.position.x = start.x + ratio * (end.x - start.x);
    pose.pose.position.y = start.y + ratio * (end.y - start.y);
    result.push_back(pose);
  }

  const auto & last = result.back().pose.position;
  const auto & goal = poses.back().pose.position;
  if (std::hypot(goal.x - last.x, goal.y - last.y) > 1e-6) {
    result.push_back(poses.back());
  }
  return result;
}

void AStarPlanner::setPathOrientations(
  std::vector<geometry_msgs::msg::PoseStamped> & poses,
  const geometry_msgs::msg::Quaternion & goal_orientation) const
{
  if (poses.empty()) {
    return;
  }

  for (size_t index = 0; index + 1 < poses.size(); ++index) {
    const auto & current = poses[index].pose.position;
    const auto & next = poses[index + 1].pose.position;
    const double yaw = std::atan2(next.y - current.y, next.x - current.x);
    tf2::Quaternion orientation;
    orientation.setRPY(0.0, 0.0, yaw);
    poses[index].pose.orientation.x = orientation.x();
    poses[index].pose.orientation.y = orientation.y();
    poses[index].pose.orientation.z = orientation.z();
    poses[index].pose.orientation.w = orientation.w();
  }
  poses.back().pose.orientation = goal_orientation;
}

}  // namespace a_star_planner

PLUGINLIB_EXPORT_CLASS(a_star_planner::AStarPlanner, planner::GlobalPlanner)
