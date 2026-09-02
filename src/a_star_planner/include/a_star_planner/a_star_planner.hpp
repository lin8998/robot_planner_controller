#ifndef A_STAR_PLANNER__A_STAR_PLANNER_HPP_
#define A_STAR_PLANNER__A_STAR_PLANNER_HPP_

#include <memory>
#include <string>
#include <vector>

#include "costmap_2d/costmap_2d.hpp"
#include "costmap_2d/costmap_2d_ros.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "planner/global_planner.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"

namespace a_star_planner
{

/**
 * @brief Eight-connected A* global planner plugin.
 */
class AStarPlanner : public planner::GlobalPlanner
{
public:
  struct GridCell
  {
    int x;
    int y;
  };

  AStarPlanner() = default;
  ~AStarPlanner() override = default;

  void configure(
    const rclcpp::Node::WeakPtr & parent,
    const std::string & name,
    const std::shared_ptr<tf2_ros::Buffer> & tf,
    const std::shared_ptr<costmap_2d::Costmap2DROS> & costmap_ros) override;
  void cleanup() override;
  void activate() override;
  void deactivate() override;

  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal) override;

private:
  struct SearchNode
  {
    unsigned int index;
    double f;
  };

  struct CompareSearchNode
  {
    bool operator()(const SearchNode & lhs, const SearchNode & rhs) const
    {
      return lhs.f > rhs.f;
    }
  };

  bool search(
    const GridCell & start,
    const GridCell & goal,
    std::vector<unsigned int> & path_indices) const;
  bool isBlocked(unsigned int index) const;
  double traversalCost(unsigned int index) const;
  bool hasLineOfSight(int x0, int y0, int x1, int y1) const;

  std::vector<geometry_msgs::msg::PoseStamped> removeCollinearPoints(
    const std::vector<geometry_msgs::msg::PoseStamped> & poses) const;
  std::vector<geometry_msgs::msg::PoseStamped> simplifyLineOfSight(
    const std::vector<geometry_msgs::msg::PoseStamped> & poses) const;
  std::vector<geometry_msgs::msg::PoseStamped> resamplePath(
    const std::vector<geometry_msgs::msg::PoseStamped> & poses) const;
  void setPathOrientations(
    std::vector<geometry_msgs::msg::PoseStamped> & poses,
    const geometry_msgs::msg::Quaternion & goal_orientation) const;

  rclcpp::Node::WeakPtr node_;
  std::string name_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<costmap_2d::Costmap2DROS> costmap_ros_;
  costmap_2d::Costmap2D * costmap_{nullptr};

  double sampling_distance_{0.1};
  bool allow_unknown_{false};
  int line_of_sight_cost_threshold_{205};
};

}  // namespace a_star_planner

#endif  // A_STAR_PLANNER__A_STAR_PLANNER_HPP_
