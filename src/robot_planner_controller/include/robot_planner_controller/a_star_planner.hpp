#ifndef A_STAR_PLANNER_NODE_HPP
#define A_STAR_PLANNER_NODE_HPP

#include <string>
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include <queue>
#include <vector>
#include <cmath>
#include <limits>
#include <algorithm>
#include <cstdlib>

namespace robot_planner_controller
{
class AStarPlanner
{
public:
    struct GridCell
    {
        int x;
        int y;
    };

    struct AStarNode
    {
        int index;
        double f;
    };

    struct CompareAStarNode
    {
        bool operator()(const AStarNode & a, const AStarNode & b) const
        {
            return a.f > b.f;  // f 小的优先
        }
    }; 

    explicit AStarPlanner();
    ~AStarPlanner();
    
    bool a_star_algorithm(nav_msgs::msg::OccupancyGrid map, double sampling_distance,
        GridCell start, GridCell goal, nav_msgs::msg::Path &origin_path,
        nav_msgs::msg::Path &smooth_path);
    bool has_line_of_sight(int x0, int y0, int x1, int y1);
    std::vector<geometry_msgs::msg::PoseStamped> remove_collinear_points(std::vector<geometry_msgs::msg::PoseStamped> poses);//删除共线点
    std::vector<geometry_msgs::msg::PoseStamped> simple_line_of_sight_points(std::vector<geometry_msgs::msg::PoseStamped> poses);//路径点之间无障碍直连
    std::vector<geometry_msgs::msg::PoseStamped> resample_path(std::vector<geometry_msgs::msg::PoseStamped> poses, double sampling_distance);//路径点重采样

    nav_msgs::msg::OccupancyGrid map_;
};
}

#endif