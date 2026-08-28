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
    /**
     * @brief 栅格坐标，x 表示列，y 表示行。
     */
    struct GridCell
    {
        int x;
        int y;
    };

    /**
     * @brief A* open list 节点，index 为一维栅格索引，f 为总代价。
     */
    struct AStarNode
    {
        int index;
        double f;
    };

    /**
     * @brief priority_queue 比较器，使 f 值小的节点优先弹出。
     */
    struct CompareAStarNode
    {
        /**
         * @brief 比较两个 A* 节点的 f 值。
         *
         * @param a 第一个节点。
         * @param b 第二个节点。
         * @return bool a 的 f 值更大时返回 true，使小 f 节点优先。
         */
        bool operator()(const AStarNode & a, const AStarNode & b) const
        {
            return a.f > b.f;  // f 小的优先
        }
    };

    /**
     * @brief 构造 A* 规划器。
     */
    explicit AStarPlanner();

    /**
     * @brief 析构 A* 规划器。
     */
    ~AStarPlanner();

    /**
     * @brief 执行 A* 搜索并输出原始路径和平滑路径。
     */
    bool a_star_algorithm(nav_msgs::msg::OccupancyGrid map, double sampling_distance,
        GridCell start, GridCell goal, nav_msgs::msg::Path &origin_path,
        nav_msgs::msg::Path &smooth_path);

    /**
     * @brief 检查两栅格点之间是否可无障碍直连。
     */
    bool has_line_of_sight(int x0, int y0, int x1, int y1);

    /**
     * @brief 删除路径中的共线冗余点。
     */
    std::vector<geometry_msgs::msg::PoseStamped> remove_collinear_points(std::vector<geometry_msgs::msg::PoseStamped> poses);//删除共线点

    /**
     * @brief 删除可通过视线直连跳过的中间路径点。
     */
    std::vector<geometry_msgs::msg::PoseStamped> simple_line_of_sight_points(std::vector<geometry_msgs::msg::PoseStamped> poses);//路径点之间无障碍直连

    /**
     * @brief 按固定间距对路径做重采样。
     */
    std::vector<geometry_msgs::msg::PoseStamped> resample_path(std::vector<geometry_msgs::msg::PoseStamped> poses, double sampling_distance);//路径点重采样

    nav_msgs::msg::OccupancyGrid map_;
};
}

#endif
