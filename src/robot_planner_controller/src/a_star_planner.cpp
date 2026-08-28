#include "robot_planner_controller/a_star_planner.hpp"


namespace robot_planner_controller
{
/**
 * @brief A* 路径规划器构造函数。
 *
 * @param 无。
 * @return 无。
 */
AStarPlanner::AStarPlanner()
{
}

/**
 * @brief A* 路径规划器析构函数。
 *
 * @param 无。
 * @return 无。
 */
AStarPlanner::~AStarPlanner()
{
}

/**
 * @brief 在占据栅格地图上执行 A* 搜索，并生成原始路径和平滑重采样路径。
 *
 * @param map 用于规划的占据/代价地图，100 和 -1 视为不可通行。
 * @param sampling_distance 平滑路径重采样间距，单位 m。
 * @param start 起点栅格坐标。
 * @param goal 终点栅格坐标。
 * @param[out] origin_path 输出 A* 回溯得到的原始路径。
 * @param[out] smooth_path 输出删点、视线优化、重采样后的路径。
 * @return bool 规划成功返回 true，无法找到路径返回 false。
 */
bool AStarPlanner::a_star_algorithm(nav_msgs::msg::OccupancyGrid map, double sampling_distance,
        GridCell start, GridCell goal, nav_msgs::msg::Path &origin_path,
        nav_msgs::msg::Path &smooth_path)
{
    origin_path = nav_msgs::msg::Path{};
    smooth_path = nav_msgs::msg::Path{};

    std::priority_queue<AStarNode,std::vector<AStarNode>,CompareAStarNode> open_list_;//小顶堆
    std::vector<bool> closed_list_;
    std::vector<double> g_score_;
    std::vector<int> parent_;

    map_ = map;

    int width = map.info.width;
    int height = map.info.height;

    int size = width * height;
    if (width <= 0 || height <= 0 || map.info.resolution <= 0.0 ||
        map.data.size() != static_cast<size_t>(size)) {
        return false;
    }

    auto is_grid_in_bounds = [width, height](const GridCell & cell) {
        return cell.x >= 0 && cell.x < width && cell.y >= 0 && cell.y < height;
    };

    if (!is_grid_in_bounds(start) || !is_grid_in_bounds(goal)) {
        return false;
    }

    auto is_blocked_cell = [&map, width](const GridCell & cell) {
        const int index = cell.y * width + cell.x;
        return map.data[index] == 100 || map.data[index] == -1;
    };

    // A* 本体也自检起终点，避免其他调用者绕过 ControllerNode 的输入检查。
    if (is_blocked_cell(start) || is_blocked_cell(goal)) {
        return false;
    }

    closed_list_.assign(size, false);
    g_score_.assign(size, std::numeric_limits<double>::infinity());
    parent_.assign(size, -1);

    int start_index = start.y * width + start.x;

    AStarNode node;
    node.index = start_index;
    g_score_[node.index] = 0 + map.data[start_index];
    node.f = g_score_[node.index] + std::abs(start.x-goal.x) + std::abs(start.y-goal.y);
    open_list_.push(node);

    int index;
    double f,g,h,g_temp;
    int child_index,child_x,child_y;
    int iterator = 0;

    while(!open_list_.empty())
    {
        iterator++;
        AStarNode current = open_list_.top();//取出最小f值节点继续扩展8邻居
        open_list_.pop();

        if(current.index == (goal.y*width+goal.x))//找到了目标节点
        {
            break;
        }

        if (closed_list_[current.index]) {
            continue;
        }
        closed_list_[current.index] = true;

        // 采用 8 邻接扩展；斜向移动时额外检查相邻直向栅格，避免从障碍物墙角切过去。
        for(int i=0; i<8; i++)
        {
            switch(i)
            {
                case 0://左
                    child_index = current.index - 1;
                    g_temp = 1;
                    if((0 == current.index%width)||(100 == map.data[child_index])
                        ||(-1 == map.data[child_index])) {
                        continue;
                    }
                    break;
                case 1://右
                    child_index = current.index + 1;
                    g_temp = 1;
                    if(((width-1) == current.index%width)||(100 == map.data[child_index])
                        ||(-1 == map.data[child_index])) {
                        continue;
                    }
                    break;
                case 2://上
                    child_index = current.index + width;
                    g_temp = 1;
                    if(((height-1) == current.index/width)||(100 == map.data[child_index])
                        ||(-1 == map.data[child_index])) {
                        continue;
                    }
                    break;
                case 3://下
                    child_index = current.index - width;
                    g_temp = 1;
                    if((0 == current.index/width)||(100 == map.data[child_index])
                        ||(-1 == map.data[child_index])) {
                        continue;
                    }
                    break;
                case 4://左上
                    child_index = current.index + width - 1;
                    g_temp = std::sqrt(2.0);
                    if((0 == current.index%width)||
                        ((height-1) == current.index/width)||
                        (100 == map.data[child_index])||
                        (-1 == map.data[child_index])||
                        (100 == map.data[current.index - 1])||
                        (100 == map.data[current.index + width])||
                        (-1 == map.data[current.index - 1])||
                        (-1 == map.data[current.index + width])) {
                        continue;
                    }
                    break;
                case 5://右上
                    child_index = current.index + width + 1;
                    g_temp = std::sqrt(2.0);
                    if(((width-1) == current.index%width)||
                        ((height-1) == current.index/width)||
                        (100 == map.data[child_index])||
                        (-1 == map.data[child_index])||
                        (100 == map.data[current.index + 1])||
                        (100 == map.data[current.index + width])||
                        (-1 == map.data[current.index + 1])||
                        (-1 == map.data[current.index + width])) {
                        continue;
                    }
                    break;
                case 6://左下
                    child_index = current.index - width - 1;
                    g_temp = std::sqrt(2.0);
                    if((0 == current.index%width)||
                        (0 == current.index/width)||
                        (100 == map.data[child_index])||
                        (-1 == map.data[child_index])||
                        (100 == map.data[current.index - 1])||
                        (100 == map.data[current.index - width])||
                        (-1 == map.data[current.index - 1])||
                        (-1 == map.data[current.index - width])) {
                        continue;
                    }
                    break;
                case 7://右下
                    child_index = current.index - width + 1;
                    g_temp = std::sqrt(2.0);
                    if(((width-1) == current.index%width)||
                        (0 == current.index/width)||
                        (100 == map.data[child_index])||
                        (-1 == map.data[child_index])||
                        (100 == map.data[current.index + 1])||
                        (100 == map.data[current.index - width])||
                        (-1 == map.data[current.index + 1])||
                        (-1 == map.data[current.index - width])) {
                        continue;
                    }
                    break;
                default:
                    continue;
                    break;
            }

            child_x = child_index % width;
            child_y = child_index / width;

            // g 包含移动代价和地图代价值，h 使用到目标栅格的欧氏距离。
            g = g_temp + map.data[child_index] + g_score_[current.index];
            h = std::hypot(child_x - goal.x,
               child_y - goal.y);
            f = g + h;

            if((!closed_list_[child_index])&&(g_score_[child_index] > g))//当前节点已有父节点
            {
                parent_[child_index] = current.index;
                g_score_[child_index] = g;
                open_list_.push(AStarNode{child_index, f});
            }
        }
    }

    // 从终点沿 parent_ 回溯到起点，若中途 parent 为 -1 表示没有连通路径。
    std::vector<int> path_indices;
    index = goal.y*width+goal.x;
    while(index != (start.x + start.y*width))
    {
        path_indices.push_back(index);
        index = parent_[index];
        if (index == -1) {
            return false;  // 没找到路径
        }
    }
    path_indices.push_back(start_index);
    std::reverse(path_indices.begin(), path_indices.end());

    origin_path.header.frame_id = "map";

    for (int index : path_indices) {
        int x = index % width;
        int y = index / width;

        geometry_msgs::msg::PoseStamped pose;
        pose.header = origin_path.header;

        pose.pose.position.x =
            map.info.origin.position.x + (x + 0.5) * map.info.resolution;
        pose.pose.position.y =
            map.info.origin.position.y + (y + 0.5) * map.info.resolution;
        pose.pose.position.z = 0.0;
        pose.pose.orientation.w = 1.0;
        origin_path.poses.push_back(pose);
    }

    smooth_path = origin_path;

    if (smooth_path.poses.size() >= 3) {

        // 先删除共线点，再尝试用无碰撞直连减少拐点数量。
        smooth_path.poses = remove_collinear_points(smooth_path.poses);
        smooth_path.poses = simple_line_of_sight_points(smooth_path.poses);
    }

    smooth_path.poses = resample_path(smooth_path.poses, sampling_distance);
    return true;
}

/**
 * @brief 删除路径中前后共线的中间点，减少冗余路径点。
 *
 * @param poses 输入路径点序列。
 * @return std::vector<geometry_msgs::msg::PoseStamped> 删除共线点后的路径点序列。
 */
std::vector<geometry_msgs::msg::PoseStamped> AStarPlanner::remove_collinear_points(std::vector<geometry_msgs::msg::PoseStamped> poses)//删除共线点
{
    if (poses.size() < 3) {
        return poses;
    }

    std::vector<geometry_msgs::msg::PoseStamped> path_temp;
    //删除路径共线点
    path_temp.push_back(poses.front());

    for(size_t i=1; i<poses.size()-1; i++)
    {
        const auto & A = poses[i - 1].pose.position;
        const auto & B = poses[i].pose.position;
        const auto & C = poses[i + 1].pose.position;

        double cross =
        (B.x - A.x) * (C.y - B.y) -
        (B.y - A.y) * (C.x - B.x);
        if (std::abs(cross) >= 1e-6) {
            path_temp.push_back(poses[i]);
        }
    }
    path_temp.push_back(poses.back());
    return path_temp;
}

/**
 * @brief 使用视线检测删除可直连的中间路径点。
 *
 * @param poses 输入路径点序列。
 * @return std::vector<geometry_msgs::msg::PoseStamped> 视线优化后的路径点序列。
 */
std::vector<geometry_msgs::msg::PoseStamped> AStarPlanner::simple_line_of_sight_points(std::vector<geometry_msgs::msg::PoseStamped> poses)//路径点之间无障碍直连
{
    if (poses.size() < 2) {
        return poses;
    }

    const int width = static_cast<int>(map_.info.width);
    const int height = static_cast<int>(map_.info.height);
    if (width <= 0 || height <= 0 || map_.info.resolution <= 0.0 ||
        map_.data.size() != static_cast<size_t>(width * height)) {
        return poses;
    }

    std::vector<geometry_msgs::msg::PoseStamped> path_temp;
    path_temp.push_back(poses.front());

    int x0,y0,x1,y1;
    //两点间不穿障碍直接连接
    for(size_t i=0; i<poses.size()-1; )
    {
        const auto & A = poses[i].pose.position;
        x0 = static_cast<int>(
                std::floor((A.x - map_.info.origin.position.x) / map_.info.resolution));
        y0 = static_cast<int>(
            std::floor((A.y - map_.info.origin.position.y) / map_.info.resolution));

        x1 = static_cast<int>(
            std::floor((poses.back().pose.position.x - map_.info.origin.position.x) / map_.info.resolution));
        y1 = static_cast<int>(
            std::floor((poses.back().pose.position.y - map_.info.origin.position.y) / map_.info.resolution));

        if(true == has_line_of_sight(x0,y0,x1,y1))//和终点直连无障碍
        {
            // 当前点能直接连到终点时，后续中间点都可以省略。
            break;
        }

        for(size_t j=i+1; j<poses.size(); j++)
        {
            const auto & B = poses[j].pose.position;
            x1 = static_cast<int>(
                std::floor((B.x - map_.info.origin.position.x) / map_.info.resolution));
            y1 = static_cast<int>(
                std::floor((B.y - map_.info.origin.position.y) / map_.info.resolution));
            if(false == has_line_of_sight(x0,y0,x1,y1))//直连有障碍
            {
                if(j == i+1)
                {
                    return poses;
                }
                path_temp.push_back(poses[j-1]);
                i = j - 1;
                break;
            }
        }
    }
    path_temp.push_back(poses.back());
    return path_temp;
}

/**
 * @brief 使用 Bresenham 栅格遍历检查两点之间是否无障碍直连。
 *
 * @param x0 起点栅格 x 坐标。
 * @param y0 起点栅格 y 坐标。
 * @param x1 终点栅格 x 坐标。
 * @param y1 终点栅格 y 坐标。
 * @return bool 两点间所有经过栅格均可通行返回 true，否则返回 false。
 */
bool AStarPlanner::has_line_of_sight(int x0, int y0, int x1, int y1)
{
    int width = static_cast<int>(map_.info.width);
    int height = static_cast<int>(map_.info.height);
    const auto & data = map_.data;
    if (width <= 0 || height <= 0 ||
        data.size() != static_cast<size_t>(width * height)) {
        return false;
    }

    int abs_dx = std::abs(x1 - x0);
    int abs_dy = std::abs(y1 - y0);
    int x_step = (x1 >= x0) ? 1 : -1;
    int y_step = (y1 >= y0) ? 1 : -1;

    int error = 0;
    int x=x0,y=y0;

    while (true) {
        if (x < 0 || x >= width || y < 0 || y >= height) {
            return false;
        }
        int index = x + y * width;

        if (data[index] == -1 || data[index] >= 80) {//设计80是因为防止过度靠近外切圆膨胀区
            return false;
        }

        if (x == x1 && y == y1) {
            break;
        }

        // 然后执行 Bresenham 步进
        if(abs_dx>=abs_dy)//x主轴
        {
            x += x_step;
            error += abs_dy;
            if(2*error >= abs_dx)
            {
                y += y_step;
                error -= abs_dx;  // X 主轴
            }
        }
        else
        {
            y += y_step;
            error += abs_dx;
            if(2*error >= abs_dy)
            {
                x += x_step;
                error -= abs_dy;  // Y 主轴
            }
        }
    }
    return true;
}

/**
 * @brief 按固定距离对路径做全局累计弧长重采样。
 *
 * @param poses 输入路径点序列。
 * @param sampling_distance 目标采样间距，单位 m。
 * @return std::vector<geometry_msgs::msg::PoseStamped> 重采样后的路径点序列。
 */
std::vector<geometry_msgs::msg::PoseStamped> AStarPlanner::resample_path(std::vector<geometry_msgs::msg::PoseStamped> poses, double sampling_distance)//路径点重采样
{
    std::vector<geometry_msgs::msg::PoseStamped> path_temp;
    if (poses.empty()) {
        return path_temp;
    }

    if (poses.size() == 1 || sampling_distance <= 1e-6) {
        return poses;
    }

    // 先计算从起点到每个原始路径点的累计弧长，避免逐段重采样造成点距不均。
    std::vector<double> cumulative_dist(poses.size(), 0.0);
    for(size_t i=1; i<poses.size(); i++)
    {
        const auto & A = poses[i-1].pose.position;
        const auto & B = poses[i].pose.position;
        cumulative_dist[i] = cumulative_dist[i-1] + std::hypot(B.x - A.x, B.y - A.y);
    }

    const double total_length = cumulative_dist.back();
    path_temp.push_back(poses.front());
    if (total_length <= 1e-6) {
        return path_temp;
    }

    size_t segment_index = 1;
    for (double target_dist = sampling_distance; target_dist < total_length; target_dist += sampling_distance) {
        while(segment_index < cumulative_dist.size()-1 &&
            cumulative_dist[segment_index] < target_dist)
        {
            segment_index++;
        }

        const double segment_start_dist = cumulative_dist[segment_index-1];
        const double segment_length = cumulative_dist[segment_index] - segment_start_dist;
        if (segment_length <= 1e-6) {
            continue;
        }

        const auto & A = poses[segment_index-1].pose.position;
        const auto & B = poses[segment_index].pose.position;
        const double t = (target_dist - segment_start_dist) / segment_length;

        // 在目标弧长所在的原始线段内做线性插值，生成等间距路径点。
        geometry_msgs::msg::PoseStamped P = poses[segment_index-1];
        P.pose.position.x = A.x + t * (B.x - A.x);
        P.pose.position.y = A.y + t * (B.y - A.y);
        P.pose.orientation.w = 1.0;
        path_temp.push_back(P);
    }

    const auto & last = path_temp.back().pose.position;
    const auto & goal = poses.back().pose.position;
    if (std::hypot(goal.x - last.x, goal.y - last.y) > 1e-6) {
        path_temp.push_back(poses.back());
    }
    return path_temp;
}
}
