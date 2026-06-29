#include "robot_planner_controller/a_star_planner.hpp"


namespace robot_planner_controller
{
AStarPlanner::AStarPlanner()
{
}

AStarPlanner::~AStarPlanner()
{
    
}

bool AStarPlanner::a_star_algorithm(nav_msgs::msg::OccupancyGrid map, double sampling_distance,
        GridCell start, GridCell goal, nav_msgs::msg::Path &origin_path, 
        nav_msgs::msg::Path &smooth_path)
{
    std::priority_queue<AStarNode,std::vector<AStarNode>,CompareAStarNode> open_list_;//小顶堆
    std::vector<bool> closed_list_; 
    std::vector<double> g_score_;
    std::vector<int> parent_;

    map_ = map;

    int width = map.info.width;
    int height = map.info.height;

    int size = width * height;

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

        smooth_path.poses = remove_collinear_points(smooth_path.poses);
        smooth_path.poses = simple_line_of_sight_points(smooth_path.poses);
    }

    smooth_path.poses = resample_path(smooth_path.poses, sampling_distance);
    return true;
}

std::vector<geometry_msgs::msg::PoseStamped> AStarPlanner::remove_collinear_points(std::vector<geometry_msgs::msg::PoseStamped> poses)//删除共线点
{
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

std::vector<geometry_msgs::msg::PoseStamped> AStarPlanner::simple_line_of_sight_points(std::vector<geometry_msgs::msg::PoseStamped> poses)//路径点之间无障碍直连
{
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

bool AStarPlanner::has_line_of_sight(int x0, int y0, int x1, int y1)
{
    int width = map_.info.width;
    const auto & data = map_.data;

    int abs_dx = std::abs(x1 - x0);
    int abs_dy = std::abs(y1 - y0);
    int x_step = (x1 >= x0) ? 1 : -1;
    int y_step = (y1 >= y0) ? 1 : -1;

    int error = 0;
    int x=x0,y=y0;

    while (true) {
        if (x < 0 || x >= width || y < 0 || y >= map_.info.height) {
            return false;
        }
        int index = x + y * width;

        if (data[index] == -1 || data[index] >= 80) {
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

std::vector<geometry_msgs::msg::PoseStamped> AStarPlanner::resample_path(std::vector<geometry_msgs::msg::PoseStamped> poses, double sampling_distance)//路径点重采样
{
    std::vector<geometry_msgs::msg::PoseStamped> path_temp;
    //路径点重采样
    for(int i=0; i<poses.size()-1; i++)
    {
        const auto A = poses[i];
        const auto B = poses[i+1];
        path_temp.push_back(A);
        double distance = std::hypot(B.pose.position.x - A.pose.position.x, B.pose.position.y - A.pose.position.y);
        geometry_msgs::msg::PoseStamped P;
        if(distance > 1e-6)
        {
            for (double d = sampling_distance; d < distance; d += sampling_distance) {
                double t = d / distance;
                P.pose.position.x = A.pose.position.x + t * (B.pose.position.x - A.pose.position.x);
                P.pose.position.y = A.pose.position.y + t * (B.pose.position.y - A.pose.position.y);

                P.pose.orientation.w = 1.0;
                path_temp.push_back(P);
            }
        }
    }
    path_temp.push_back(poses.back());
    return path_temp;
}
}
