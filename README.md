# PracticeProject

`PracticeProject` 是一个模块化 ROS2 导航工程。当前版本参考 Nav2 的分层和插件化设计，将v1.0.0版本单节点中的代价地图、全局规划、路径跟踪、导航状态机拆分为独立功能包。系统通过 `NavigateToPose` Action 接收导航目标，依次调用规划和控制 Action，使用 A* 全局规划插件生成路径，再使用 Regulated Pure Pursuit 控制插件跟踪至目标位姿。

操作系统：Ubuntu 22.04  
软件环境：ROS2 Humble  
机器人：TurtleBot3 Waffle  
仿真环境：TurtleBot3 六角迷宫

## 版本说明

- `v1.0.0`：单功能包版本，规划、控制、障碍处理和状态机集成在 `robot_planner_controller` 节点中。

- 当前版本：分包重构版本，将功能拆分为代价地图、规划服务器、规划插件、控制服务器、控制插件、状态机、Navigator 和 Bringup。

`v1.0.0` 的 README 和源码可通过 Git 标签查看：

```bash
git show v1.0.0:src/robot_planner_controller/README.md
```

## 坐标系

- `map` 坐标系：全局地图坐标系，用于全局代价地图、导航目标和全局路径。
- `odom` 坐标系：局部连续坐标系，用于 rolling window 局部代价地图和路径跟踪。
- `base_footprint` 坐标系：机器人底盘坐标系，x 轴指向机器人前方，y 轴指向机器人左方。
- `base_scan` 坐标系：激光雷达坐标系，雷达数据在加入代价地图前会转换到目标 costmap 坐标系。

## 系统架构

导航请求的调用关系如下：

NavigateToPose Action Client
  -> navigator
  -> state_machine
       -> PlanningState
          -> ComputePathToPose Action
          -> planner_server
          -> a_star_planner
          -> global_costmap
       -> FollowPathState
          -> FollowPath Action
          -> controller_server
          -> regulated_pure_pursuit_controller
          -> local_costmap
          -> /cmd_vel
       -> LocalizationRecoveryState（满足定位异常碰撞条件时）
          -> 沿历史 odom 轨迹低速往返
          -> /cmd_vel

`planner_server` 和 `controller_server` 分别创建 `global_costmap` 和 `local_costmap` 实例，并直接共享各自 `Costmap2DROS` 创建的 TF Buffer。

## 主要功能

- 分层代价地图
  - `Costmap2D` 负责二维代价数据存储、坐标转换和线段写入等基础操作。
  - `LayeredCostmap` 负责管理图层和 master costmap。
  - `StaticLayer`、`ObstacleLayer` 和 `InflationLayer` 通过 pluginlib 加载。
  - `Costmap2DROS` 负责参数、TF、定时更新、发布和图层实例化。
  - 代价值使用 Nav2 格式：`FREE_SPACE=0`、`INSCRIBED_INFLATED_OBSTACLE=253`、`LETHAL_OBSTACLE=254`、`NO_INFORMATION=255`。
- 全局代价地图
  - 使用 `map` 坐标系，默认非 rolling window。
  - 叠加 `StaticLayer`、`ObstacleLayer` 和 `InflationLayer`。
  - 默认更新和发布频率均为 1 Hz。
- 局部代价地图
  - 使用 `odom` 坐标系，默认为 3 m x 3 m rolling window。
  - 叠加 `ObstacleLayer` 和 `InflationLayer`。
  - 默认更新频率为 5 Hz，发布频率为 2 Hz。
- 路径规划
  - `planner_server` 提供 `ComputePathToPose` Action Server，并通过 pluginlib 加载全局规划器。
  - 规划前等待 `global_costmap` 处于 current 状态，超时或无法获得起点 TF 时终止规划。
  - `a_star_planner` 使用 8 邻接 A* 搜索，禁止斜向穿越障碍物墙角。
  - A* 会拒绝越界、致命障碍或内切膨胀区内的起点和终点。
  - 对搜索路径进行共线点删除、视线简化和固定弧长重采样，并设置路径点航向。
- 路径跟踪
  - `controller_server` 提供 `FollowPath` Action Server，并通过 pluginlib 加载控制器。
  - 控制前等待 `local_costmap` 和 `/odom` 有效；跟踪期间持续检查 costmap、TF 和里程计数据新鲜度。
  - 使用路径剩余弧长和当前速度发布 `FollowPath` feedback。
  - 进入位置和航向容差后发布零速并返回跟踪成功。
- Regulated Pure Pursuit 控制
  - 根据当前线速度、前方配置距离内的最大路径曲率和横向偏差计算自适应前视距离。
  - 航向与前视点误差超过进入阈值时原地转向，并持续对齐到退出阈值以内再前进。
  - 进入终点位置容差后锁存终点航向对齐状态；仅在位置偏离超过安全退出距离时才恢复路径跟踪，避免定位微小漂移造成反复切换和左右旋转。
  - 默认最高线速度为 0.4 m/s；根据终点距离、当前点至前视点区间内的最大路径曲率以及横向偏差共同限制线速度，最终采用各限制中的最小值。
  - 横向偏差不超过 0.02 m 时不额外限速，0.02～0.08 m 内按平方曲线降速，达到 0.08 m 时限制到最低 0.03 m/s。
  - 计算速度指令后，预测到前视点或最大允许时间内的运动轨迹，并使用带安全余量的 Waffle 多边形 footprint 检查平移和旋转碰撞。
  - 预测碰撞时记录预测时刻、位姿、代价值和速度，并通过 `/controller_server/collision_failure` 通知状态机。
- 导航状态机
  - `navigator` 提供 `NavigateToPose` Action Server，发布当前位姿、导航时间、剩余距离和预计剩余时间 feedback。
  - `state_machine` 本身不是 ROS 节点，由 Navigator 创建并加载状态插件。
  - 各状态通过强类型 `StatePorts` 只读取声明的输入并写入声明的输出，不直接访问完整 Blackboard。
  - `FollowPathState` 保存 odom 历史轨迹，并以激光端点与静态地图障碍的匹配率维护定位异常标志：匹配率低于 0.75 时立即置为异常，高于 0.75 连续 2 帧后恢复正常。它还比较同一采样周期内 map 位姿变化与 odom 运动增量；定位创新量超过 0.06 m 或 3° 且激光匹配不良时同样置为异常。
  - 定位异常标志本身不会中止导航；只有控制器因预测碰撞失败、定位异常标志有效且历史轨迹长度足够时，才请求定位恢复。
  - 当前包含实验性的 `LocalizationRecoveryState`。该功能用于 Gazebo 工况验证，参数和策略尚未完成稳定性调优，不应视为通用定位恢复方案。

## 状态机

Navigator 默认以 20 Hz 频率 tick 状态机：

| 状态 | 功能 |
| --- | --- |
| `Idle` | 空闲状态，等待新的 `NavigateToPose` 目标 |
| `Planning` | 从自身输入端口读取目标和 `planner_id`，发送 `ComputePathToPose` 请求，成功后把规划路径写入输出端口 |
| `FollowPath` | 读取路径并发送 `FollowPath` 请求；记录 odom 历史、维护激光-地图匹配状态，并把剩余距离和当前速度写回 feedback 端口 |
| `LocalizationRecovery` | 沿最近最多 0.30 m 的历史 odom 轨迹以 0.05 m/s 后退再前进，默认最多往返 2 次；运动方向存在近障碍时停止，定位恢复正常时提前结束 |

默认状态流程：

```text
Idle -> Planning -> FollowPath -> 成功 -> Idle
                       |
                       +-- 定位异常导致预测碰撞 --> LocalizationRecovery
                                                    |
                                                    +--> FollowPath（继续原路径）
```

`Planning` 失败会直接结束任务。`FollowPath` 的普通失败也会结束任务；只有“预测碰撞 + 定位异常 + 历史轨迹足够”同时成立时才进入 `LocalizationRecovery`。恢复成功后不重新规划，而是继续跟踪原全局路径；恢复失败、超过最多恢复次数、取消或抛出异常时返回 `Idle` 并结束对外 Action。

## 代码结构

| 功能包 | 功能 |
| --- | --- |
| `costmap_2d` | `Costmap2D`、`LayeredCostmap`、`Costmap2DROS`、分层插件和 `FootprintCollisionChecker` |
| `planner` | 全局规划器插件基类、`ComputePathToPose` Action Server 和 global costmap 管理 |
| `a_star_planner` | 8 邻接 A* 全局规划插件、路径简化和重采样 |
| `controller` | 控制器插件基类、`FollowPath` Action Server、里程计检查和 local costmap 管理 |
| `regulated_pure_pursuit_controller` | 自适应前视 Regulated Pure Pursuit 控制插件和预测碰撞检查 |
| `state_machine` | 状态插件基类、状态管理器、受限端口和 `Idle/Planning/FollowPath/LocalizationRecovery` 状态插件 |
| `navigator` | `NavigateToPose` Action Server、状态机驱动、取消传递和导航 feedback/result |
| `bringup` | 整体启动文件和集中参数文件 |

## ROS 接口

### Action

| Action 名称 | Action 类型 | 提供者 | 用途 |
| --- | --- | --- | --- |
| `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | `navigator` | 对外导航目标接口 |
| `/compute_path_to_pose` | `nav2_msgs/action/ComputePathToPose` | `planner_server` | `PlanningState` 请求全局路径 |
| `/follow_path` | `nav2_msgs/action/FollowPath` | `controller_server` | `FollowPathState` 请求路径跟踪 |

### 订阅话题

| 话题 | 消息类型 | 用途 |
| --- | --- | --- |
| `/map` | `nav_msgs/msg/OccupancyGrid` | `StaticLayer` 静态地图数据 |
| `/scan` | `sensor_msgs/msg/LaserScan` | 全局和局部 `ObstacleLayer` 障碍观测 |
| `/odom` | `nav_msgs/msg/Odometry` | `controller_server` 当前速度和数据新鲜度检查 |
| `/controller_server/collision_failure` | `std_msgs/msg/Bool` | `FollowPathState` 接收控制器预测碰撞失败原因 |

### 发布话题

| 话题 | 消息类型 | 用途 |
| --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | 机器人速度指令 |
| `/plan` | `nav_msgs/msg/Path` | 规划成功后发布的全局路径 |
| `/global_path_smooth_marker` | `visualization_msgs/msg/Marker` | 全局跟踪路径点可视化 |
| `/lookahead_point_marker` | `visualization_msgs/msg/Marker` | RPP 当前前视点可视化 |
| `/cmd_marker` | `visualization_msgs/msg/Marker` | 实际发布线速度和角速度文本 |
| `/controller_server/collision_failure` | `std_msgs/msg/Bool` | 控制器因预测轨迹碰撞终止跟踪时发布失败标志 |
| `/navigator/localization_error` | `std_msgs/msg/Bool` | 具有 transient-local 持久性的定位异常状态，供恢复状态读取 |
| `/global_costmap` | `nav2_msgs/msg/Costmap` | Nav2 代价值格式的全局代价地图 |
| `/global_costmap_grid` | `nav_msgs/msg/OccupancyGrid` | 便于 RViz 显示的全局代价地图 |
| `/local_costmap` | `nav2_msgs/msg/Costmap` | Nav2 代价值格式的局部代价地图 |
| `/local_costmap_grid` | `nav_msgs/msg/OccupancyGrid` | 便于 RViz 显示的局部代价地图 |

## TF 要求

运行前需要保证 TF 树能够提供以下转换：

- `map` 到 `base_footprint`，用于全局代价地图、Navigator 反馈和全局规划起点。
- `odom` 到 `base_footprint`，用于 local costmap rolling window 和控制器位姿。
- 激光雷达坐标系（通常为 `base_scan`）到 `map` 和 `odom`，用于全局和局部障碍图层。
- `base_scan` 到 `base_footprint` 通常是机器人模型发布的 static TF，不做新鲜度超时判断。

`Costmap2DROS` 会检查机器人动态 TF 与当前 ROS 时间的偏差。TF 缺失、过旧或超前过多时，costmap 不会继续更新。

## 参数

集中参数文件位于：

```text
src/bringup/params/navigator.yaml
```

该文件包含：

- `planner_server` 与 `GridBased` A* 规划插件参数。
- `global_costmap` 和全局图层参数。
- `controller_server` 与 `FollowPath` RPP 控制插件参数。
- `local_costmap` 和局部图层参数。
- `navigator` 和状态插件参数。

当前控制与定位恢复相关的主要默认参数为：

| 参数 | 默认值 | 说明 |
| --- | ---: | --- |
| `controller_server.FollowPath.max_linear_speed` | `0.4` | 直线段最高线速度，单位 m/s |
| `controller_server.FollowPath.curvature_preview_distance` | `0.5` | 自适应前视距离计算使用的曲率预览距离，单位 m |
| `controller_server.FollowPath.lateral_error_slowdown_start` | `0.02` | 开始根据横向偏差降速的阈值，单位 m |
| `controller_server.FollowPath.lateral_error_slowdown_end` | `0.08` | 横向偏差限速达到最低速度的阈值，单位 m |
| `navigator.FollowPath.bad_match_ratio` | `0.75` | 低于该激光-地图匹配率时设置定位异常标志 |
| `navigator.FollowPath.good_confirmation_scans` | `2` | 清除定位异常标志所需的连续良好匹配帧数 |
| `navigator.LocalizationRecovery.motion_speed` | `0.05` | 恢复往返速度，单位 m/s |
| `navigator.LocalizationRecovery.retreat_distance` | `0.30` | 每次沿历史轨迹后退的最大距离，单位 m |
| `navigator.LocalizationRecovery.round_trips` | `2` | 后退再前进的最大往返次数 |

工程根目录下的 `param/config.yaml` 和 `param/path.yaml` 为旧版开发阶段保留文件，当前 Bringup 默认使用 `src/bringup/params/navigator.yaml`。

## 编译

在工作空间根目录执行：

```bash
colcon build --symlink-install
source install/setup.bash
```

## 运行

先启动仿真、地图、定位、激光雷达、里程计和 TF，然后在工作空间根目录执行：

```bash
source install/setup.bash
ros2 launch bringup navigation_launch.py
```

可以覆盖默认参数文件或仿真时间：

```bash
ros2 launch bringup navigation_launch.py \
  params_file:=/absolute/path/to/navigator.yaml \
  use_sim_time:=true
```

使用 Nav2 RViz 导航目标工具，或者通过命令行发送目标：

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 1.0, y: 1.0}, orientation: {w: 1.0}}}}" \
  --feedback
```

节点在 `global_costmap`、`local_costmap`、`/odom` 和必要 TF 有效前不会输出非零速度。

## 调试命令

检查 Action Server：

```bash
ros2 action list -t
ros2 action info /navigate_to_pose
ros2 action info /compute_path_to_pose
ros2 action info /follow_path
```

检查代价地图和传感器频率：

```bash
ros2 topic hz /global_costmap_grid
ros2 topic hz /local_costmap_grid
ros2 topic hz /scan
ros2 topic hz /odom
```

检查 TF：

```bash
ros2 run tf2_ros tf2_echo map base_footprint
ros2 run tf2_ros tf2_echo odom base_footprint
```

从 rosbag 导出 `/cmd_vel` 线速度和角速度曲线：

```bash
python3 scripts/plot_cmd_vel_bag.py <bag目录> \
  --output-dir cmd_vel_report
```

脚本使用 rosbag 记录时间作为横轴，生成 `cmd_vel.csv` 和
`cmd_vel.svg`。SVG 中分别显示 `linear.x` 和 `angular.z` 的阶梯曲线。

## 单元测试

当前分包版本以完成架构拆分和功能隔离为主，尚未把 `v1.0.0` 的单元测试迁移到各个新功能包。旧版测试可在 `v1.0.0` 标签中查看。

新版后续应按包分别补充：

- `costmap_2d` 数据结构、图层更新和碰撞检查测试。
- `a_star_planner` 搜索、越界、路径简化和重采样测试。
- `regulated_pure_pursuit_controller` 前视点、速度限制、原地转向和碰撞预测测试。
- `planner_server`、`controller_server`、`state_machine` 和 `navigator` 的 Action 及状态转换测试。
