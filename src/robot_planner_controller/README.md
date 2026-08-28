# robot_planner_controller

`robot_planner_controller` 是单体ROS2功能包。该版本在一个节点中订阅静态栅格地图/机器人里程计/激光雷达扫描结果信息和目标点信息，进行路径规划和跟踪控制，跟踪过程中对静动态障碍物进行停车等待、路径纠偏和动态重规划，实现自主前进行驶至目标点的功能。

操作系统：ubuntu 22.04
软件环境：ros humble
机器人：waffle
仿真环境：六角迷宫

## 坐标系
- map坐标系：东北天坐标系，原点在map配置文件指定位置。
- odom坐标系：东北天坐标系，以软件运行时的机器人初始位置为原点。
- base_footprint坐标系：x轴为机器人前方，y轴指向机器人左方，z轴指天。以机器人轮廓中心为原点。
- base_scan坐标系：x轴为激光雷达前方，y轴指向激光雷达左方，z轴指天。以激光雷达中心为原点。

## 主要功能

- 地图处理
  - 接收静态占据栅格地图，并计算每个空闲栅格到最近静态障碍物的距离地图。
  - 根据机器人外切圆半径、安全距离和膨胀参数生成静态膨胀地图。
  - 接收激光雷达扫描结果，把指定距离内且未被判断为静态障碍物的360度激光点加入静态栅格地图中，生成包含动态障碍的动态膨胀地图。前方指定角度范围只用于路径运动时的动态障碍判断。
- 路径规划
  - 检查规划起点、终点、地图尺寸和未知栅格等非法输入。
  - 使用 8 邻接 A* 搜索全局路径，并阻止斜向穿越障碍物墙角。
  - 对 A* 原始路径进行共线点删除、视线简化和固定弧长重采样。
- 路径跟踪
  - 使用自适应前视距离的Pure Pursuit 算法计算速度指令。
  - 根据路径曲率和机器人速度调节前视距离。
  - 邻近终点开始减速，进入终点容差停车。
  - 起步和路径跟踪过程中航向误差过大时先原地旋转。
  - 跟踪过程中与路径横向偏差过大时，慢速回到路径上，如果叠加航向偏差过大，则先原地旋转。
  - 根据路径曲率限制线速度。
- 障碍处理
  - 原地旋转时检查360度静态和动态障碍物距离，小于安全阈值则发零速。
  - 检查360度静态障碍物，小于碰撞预警距离且未触发前方硬停车时，进入RECOVERY_TO_PATH进行慢速路径纠偏。主要是应对窄路径上离侧方障碍物过近，如果不纠偏，就可能进一步触发碰撞硬停车。
  - 检测机器人前方指定角度范围内的静态障碍物，小于硬停车阈值时发零速并进入RECOVERY状态，RECOVERY状态暂时不执行恢复动作。
  - 检测机器人360度范围内的动态障碍物，如果与机器人的距离小于外切圆硬安全阈值，则发零速并进入WAIT_OBSTACLE状态，等待动态障碍物离开硬安全范围，不进行超时重规划。
  - 检测机器人前方指定角度范围内的动态障碍物。如果与机器人距离小于预警阈值并且与路径距离小于安全阈值，则发零速并进入WAIT_OBSTACLE状态，持续等待超过10秒后使用动态膨胀地图重新规划。如果动态障碍物离路径较远，只有进入外切圆硬安全范围时才停车等待，否则继续跟踪，不区分原始路径和重规划路径。
- 可靠性处理
  - 检测 ROS 仿真时钟跳变，并重置依赖时间连续性的内部状态。
  - 检查 `/odom`、`/scan` 和动态 TF 的新鲜度；数据缺失或超时时发布零速。
  - 节点退出前连续发布零速，降低最后一帧速度指令丢失的风险。
- 显示处理
  - 发布静态膨胀地图。
  - 发布动态膨胀地图。
  - 发布原始规划路径和简化重采样后的跟踪路径。
  - 发布前视点和控制命令值，状态阶段。

## 状态机

节点以 50 ms 周期运行以下状态：

| 状态 | 功能 |
| --- | --- |
| `IDLE` | 系统启动时处于空闲状态。地图和定位有效时，收到/goal_pose消息后进入PLAN_PATH状态；条件未满足时先保存目标并保持当前状态 |
| `PLAN_PATH` | 在静态膨胀地图上执行首次规划 |
| `ALIGN_HEADING` | PLAN_PATH规划成功后进入ALIGN_HEADING状态，原地旋转，使机器人朝向前视点 |
| `FOLLOW_PATH` | ALIGN_HEADING状态中如果机器人和路径航向差小于阈值进入FOLLOW_PATH状态，跟踪简化重采样后的路径并进行碰撞检查 |
| `WAIT_OBSTACLE` | 等待阻塞路径、距离机器人过近或影响原地旋转的动态障碍物。只有前方动态障碍物阻塞路径时才会在等待超时后进入REPLAN_PATH，单纯距离过近或影响旋转时只停车等待障碍物离开。 |
| `REPLAN_PATH` | 在包含动态障碍的膨胀地图上重新规划 |
| `RECOVERY_TO_PATH` | 在FOLLOW_PATH状态下，如果机器人进入360度静态障碍物软碰撞预警范围但未触发前方硬停车，或路径横向偏差大于安全阈值，则进入恢复至路径状态。采用原地旋转和慢速前进的方式回归到路径上。 |
| `RECOVERY` | 与静态障碍物存在硬碰撞风险时进入RECOVERY状态，当前状态为空，后续再添加恢复处理 |

## 代码结构

| 文件 | 功能 |
| --- | --- |
| `src/controller_node.cpp` | ROS 接口、TF、状态机、规划与控制流程、障碍处理 |
| `src/a_star_planner.cpp` | A* 搜索、路径简化和固定弧长重采样 |
| `src/path_tracking_utils.cpp` | 最近路径点、横向误差、曲率和前视点计算 |
| `src/pure_pursuit_controller.cpp` | 终点减速、曲率限速和 Pure Pursuit 控制量计算 |
| `src/collision_utils.cpp` | 静态障碍距离地图、地图膨胀和碰撞检查 |
| `include/robot_planner_controller/transform_provider.hpp` | 可替换的 TF 查询接口，便于单元测试打桩 |
| `test/` | 各算法模块和 ControllerNode 的 GTest 单元测试 |
| `scripts/` | 单元测试覆盖率生成脚本 |

## ROS 接口

### 订阅话题

| 话题 | 消息类型 | 用途 |
| --- | --- | --- |
| `/map` | `nav_msgs/msg/OccupancyGrid` | 静态地图 |
| `/scan` | `sensor_msgs/msg/LaserScan` | 动态障碍检测 |
| `/odom` | `nav_msgs/msg/Odometry` | 当前速度和里程计数据新鲜度检测 |
| `/goal_pose` | `geometry_msgs/msg/PoseStamped` | 导航目标点 |

### 发布话题

| 话题 | 消息类型 | 用途 |
| --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | 机器人速度指令 |
| `/path` | `nav_msgs/msg/Path` | A* 原始路径 |
| `/smooth_path` | `nav_msgs/msg/Path` | 简化并按固定弧长重采样后的跟踪路径 |
| `/inflated_map` | `nav_msgs/msg/OccupancyGrid` | 静态障碍膨胀地图 |
| `/dynamic_obstacle_map` | `nav_msgs/msg/OccupancyGrid` | 动态障碍膨胀地图 |
| `/global_path_marker` | `visualization_msgs/msg/Marker` | 原始路径可视化 |
| `/global_path_smooth_marker` | `visualization_msgs/msg/Marker` | 简化重采样后的路径可视化 |
| `/lookahead_point_marker` | `visualization_msgs/msg/Marker` | 当前前视点可视化 |
| `/cmd_marker` | `visualization_msgs/msg/Marker` | 速度、横向误差和状态信息可视化 |

该旧版使用 `/goal_pose` 接收目标，不提供 NavigateToPose Action 接口。

## TF 要求

运行前需要保证 TF 树能够提供以下变换：

- `map` 到 `base_footprint`
- 激光雷达坐标系（通常为 `base_scan`）到 `map`
- 激光雷达坐标系到 `base_footprint`

`base_scan` 到 `base_footprint` 通常应由 static TF 发布。`map`、`odom` 和 `base_footprint` 之间的动态变换应由定位和底盘节点持续更新。

## 参数

示例参数位于工作空间根目录的 `param/config.yaml`。

## 运行

先启动地图、定位、激光雷达、里程计和 TF，然后在工作空间根目录执行：

```bash
source install/setup.bash
ros2 run robot_planner_controller robot_planner_controller_node \
  --ros-args --params-file "$PWD/param/config.yaml"
```

在 RViz 中设置初始位姿并通过 2D Goal Pose 发布 `/goal_pose` 后，节点将进行规划和路径跟踪。机器人在首次收到有效 `/map`、`/odom`、`/scan` 和定位 TF 之前不会运动。

## 单元测试

运行全部测试：

```bash
colcon build --packages-select robot_planner_controller --cmake-args -DBUILD_TESTING=ON
colcon test --packages-select robot_planner_controller --ctest-args --output-on-failure
colcon test-result --verbose
```

包内包含以下测试目标：

- `test_a_star_planner`
- `test_collision_utils`
- `test_controller_node`
- `test_path_tracking_utils`
- `test_pure_pursuit_controller`

## 覆盖率报告

安装 `lcov` 后，可一次运行全部单元测试并生成 HTML 覆盖率报告：

```bash
cd ~/MyWorkSpace/备份/PracticeProject
REPORT_DIR="$PWD/coverage_report" \
  ./src/robot_planner_controller/scripts/coverage_all_unit_tests.sh
xdg-open coverage_report/index.html
```

`build_cov_all/`、`install_cov_all/` 和 `coverage_report/` 是生成文件，不应提交到 Git 仓库。
