#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "robot_planner_controller/controller_node.hpp"

namespace
{

class FakeTransformProvider : public robot_planner_controller::TransformProvider
{
public:
  bool should_succeed{true};
  int call_count{0};
  std::string last_target_frame;
  std::string last_source_frame;
  geometry_msgs::msg::TransformStamped transform;
  bool use_target_frame_transforms{false};
  geometry_msgs::msg::TransformStamped map_transform;
  geometry_msgs::msg::TransformStamped base_footprint_transform;

  bool lookupTransform(
    const std::string & target_frame,
    const std::string & source_frame,
    const tf2::TimePoint & time,
    geometry_msgs::msg::TransformStamped & transform_out,
    std::string & error_msg) override
  {
    (void)time;
    ++call_count;
    last_target_frame = target_frame;
    last_source_frame = source_frame;

    if (!should_succeed) {
      error_msg = "fake transform failure";
      return false;
    }

    if (use_target_frame_transforms && target_frame == "map") {
      transform_out = map_transform;
    } else if (use_target_frame_transforms && target_frame == "base_footprint") {
      transform_out = base_footprint_transform;
    } else {
      transform_out = transform;
    }
    error_msg.clear();
    return true;
  }
};

class ControllerNodeTest : public ::testing::Test
{
public:
  static std::shared_ptr<robot_planner_controller::ControllerNode> shared_node_;

protected:
  static void SetUpTestSuite()
  {
    setenv("ROS_LOG_DIR", "/tmp", 1);
    if (!rclcpp::ok()) {
      int argc = 0;
      char ** argv = nullptr;
      rclcpp::init(argc, argv);
    }
  }

  static void TearDownTestSuite()
  {
    shared_node_.reset();
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }

};

std::shared_ptr<robot_planner_controller::ControllerNode> ControllerNodeTest::shared_node_;

geometry_msgs::msg::TransformStamped makeTransform(double x, double y, double yaw)
{
  geometry_msgs::msg::TransformStamped transform;
  transform.transform.translation.x = x;
  transform.transform.translation.y = y;
  transform.transform.rotation.z = std::sin(yaw * 0.5);
  transform.transform.rotation.w = std::cos(yaw * 0.5);
  return transform;
}

builtin_interfaces::msg::Time makeStamp(const rclcpp::Time & time)
{
  const int64_t nanoseconds = time.nanoseconds();
  builtin_interfaces::msg::Time stamp;
  stamp.sec = static_cast<int32_t>(nanoseconds / 1000000000LL);
  stamp.nanosec = static_cast<uint32_t>(nanoseconds % 1000000000LL);
  return stamp;
}

geometry_msgs::msg::PoseStamped makePose(double x, double y)
{
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "map";
  pose.pose.position.x = x;
  pose.pose.position.y = y;
  pose.pose.orientation.w = 1.0;
  return pose;
}

nav_msgs::msg::Path makePath(const std::vector<std::pair<double, double>> & points)
{
  nav_msgs::msg::Path path;
  path.header.frame_id = "map";
  for (const auto & point : points) {
    path.poses.push_back(makePose(point.first, point.second));
  }
  return path;
}

nav_msgs::msg::OccupancyGrid makeMap(int width, int height, double resolution)
{
  nav_msgs::msg::OccupancyGrid map;
  map.header.frame_id = "map";
  map.info.width = width;
  map.info.height = height;
  map.info.resolution = resolution;
  map.info.origin.orientation.w = 1.0;
  map.data.assign(static_cast<size_t>(width * height), 0);
  return map;
}

sensor_msgs::msg::LaserScan makeScan(
  const std::vector<float> & ranges,
  double angle_min,
  double angle_increment)
{
  sensor_msgs::msg::LaserScan scan;
  scan.header.frame_id = "base_scan";
  scan.angle_min = static_cast<float>(angle_min);
  scan.angle_increment = static_cast<float>(angle_increment);
  scan.range_min = 0.0F;
  scan.range_max = 10.0F;
  scan.ranges = ranges;
  return scan;
}

void setDefaultParameters(const std::shared_ptr<robot_planner_controller::ControllerNode> & node)
{
  node->xy_goal_tolerance_ = 0.15;
  node->slow_down_distance_ = 0.6;
  node->min_linear_speed_ = 0.03;
  node->max_linear_speed_ = 0.11;
  node->static_collision_margin_ = 0.5;
  node->static_stop_margin_ = 0.25;
  node->static_stop_forward_angle_ = 0.785;
  node->dynamic_collision_margin_ = 0.5;
  node->yaw_align_threshold_ = 0.5;
  node->k_yaw_ = 0.5;
  node->base_ld_ = 0.45;
  node->min_ld_ = 0.3;
  node->max_ld_ = 0.8;
  node->k_v_ = 1.8;
  node->k_c_ = 0.08;
  node->dynamic_path_clearance_ = 0.3;
  node->dynamic_detect_range_ = 1.2;
  node->dynamic_static_localization_tolerance_ = 0.15;
  node->dynamic_static_laser_tolerance_ = 0.02;
  node->dynamic_static_filter_margin_ = 0.05;
  node->dynamic_obstacle_timeout_ = 0.5;
  node->dynamic_tf_timeout_ = 0.5;
  node->odom_timeout_ = 0.1;
  node->scan_timeout_ = 0.5;
  node->path_relocalize_distance_ = 0.3;
  node->robot_radius_ = 0.22;
  node->safety_margin_ = 0.05;
  node->sampling_distance_ = 0.1;
  node->inflation_radius_ = 0.7;
  node->k_ = 10.0;
  node->obstacle_scan_angle_left_ = -1.047;
  node->obstacle_scan_angle_right_ = 1.047;
  node->max_dynamic_scan_dist_ = 2.0;
  node->min_dynamic_scan_dist_ = 0.3;
  node->max_horizon_error_ = 0.22;
  node->look_ahead_dist_ = 0.0;
}

void setMapAndDistanceFields(
  const std::shared_ptr<robot_planner_controller::ControllerNode> & node,
  const nav_msgs::msg::OccupancyGrid & map)
{
  node->map_ = map;
  node->static_distance_map_ = robot_planner_controller::compute_distance_map_to_obstacle(map);
  node->inflated_map_ = robot_planner_controller::compute_inflated_map(
    map,
    node->robot_radius_,
    node->safety_margin_,
    node->inflation_radius_,
    node->k_);
  node->has_map_ = true;
}

void setSafeStaticWorld(const std::shared_ptr<robot_planner_controller::ControllerNode> & node)
{
  auto map = makeMap(30, 30, 0.1);
  map.data[29 * 30 + 29] = 100;
  setMapAndDistanceFields(node, map);
}

void setTrackingPath(const std::shared_ptr<robot_planner_controller::ControllerNode> & node)
{
  node->global_path_ = makePath({{0.0, 0.0}, {1.0, 0.0}, {2.0, 0.0}, {3.0, 0.0}});
  node->curvatures_.assign(node->global_path_.poses.size(), 0.0);
  node->last_near_point_index_ = 0;
  node->robot_x_ = 0.0;
  node->robot_y_ = 0.0;
  node->robot_yaw_ = 0.0;
  node->goal_x_ = 3.0;
  node->goal_y_ = 0.0;
  node->has_goal_ = true;
}

std::shared_ptr<robot_planner_controller::ControllerNode> makeNode(
  const std::shared_ptr<FakeTransformProvider> & fake_transform)
{
  if (!ControllerNodeTest::shared_node_) {
    auto options = rclcpp::NodeOptions();
    options.use_global_arguments(false);
    options.enable_rosout(false);
    options.start_parameter_services(false);
    options.start_parameter_event_publisher(false);
    ControllerNodeTest::shared_node_ =
      std::make_shared<robot_planner_controller::ControllerNode>(
      options,
      fake_transform,
      false);
  }

  fake_transform->call_count = 0;
  fake_transform->last_target_frame.clear();
  fake_transform->last_source_frame.clear();
  fake_transform->use_target_frame_transforms = false;
  fake_transform->map_transform = makeTransform(0.0, 0.0, 0.0);
  fake_transform->base_footprint_transform = makeTransform(0.0, 0.0, 0.0);

  auto node = ControllerNodeTest::shared_node_;
  fake_transform->transform.header.stamp = makeStamp(node->now());
  fake_transform->map_transform.header.stamp = makeStamp(node->now());
  setDefaultParameters(node);
  node->transform_provider_ = fake_transform;
  node->state_ = robot_planner_controller::ControllerNode::IDLE;
  node->last_state_ = robot_planner_controller::ControllerNode::IDLE;
  node->wait_obstacle_reason_ =
    robot_planner_controller::ControllerNode::WaitObstacleReason::NONE;
  node->has_map_ = false;
  node->has_goal_ = false;
  node->has_location_ = false;
  node->path_replan_ = false;
  node->wait_dynamic_scan_after_replan_ = false;
  node->path_file_.clear();
  node->initial_heading_aligned_ = false;
  node->last_near_point_index_ = 0;
  node->horizon_error_ = 0.0;
  node->goal_x_ = 0.0;
  node->goal_y_ = 0.0;
  node->robot_x_ = 0.0;
  node->robot_y_ = 0.0;
  node->robot_yaw_ = 0.0;
  node->min_front_sector_dynamic_obstacle_dist_ = std::numeric_limits<double>::infinity();
  node->min_surrounding_dynamic_obstacle_dist_ = std::numeric_limits<double>::infinity();
  node->min_front_dynamic_obstacle_path_dist_ = std::numeric_limits<double>::infinity();
  node->has_dynamic_obstacle_observation_ = false;
  node->last_dynamic_obstacle_update_time_ = std::chrono::steady_clock::now();
  node->has_odom_msg_ = false;
  node->has_scan_msg_ = false;
  node->last_odom_update_time_ = std::chrono::steady_clock::now();
  node->last_scan_update_time_ = std::chrono::steady_clock::now();
  node->wait_obstacle_start_ = false;
  node->global_path_ = nav_msgs::msg::Path{};
  node->robot_pos_ = nav_msgs::msg::Odometry{};
  node->map_ = nav_msgs::msg::OccupancyGrid{};
  node->inflated_map_ = nav_msgs::msg::OccupancyGrid{};
  node->dynamic_obstacle_map_ = nav_msgs::msg::OccupancyGrid{};
  node->static_distance_map_.clear();
  node->dynamic_distance_map_.clear();
  node->curvatures_.clear();
  return node;
}

}  // namespace

TEST_F(ControllerNodeTest, NavStateNameReturnsReadableNames)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);

  EXPECT_STREQ(node->navStateName(robot_planner_controller::ControllerNode::IDLE), "IDLE");
  EXPECT_STREQ(node->navStateName(robot_planner_controller::ControllerNode::PLAN_PATH), "PLAN_PATH");
  EXPECT_STREQ(
    node->navStateName(robot_planner_controller::ControllerNode::ALIGN_HEADING),
    "ALIGN_HEADING");
  EXPECT_STREQ(node->navStateName(robot_planner_controller::ControllerNode::FOLLOW_PATH), "FOLLOW_PATH");
  EXPECT_STREQ(node->navStateName(robot_planner_controller::ControllerNode::RECOVERY), "RECOVERY");
  EXPECT_STREQ(
    node->navStateName(robot_planner_controller::ControllerNode::WAIT_OBSTACLE),
    "WAIT_OBSTACLE");
  EXPECT_STREQ(
    node->navStateName(robot_planner_controller::ControllerNode::RECOVERY_TO_PATH),
    "RECOVERY_TO_PATH");
  EXPECT_STREQ(node->navStateName(robot_planner_controller::ControllerNode::REPLAN_PATH), "REPLAN_PATH");
  EXPECT_STREQ(
    node->navStateName(static_cast<robot_planner_controller::ControllerNode::NavState>(999)),
    "UNKNOWN");
}

TEST_F(ControllerNodeTest, RobotOdomCallbackStoresOdomWithoutLookingUpTf)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  const auto odom = std::make_shared<nav_msgs::msg::Odometry>();
  odom->twist.twist.linear.x = 0.12;

  node->robot_odom_callback(odom);

  EXPECT_EQ(fake_transform->call_count, 0);
  EXPECT_FALSE(node->has_location_);
  EXPECT_TRUE(node->has_odom_msg_);
  EXPECT_NEAR(node->robot_pos_.twist.twist.linear.x, 0.12, 1e-9);
}

TEST_F(ControllerNodeTest, UpdateRobotPoseFromTfUpdatesMapPose)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  fake_transform->transform = makeTransform(1.2, -0.4, 0.7);
  const auto node = makeNode(fake_transform);
  fake_transform->transform.header.stamp = makeStamp(node->now());

  EXPECT_TRUE(node->updateRobotPoseFromTf());

  EXPECT_TRUE(node->has_location_);
  EXPECT_EQ(fake_transform->call_count, 1);
  EXPECT_EQ(fake_transform->last_target_frame, "map");
  EXPECT_EQ(fake_transform->last_source_frame, "base_footprint");
  EXPECT_NEAR(node->robot_x_, 1.2, 1e-9);
  EXPECT_NEAR(node->robot_y_, -0.4, 1e-9);
  EXPECT_NEAR(node->robot_yaw_, 0.7, 1e-9);
}

TEST_F(ControllerNodeTest, UpdateRobotPoseFromTfRejectsStaleTransform)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  fake_transform->transform = makeTransform(1.2, -0.4, 0.7);
  const auto node = makeNode(fake_transform);
  const rclcpp::Time stale_time =
    node->now() - rclcpp::Duration::from_seconds(node->dynamic_tf_timeout_ + 0.1);
  fake_transform->transform.header.stamp =
    makeStamp(stale_time);
  node->has_location_ = true;

  EXPECT_FALSE(node->updateRobotPoseFromTf());
  EXPECT_FALSE(node->has_location_);
  EXPECT_EQ(fake_transform->call_count, 1);
}

TEST_F(ControllerNodeTest, UpdateRobotPoseFromTfLeavesLocationInvalidWhenTransformFails)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  fake_transform->should_succeed = false;
  const auto node = makeNode(fake_transform);

  node->robot_x_ = 5.0;
  node->robot_y_ = 6.0;
  node->has_location_ = true;

  EXPECT_FALSE(node->updateRobotPoseFromTf());
  EXPECT_FALSE(node->has_location_);
  EXPECT_EQ(fake_transform->call_count, 1);
  EXPECT_DOUBLE_EQ(node->robot_x_, 5.0);
  EXPECT_DOUBLE_EQ(node->robot_y_, 6.0);
}

TEST_F(ControllerNodeTest, MapCallbackUpdatesDistanceAndInflatedMaps)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  auto map = std::make_shared<nav_msgs::msg::OccupancyGrid>(makeMap(3, 3, 0.1));
  map->data[4] = 100;

  node->map_callback(map);

  EXPECT_TRUE(node->has_map_);
  EXPECT_EQ(node->map_.data.size(), 9u);
  EXPECT_EQ(node->static_distance_map_.size(), 9u);
  EXPECT_EQ(node->inflated_map_.data.size(), 9u);
  EXPECT_DOUBLE_EQ(node->static_distance_map_[4], 0.0);
  EXPECT_EQ(node->inflated_map_.data[4], 100);
}

TEST_F(ControllerNodeTest, GoalCallbackSetsPlanStateWhenMapAndLocationAreReady)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  const auto goal = std::make_shared<geometry_msgs::msg::PoseStamped>(makePose(2.0, 3.0));

  node->has_map_ = true;
  node->has_location_ = true;
  node->path_replan_ = true;
  node->last_near_point_index_ = 7;
  node->goal_pos_callback(goal);

  EXPECT_TRUE(node->has_goal_);
  EXPECT_DOUBLE_EQ(node->goal_x_, 2.0);
  EXPECT_DOUBLE_EQ(node->goal_y_, 3.0);
  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::PLAN_PATH);
  EXPECT_FALSE(node->path_replan_);
  EXPECT_EQ(node->last_near_point_index_, 0);
}

TEST_F(ControllerNodeTest, GoalCallbackWaitsWhenMapOrLocationIsMissing)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  const auto goal = std::make_shared<geometry_msgs::msg::PoseStamped>(makePose(2.0, 3.0));

  node->has_map_ = false;
  node->has_location_ = true;
  node->state_ = robot_planner_controller::ControllerNode::IDLE;
  node->goal_pos_callback(goal);

  EXPECT_TRUE(node->has_goal_);
  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::IDLE);

  node->has_map_ = true;
  node->has_location_ = false;
  node->goal_pos_callback(goal);

  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::IDLE);
}

TEST_F(ControllerNodeTest, HandleIdleTransitionsToPlanOnlyWhenInputsAreReady)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);

  node->handleIdle();
  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::IDLE);

  node->has_map_ = true;
  node->has_location_ = true;
  node->has_goal_ = true;
  node->handleIdle();

  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::PLAN_PATH);
}

TEST_F(ControllerNodeTest, CheckStaticForwardObstacleDetectsFrontObstacle)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  node->map_ = makeMap(10, 10, 0.1);
  node->map_.data[5 * 10 + 7] = 100;
  node->robot_x_ = 0.55;
  node->robot_y_ = 0.55;
  node->robot_yaw_ = 0.0;
  node->static_stop_forward_angle_ = 0.4;

  const auto result = node->checkStaticForwardObstacle(0.3);

  EXPECT_FALSE(result.is_safe);
  EXPECT_NEAR(result.static_obstacle_distance, 0.15, 1e-6);
}

TEST_F(ControllerNodeTest, CheckStaticForwardObstacleTreatsUnknownAsFrontObstacle)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  node->map_ = makeMap(10, 10, 0.1);
  node->map_.data[5 * 10 + 7] = -1;
  node->robot_x_ = 0.55;
  node->robot_y_ = 0.55;
  node->robot_yaw_ = 0.0;
  node->static_stop_forward_angle_ = 0.4;

  const auto result = node->checkStaticForwardObstacle(0.3);

  EXPECT_FALSE(result.is_safe);
  EXPECT_NEAR(result.static_obstacle_distance, 0.15, 1e-6);
}

TEST_F(ControllerNodeTest, CheckStaticForwardObstacleUsesCellRectangleDistance)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  node->map_ = makeMap(10, 10, 0.1);
  node->map_.data[5 * 10 + 8] = 100;
  node->robot_x_ = 0.55;
  node->robot_y_ = 0.55;
  node->robot_yaw_ = 0.0;
  node->static_stop_forward_angle_ = 0.2;

  const auto result = node->checkStaticForwardObstacle(0.26);

  EXPECT_FALSE(result.is_safe);
  EXPECT_NEAR(result.static_obstacle_distance, 0.25, 1e-6);
}

TEST_F(ControllerNodeTest, CheckStaticForwardObstacleIgnoresRearObstacle)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  node->map_ = makeMap(10, 10, 0.1);
  node->map_.data[5 * 10 + 3] = 100;
  node->robot_x_ = 0.55;
  node->robot_y_ = 0.55;
  node->robot_yaw_ = 0.0;
  node->static_stop_forward_angle_ = 0.4;

  const auto result = node->checkStaticForwardObstacle(0.3);

  EXPECT_TRUE(result.is_safe);
}

TEST_F(ControllerNodeTest, CollisionCheckCoversSafeAndUnsafeCompatibilityWrapper)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);

  setSafeStaticWorld(node);
  node->robot_x_ = 0.2;
  node->robot_y_ = 0.2;
  EXPECT_TRUE(node->collision_check());

  auto near_map = makeMap(10, 10, 0.1);
  near_map.data[5 * 10 + 6] = 100;
  setMapAndDistanceFields(node, near_map);
  node->robot_x_ = 0.55;
  node->robot_y_ = 0.55;
  node->static_collision_margin_ = 0.2;
  EXPECT_FALSE(node->collision_check());
}

TEST_F(ControllerNodeTest, HandleRecoveryLeavesStateUnchanged)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  node->state_ = robot_planner_controller::ControllerNode::RECOVERY;
  node->last_state_ = robot_planner_controller::ControllerNode::FOLLOW_PATH;

  node->handleRecovery();

  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::RECOVERY);
  EXPECT_EQ(node->last_state_, robot_planner_controller::ControllerNode::FOLLOW_PATH);
}

TEST_F(ControllerNodeTest, HandleWaitObstacleDynamicReasonReturnsToPreviousStateWhenClear)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  node->state_ = robot_planner_controller::ControllerNode::WAIT_OBSTACLE;
  node->last_state_ = robot_planner_controller::ControllerNode::FOLLOW_PATH;
  node->wait_obstacle_reason_ =
    robot_planner_controller::ControllerNode::WaitObstacleReason::DYNAMIC_PATH_BLOCKED;
  node->min_front_sector_dynamic_obstacle_dist_ = node->dynamic_collision_margin_ + 0.1;
  node->min_front_dynamic_obstacle_path_dist_ = 0.0;
  node->wait_obstacle_start_ = true;
  node->wait_obstacle_steady_start_time_ =
    std::chrono::steady_clock::now() - std::chrono::seconds(11);

  node->handleWaitObstacle();

  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::FOLLOW_PATH);
  EXPECT_FALSE(node->wait_obstacle_start_);
  EXPECT_EQ(
    node->wait_obstacle_reason_,
    robot_planner_controller::ControllerNode::WaitObstacleReason::NONE);
}

TEST_F(ControllerNodeTest, FindLookAheadPointTransformsPathPointWithFakeTf)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  fake_transform->transform = makeTransform(0.0, 0.0, 0.0);
  const auto node = makeNode(fake_transform);
  node->global_path_ = makePath({{0.0, 0.0}, {0.25, 0.0}, {0.5, 0.0}, {0.75, 0.0}});
  node->curvatures_.assign(node->global_path_.poses.size(), 0.0);
  node->robot_x_ = 0.0;
  node->robot_y_ = 0.0;
  node->last_near_point_index_ = 0;
  node->robot_pos_.twist.twist.linear.x = 0.0;

  double look_ahead_x = 0.0;
  double look_ahead_y = 0.0;
  const bool found = node->find_look_ahead_point_trans_robot_axixs(
    look_ahead_x,
    look_ahead_y);

  EXPECT_TRUE(found);
  EXPECT_EQ(fake_transform->last_target_frame, "base_footprint");
  EXPECT_EQ(fake_transform->last_source_frame, "map");
  EXPECT_NEAR(node->look_ahead_dist_, 0.45, 1e-9);
  EXPECT_NEAR(look_ahead_x, 0.5, 1e-9);
  EXPECT_NEAR(look_ahead_y, 0.0, 1e-9);
}

TEST_F(ControllerNodeTest, FindLookAheadPointReturnsFalseWhenTransformFails)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  fake_transform->should_succeed = false;
  const auto node = makeNode(fake_transform);
  node->global_path_ = makePath({{0.0, 0.0}, {1.0, 0.0}});
  node->curvatures_.assign(node->global_path_.poses.size(), 0.0);

  double look_ahead_x = 0.0;
  double look_ahead_y = 0.0;

  EXPECT_FALSE(node->find_look_ahead_point_trans_robot_axixs(look_ahead_x, look_ahead_y));
}

TEST_F(ControllerNodeTest, FindLookAheadPointReturnsFalseWhenTransformIsStale)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  fake_transform->transform = makeTransform(0.0, 0.0, 0.0);
  const auto node = makeNode(fake_transform);
  fake_transform->transform.header.stamp =
    makeStamp(node->now() - rclcpp::Duration::from_seconds(node->dynamic_tf_timeout_ + 0.1));
  node->global_path_ = makePath({{0.0, 0.0}, {0.25, 0.0}, {0.5, 0.0}, {0.75, 0.0}});
  node->curvatures_.assign(node->global_path_.poses.size(), 0.0);

  double look_ahead_x = 0.0;
  double look_ahead_y = 0.0;

  EXPECT_FALSE(node->find_look_ahead_point_trans_robot_axixs(look_ahead_x, look_ahead_y));
  EXPECT_EQ(fake_transform->last_target_frame, "base_footprint");
  EXPECT_EQ(fake_transform->last_source_frame, "map");
}

TEST_F(ControllerNodeTest, AcceptPlannedPathWithValidPathSetsAlignHeading)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  auto origin_path = makePath({{0.0, 0.0}, {1.0, 0.0}});
  auto smooth_path = makePath({{0.0, 0.0}, {0.5, 0.0}, {1.0, 0.0}});

  node->wait_obstacle_start_ = true;
  node->wait_obstacle_reason_ =
    robot_planner_controller::ControllerNode::WaitObstacleReason::DYNAMIC_PATH_BLOCKED;
  node->accept_planned_path(origin_path, smooth_path);

  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::ALIGN_HEADING);
  EXPECT_FALSE(node->initial_heading_aligned_);
  EXPECT_FALSE(node->wait_obstacle_start_);
  EXPECT_EQ(
    node->wait_obstacle_reason_,
    robot_planner_controller::ControllerNode::WaitObstacleReason::NONE);
  EXPECT_EQ(node->global_path_.poses.size(), smooth_path.poses.size());
  EXPECT_EQ(node->curvatures_.size(), smooth_path.poses.size());
}

TEST_F(ControllerNodeTest, AcceptPlannedPathWithTooFewPointsStopsAndGoesIdle)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  auto origin_path = makePath({{0.0, 0.0}});
  auto smooth_path = makePath({{0.0, 0.0}});

  node->has_goal_ = true;
  node->state_ = robot_planner_controller::ControllerNode::PLAN_PATH;
  node->accept_planned_path(origin_path, smooth_path);

  EXPECT_FALSE(node->has_goal_);
  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::IDLE);
}

TEST_F(ControllerNodeTest, MakePathOnMapRejectsInvalidMap)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  nav_msgs::msg::Path origin_path;
  nav_msgs::msg::Path smooth_path;
  nav_msgs::msg::OccupancyGrid invalid_map;

  const auto result = node->make_path_on_map(invalid_map, origin_path, smooth_path);

  EXPECT_EQ(result, robot_planner_controller::ControllerNode::PlanResult::INVALID_INPUT);
  EXPECT_TRUE(origin_path.poses.empty());
  EXPECT_TRUE(smooth_path.poses.empty());
}

TEST_F(ControllerNodeTest, ResetOnClockJumpIgnoresForwardNoChangeJump)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  node->state_ = robot_planner_controller::ControllerNode::FOLLOW_PATH;
  node->has_location_ = true;
  node->path_replan_ = true;

  rcl_time_jump_t jump{};
  jump.clock_change = RCL_ROS_TIME_NO_CHANGE;
  jump.delta.nanoseconds = 1;
  node->resetOnClockJump(jump);

  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::FOLLOW_PATH);
  EXPECT_TRUE(node->has_location_);
  EXPECT_TRUE(node->path_replan_);
}

TEST_F(ControllerNodeTest, ResetOnClockJumpClearsTimeDependentState)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  node->state_ = robot_planner_controller::ControllerNode::WAIT_OBSTACLE;
  node->last_state_ = robot_planner_controller::ControllerNode::FOLLOW_PATH;
  node->wait_obstacle_reason_ =
    robot_planner_controller::ControllerNode::WaitObstacleReason::DYNAMIC_PATH_BLOCKED;
  node->wait_obstacle_start_ = true;
  node->has_location_ = true;
  node->initial_heading_aligned_ = true;
  node->last_near_point_index_ = 5;
  node->path_replan_ = true;
  node->min_front_sector_dynamic_obstacle_dist_ = 0.1;
  node->min_surrounding_dynamic_obstacle_dist_ = 0.1;
  node->min_front_dynamic_obstacle_path_dist_ = 0.1;
  node->dynamic_obstacle_map_ = makeMap(2, 2, 0.1);

  rcl_time_jump_t jump{};
  jump.clock_change = RCL_ROS_TIME_ACTIVATED;
  jump.delta.nanoseconds = 0;
  node->resetOnClockJump(jump);

  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::IDLE);
  EXPECT_EQ(node->last_state_, robot_planner_controller::ControllerNode::IDLE);
  EXPECT_EQ(
    node->wait_obstacle_reason_,
    robot_planner_controller::ControllerNode::WaitObstacleReason::NONE);
  EXPECT_FALSE(node->wait_obstacle_start_);
  EXPECT_FALSE(node->has_location_);
  EXPECT_FALSE(node->initial_heading_aligned_);
  EXPECT_EQ(node->last_near_point_index_, 0);
  EXPECT_FALSE(node->path_replan_);
  EXPECT_TRUE(std::isinf(node->min_front_sector_dynamic_obstacle_dist_));
  EXPECT_TRUE(std::isinf(node->min_surrounding_dynamic_obstacle_dist_));
  EXPECT_TRUE(std::isinf(node->min_front_dynamic_obstacle_path_dist_));
  EXPECT_TRUE(node->dynamic_obstacle_map_.data.empty());
}

TEST_F(ControllerNodeTest, DynamicObstacleMapReturnsEarlyWithoutMapOrLocation)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  auto map = makeMap(10, 10, 0.1);
  const auto scan = makeScan({1.0F}, 0.0, 0.0);

  node->has_map_ = false;
  node->has_location_ = true;
  node->dynamic_obstacle_add_to_map(map, scan, 0.1, 2.0);
  EXPECT_EQ(fake_transform->call_count, 0);

  node->has_map_ = true;
  node->has_location_ = false;
  node->dynamic_obstacle_add_to_map(map, scan, 0.1, 2.0);
  EXPECT_EQ(fake_transform->call_count, 0);
}

TEST_F(ControllerNodeTest, DynamicObstacleMapReturnsEarlyWhenTransformFails)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  fake_transform->should_succeed = false;
  const auto node = makeNode(fake_transform);
  auto map = makeMap(10, 10, 0.1);
  node->has_map_ = true;
  node->has_location_ = true;
  node->inflated_map_ = map;
  node->static_distance_map_.assign(map.data.size(), std::numeric_limits<double>::infinity());

  node->dynamic_obstacle_add_to_map(map, makeScan({1.0F}, 0.0, 0.0), 0.1, 2.0);

  EXPECT_EQ(fake_transform->call_count, 1);
  EXPECT_TRUE(node->dynamic_obstacle_map_.data.empty());
}

TEST_F(ControllerNodeTest, DynamicObstacleMapRejectsMalformedGridStorage)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  auto map = makeMap(10, 10, 0.1);
  map.data.pop_back();
  node->has_map_ = true;
  node->has_location_ = true;
  node->inflated_map_ = makeMap(10, 10, 0.1);
  node->static_distance_map_.assign(100, std::numeric_limits<double>::infinity());

  node->dynamic_obstacle_add_to_map(map, makeScan({1.0F}, 0.0, 0.0), 0.1, 2.0);

  EXPECT_EQ(fake_transform->call_count, 0);
  EXPECT_FALSE(node->has_dynamic_obstacle_observation_);
}

TEST_F(ControllerNodeTest, MotionDataFreshRejectsMissingAndTimedOutTopics)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  node->has_dynamic_obstacle_observation_ = true;

  EXPECT_FALSE(node->isMotionDataFresh(true));

  node->has_odom_msg_ = true;
  node->last_odom_update_time_ = std::chrono::steady_clock::now();
  EXPECT_FALSE(node->isMotionDataFresh(true));

  node->has_scan_msg_ = true;
  node->last_scan_update_time_ = std::chrono::steady_clock::now();
  EXPECT_TRUE(node->isMotionDataFresh(true));

  node->last_odom_update_time_ =
    std::chrono::steady_clock::now() -
    std::chrono::duration_cast<std::chrono::steady_clock::duration>(
    std::chrono::duration<double>(node->odom_timeout_ + 0.1));
  EXPECT_FALSE(node->isMotionDataFresh(true));

  node->last_odom_update_time_ = std::chrono::steady_clock::now();
  node->last_scan_update_time_ =
    std::chrono::steady_clock::now() -
    std::chrono::duration_cast<std::chrono::steady_clock::duration>(
    std::chrono::duration<double>(node->scan_timeout_ + 0.1));
  EXPECT_FALSE(node->isMotionDataFresh(true));
}

TEST_F(ControllerNodeTest, MotionDataFreshRequiresPoseAndDynamicObservation)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  node->has_odom_msg_ = true;
  node->has_scan_msg_ = true;
  node->last_odom_update_time_ = std::chrono::steady_clock::now();
  node->last_scan_update_time_ = std::chrono::steady_clock::now();
  node->has_dynamic_obstacle_observation_ = true;

  EXPECT_FALSE(node->isMotionDataFresh(false));

  node->has_dynamic_obstacle_observation_ = false;
  EXPECT_FALSE(node->isMotionDataFresh(true));
}

TEST_F(ControllerNodeTest, ExpireDynamicObstacleClearsStaleScanResult)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  node->dynamic_obstacle_timeout_ = 0.1;
  node->has_dynamic_obstacle_observation_ = true;
  node->last_dynamic_obstacle_update_time_ =
    std::chrono::steady_clock::now() - std::chrono::seconds(1);
  node->min_front_sector_dynamic_obstacle_dist_ = 0.2;
  node->min_surrounding_dynamic_obstacle_dist_ = 0.2;
  node->min_front_dynamic_obstacle_path_dist_ = 0.1;
  node->dynamic_obstacle_map_ = makeMap(2, 2, 0.1);

  node->expireDynamicObstacleIfStale();

  EXPECT_FALSE(node->has_dynamic_obstacle_observation_);
  EXPECT_TRUE(std::isinf(node->min_front_sector_dynamic_obstacle_dist_));
  EXPECT_TRUE(std::isinf(node->min_surrounding_dynamic_obstacle_dist_));
  EXPECT_TRUE(std::isinf(node->min_front_dynamic_obstacle_path_dist_));
  EXPECT_TRUE(node->dynamic_obstacle_map_.data.empty());
}

TEST_F(ControllerNodeTest, DynamicObstacleMapFiltersInvalidRangeAndStaticCells)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  fake_transform->transform = makeTransform(0.0, 0.0, 0.0);
  const auto node = makeNode(fake_transform);
  auto map = makeMap(20, 20, 0.1);
  map.data[10] = 100;
  node->has_map_ = true;
  node->has_location_ = true;
  setMapAndDistanceFields(node, map);

  node->dynamic_obstacle_add_to_map(
    map,
    makeScan({std::numeric_limits<float>::quiet_NaN(), 0.1F, 1.05F}, 0.0, 0.0),
    0.3,
    2.0);

  EXPECT_TRUE(std::isinf(node->min_front_sector_dynamic_obstacle_dist_));
  EXPECT_TRUE(std::isinf(node->min_surrounding_dynamic_obstacle_dist_));
  EXPECT_TRUE(std::isinf(node->min_front_dynamic_obstacle_path_dist_));
}

TEST_F(ControllerNodeTest, DynamicObstacleMapFiltersPointWithinRawStaticTolerance)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  fake_transform->transform = makeTransform(0.0, 0.0, 0.0);
  const auto node = makeNode(fake_transform);
  auto map = makeMap(60, 60, 0.05);
  map.data[22] = 100;
  setMapAndDistanceFields(node, map);
  node->has_location_ = true;

  node->dynamic_obstacle_add_to_map(map, makeScan({1.025F}, 0.0, 0.0), 0.3, 2.0);

  EXPECT_TRUE(std::isinf(node->min_front_sector_dynamic_obstacle_dist_));
  EXPECT_TRUE(std::isinf(node->min_surrounding_dynamic_obstacle_dist_));
}

TEST_F(ControllerNodeTest, DynamicObstacleMapKeepsPointOutsideRawStaticTolerance)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  fake_transform->transform = makeTransform(0.0, 0.0, 0.0);
  const auto node = makeNode(fake_transform);
  auto map = makeMap(60, 60, 0.05);
  map.data[25] = 100;
  setMapAndDistanceFields(node, map);
  node->has_location_ = true;
  node->global_path_ = makePath({{0.0, 0.0}, {2.0, 0.0}});

  ASSERT_EQ(node->inflated_map_.data[20], 100);
  node->dynamic_obstacle_add_to_map(map, makeScan({1.025F}, 0.0, 0.0), 0.3, 2.0);

  EXPECT_NEAR(node->min_front_sector_dynamic_obstacle_dist_, 1.025, 1e-6);
  EXPECT_NEAR(node->min_surrounding_dynamic_obstacle_dist_, 1.025, 1e-6);
  EXPECT_NEAR(node->min_front_dynamic_obstacle_path_dist_, 0.0, 1e-9);
}

TEST_F(ControllerNodeTest, DynamicObstacleMapAddsValidObstacleAndUpdatesDistances)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  fake_transform->transform = makeTransform(0.0, 0.0, 0.0);
  const auto node = makeNode(fake_transform);
  auto map = makeMap(30, 30, 0.1);
  node->has_map_ = true;
  node->has_location_ = true;
  node->robot_x_ = 0.0;
  node->robot_y_ = 0.0;
  node->inflated_map_ = map;
  node->static_distance_map_.assign(map.data.size(), std::numeric_limits<double>::infinity());
  node->global_path_ = makePath({{0.0, 0.0}, {2.0, 0.0}});
  node->wait_dynamic_scan_after_replan_ = true;

  node->dynamic_obstacle_add_to_map(map, makeScan({1.0F}, 0.0, 0.0), 0.3, 2.0);

  EXPECT_EQ(fake_transform->call_count, 2);
  EXPECT_EQ(fake_transform->last_target_frame, "base_footprint");
  EXPECT_EQ(fake_transform->last_source_frame, "base_scan");
  EXPECT_NEAR(node->min_front_sector_dynamic_obstacle_dist_, 1.0, 1e-9);
  EXPECT_NEAR(node->min_surrounding_dynamic_obstacle_dist_, 1.0, 1e-9);
  EXPECT_NEAR(node->min_front_dynamic_obstacle_path_dist_, 0.0, 1e-9);
  EXPECT_FALSE(node->dynamic_obstacle_map_.data.empty());
  EXPECT_TRUE(node->has_dynamic_obstacle_observation_);
  EXPECT_FALSE(node->wait_dynamic_scan_after_replan_);
}

TEST_F(ControllerNodeTest, DynamicObstacleMapNormalizesNegativeScanAngles)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  fake_transform->transform = makeTransform(0.0, 0.0, 0.0);
  const auto node = makeNode(fake_transform);
  auto map = makeMap(30, 30, 0.1);
  map.info.origin.position.x = -1.5;
  map.info.origin.position.y = -1.5;
  node->has_map_ = true;
  node->has_location_ = true;
  node->inflated_map_ = map;
  node->static_distance_map_.assign(map.data.size(), std::numeric_limits<double>::infinity());
  node->global_path_ = makePath({{0.0, 0.0}, {2.0, 0.0}});

  node->dynamic_obstacle_add_to_map(map, makeScan({1.0F}, -0.5, 0.0), 0.3, 2.0);

  EXPECT_NEAR(node->min_front_sector_dynamic_obstacle_dist_, 1.0, 1e-9);
  EXPECT_NEAR(node->min_surrounding_dynamic_obstacle_dist_, 1.0, 1e-9);
}

TEST_F(ControllerNodeTest, DynamicObstacleMapAcceptsAngleSectorAcrossPiBoundary)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  fake_transform->transform = makeTransform(0.0, 0.0, 0.0);
  const auto node = makeNode(fake_transform);
  auto map = makeMap(30, 30, 0.1);
  map.info.origin.position.x = -1.5;
  map.info.origin.position.y = -1.5;
  node->has_map_ = true;
  node->has_location_ = true;
  node->inflated_map_ = map;
  node->static_distance_map_.assign(map.data.size(), std::numeric_limits<double>::infinity());
  node->global_path_ = makePath({{-2.0, 0.0}, {0.0, 0.0}});
  node->obstacle_scan_angle_left_ = 2.8;
  node->obstacle_scan_angle_right_ = -2.8;

  node->dynamic_obstacle_add_to_map(
    map,
    makeScan({1.0F}, std::acos(-1.0), 0.0),
    0.3,
    2.0);

  EXPECT_NEAR(node->min_front_sector_dynamic_obstacle_dist_, 1.0, 1e-9);
  EXPECT_NEAR(node->min_surrounding_dynamic_obstacle_dist_, 1.0, 1e-9);
}

TEST_F(ControllerNodeTest, DynamicObstacleMapUsesBaseFootprintAngleForFrontSector)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  fake_transform->use_target_frame_transforms = true;
  fake_transform->map_transform = makeTransform(0.0, 0.0, 0.0);
  fake_transform->map_transform.header.stamp = makeStamp(node->now());
  fake_transform->base_footprint_transform = makeTransform(0.0, 0.0, std::acos(-1.0));
  auto map = makeMap(30, 30, 0.1);
  map.info.origin.position.x = -1.5;
  map.info.origin.position.y = -1.5;
  node->has_map_ = true;
  node->has_location_ = true;
  node->inflated_map_ = map;
  node->static_distance_map_.assign(map.data.size(), std::numeric_limits<double>::infinity());
  node->global_path_ = makePath({{0.0, 0.0}, {2.0, 0.0}});
  node->obstacle_scan_angle_left_ = -0.5;
  node->obstacle_scan_angle_right_ = 0.5;

  node->dynamic_obstacle_add_to_map(map, makeScan({1.0F}, 0.0, 0.0), 0.3, 2.0);

  EXPECT_TRUE(std::isinf(node->min_front_sector_dynamic_obstacle_dist_));
  EXPECT_NEAR(node->min_surrounding_dynamic_obstacle_dist_, 1.0, 1e-9);
  EXPECT_TRUE(node->has_dynamic_obstacle_observation_);
}

TEST_F(ControllerNodeTest, DynamicObstacleMapRejectsStaleMapTransform)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  fake_transform->transform = makeTransform(0.0, 0.0, 0.0);
  const auto node = makeNode(fake_transform);
  fake_transform->transform.header.stamp =
    makeStamp(node->now() - rclcpp::Duration::from_seconds(node->dynamic_tf_timeout_ + 0.1));
  auto map = makeMap(30, 30, 0.1);
  node->has_map_ = true;
  node->has_location_ = true;
  node->inflated_map_ = map;
  node->static_distance_map_.assign(map.data.size(), std::numeric_limits<double>::infinity());

  node->dynamic_obstacle_add_to_map(map, makeScan({1.0F}, 0.0, 0.0), 0.3, 2.0);

  EXPECT_EQ(fake_transform->call_count, 1);
  EXPECT_FALSE(node->has_dynamic_obstacle_observation_);
  EXPECT_TRUE(node->dynamic_obstacle_map_.data.empty());
}

TEST_F(ControllerNodeTest, DynamicObstacleMapTracksSideObstacleForRotationOnly)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  fake_transform->transform = makeTransform(0.0, 0.0, 0.0);
  const auto node = makeNode(fake_transform);
  auto map = makeMap(30, 30, 0.1);
  map.info.origin.position.x = -1.5;
  map.info.origin.position.y = -1.5;
  node->has_map_ = true;
  node->has_location_ = true;
  node->inflated_map_ = map;
  node->static_distance_map_.assign(map.data.size(), std::numeric_limits<double>::infinity());
  node->global_path_ = makePath({{0.0, 0.0}, {2.0, 0.0}});
  node->obstacle_scan_angle_left_ = -0.5;
  node->obstacle_scan_angle_right_ = 0.5;

  node->dynamic_obstacle_add_to_map(
    map,
    makeScan({1.0F}, std::acos(-1.0), 0.0),
    0.3,
    2.0);

  EXPECT_TRUE(std::isinf(node->min_front_sector_dynamic_obstacle_dist_));
  EXPECT_NEAR(node->min_surrounding_dynamic_obstacle_dist_, 1.0, 1e-9);
  EXPECT_TRUE(std::isinf(node->min_front_dynamic_obstacle_path_dist_));
}

TEST_F(ControllerNodeTest, LaserScanCallbackUsesDynamicObstacleMapBuilder)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  fake_transform->transform = makeTransform(0.0, 0.0, 0.0);
  const auto node = makeNode(fake_transform);
  node->map_ = makeMap(30, 30, 0.1);
  node->has_map_ = true;
  node->has_location_ = true;
  node->inflated_map_ = node->map_;
  node->static_distance_map_.assign(node->map_.data.size(), std::numeric_limits<double>::infinity());
  node->global_path_ = makePath({{0.0, 0.0}, {2.0, 0.0}});
  const auto scan = std::make_shared<sensor_msgs::msg::LaserScan>(
    makeScan({1.0F}, 0.0, 0.0));

  node->laser_scan_callback(scan);

  EXPECT_TRUE(node->has_scan_msg_);
  EXPECT_NEAR(node->min_front_sector_dynamic_obstacle_dist_, 1.0, 1e-9);
  EXPECT_NEAR(node->min_surrounding_dynamic_obstacle_dist_, 1.0, 1e-9);
}

TEST_F(ControllerNodeTest, MakePathOnMapRejectsRobotAndGoalOutOfBounds)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  node->map_ = makeMap(5, 5, 1.0);
  auto planning_map = makeMap(5, 5, 1.0);
  nav_msgs::msg::Path origin_path;
  nav_msgs::msg::Path smooth_path;

  node->robot_x_ = -1.0;
  node->robot_y_ = 0.5;
  node->goal_x_ = 4.5;
  node->goal_y_ = 0.5;
  EXPECT_EQ(
    node->make_path_on_map(planning_map, origin_path, smooth_path),
    robot_planner_controller::ControllerNode::PlanResult::INVALID_INPUT);

  node->robot_x_ = 0.5;
  node->robot_y_ = 0.5;
  node->goal_x_ = 9.0;
  node->goal_y_ = 0.5;
  EXPECT_EQ(
    node->make_path_on_map(planning_map, origin_path, smooth_path),
    robot_planner_controller::ControllerNode::PlanResult::INVALID_INPUT);
}

TEST_F(ControllerNodeTest, MakePathOnMapRejectsMalformedPlanningMap)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  node->map_ = makeMap(5, 5, 1.0);
  auto planning_map = makeMap(5, 5, 1.0);
  planning_map.data.pop_back();
  nav_msgs::msg::Path origin_path;
  nav_msgs::msg::Path smooth_path;

  node->robot_x_ = 0.5;
  node->robot_y_ = 0.5;
  node->goal_x_ = 4.5;
  node->goal_y_ = 0.5;

  EXPECT_EQ(
    node->make_path_on_map(planning_map, origin_path, smooth_path),
    robot_planner_controller::ControllerNode::PlanResult::INVALID_INPUT);
}

TEST_F(ControllerNodeTest, MakePathOnMapRejectsBlockedStaticStartAndFailsPlanningGoal)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  auto static_map = makeMap(5, 5, 1.0);
  auto planning_map = makeMap(5, 5, 1.0);
  nav_msgs::msg::Path origin_path;
  nav_msgs::msg::Path smooth_path;
  node->robot_x_ = 0.5;
  node->robot_y_ = 0.5;
  node->goal_x_ = 4.5;
  node->goal_y_ = 0.5;

  static_map.data[0] = 100;
  node->map_ = static_map;
  EXPECT_EQ(
    node->make_path_on_map(planning_map, origin_path, smooth_path),
    robot_planner_controller::ControllerNode::PlanResult::INVALID_INPUT);

  node->map_ = makeMap(5, 5, 1.0);
  planning_map.data[4] = 100;
  EXPECT_EQ(
    node->make_path_on_map(planning_map, origin_path, smooth_path),
    robot_planner_controller::ControllerNode::PlanResult::FAILED);
}

TEST_F(ControllerNodeTest, MakePathOnMapFailsWhenStartIsInPlanningInflation)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  node->map_ = makeMap(5, 5, 1.0);
  auto planning_map = makeMap(5, 5, 1.0);
  planning_map.data[0] = 100;
  node->sampling_distance_ = 1.0;
  node->robot_x_ = 0.5;
  node->robot_y_ = 0.5;
  node->goal_x_ = 4.5;
  node->goal_y_ = 0.5;
  nav_msgs::msg::Path origin_path;
  nav_msgs::msg::Path smooth_path;

  EXPECT_EQ(
    node->make_path_on_map(planning_map, origin_path, smooth_path),
    robot_planner_controller::ControllerNode::PlanResult::FAILED);
  EXPECT_TRUE(origin_path.poses.empty());
  EXPECT_TRUE(smooth_path.poses.empty());
}

TEST_F(ControllerNodeTest, MakePathOnMapFailsWhenStartInflationHasNearbyBlockedCells)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  node->map_ = makeMap(5, 5, 1.0);
  auto planning_map = makeMap(5, 5, 1.0);
  planning_map.data[0] = 100;
  planning_map.data[1] = 100;
  planning_map.data[5] = 100;
  planning_map.data[6] = 100;
  node->sampling_distance_ = 1.0;
  node->robot_x_ = 0.5;
  node->robot_y_ = 0.5;
  node->goal_x_ = 4.5;
  node->goal_y_ = 4.5;
  nav_msgs::msg::Path origin_path;
  nav_msgs::msg::Path smooth_path;

  EXPECT_EQ(
    node->make_path_on_map(planning_map, origin_path, smooth_path),
    robot_planner_controller::ControllerNode::PlanResult::FAILED);
}

TEST_F(ControllerNodeTest, MakePathOnMapFailsWhenStartCannotMoveOrWallBlocksPath)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  node->map_ = makeMap(5, 5, 1.0);
  nav_msgs::msg::Path origin_path;
  nav_msgs::msg::Path smooth_path;

  auto blocked_start_map = makeMap(5, 5, 1.0);
  blocked_start_map.data.assign(blocked_start_map.data.size(), 100);
  blocked_start_map.data[4 * 5 + 4] = 0;
  node->robot_x_ = 0.5;
  node->robot_y_ = 0.5;
  node->goal_x_ = 4.5;
  node->goal_y_ = 4.5;
  EXPECT_EQ(
    node->make_path_on_map(blocked_start_map, origin_path, smooth_path),
    robot_planner_controller::ControllerNode::PlanResult::FAILED);

  auto wall_map = makeMap(5, 5, 1.0);
  for (int y = 0; y < 5; ++y) {
    wall_map.data[y * 5 + 2] = 100;
  }
  node->robot_x_ = 0.5;
  node->robot_y_ = 0.5;
  node->goal_x_ = 4.5;
  node->goal_y_ = 0.5;
  EXPECT_EQ(
    node->make_path_on_map(wall_map, origin_path, smooth_path),
    robot_planner_controller::ControllerNode::PlanResult::FAILED);
}

TEST_F(ControllerNodeTest, MakePathOnMapSucceedsOnFreeMap)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  node->map_ = makeMap(5, 5, 1.0);
  node->sampling_distance_ = 1.0;
  node->robot_x_ = 0.5;
  node->robot_y_ = 0.5;
  node->goal_x_ = 4.5;
  node->goal_y_ = 0.5;
  nav_msgs::msg::Path origin_path;
  nav_msgs::msg::Path smooth_path;

  EXPECT_EQ(
    node->make_path_on_map(makeMap(5, 5, 1.0), origin_path, smooth_path),
    robot_planner_controller::ControllerNode::PlanResult::SUCCESS);
  EXPECT_GE(smooth_path.poses.size(), 2u);
}

TEST_F(ControllerNodeTest, HandlePlanAcceptsSuccessfulPath)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  node->map_ = makeMap(5, 5, 1.0);
  node->inflated_map_ = makeMap(5, 5, 1.0);
  node->sampling_distance_ = 1.0;
  node->robot_x_ = 0.5;
  node->robot_y_ = 0.5;
  node->goal_x_ = 4.5;
  node->goal_y_ = 0.5;
  node->path_replan_ = true;

  node->handlePlan();

  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::ALIGN_HEADING);
  EXPECT_FALSE(node->path_replan_);
  EXPECT_GE(node->global_path_.poses.size(), 2u);
}

TEST_F(ControllerNodeTest, HandlePlanStopsGoalWhenPlanningFails)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  node->map_ = makeMap(5, 5, 1.0);
  node->inflated_map_ = makeMap(5, 5, 1.0);
  for (int y = 0; y < 5; ++y) {
    node->inflated_map_.data[y * 5 + 2] = 100;
  }
  node->robot_x_ = 0.5;
  node->robot_y_ = 0.5;
  node->goal_x_ = 4.5;
  node->goal_y_ = 0.5;
  node->has_goal_ = true;
  node->state_ = robot_planner_controller::ControllerNode::PLAN_PATH;

  node->handlePlan();

  EXPECT_FALSE(node->has_goal_);
  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::IDLE);
}

TEST_F(ControllerNodeTest, HandlePlanClearsGoalWhenInputIsInvalid)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  node->state_ = robot_planner_controller::ControllerNode::PLAN_PATH;
  node->has_goal_ = true;

  node->handlePlan();

  EXPECT_FALSE(node->has_goal_);
  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::IDLE);
}

TEST_F(ControllerNodeTest, HandleAlignTransitionsToFollowWhenYawIsAligned)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  setSafeStaticWorld(node);
  setTrackingPath(node);
  node->state_ = robot_planner_controller::ControllerNode::ALIGN_HEADING;
  node->robot_yaw_ = 0.0;

  node->handleAlign();

  EXPECT_TRUE(node->initial_heading_aligned_);
  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::FOLLOW_PATH);
}

TEST_F(ControllerNodeTest, HandleAlignKeepsAligningWhenYawErrorIsLarge)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  fake_transform->transform = makeTransform(0.0, 0.0, 1.0);
  const auto node = makeNode(fake_transform);
  setSafeStaticWorld(node);
  setTrackingPath(node);
  node->state_ = robot_planner_controller::ControllerNode::ALIGN_HEADING;

  node->handleAlign();

  EXPECT_FALSE(node->initial_heading_aligned_);
  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::ALIGN_HEADING);
}

TEST_F(ControllerNodeTest, HandleAlignWaitsForFreshScanAfterDynamicReplan)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  setSafeStaticWorld(node);
  setTrackingPath(node);
  node->state_ = robot_planner_controller::ControllerNode::ALIGN_HEADING;
  node->wait_dynamic_scan_after_replan_ = true;
  node->robot_yaw_ = 0.0;

  node->handleAlign();

  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::ALIGN_HEADING);
  EXPECT_FALSE(node->initial_heading_aligned_);
}

TEST_F(ControllerNodeTest, HandleAlignEntersRecoveryWhenStaticObstacleIsTooClose)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  auto map = makeMap(10, 10, 0.1);
  map.data[5 * 10 + 5] = 100;
  setMapAndDistanceFields(node, map);
  setTrackingPath(node);
  node->robot_x_ = 0.55;
  node->robot_y_ = 0.55;
  node->state_ = robot_planner_controller::ControllerNode::ALIGN_HEADING;

  node->handleAlign();

  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::RECOVERY);
  EXPECT_EQ(
    node->wait_obstacle_reason_,
    robot_planner_controller::ControllerNode::WaitObstacleReason::NONE);
}

TEST_F(ControllerNodeTest, HandleAlignUsesFootprintMarginForDynamicObstacle)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  fake_transform->transform = makeTransform(0.0, 0.0, 1.0);
  const auto node = makeNode(fake_transform);
  setSafeStaticWorld(node);
  setTrackingPath(node);
  node->state_ = robot_planner_controller::ControllerNode::ALIGN_HEADING;
  const double dynamic_rotation_stop_margin = node->robot_radius_ + node->safety_margin_;

  node->min_front_sector_dynamic_obstacle_dist_ = std::numeric_limits<double>::infinity();
  node->min_surrounding_dynamic_obstacle_dist_ = dynamic_rotation_stop_margin + 0.01;
  node->handleAlign();

  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::ALIGN_HEADING);
  EXPECT_EQ(
    node->wait_obstacle_reason_,
    robot_planner_controller::ControllerNode::WaitObstacleReason::NONE);

  node->min_surrounding_dynamic_obstacle_dist_ = dynamic_rotation_stop_margin - 0.01;
  node->handleAlign();

  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::WAIT_OBSTACLE);
  EXPECT_EQ(node->last_state_, robot_planner_controller::ControllerNode::ALIGN_HEADING);
  EXPECT_EQ(
    node->wait_obstacle_reason_,
    robot_planner_controller::ControllerNode::WaitObstacleReason::DYNAMIC_ROTATION_COLLISION);
}

TEST_F(ControllerNodeTest, HandleAlignReturnsWhenPathIsTooShort)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  setSafeStaticWorld(node);
  node->global_path_ = makePath({{0.0, 0.0}});
  node->state_ = robot_planner_controller::ControllerNode::ALIGN_HEADING;

  node->handleAlign();

  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::ALIGN_HEADING);
}

TEST_F(ControllerNodeTest, HandleFollowStopsAtGoal)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  fake_transform->transform = makeTransform(0.0, 0.0, 0.0);
  const auto node = makeNode(fake_transform);
  setSafeStaticWorld(node);
  setTrackingPath(node);
  node->state_ = robot_planner_controller::ControllerNode::FOLLOW_PATH;
  node->goal_x_ = 0.01;
  node->goal_y_ = 0.0;

  node->handleFollow();

  EXPECT_FALSE(node->has_goal_);
  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::IDLE);
}

TEST_F(ControllerNodeTest, HandleFollowEntersRecoveryForFrontStaticObstacle)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  auto map = makeMap(10, 10, 0.1);
  map.data[5 * 10 + 7] = 100;
  setMapAndDistanceFields(node, map);
  setTrackingPath(node);
  node->robot_x_ = 0.55;
  node->robot_y_ = 0.55;
  node->goal_x_ = 2.0;
  node->state_ = robot_planner_controller::ControllerNode::FOLLOW_PATH;
  node->static_stop_forward_angle_ = 0.4;

  node->handleFollow();

  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::RECOVERY);
  EXPECT_EQ(
    node->wait_obstacle_reason_,
    robot_planner_controller::ControllerNode::WaitObstacleReason::NONE);
}

TEST_F(ControllerNodeTest, HandleFollowRecoversWhenStaticSoftDistanceIsTooSmall)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  auto map = makeMap(10, 10, 0.1);
  map.data[7 * 10 + 5] = 100;
  setMapAndDistanceFields(node, map);
  setTrackingPath(node);
  node->robot_x_ = 0.55;
  node->robot_y_ = 0.55;
  node->goal_x_ = 2.0;
  node->state_ = robot_planner_controller::ControllerNode::FOLLOW_PATH;
  node->static_stop_forward_angle_ = 0.4;

  node->handleFollow();

  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::RECOVERY_TO_PATH);
}

TEST_F(ControllerNodeTest, HandleFollowWaitsForDynamicObstacleOnPath)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  setSafeStaticWorld(node);
  setTrackingPath(node);
  node->state_ = robot_planner_controller::ControllerNode::FOLLOW_PATH;
  node->min_front_sector_dynamic_obstacle_dist_ = 0.2;
  node->min_front_dynamic_obstacle_path_dist_ = 0.1;

  node->handleFollow();

  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::WAIT_OBSTACLE);
  EXPECT_EQ(
    node->wait_obstacle_reason_,
    robot_planner_controller::ControllerNode::WaitObstacleReason::DYNAMIC_PATH_BLOCKED);
}

TEST_F(ControllerNodeTest, HandleFollowWaitsWhenDynamicObstacleIsNearButOffPath)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  setSafeStaticWorld(node);
  setTrackingPath(node);
  node->state_ = robot_planner_controller::ControllerNode::FOLLOW_PATH;
  node->min_front_sector_dynamic_obstacle_dist_ = 0.2;
  node->min_front_dynamic_obstacle_path_dist_ = 1.0;
  node->path_replan_ = false;

  node->handleFollow();

  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::WAIT_OBSTACLE);
  EXPECT_EQ(node->last_state_, robot_planner_controller::ControllerNode::FOLLOW_PATH);
  EXPECT_EQ(
    node->wait_obstacle_reason_,
    robot_planner_controller::ControllerNode::WaitObstacleReason::DYNAMIC_PROXIMITY);
}

TEST_F(ControllerNodeTest, HandleFollowWaitsForSurroundingDynamicHardStopAndResumesWhenClear)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  setSafeStaticWorld(node);
  setTrackingPath(node);
  const double dynamic_hard_stop_margin = node->robot_radius_ + node->safety_margin_;
  node->state_ = robot_planner_controller::ControllerNode::FOLLOW_PATH;
  node->min_front_sector_dynamic_obstacle_dist_ = std::numeric_limits<double>::infinity();
  node->min_surrounding_dynamic_obstacle_dist_ = dynamic_hard_stop_margin - 0.01;

  node->handleFollow();

  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::WAIT_OBSTACLE);
  EXPECT_EQ(node->last_state_, robot_planner_controller::ControllerNode::FOLLOW_PATH);
  EXPECT_EQ(
    node->wait_obstacle_reason_,
    robot_planner_controller::ControllerNode::WaitObstacleReason::DYNAMIC_SURROUNDING_PROXIMITY);

  node->handleWaitObstacle();

  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::WAIT_OBSTACLE);
  EXPECT_EQ(
    node->wait_obstacle_reason_,
    robot_planner_controller::ControllerNode::WaitObstacleReason::DYNAMIC_SURROUNDING_PROXIMITY);

  node->min_surrounding_dynamic_obstacle_dist_ = dynamic_hard_stop_margin + 0.01;
  node->handleWaitObstacle();

  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::FOLLOW_PATH);
  EXPECT_EQ(
    node->wait_obstacle_reason_,
    robot_planner_controller::ControllerNode::WaitObstacleReason::NONE);
}

TEST_F(ControllerNodeTest, HandleFollowKeepsFollowingOnReplannedPathWhenDynamicObstacleIsOffPath)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  fake_transform->transform = makeTransform(0.0, 0.0, 0.0);
  const auto node = makeNode(fake_transform);
  setSafeStaticWorld(node);
  setTrackingPath(node);
  node->state_ = robot_planner_controller::ControllerNode::FOLLOW_PATH;
  node->min_front_sector_dynamic_obstacle_dist_ = node->robot_radius_ + node->safety_margin_ + 0.03;
  node->min_front_dynamic_obstacle_path_dist_ = 1.0;
  node->path_replan_ = true;

  node->handleFollow();

  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::FOLLOW_PATH);
}

TEST_F(ControllerNodeTest, HandleFollowKeepsFollowingOnOriginalPathWhenDynamicObstacleIsOffPath)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  fake_transform->transform = makeTransform(0.0, 0.0, 0.0);
  const auto node = makeNode(fake_transform);
  setSafeStaticWorld(node);
  setTrackingPath(node);
  node->state_ = robot_planner_controller::ControllerNode::FOLLOW_PATH;
  node->min_front_sector_dynamic_obstacle_dist_ =
    node->robot_radius_ + node->safety_margin_ + 0.03;
  node->min_front_dynamic_obstacle_path_dist_ = 1.0;
  node->path_replan_ = false;

  node->handleFollow();

  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::FOLLOW_PATH);
}

TEST_F(ControllerNodeTest, HandleFollowHardStopsOnReplannedPathWhenDynamicObstacleIsTooClose)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  setSafeStaticWorld(node);
  setTrackingPath(node);
  node->state_ = robot_planner_controller::ControllerNode::FOLLOW_PATH;
  node->min_front_sector_dynamic_obstacle_dist_ = node->robot_radius_ + node->safety_margin_ - 0.01;
  node->min_front_dynamic_obstacle_path_dist_ = 1.0;
  node->path_replan_ = true;

  node->handleFollow();

  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::WAIT_OBSTACLE);
  EXPECT_EQ(node->last_state_, robot_planner_controller::ControllerNode::FOLLOW_PATH);
  EXPECT_EQ(
    node->wait_obstacle_reason_,
    robot_planner_controller::ControllerNode::WaitObstacleReason::DYNAMIC_PROXIMITY);
}

TEST_F(ControllerNodeTest, ComputeVelocityCmdHandlesShortPathLargeErrorAndTransformFailure)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  node->state_ = robot_planner_controller::ControllerNode::FOLLOW_PATH;
  node->global_path_ = makePath({{0.0, 0.0}});
  node->compute_velocity_cmd();
  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::FOLLOW_PATH);

  node->global_path_ = makePath({{0.0, 0.0}, {1.0, 0.0}});
  node->curvatures_.assign(node->global_path_.poses.size(), 0.0);
  node->horizon_error_ = 1.0;
  node->compute_velocity_cmd();
  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::RECOVERY_TO_PATH);

  fake_transform->should_succeed = false;
  node->state_ = robot_planner_controller::ControllerNode::FOLLOW_PATH;
  node->horizon_error_ = 0.0;
  node->compute_velocity_cmd();
  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::FOLLOW_PATH);

  fake_transform->should_succeed = true;
  fake_transform->transform = makeTransform(-2.0, 0.0, 0.0);
  fake_transform->transform.header.stamp = makeStamp(node->now());
  node->state_ = robot_planner_controller::ControllerNode::FOLLOW_PATH;
  node->global_path_ = makePath({{0.0, 0.0}, {1.0, 0.0}, {2.0, 0.0}});
  node->curvatures_.assign(node->global_path_.poses.size(), 0.0);
  node->last_near_point_index_ = 0;
  node->robot_x_ = 0.0;
  node->robot_y_ = 0.0;
  node->goal_x_ = 2.0;
  node->goal_y_ = 0.0;
  node->horizon_error_ = 0.0;
  node->compute_velocity_cmd();
  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::FOLLOW_PATH);

  fake_transform->transform = makeTransform(0.0, 0.0, 0.0);
  fake_transform->transform.header.stamp = makeStamp(node->now());
  node->state_ = robot_planner_controller::ControllerNode::FOLLOW_PATH;
  node->curvatures_.clear();
  node->last_near_point_index_ = 0;
  node->robot_x_ = 0.0;
  node->robot_y_ = 0.0;
  node->goal_x_ = 2.0;
  node->goal_y_ = 0.0;
  node->compute_velocity_cmd();
  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::FOLLOW_PATH);
}

TEST_F(ControllerNodeTest, ReadPathFileHandlesEmptyParameterAndLoadsValidYaml)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);

  node->path_file_.clear();
  node->ReadPathFile();
  EXPECT_TRUE(node->global_path_.poses.empty());

  const std::string path_file = "/tmp/robot_planner_controller_test_path.yaml";
  {
    std::ofstream out(path_file);
    out << "path:\n";
    out << "  - {x: 1.0, y: 2.0}\n";
    out << "  - {x: 3.0, y: 4.0}\n";
  }

  node->path_file_ = path_file;
  node->ReadPathFile();

  ASSERT_EQ(node->global_path_.poses.size(), 2U);
  EXPECT_NEAR(node->goal_x_, 3.0, 1e-9);
  EXPECT_NEAR(node->goal_y_, 4.0, 1e-9);
  EXPECT_EQ(node->curvatures_.size(), node->global_path_.poses.size());
}

TEST_F(ControllerNodeTest, HandleWaitObstacleProximityWaitsWithoutTimeoutReplan)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  const double dynamic_hard_stop_margin = node->robot_radius_ + node->safety_margin_;
  node->state_ = robot_planner_controller::ControllerNode::WAIT_OBSTACLE;
  node->last_state_ = robot_planner_controller::ControllerNode::FOLLOW_PATH;
  node->wait_obstacle_reason_ =
    robot_planner_controller::ControllerNode::WaitObstacleReason::DYNAMIC_PROXIMITY;
  node->min_front_sector_dynamic_obstacle_dist_ = 0.2;
  node->min_front_dynamic_obstacle_path_dist_ = node->dynamic_path_clearance_ + 0.1;
  node->wait_obstacle_start_ = true;
  node->wait_obstacle_steady_start_time_ =
    std::chrono::steady_clock::now() - std::chrono::seconds(11);

  node->handleWaitObstacle();

  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::WAIT_OBSTACLE);
  EXPECT_FALSE(node->wait_obstacle_start_);
  EXPECT_EQ(
    node->wait_obstacle_reason_,
    robot_planner_controller::ControllerNode::WaitObstacleReason::DYNAMIC_PROXIMITY);

  node->min_front_sector_dynamic_obstacle_dist_ = dynamic_hard_stop_margin + 0.01;
  node->handleWaitObstacle();

  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::FOLLOW_PATH);
  EXPECT_EQ(
    node->wait_obstacle_reason_,
    robot_planner_controller::ControllerNode::WaitObstacleReason::NONE);
}

TEST_F(ControllerNodeTest, HandleWaitObstacleSwitchesBetweenDynamicReasons)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  node->state_ = robot_planner_controller::ControllerNode::WAIT_OBSTACLE;
  node->last_state_ = robot_planner_controller::ControllerNode::FOLLOW_PATH;
  node->wait_obstacle_reason_ =
    robot_planner_controller::ControllerNode::WaitObstacleReason::DYNAMIC_PROXIMITY;
  node->min_front_sector_dynamic_obstacle_dist_ = 0.2;
  node->min_front_dynamic_obstacle_path_dist_ = 0.1;

  node->handleWaitObstacle();

  EXPECT_TRUE(node->wait_obstacle_start_);
  EXPECT_EQ(
    node->wait_obstacle_reason_,
    robot_planner_controller::ControllerNode::WaitObstacleReason::DYNAMIC_PATH_BLOCKED);

  node->min_front_dynamic_obstacle_path_dist_ = node->dynamic_path_clearance_ + 0.1;
  node->handleWaitObstacle();

  EXPECT_FALSE(node->wait_obstacle_start_);
  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::WAIT_OBSTACLE);
  EXPECT_EQ(
    node->wait_obstacle_reason_,
    robot_planner_controller::ControllerNode::WaitObstacleReason::DYNAMIC_PROXIMITY);
}

TEST_F(ControllerNodeTest, HandleWaitObstacleDynamicReasonStartsTimerAndTimesOutToReplan)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  node->state_ = robot_planner_controller::ControllerNode::WAIT_OBSTACLE;
  node->last_state_ = robot_planner_controller::ControllerNode::FOLLOW_PATH;
  node->wait_obstacle_reason_ =
    robot_planner_controller::ControllerNode::WaitObstacleReason::DYNAMIC_PATH_BLOCKED;
  node->min_front_sector_dynamic_obstacle_dist_ = 0.2;
  node->min_front_dynamic_obstacle_path_dist_ = 0.1;

  node->handleWaitObstacle();
  EXPECT_TRUE(node->wait_obstacle_start_);
  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::WAIT_OBSTACLE);

  node->wait_obstacle_steady_start_time_ =
    std::chrono::steady_clock::now() - std::chrono::seconds(11);
  node->last_near_point_index_ = 5;
  node->initial_heading_aligned_ = true;
  node->handleWaitObstacle();

  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::REPLAN_PATH);
  EXPECT_EQ(node->last_near_point_index_, 5);
  EXPECT_FALSE(node->initial_heading_aligned_);
}

TEST_F(ControllerNodeTest, HandleWaitObstacleDynamicRotationOnlyWaitsWithoutReplan)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  const double dynamic_rotation_stop_margin = node->robot_radius_ + node->safety_margin_;
  node->state_ = robot_planner_controller::ControllerNode::WAIT_OBSTACLE;
  node->last_state_ = robot_planner_controller::ControllerNode::ALIGN_HEADING;
  node->wait_obstacle_reason_ =
    robot_planner_controller::ControllerNode::WaitObstacleReason::DYNAMIC_ROTATION_COLLISION;
  node->wait_obstacle_start_ = true;
  node->wait_obstacle_steady_start_time_ =
    std::chrono::steady_clock::now() - std::chrono::seconds(11);
  node->min_front_sector_dynamic_obstacle_dist_ = std::numeric_limits<double>::infinity();
  node->min_surrounding_dynamic_obstacle_dist_ = dynamic_rotation_stop_margin - 0.01;

  node->handleWaitObstacle();

  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::WAIT_OBSTACLE);
  EXPECT_EQ(
    node->wait_obstacle_reason_,
    robot_planner_controller::ControllerNode::WaitObstacleReason::DYNAMIC_ROTATION_COLLISION);

  node->min_surrounding_dynamic_obstacle_dist_ = dynamic_rotation_stop_margin + 0.01;
  node->handleWaitObstacle();

  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::ALIGN_HEADING);
  EXPECT_FALSE(node->wait_obstacle_start_);
  EXPECT_EQ(
    node->wait_obstacle_reason_,
    robot_planner_controller::ControllerNode::WaitObstacleReason::NONE);
}

TEST_F(ControllerNodeTest, HandleRecoveryToPathCoversGoalStaticTransformAndFollowBranches)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  fake_transform->transform = makeTransform(0.0, 0.0, 0.0);
  const auto node = makeNode(fake_transform);
  setSafeStaticWorld(node);
  setTrackingPath(node);
  node->state_ = robot_planner_controller::ControllerNode::RECOVERY_TO_PATH;
  node->goal_x_ = 0.01;
  node->handleRecoveryToPath();
  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::IDLE);
  EXPECT_FALSE(node->has_goal_);

  auto front_map = makeMap(10, 10, 0.1);
  front_map.data[5 * 10 + 7] = 100;
  setMapAndDistanceFields(node, front_map);
  setTrackingPath(node);
  node->robot_x_ = 0.55;
  node->robot_y_ = 0.55;
  node->goal_x_ = 2.0;
  node->state_ = robot_planner_controller::ControllerNode::RECOVERY_TO_PATH;
  node->static_stop_forward_angle_ = 0.4;
  node->handleRecoveryToPath();
  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::RECOVERY);

  auto rear_map = makeMap(10, 10, 0.1);
  rear_map.data[5 * 10 + 4] = 100;
  setMapAndDistanceFields(node, rear_map);
  node->global_path_ = makePath({{0.55, 0.55}, {0.55, 1.05}, {0.55, 1.55}});
  node->curvatures_.assign(node->global_path_.poses.size(), 0.0);
  node->last_near_point_index_ = 0;
  node->robot_x_ = 0.55;
  node->robot_y_ = 0.55;
  node->robot_yaw_ = 0.0;
  node->goal_x_ = 2.0;
  node->goal_y_ = 2.0;
  node->has_goal_ = true;
  node->state_ = robot_planner_controller::ControllerNode::RECOVERY_TO_PATH;
  fake_transform->should_succeed = true;
  node->handleRecoveryToPath();
  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::RECOVERY);
  EXPECT_EQ(
    node->wait_obstacle_reason_,
    robot_planner_controller::ControllerNode::WaitObstacleReason::NONE);

  setSafeStaticWorld(node);
  setTrackingPath(node);
  node->state_ = robot_planner_controller::ControllerNode::RECOVERY_TO_PATH;
  node->robot_y_ = 0.01;
  node->max_horizon_error_ = 0.05;
  fake_transform->should_succeed = true;
  node->handleRecoveryToPath();
  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::FOLLOW_PATH);

  fake_transform->should_succeed = false;
  setSafeStaticWorld(node);
  setTrackingPath(node);
  node->state_ = robot_planner_controller::ControllerNode::RECOVERY_TO_PATH;
  node->robot_y_ = 0.2;
  node->handleRecoveryToPath();
  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::RECOVERY_TO_PATH);
}

TEST_F(ControllerNodeTest, HandleRecoveryToPathHandlesDynamicObstaclesBeforeMotion)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  setSafeStaticWorld(node);
  setTrackingPath(node);
  node->state_ = robot_planner_controller::ControllerNode::RECOVERY_TO_PATH;
  node->goal_x_ = 2.0;
  node->min_front_sector_dynamic_obstacle_dist_ = 0.2;
  node->min_front_dynamic_obstacle_path_dist_ = 0.1;

  node->handleRecoveryToPath();

  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::WAIT_OBSTACLE);
  EXPECT_EQ(node->last_state_, robot_planner_controller::ControllerNode::RECOVERY_TO_PATH);
  EXPECT_EQ(
    node->wait_obstacle_reason_,
    robot_planner_controller::ControllerNode::WaitObstacleReason::DYNAMIC_PATH_BLOCKED);

  makeNode(fake_transform);
  setSafeStaticWorld(node);
  setTrackingPath(node);
  node->state_ = robot_planner_controller::ControllerNode::RECOVERY_TO_PATH;
  node->goal_x_ = 2.0;
  node->min_front_sector_dynamic_obstacle_dist_ = 0.2;
  node->min_front_dynamic_obstacle_path_dist_ = 1.0;
  node->path_replan_ = false;

  node->handleRecoveryToPath();

  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::WAIT_OBSTACLE);
  EXPECT_EQ(node->last_state_, robot_planner_controller::ControllerNode::RECOVERY_TO_PATH);
  EXPECT_EQ(
    node->wait_obstacle_reason_,
    robot_planner_controller::ControllerNode::WaitObstacleReason::DYNAMIC_PROXIMITY);
}

TEST_F(ControllerNodeTest, HandleRecoveryToPathUsesAllAroundDynamicObstacleWhileRotating)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  fake_transform->transform = makeTransform(0.0, 0.0, std::acos(-1.0));
  const auto node = makeNode(fake_transform);
  setSafeStaticWorld(node);
  setTrackingPath(node);
  node->state_ = robot_planner_controller::ControllerNode::RECOVERY_TO_PATH;
  node->goal_x_ = 2.0;
  const double dynamic_rotation_stop_margin = node->robot_radius_ + node->safety_margin_;
  node->min_front_sector_dynamic_obstacle_dist_ = std::numeric_limits<double>::infinity();
  node->min_surrounding_dynamic_obstacle_dist_ = dynamic_rotation_stop_margin - 0.01;

  node->handleRecoveryToPath();

  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::WAIT_OBSTACLE);
  EXPECT_EQ(node->last_state_, robot_planner_controller::ControllerNode::RECOVERY_TO_PATH);
  EXPECT_EQ(
    node->wait_obstacle_reason_,
    robot_planner_controller::ControllerNode::WaitObstacleReason::DYNAMIC_ROTATION_COLLISION);
}

TEST_F(ControllerNodeTest, HandleReplanPathCoversEmptyInvalidFailedAndSuccessBranches)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  node->handleReplanPath();
  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::WAIT_OBSTACLE);

  node->dynamic_obstacle_map_ = makeMap(5, 5, 1.0);
  node->robot_x_ = -1.0;
  node->robot_y_ = 0.5;
  node->goal_x_ = 4.5;
  node->goal_y_ = 0.5;
  node->handleReplanPath();
  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::WAIT_OBSTACLE);

  node->map_ = makeMap(5, 5, 1.0);
  node->dynamic_obstacle_map_ = makeMap(5, 5, 1.0);
  for (int y = 0; y < 5; ++y) {
    node->dynamic_obstacle_map_.data[y * 5 + 2] = 100;
  }
  node->robot_x_ = 0.5;
  node->robot_y_ = 0.5;
  node->goal_x_ = 4.5;
  node->goal_y_ = 0.5;
  node->handleReplanPath();
  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::WAIT_OBSTACLE);

  node->dynamic_obstacle_map_ = makeMap(5, 5, 1.0);
  node->sampling_distance_ = 1.0;
  node->min_front_sector_dynamic_obstacle_dist_ = 0.2;
  node->min_front_dynamic_obstacle_path_dist_ = 0.1;
  node->has_dynamic_obstacle_observation_ = true;
  node->handleReplanPath();
  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::ALIGN_HEADING);
  EXPECT_TRUE(node->path_replan_);
  EXPECT_TRUE(node->wait_dynamic_scan_after_replan_);
  EXPECT_FALSE(node->dynamic_obstacle_map_.data.empty());
  EXPECT_NEAR(node->min_front_sector_dynamic_obstacle_dist_, 0.2, 1e-9);
  EXPECT_NEAR(node->min_front_dynamic_obstacle_path_dist_, 0.1, 1e-9);
  EXPECT_TRUE(node->has_dynamic_obstacle_observation_);
}

TEST_F(ControllerNodeTest, HandleWaitObstacleReplannedProximityUsesHardStopResumeDistance)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  const double dynamic_hard_stop_margin = node->robot_radius_ + node->safety_margin_;
  node->state_ = robot_planner_controller::ControllerNode::WAIT_OBSTACLE;
  node->last_state_ = robot_planner_controller::ControllerNode::FOLLOW_PATH;
  node->path_replan_ = true;
  node->min_front_sector_dynamic_obstacle_dist_ = dynamic_hard_stop_margin - 0.01;
  node->min_front_dynamic_obstacle_path_dist_ = node->dynamic_path_clearance_ + 0.1;
  node->wait_obstacle_reason_ =
    robot_planner_controller::ControllerNode::WaitObstacleReason::DYNAMIC_PROXIMITY;

  node->handleWaitObstacle();

  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::WAIT_OBSTACLE);
  EXPECT_EQ(
    node->wait_obstacle_reason_,
    robot_planner_controller::ControllerNode::WaitObstacleReason::DYNAMIC_PROXIMITY);

  node->min_front_sector_dynamic_obstacle_dist_ = dynamic_hard_stop_margin + 0.01;
  node->handleWaitObstacle();

  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::FOLLOW_PATH);
  EXPECT_EQ(
    node->wait_obstacle_reason_,
    robot_planner_controller::ControllerNode::WaitObstacleReason::NONE);
}

TEST_F(ControllerNodeTest, RosInterfaceModeCoversPublisherBranches)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  fake_transform->transform = makeTransform(0.0, 0.0, 0.0);

  auto options = rclcpp::NodeOptions();
  options.use_global_arguments(false);
  options.enable_rosout(false);
  options.start_parameter_services(false);
  options.start_parameter_event_publisher(false);
  options.arguments({"--ros-args", "-r", "__node:=controller_node_pub_branch_test"});

  auto node = std::make_shared<robot_planner_controller::ControllerNode>(
    options,
    fake_transform,
    true);
  fake_transform->transform.header.stamp = makeStamp(node->now());
  setDefaultParameters(node);

  auto map = makeMap(30, 30, 0.1);
  map.data[29 * 30 + 29] = 100;
  node->map_callback(std::make_shared<nav_msgs::msg::OccupancyGrid>(map));
  EXPECT_TRUE(node->has_map_);
  EXPECT_FALSE(node->inflated_map_.data.empty());

  auto origin_path = makePath({{0.0, 0.0}, {0.5, 0.0}, {1.0, 0.0}});
  auto smooth_path = origin_path;
  node->accept_planned_path(origin_path, smooth_path);
  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::ALIGN_HEADING);

  node->path_maker_pub(origin_path, "global_path");
  node->path_maker_pub(smooth_path, "global_path_smooth");
  node->look_ahead_point_pub(0.5, 0.0);
  node->publish_zero_cmd();
  node->publish_veloctiy_value_marker(geometry_msgs::msg::Twist{});

  node->has_location_ = true;
  node->robot_x_ = 0.0;
  node->robot_y_ = 0.0;
  node->robot_yaw_ = 0.0;
  node->global_path_ = makePath({{0.0, 0.0}, {2.0, 0.0}});
  node->laser_scan_callback(std::make_shared<sensor_msgs::msg::LaserScan>(
      makeScan({1.0F}, 0.0, 0.1)));
  EXPECT_FALSE(node->dynamic_obstacle_map_.data.empty());

  node->has_map_ = true;
  node->has_location_ = true;
  node->goal_pos_callback(std::make_shared<geometry_msgs::msg::PoseStamped>(
      makePose(1.0, 0.0)));
  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::PLAN_PATH);
}

TEST_F(ControllerNodeTest, TimerCallbackSkipsStateMachineWhenLocationIsInvalid)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  fake_transform->should_succeed = false;
  const auto node = makeNode(fake_transform);
  node->state_ = robot_planner_controller::ControllerNode::PLAN_PATH;
  node->has_goal_ = true;
  node->has_location_ = false;

  node->timer_callback();

  EXPECT_TRUE(node->has_goal_);
  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::PLAN_PATH);
}

TEST_F(ControllerNodeTest, TimerCallbackBlocksIdleTransitionUntilMotionDataIsFresh)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  node->state_ = robot_planner_controller::ControllerNode::IDLE;
  node->has_map_ = true;
  node->has_goal_ = true;
  node->has_location_ = true;

  node->timer_callback();
  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::IDLE);

  node->has_odom_msg_ = true;
  node->has_scan_msg_ = true;
  node->last_odom_update_time_ = std::chrono::steady_clock::now();
  node->last_scan_update_time_ = std::chrono::steady_clock::now();
  node->has_dynamic_obstacle_observation_ = true;

  node->timer_callback();
  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::PLAN_PATH);
}

TEST_F(ControllerNodeTest, TimerCallbackDispatchesRecoveryAndUnknownStates)
{
  const auto fake_transform = std::make_shared<FakeTransformProvider>();
  const auto node = makeNode(fake_transform);
  node->has_location_ = true;

  node->state_ = robot_planner_controller::ControllerNode::RECOVERY;
  node->timer_callback();
  EXPECT_EQ(node->state_, robot_planner_controller::ControllerNode::RECOVERY);

  node->state_ = static_cast<robot_planner_controller::ControllerNode::NavState>(999);
  node->timer_callback();
  EXPECT_EQ(
    node->state_,
    static_cast<robot_planner_controller::ControllerNode::NavState>(999));
}
