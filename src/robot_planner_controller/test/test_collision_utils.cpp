#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include "robot_planner_controller/collision_utils.hpp"

namespace
{

nav_msgs::msg::OccupancyGrid makeFreeMap(int width = 3, int height = 3)
{
  nav_msgs::msg::OccupancyGrid map;
  map.info.width = width;
  map.info.height = height;
  map.info.resolution = 1.0;
  map.data.assign(static_cast<size_t>(width * height), 0);
  return map;
}

}  // namespace

TEST(CollisionUtils, ComputeDistanceMapUsesNearestObstacleDistance)
{
  auto map = makeFreeMap();
  map.data[1 + 1 * map.info.width] = 100;

  const auto dist = robot_planner_controller::compute_distance_map_to_obstacle(map);

  ASSERT_EQ(dist.size(), 9U);
  EXPECT_NEAR(dist[1 + 1 * map.info.width], 0.0, 1e-9);
  EXPECT_NEAR(dist[2 + 1 * map.info.width], 1.0, 1e-9);
  EXPECT_NEAR(dist[2 + 2 * map.info.width], std::sqrt(2.0), 1e-9);
}

TEST(CollisionUtils, ComputeDistanceMapTreatsUnknownAsObstacle)
{
  auto map = makeFreeMap();
  map.data[1 + 1 * map.info.width] = -1;

  const auto dist = robot_planner_controller::compute_distance_map_to_obstacle(map);

  ASSERT_EQ(dist.size(), 9U);
  EXPECT_NEAR(dist[1 + 1 * map.info.width], 0.0, 1e-9);
  EXPECT_NEAR(dist[2 + 1 * map.info.width], 1.0, 1e-9);
  EXPECT_NEAR(dist[2 + 2 * map.info.width], std::sqrt(2.0), 1e-9);
}

TEST(CollisionUtils, ComputeDistanceMapReturnsInfinityWhenMapHasNoObstacle)
{
  const auto dist = robot_planner_controller::compute_distance_map_to_obstacle(makeFreeMap());

  ASSERT_EQ(dist.size(), 9U);
  for (const double value : dist) {
    EXPECT_TRUE(std::isinf(value));
  }
}

TEST(CollisionUtils, ComputeDistanceMapReturnsEmptyWhenMapIsInvalid)
{
  nav_msgs::msg::OccupancyGrid map;
  map.info.width = 3;
  map.info.height = 3;
  map.info.resolution = 1.0;

  EXPECT_TRUE(robot_planner_controller::compute_distance_map_to_obstacle(map).empty());
}

TEST(CollisionUtils, ComputeInflatedMapMarksLethalAndInflationCells)
{
  auto map = makeFreeMap(5, 5);
  const int center = 2 + 2 * map.info.width;
  map.data[center] = 100;

  const auto inflated = robot_planner_controller::compute_inflated_map(
    map, 1.0, 0.0, 2.0, 1.0);

  ASSERT_EQ(inflated.data.size(), map.data.size());
  EXPECT_EQ(inflated.data[center], 100);
  EXPECT_EQ(inflated.data[3 + 2 * map.info.width], 100);
  EXPECT_GT(inflated.data[3 + 3 * map.info.width], 0);
  EXPECT_LT(inflated.data[3 + 3 * map.info.width], 100);
  EXPECT_EQ(inflated.data[0], 0);
}

TEST(CollisionUtils, ComputeInflatedMapTreatsUnknownAsLethalSource)
{
  auto map = makeFreeMap(5, 5);
  const int center = 2 + 2 * map.info.width;
  map.data[center] = -1;

  const auto inflated = robot_planner_controller::compute_inflated_map(
    map, 1.0, 0.0, 2.0, 1.0);

  ASSERT_EQ(inflated.data.size(), map.data.size());
  EXPECT_EQ(inflated.data[center], 100);
  EXPECT_EQ(inflated.data[3 + 2 * map.info.width], 100);
  EXPECT_GT(inflated.data[3 + 3 * map.info.width], 0);
  EXPECT_LT(inflated.data[3 + 3 * map.info.width], 100);
  EXPECT_EQ(inflated.data[0], 0);
}

TEST(CollisionUtils, ComputeInflatedMapReturnsInputWhenMapIsInvalid)
{
  nav_msgs::msg::OccupancyGrid map;
  map.info.width = 3;
  map.info.height = 3;
  map.info.resolution = 1.0;

  const auto inflated = robot_planner_controller::compute_inflated_map(
    map, 1.0, 0.0, 2.0, 1.0);

  EXPECT_TRUE(inflated.data.empty());
  EXPECT_EQ(inflated.info.width, 3U);
  EXPECT_EQ(inflated.info.height, 3U);
}

TEST(CollisionUtils, CheckCollisionReturnsSafeWhenStaticDistanceIsLargeEnough)
{
  auto map = makeFreeMap();
  std::vector<double> static_distance_map(9, 2.0);

  const auto result = robot_planner_controller::check_collision(
    map, static_distance_map, 1.5, 1.5, 1.0, 0.6, std::numeric_limits<double>::infinity());

  EXPECT_TRUE(result.is_safe);
  EXPECT_NEAR(result.static_obstacle_distance, 2.0, 1e-9);
}

TEST(CollisionUtils, CheckCollisionReturnsUnsafeWhenStaticDistanceIsTooSmall)
{
  auto map = makeFreeMap();
  std::vector<double> static_distance_map(9, 2.0);
  static_distance_map[1 + 1 * map.info.width] = 0.5;

  const auto result = robot_planner_controller::check_collision(
    map, static_distance_map, 1.5, 1.5, 1.0, 0.6, std::numeric_limits<double>::infinity());

  EXPECT_FALSE(result.is_safe);
  EXPECT_NEAR(result.static_obstacle_distance, 0.5, 1e-9);
  EXPECT_FALSE(result.message.empty());
}

TEST(CollisionUtils, CheckCollisionReturnsUnsafeWhenRobotPositionOutOfBounds)
{
  auto map = makeFreeMap();
  std::vector<double> static_distance_map(9, 2.0);

  struct TestCase
  {
    const char * name;
    double robot_x;
    double robot_y;
  };

  const std::vector<TestCase> test_cases{
    {"x_negative", -0.1, 1.5},
    {"y_negative", 1.5, -0.1},
    {"x_too_large", 3.0, 1.5},
    {"y_too_large", 1.5, 3.0},
  };

  for (const auto & test_case : test_cases) {
    SCOPED_TRACE(test_case.name);
    const auto result = robot_planner_controller::check_collision(
      map,
      static_distance_map,
      test_case.robot_x,
      test_case.robot_y,
      1.0,
      0.6,
      std::numeric_limits<double>::infinity());
    EXPECT_FALSE(result.is_safe);
    EXPECT_FALSE(result.message.empty());
  }
}

TEST(CollisionUtils, CheckCollisionReturnsUnsafeWhenInputsAreInvalid)
{
  auto map = makeFreeMap();
  std::vector<double> static_distance_map(9, 2.0);

  EXPECT_FALSE(robot_planner_controller::check_collision(
    nav_msgs::msg::OccupancyGrid{},
    static_distance_map,
    1.5,
    1.5,
    1.0,
    0.6,
    std::numeric_limits<double>::infinity()).is_safe);

  EXPECT_FALSE(robot_planner_controller::check_collision(
    map,
    {},
    1.5,
    1.5,
    1.0,
    0.6,
    std::numeric_limits<double>::infinity()).is_safe);

  static_distance_map.pop_back();
  EXPECT_FALSE(robot_planner_controller::check_collision(
    map,
    static_distance_map,
    1.5,
    1.5,
    1.0,
    0.6,
    std::numeric_limits<double>::infinity()).is_safe);
}
