#include <gtest/gtest.h>

#include <vector>

#include "robot_planner_controller/a_star_planner.hpp"

namespace
{

geometry_msgs::msg::PoseStamped makePose(double x, double y)
{
  geometry_msgs::msg::PoseStamped pose;
  pose.pose.position.x = x;
  pose.pose.position.y = y;
  pose.pose.orientation.w = 1.0;
  return pose;
}

nav_msgs::msg::OccupancyGrid makeFreeMap(int width = 5, int height = 5)
{
  nav_msgs::msg::OccupancyGrid map;
  map.info.width = width;
  map.info.height = height;
  map.info.resolution = 1.0;
  map.data.assign(static_cast<size_t>(width * height), 0);
  return map;
}

}  // namespace

TEST(AStarPlanner, HasLineOfSightReturnsTrueOnFreeMap)
{
  robot_planner_controller::AStarPlanner planner;
  planner.map_ = makeFreeMap();

  EXPECT_TRUE(planner.has_line_of_sight(0, 0, 4, 4));
}

TEST(AStarPlanner, HasLineOfSightReturnsFalseWhenObstacleBlocksLine)
{
  robot_planner_controller::AStarPlanner planner;
  planner.map_ = makeFreeMap();

  planner.map_.data[2 + 2 * planner.map_.info.width] = 100;

  EXPECT_FALSE(planner.has_line_of_sight(0, 0, 4, 4));
}

TEST(AStarPlanner, HasLineOfSightReturnsFalseWhenCoordinateOutOfBounds)
{
  robot_planner_controller::AStarPlanner planner;
  planner.map_ = makeFreeMap();

  struct TestCase
  {
    const char * name;
    int x0;
    int y0;
    int x1;
    int y1;
  };

  const std::vector<TestCase> test_cases{
    {"start_x_negative", -1, 0, 4, 4},
    {"start_y_negative", 0, -1, 4, 4},
    {"start_x_too_large", 5, 0, 4, 4},
    {"start_y_too_large", 0, 5, 4, 4},
    {"goal_x_negative", 0, 0, -1, 4},
    {"goal_y_negative", 0, 0, 4, -1},
    {"goal_x_too_large", 0, 0, 5, 4},
    {"goal_y_too_large", 0, 0, 4, 5},
  };

  for (const auto & test_case : test_cases) {
    SCOPED_TRACE(test_case.name);
    EXPECT_FALSE(
      planner.has_line_of_sight(test_case.x0, test_case.y0, test_case.x1, test_case.y1));
  }
}

TEST(AStarPlanner, HasLineOfSightReturnsFalseWhenMapIsInvalid)
{
  robot_planner_controller::AStarPlanner planner;
  planner.map_.info.width = 5;
  planner.map_.info.height = 5;
  planner.map_.info.resolution = 1.0;

  EXPECT_FALSE(planner.has_line_of_sight(0, 0, 4, 4));
}

TEST(AStarPlanner, AStarAlgorithmReturnsFalseWhenStartOrGoalOutOfBounds)
{
  robot_planner_controller::AStarPlanner planner;
  nav_msgs::msg::Path origin_path;
  nav_msgs::msg::Path smooth_path;

  struct TestCase
  {
    const char * name;
    robot_planner_controller::AStarPlanner::GridCell start;
    robot_planner_controller::AStarPlanner::GridCell goal;
  };

  const std::vector<TestCase> test_cases{
    {"start_x_negative", {-1, 0}, {4, 4}},
    {"start_y_negative", {0, -1}, {4, 4}},
    {"start_x_too_large", {5, 0}, {4, 4}},
    {"start_y_too_large", {0, 5}, {4, 4}},
    {"goal_x_negative", {0, 0}, {-1, 4}},
    {"goal_y_negative", {0, 0}, {4, -1}},
    {"goal_x_too_large", {0, 0}, {5, 4}},
    {"goal_y_too_large", {0, 0}, {4, 5}},
  };

  for (const auto & test_case : test_cases) {
    SCOPED_TRACE(test_case.name);
    EXPECT_FALSE(planner.a_star_algorithm(
      makeFreeMap(), 0.1, test_case.start, test_case.goal, origin_path, smooth_path));
  }
}

TEST(AStarPlanner, AStarAlgorithmReturnsFalseWhenMapIsInvalid)
{
  robot_planner_controller::AStarPlanner planner;
  nav_msgs::msg::OccupancyGrid map;
  map.info.width = 5;
  map.info.height = 5;
  map.info.resolution = 1.0;
  nav_msgs::msg::Path origin_path;
  nav_msgs::msg::Path smooth_path;
  origin_path.poses.push_back(makePose(1.0, 1.0));
  smooth_path.poses.push_back(makePose(2.0, 2.0));

  EXPECT_FALSE(planner.a_star_algorithm(
    map, 0.1, {0, 0}, {4, 4}, origin_path, smooth_path));
  EXPECT_TRUE(origin_path.poses.empty());
  EXPECT_TRUE(smooth_path.poses.empty());
}

TEST(AStarPlanner, AStarAlgorithmReturnsFalseWhenStartOrGoalIsBlocked)
{
  robot_planner_controller::AStarPlanner planner;

  struct TestCase
  {
    const char * name;
    robot_planner_controller::AStarPlanner::GridCell start;
    robot_planner_controller::AStarPlanner::GridCell goal;
    int blocked_x;
    int blocked_y;
    int8_t blocked_value;
  };

  const std::vector<TestCase> test_cases{
    {"start_occupied", {0, 0}, {4, 4}, 0, 0, 100},
    {"start_unknown", {0, 0}, {4, 4}, 0, 0, -1},
    {"goal_occupied", {0, 0}, {4, 4}, 4, 4, 100},
    {"goal_unknown", {0, 0}, {4, 4}, 4, 4, -1},
  };

  for (const auto & test_case : test_cases) {
    SCOPED_TRACE(test_case.name);
    auto map = makeFreeMap();
    map.data[test_case.blocked_x + test_case.blocked_y * map.info.width] =
      test_case.blocked_value;
    nav_msgs::msg::Path origin_path;
    nav_msgs::msg::Path smooth_path;

    EXPECT_FALSE(planner.a_star_algorithm(
      map, 0.1, test_case.start, test_case.goal, origin_path, smooth_path));
    EXPECT_TRUE(origin_path.poses.empty());
    EXPECT_TRUE(smooth_path.poses.empty());
  }
}

TEST(AStarPlanner, AStarAlgorithmFindsPathOnFreeMap)
{
  robot_planner_controller::AStarPlanner planner;
  nav_msgs::msg::Path origin_path;
  nav_msgs::msg::Path smooth_path;

  EXPECT_TRUE(planner.a_star_algorithm(
    makeFreeMap(3, 3), 1.0, {0, 0}, {2, 0}, origin_path, smooth_path));

  ASSERT_FALSE(origin_path.poses.empty());
  ASSERT_FALSE(smooth_path.poses.empty());
  EXPECT_EQ(origin_path.header.frame_id, "map");
  EXPECT_EQ(smooth_path.header.frame_id, "map");

  EXPECT_NEAR(origin_path.poses.front().pose.position.x, 0.5, 1e-9);
  EXPECT_NEAR(origin_path.poses.front().pose.position.y, 0.5, 1e-9);
  EXPECT_NEAR(origin_path.poses.back().pose.position.x, 2.5, 1e-9);
  EXPECT_NEAR(origin_path.poses.back().pose.position.y, 0.5, 1e-9);

  EXPECT_NEAR(smooth_path.poses.front().pose.position.x, 0.5, 1e-9);
  EXPECT_NEAR(smooth_path.poses.front().pose.position.y, 0.5, 1e-9);
  EXPECT_NEAR(smooth_path.poses.back().pose.position.x, 2.5, 1e-9);
  EXPECT_NEAR(smooth_path.poses.back().pose.position.y, 0.5, 1e-9);
}

TEST(AStarPlanner, AStarAlgorithmReturnsFalseWhenObstacleWallBlocksPath)
{
  robot_planner_controller::AStarPlanner planner;
  nav_msgs::msg::OccupancyGrid map = makeFreeMap(3, 3);
  nav_msgs::msg::Path origin_path;
  nav_msgs::msg::Path smooth_path;

  for (int y = 0; y < 3; ++y) {
    map.data[1 + y * map.info.width] = 100;
  }

  EXPECT_FALSE(planner.a_star_algorithm(
    map, 1.0, {0, 1}, {2, 1}, origin_path, smooth_path));
  EXPECT_TRUE(origin_path.poses.empty());
  EXPECT_TRUE(smooth_path.poses.empty());
}

TEST(AStarPlanner, RemoveCollinearPointsDropsMiddleCollinearPoint)
{
  robot_planner_controller::AStarPlanner planner;
  std::vector<geometry_msgs::msg::PoseStamped> poses{
    makePose(0.0, 0.0),
    makePose(1.0, 0.0),
    makePose(2.0, 0.0),
    makePose(2.0, 1.0),
  };

  const auto result = planner.remove_collinear_points(poses);

  ASSERT_EQ(result.size(), 3U);
  EXPECT_DOUBLE_EQ(result[0].pose.position.x, 0.0);
  EXPECT_DOUBLE_EQ(result[0].pose.position.y, 0.0);
  EXPECT_DOUBLE_EQ(result[1].pose.position.x, 2.0);
  EXPECT_DOUBLE_EQ(result[1].pose.position.y, 0.0);
  EXPECT_DOUBLE_EQ(result[2].pose.position.x, 2.0);
  EXPECT_DOUBLE_EQ(result[2].pose.position.y, 1.0);
}

TEST(AStarPlanner, RemoveCollinearPointsReturnsInputWhenPathHasTooFewPoints)
{
  robot_planner_controller::AStarPlanner planner;
  EXPECT_TRUE(planner.remove_collinear_points({}).empty());

  std::vector<geometry_msgs::msg::PoseStamped> one_point{makePose(1.0, 2.0)};
  EXPECT_EQ(planner.remove_collinear_points(one_point).size(), 1U);

  std::vector<geometry_msgs::msg::PoseStamped> two_points{
    makePose(1.0, 2.0),
    makePose(3.0, 4.0),
  };
  const auto result = planner.remove_collinear_points(two_points);
  ASSERT_EQ(result.size(), 2U);
  EXPECT_DOUBLE_EQ(result[0].pose.position.x, 1.0);
  EXPECT_DOUBLE_EQ(result[1].pose.position.x, 3.0);
}

TEST(AStarPlanner, SimpleLineOfSightPointsConnectsStartToGoalOnFreeMap)
{
  robot_planner_controller::AStarPlanner planner;
  planner.map_ = makeFreeMap();

  std::vector<geometry_msgs::msg::PoseStamped> poses{
    makePose(0.5, 0.5),
    makePose(1.5, 1.5),
    makePose(2.5, 2.5),
    makePose(4.5, 4.5),
  };

  const auto result = planner.simple_line_of_sight_points(poses);

  ASSERT_EQ(result.size(), 2U);
  EXPECT_DOUBLE_EQ(result.front().pose.position.x, 0.5);
  EXPECT_DOUBLE_EQ(result.front().pose.position.y, 0.5);
  EXPECT_DOUBLE_EQ(result.back().pose.position.x, 4.5);
  EXPECT_DOUBLE_EQ(result.back().pose.position.y, 4.5);
}

TEST(AStarPlanner, SimpleLineOfSightPointsKeepsWaypointWhenObstacleBlocksShortcut)
{
  robot_planner_controller::AStarPlanner planner;
  planner.map_ = makeFreeMap();
  planner.map_.data[2 + 2 * planner.map_.info.width] = 100;

  std::vector<geometry_msgs::msg::PoseStamped> poses{
    makePose(0.5, 0.5),
    makePose(0.5, 4.5),
    makePose(4.5, 4.5),
  };

  const auto result = planner.simple_line_of_sight_points(poses);

  ASSERT_EQ(result.size(), 3U);
  EXPECT_DOUBLE_EQ(result[0].pose.position.x, 0.5);
  EXPECT_DOUBLE_EQ(result[0].pose.position.y, 0.5);
  EXPECT_DOUBLE_EQ(result[1].pose.position.x, 0.5);
  EXPECT_DOUBLE_EQ(result[1].pose.position.y, 4.5);
  EXPECT_DOUBLE_EQ(result[2].pose.position.x, 4.5);
  EXPECT_DOUBLE_EQ(result[2].pose.position.y, 4.5);
}

TEST(AStarPlanner, SimpleLineOfSightPointsReturnsInputWhenPathHasTooFewPoints)
{
  robot_planner_controller::AStarPlanner planner;
  planner.map_ = makeFreeMap();

  EXPECT_TRUE(planner.simple_line_of_sight_points({}).empty());

  std::vector<geometry_msgs::msg::PoseStamped> one_point{makePose(1.0, 2.0)};
  const auto result = planner.simple_line_of_sight_points(one_point);

  ASSERT_EQ(result.size(), 1U);
  EXPECT_DOUBLE_EQ(result[0].pose.position.x, 1.0);
  EXPECT_DOUBLE_EQ(result[0].pose.position.y, 2.0);
}

TEST(AStarPlanner, SimpleLineOfSightPointsReturnsInputWhenPathPointOutOfMap)
{
  robot_planner_controller::AStarPlanner planner;
  planner.map_ = makeFreeMap();
  std::vector<geometry_msgs::msg::PoseStamped> poses{
    makePose(-0.5, 0.5),
    makePose(1.5, 1.5),
  };

  const auto result = planner.simple_line_of_sight_points(poses);

  ASSERT_EQ(result.size(), 2U);
  EXPECT_DOUBLE_EQ(result[0].pose.position.x, -0.5);
  EXPECT_DOUBLE_EQ(result[1].pose.position.x, 1.5);
}

TEST(AStarPlanner, ResamplePathUsesFixedArcLengthSpacing)
{
  robot_planner_controller::AStarPlanner planner;
  std::vector<geometry_msgs::msg::PoseStamped> poses{
    makePose(0.0, 0.0),
    makePose(0.3, 0.0),
    makePose(0.3, 0.7),
  };

  const auto result = planner.resample_path(poses, 0.25);

  ASSERT_EQ(result.size(), 5U);
  EXPECT_NEAR(result[0].pose.position.x, 0.0, 1e-9);
  EXPECT_NEAR(result[0].pose.position.y, 0.0, 1e-9);
  EXPECT_NEAR(result[1].pose.position.x, 0.25, 1e-9);
  EXPECT_NEAR(result[1].pose.position.y, 0.0, 1e-9);
  EXPECT_NEAR(result[2].pose.position.x, 0.3, 1e-9);
  EXPECT_NEAR(result[2].pose.position.y, 0.2, 1e-9);
  EXPECT_NEAR(result[3].pose.position.x, 0.3, 1e-9);
  EXPECT_NEAR(result[3].pose.position.y, 0.45, 1e-9);
  EXPECT_NEAR(result[4].pose.position.x, 0.3, 1e-9);
  EXPECT_NEAR(result[4].pose.position.y, 0.7, 1e-9);
}

TEST(AStarPlanner, ResamplePathHandlesBoundaryInputs)
{
  robot_planner_controller::AStarPlanner planner;

  EXPECT_TRUE(planner.resample_path({}, 0.25).empty());

  std::vector<geometry_msgs::msg::PoseStamped> one_point{makePose(1.0, 2.0)};
  const auto one_point_result = planner.resample_path(one_point, 0.25);
  ASSERT_EQ(one_point_result.size(), 1U);
  EXPECT_DOUBLE_EQ(one_point_result[0].pose.position.x, 1.0);
  EXPECT_DOUBLE_EQ(one_point_result[0].pose.position.y, 2.0);

  std::vector<geometry_msgs::msg::PoseStamped> two_points{
    makePose(0.0, 0.0),
    makePose(1.0, 0.0),
  };
  const auto invalid_sampling_result = planner.resample_path(two_points, 0.0);
  ASSERT_EQ(invalid_sampling_result.size(), 2U);
  EXPECT_DOUBLE_EQ(invalid_sampling_result[0].pose.position.x, 0.0);
  EXPECT_DOUBLE_EQ(invalid_sampling_result[1].pose.position.x, 1.0);
}
