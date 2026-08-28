#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include "robot_planner_controller/path_tracking_utils.hpp"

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

std::vector<geometry_msgs::msg::PoseStamped> makeStraightPath(size_t count, double spacing)
{
  std::vector<geometry_msgs::msg::PoseStamped> path;
  path.reserve(count);
  for (size_t i = 0; i < count; ++i) {
    path.push_back(makePose(static_cast<double>(i) * spacing, 0.0));
  }
  return path;
}

}  // namespace

TEST(PathTrackingUtils, FindNearestPathIndexGlobalFindsClosestPoint)
{
  const std::vector<geometry_msgs::msg::PoseStamped> path{
    makePose(0.0, 0.0),
    makePose(1.0, 0.0),
    makePose(2.0, 0.0),
  };
  int nearest_index = -1;

  EXPECT_TRUE(robot_planner_controller::find_nearest_path_index_global(
    path, 1.7, 0.1, nearest_index));

  EXPECT_EQ(nearest_index, 2);
}

TEST(PathTrackingUtils, FindNearestPathIndexGlobalReturnsFalseOnEmptyPath)
{
  int nearest_index = 42;

  EXPECT_FALSE(robot_planner_controller::find_nearest_path_index_global(
    {}, 0.0, 0.0, nearest_index));
  EXPECT_EQ(nearest_index, 42);
}

TEST(PathTrackingUtils, FindNearestPathIndexSearchesForwardFromLastIndex)
{
  const auto path = makeStraightPath(5, 1.0);
  int nearest_index = -1;

  EXPECT_TRUE(robot_planner_controller::find_nearest_path_index(
    path, 1.8, 0.0, 1, 2.0, nearest_index));

  EXPECT_EQ(nearest_index, 2);
}

TEST(PathTrackingUtils, FindNearestPathIndexRelocalizesWhenForwardWindowIsStale)
{
  const auto path = makeStraightPath(6, 1.0);
  int nearest_index = -1;

  EXPECT_TRUE(robot_planner_controller::find_nearest_path_index(
    path, 1.1, 0.0, 4, 2.0, nearest_index));

  EXPECT_EQ(nearest_index, 1);
}

TEST(PathTrackingUtils, FindNearestPathIndexUsesRelocalizeDistanceThreshold)
{
  const auto path = makeStraightPath(6, 1.0);
  int nearest_index = -1;

  EXPECT_TRUE(robot_planner_controller::find_nearest_path_index(
    path, 1.1, 0.0, 4, 2.0, nearest_index, 5.0));

  EXPECT_EQ(nearest_index, 4);
}

TEST(PathTrackingUtils, FindNearestPathIndexRelocalizesWhenGlobalPointIsInsideThreshold)
{
  const std::vector<geometry_msgs::msg::PoseStamped> path{
    makePose(0.0, 0.0),
    makePose(0.7, 0.0),
    makePose(1.4, 0.0),
  };
  int nearest_index = -1;

  EXPECT_TRUE(robot_planner_controller::find_nearest_path_index(
    path, 0.2, 0.0, 1, 0.5, nearest_index, 0.3));

  EXPECT_EQ(nearest_index, 0);
}

TEST(PathTrackingUtils, FindNearestPathIndexClampsStartIndexAndHandlesEmptyPath)
{
  const auto path = makeStraightPath(3, 1.0);
  int nearest_index = -1;

  EXPECT_TRUE(robot_planner_controller::find_nearest_path_index(
    path, 0.1, 0.0, -10, 1.0, nearest_index));
  EXPECT_EQ(nearest_index, 0);

  nearest_index = -1;
  EXPECT_TRUE(robot_planner_controller::find_nearest_path_index(
    path, 2.1, 0.0, 99, 1.0, nearest_index));
  EXPECT_EQ(nearest_index, 2);

  nearest_index = 42;
  EXPECT_FALSE(robot_planner_controller::find_nearest_path_index(
    {}, 0.0, 0.0, 0, 1.0, nearest_index));
  EXPECT_EQ(nearest_index, 42);
}

TEST(PathTrackingUtils, ComputeLateralErrorReturnsSignedDistance)
{
  const std::vector<geometry_msgs::msg::PoseStamped> path{
    makePose(0.0, 0.0),
    makePose(1.0, 0.0),
  };

  int nearest_index = 0;
  const double left_error = robot_planner_controller::compute_lateral_error(
    path, 0.5, 0.2, nearest_index, 2.0);

  nearest_index = 0;
  const double right_error = robot_planner_controller::compute_lateral_error(
    path, 0.5, -0.2, nearest_index, 2.0);

  EXPECT_NEAR(left_error, 0.2, 1e-9);
  EXPECT_NEAR(right_error, -0.2, 1e-9);
}

TEST(PathTrackingUtils, ComputeLateralErrorChoosesNearestAdjacentSegment)
{
  const std::vector<geometry_msgs::msg::PoseStamped> path{
    makePose(0.0, 0.0),
    makePose(1.0, 0.0),
    makePose(1.0, 1.0),
  };
  int nearest_index = 1;

  const double error = robot_planner_controller::compute_lateral_error(
    path, 1.2, 0.6, nearest_index, 2.0);

  EXPECT_NEAR(error, -0.2, 1e-9);
  EXPECT_EQ(nearest_index, 2);
}

TEST(PathTrackingUtils, ComputeLateralErrorReturnsZeroForInvalidOrDegeneratePath)
{
  int nearest_index = 7;
  EXPECT_DOUBLE_EQ(robot_planner_controller::compute_lateral_error(
    {}, 0.0, 0.0, nearest_index, 1.0), 0.0);
  EXPECT_EQ(nearest_index, 7);

  const std::vector<geometry_msgs::msg::PoseStamped> degenerate_path{
    makePose(1.0, 1.0),
    makePose(1.0, 1.0),
  };
  nearest_index = 0;
  EXPECT_DOUBLE_EQ(robot_planner_controller::compute_lateral_error(
    degenerate_path, 2.0, 2.0, nearest_index, 1.0), 0.0);
}

TEST(PathTrackingUtils, ComputeDynamicObstaclePathDistUsesSegmentNotExtendedLine)
{
  const std::vector<geometry_msgs::msg::PoseStamped> path{
    makePose(0.0, 0.0),
    makePose(1.0, 0.0),
  };

  const double distance = robot_planner_controller::compute_dynamic_obstacle_path_dist(
    path, 0, 2.0, 0.1, 2.0);

  EXPECT_NEAR(distance, std::hypot(1.0, 0.1), 1e-9);
}

TEST(PathTrackingUtils, ComputeDynamicObstaclePathDistOnlyChecksForwardDetectRange)
{
  const std::vector<geometry_msgs::msg::PoseStamped> path{
    makePose(0.0, 0.0),
    makePose(1.0, 0.0),
    makePose(2.0, 0.0),
  };

  const double distance = robot_planner_controller::compute_dynamic_obstacle_path_dist(
    path, 0, 1.5, 0.0, 0.5);

  EXPECT_NEAR(distance, 0.5, 1e-9);
}

TEST(PathTrackingUtils, ComputeDynamicObstaclePathDistStartsFromTrackingIndex)
{
  const std::vector<geometry_msgs::msg::PoseStamped> path{
    makePose(0.0, 0.0),
    makePose(1.0, 0.0),
    makePose(1.0, 1.0),
    makePose(0.0, 1.0),
  };

  const double distance = robot_planner_controller::compute_dynamic_obstacle_path_dist(
    path, 2, 0.5, 0.0, 2.0);

  EXPECT_NEAR(distance, 1.0, 1e-9);
}

TEST(PathTrackingUtils, ComputeDynamicObstaclePathDistReturnsInfinityForInvalidPath)
{
  const double distance = robot_planner_controller::compute_dynamic_obstacle_path_dist(
    {makePose(0.0, 0.0)}, 0, 1.0, 0.0, 1.0);

  EXPECT_TRUE(std::isinf(distance));
}

TEST(PathTrackingUtils, ComputePathCurvaturesComputesMiddleCurvature)
{
  std::vector<geometry_msgs::msg::PoseStamped> path(7);
  path[0] = makePose(0.0, 0.0);
  path[1] = makePose(0.2, 0.0);
  path[2] = makePose(0.5, 0.0);
  path[3] = makePose(1.0, 0.0);
  path[4] = makePose(1.0, 0.2);
  path[5] = makePose(1.0, 0.5);
  path[6] = makePose(1.0, 1.0);

  const auto curvatures = robot_planner_controller::compute_path_curvatures(path);

  ASSERT_EQ(curvatures.size(), 7U);
  EXPECT_NEAR(curvatures[3], std::sqrt(2.0), 1e-9);
  EXPECT_DOUBLE_EQ(curvatures[0], 0.0);
  EXPECT_DOUBLE_EQ(curvatures[6], 0.0);
}

TEST(PathTrackingUtils, ComputePathCurvaturesHandlesShortAndDegeneratePaths)
{
  EXPECT_TRUE(robot_planner_controller::compute_path_curvatures({}).empty());

  const std::vector<geometry_msgs::msg::PoseStamped> short_path{
    makePose(0.0, 0.0),
    makePose(1.0, 0.0),
  };
  const auto short_curvatures = robot_planner_controller::compute_path_curvatures(short_path);
  ASSERT_EQ(short_curvatures.size(), 2U);
  EXPECT_DOUBLE_EQ(short_curvatures[0], 0.0);
  EXPECT_DOUBLE_EQ(short_curvatures[1], 0.0);

  const std::vector<geometry_msgs::msg::PoseStamped> degenerate_path(7, makePose(1.0, 1.0));
  const auto degenerate_curvatures =
    robot_planner_controller::compute_path_curvatures(degenerate_path);
  ASSERT_EQ(degenerate_curvatures.size(), 7U);
  EXPECT_DOUBLE_EQ(degenerate_curvatures[3], 0.0);
}

TEST(PathTrackingUtils, ComputeAdaptiveLookAheadDistanceUsesSpeedAndCurvature)
{
  const std::vector<geometry_msgs::msg::PoseStamped> path{
    makePose(0.0, 0.0),
    makePose(0.3, 0.0),
    makePose(0.6, 0.0),
  };
  const std::vector<double> curvatures{0.1, 0.4, 0.0};

  const double look_ahead = robot_planner_controller::compute_adaptive_look_ahead_distance(
    path, curvatures, 0, 0.2, 0.5, 0.2, 1.0, 1.0, 0.5);

  EXPECT_NEAR(look_ahead, 0.5, 1e-9);
}

TEST(PathTrackingUtils, ComputeAdaptiveLookAheadDistanceClampsBoundaryInputs)
{
  EXPECT_NEAR(
    robot_planner_controller::compute_adaptive_look_ahead_distance(
      {}, {}, 0, 0.0, 2.0, 0.2, 1.0, 1.0, 0.5),
    1.0,
    1e-9);

  const auto path = makeStraightPath(2, 1.0);
  EXPECT_NEAR(
    robot_planner_controller::compute_adaptive_look_ahead_distance(
      path, {}, 99, 2.0, 0.5, 0.2, 1.0, 1.0, 0.0),
    1.0,
    1e-9);
}

TEST(PathTrackingUtils, FindLookAheadPointIndexUsesAccumulatedDistance)
{
  const auto path = makeStraightPath(4, 0.4);

  EXPECT_EQ(robot_planner_controller::find_look_ahead_point_index(path, 0, 0.5), 2);
  EXPECT_EQ(robot_planner_controller::find_look_ahead_point_index(path, 1, 0.3), 2);
}

TEST(PathTrackingUtils, FindLookAheadPointIndexHandlesBoundaryInputs)
{
  EXPECT_EQ(robot_planner_controller::find_look_ahead_point_index({}, 0, 1.0), 0);

  const auto path = makeStraightPath(3, 0.4);
  EXPECT_EQ(robot_planner_controller::find_look_ahead_point_index(path, 99, 1.0), 2);
  EXPECT_EQ(robot_planner_controller::find_look_ahead_point_index(path, -10, 10.0), 2);
  EXPECT_EQ(robot_planner_controller::find_look_ahead_point_index(path, 0, -1.0), 1);
}
