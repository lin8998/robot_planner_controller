#include <gtest/gtest.h>

#include "robot_planner_controller/pure_pursuit_controller.hpp"

TEST(PurePursuitController, ApplyGoalSlowdownKeepsMaxSpeedWhenFarFromGoal)
{
  const double speed = robot_planner_controller::apply_goal_slowdown(
    2.0, 1.0, 0.1, 0.5);

  EXPECT_DOUBLE_EQ(speed, 0.5);
}

TEST(PurePursuitController, ApplyGoalSlowdownScalesAndClampsNearGoal)
{
  const double scaled_speed = robot_planner_controller::apply_goal_slowdown(
    0.5, 1.0, 0.1, 0.5);
  const double clamped_speed = robot_planner_controller::apply_goal_slowdown(
    0.05, 1.0, 0.1, 0.5);

  EXPECT_NEAR(scaled_speed, 0.25, 1e-9);
  EXPECT_NEAR(clamped_speed, 0.1, 1e-9);
}

TEST(PurePursuitController, ApplyGoalSlowdownReturnsMaxSpeedWhenSlowdownDistanceInvalid)
{
  EXPECT_DOUBLE_EQ(
    robot_planner_controller::apply_goal_slowdown(0.1, 0.0, 0.1, 0.5),
    0.5);
  EXPECT_DOUBLE_EQ(
    robot_planner_controller::apply_goal_slowdown(0.1, -1.0, 0.1, 0.5),
    0.5);
}

TEST(PurePursuitController, ApplyCurvatureSpeedLimitKeepsLowerCurrentSpeed)
{
  const double speed = robot_planner_controller::apply_curvature_speed_limit(
    0.1, 0.5, 2.0, 1.0);

  EXPECT_DOUBLE_EQ(speed, 0.1);
}

TEST(PurePursuitController, ApplyCurvatureSpeedLimitLimitsSpeedByCurvatureMagnitude)
{
  const double positive_curvature_speed =
    robot_planner_controller::apply_curvature_speed_limit(1.0, 0.8, 2.0, 0.5);
  const double negative_curvature_speed =
    robot_planner_controller::apply_curvature_speed_limit(1.0, 0.8, 2.0, -0.5);

  EXPECT_NEAR(positive_curvature_speed, 0.4, 1e-9);
  EXPECT_NEAR(negative_curvature_speed, 0.4, 1e-9);
}

TEST(PurePursuitController, ComputePurePursuitTwistComputesAngularVelocity)
{
  const auto cmd = robot_planner_controller::compute_pure_pursuit_twist(
    1.0, 0.5, 0.2, 1.0);

  EXPECT_DOUBLE_EQ(cmd.linear.x, 0.2);
  EXPECT_NEAR(cmd.angular.z, 0.16, 1e-9);
}

TEST(PurePursuitController, ComputePurePursuitTwistClampsAngularVelocity)
{
  const auto left_cmd = robot_planner_controller::compute_pure_pursuit_twist(
    0.0, 0.1, 1.0, 0.3);
  const auto right_cmd = robot_planner_controller::compute_pure_pursuit_twist(
    0.0, -0.1, 1.0, 0.3);

  EXPECT_NEAR(left_cmd.angular.z, 0.3, 1e-9);
  EXPECT_NEAR(right_cmd.angular.z, -0.3, 1e-9);
}

TEST(PurePursuitController, ComputePurePursuitTwistKeepsZeroAngularVelocityWhenLookaheadInvalid)
{
  const auto cmd = robot_planner_controller::compute_pure_pursuit_twist(
    0.0, 0.0, 0.2, 0.3);

  EXPECT_DOUBLE_EQ(cmd.linear.x, 0.2);
  EXPECT_DOUBLE_EQ(cmd.angular.z, 0.0);
}
