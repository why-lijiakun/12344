#include <gtest/gtest.h>

#include <cmath>

#include "unitree_topo_nav/segment_controller.hpp"

TEST(SegmentController, ClampsVelocityCommand)
{
  unitree_topo_nav::SegmentControllerConfig config;
  config.kp_x = 2.0;
  config.kp_y = 2.0;
  config.kp_yaw = 2.0;
  config.max_vx = 0.3;
  config.max_wz = 0.5;
  config.min_vx = 0.1;
  config.min_wz = 0.1;

  const unitree_topo_nav::SegmentController controller(config);
  unitree_topo_nav::Pose2D current;
  current.x = 0.0;
  current.y = 0.0;
  current.yaw = 0.0;
  unitree_topo_nav::Pose2D target;
  target.x = 10.0;
  target.y = -10.0;
  target.yaw = 3.0;

  const auto command = controller.computeLineCommand(current, current, target);

  EXPECT_DOUBLE_EQ(command.vx, 0.3);
  EXPECT_DOUBLE_EQ(command.vy, 0.0);
  EXPECT_NEAR(command.wz, -0.5, 1e-9);
}

TEST(SegmentController, NormalizesYawError)
{
  EXPECT_NEAR(unitree_topo_nav::normalizeAngle(3.5), -2.7831853071795862, 1e-9);
}

TEST(SegmentController, NeverCommandsReverseOrStrafe)
{
  unitree_topo_nav::SegmentControllerConfig config;
  config.kp_x = 1.0;
  config.kp_y = 1.0;
  config.max_vx = 1.0;
  config.max_wz = 0.5;
  config.min_wz = 0.1;

  const unitree_topo_nav::SegmentController controller(config);
  unitree_topo_nav::Pose2D current;
  current.x = 0.0;
  current.y = 0.0;
  current.yaw = 0.0;
  unitree_topo_nav::Pose2D segment_start = current;
  unitree_topo_nav::Pose2D target;
  target.x = -1.0;
  target.y = 0.0;

  const auto command = controller.computeLineCommand(current, segment_start, target);

  EXPECT_NEAR(command.vx, 0.0, 1e-9);
  EXPECT_NEAR(command.vy, 0.0, 1e-9);
  EXPECT_GE(std::fabs(command.wz), config.min_wz);
}

TEST(SegmentController, AppliesMinimumForwardSpeedWhenMoving)
{
  unitree_topo_nav::SegmentControllerConfig config;
  config.kp_x = 0.2;
  config.max_vx = 0.4;
  config.min_vx = 0.1;
  config.heading_align_tolerance = 0.5;

  const unitree_topo_nav::SegmentController controller(config);
  unitree_topo_nav::Pose2D current;
  unitree_topo_nav::Pose2D target;
  target.x = 0.2;

  const auto command = controller.computeFinalPositionCommand(current, target);

  EXPECT_DOUBLE_EQ(command.vx, config.min_vx);
  EXPECT_DOUBLE_EQ(command.vy, 0.0);
}

TEST(SegmentController, FollowsLineByTurningInsteadOfStrafing)
{
  unitree_topo_nav::SegmentControllerConfig config;
  config.kp_x = 1.0;
  config.kp_y = 0.5;
  config.max_vx = 0.4;
  config.max_wz = 0.5;
  config.min_vx = 0.1;
  config.heading_align_tolerance = 0.5;

  const unitree_topo_nav::SegmentController controller(config);
  unitree_topo_nav::Pose2D current;
  current.x = 1.0;
  current.y = 0.5;
  current.yaw = 0.0;
  unitree_topo_nav::Pose2D segment_start;
  unitree_topo_nav::Pose2D target;
  target.x = 5.0;

  const auto command = controller.computeLineCommand(current, segment_start, target);

  EXPECT_GT(command.vx, 0.0);
  EXPECT_DOUBLE_EQ(command.vy, 0.0);
  EXPECT_LT(command.wz, 0.0);
}

TEST(SegmentController, RotatesInPlaceForFinalYaw)
{
  unitree_topo_nav::SegmentControllerConfig config;
  config.kp_yaw = 1.0;
  config.max_wz = 0.5;
  config.min_wz = 0.1;

  const unitree_topo_nav::SegmentController controller(config);
  unitree_topo_nav::Pose2D current;
  unitree_topo_nav::Pose2D target;
  target.yaw = 0.05;

  const auto command = controller.computeYawCommand(current, target);

  EXPECT_DOUBLE_EQ(command.vx, 0.0);
  EXPECT_DOUBLE_EQ(command.vy, 0.0);
  EXPECT_DOUBLE_EQ(command.wz, config.min_wz);
}

TEST(SegmentController, LineTrackingKeepsSmallYawCorrectionsProportional)
{
  unitree_topo_nav::SegmentControllerConfig config;
  config.kp_yaw = 2.0;
  config.min_wz = 0.2;
  const unitree_topo_nav::SegmentController controller(config);
  unitree_topo_nav::Pose2D start;
  unitree_topo_nav::Pose2D target;
  target.x = 5.0;

  for (const double yaw : {-0.01, 0.0, 0.01}) {
    unitree_topo_nav::Pose2D current;
    current.x = 1.0;
    current.yaw = yaw;
    const auto command = controller.computeLineCommand(current, start, target);
    EXPECT_NEAR(command.wz, -2.0 * yaw, 1e-9);
    EXPECT_GT(command.vx, 0.0);
    EXPECT_DOUBLE_EQ(command.vy, 0.0);
  }
}

TEST(SegmentController, LineTrackingKeepsSmallCrossTrackCorrectionsProportional)
{
  unitree_topo_nav::SegmentControllerConfig config;
  config.kp_y = 0.8;
  config.kp_yaw = 2.0;
  config.min_wz = 0.2;
  const unitree_topo_nav::SegmentController controller(config);
  unitree_topo_nav::Pose2D start;
  unitree_topo_nav::Pose2D target;
  target.x = 5.0;

  for (const double y : {-0.01, 0.01}) {
    unitree_topo_nav::Pose2D current;
    current.x = 1.0;
    current.y = y;
    const auto command = controller.computeLineCommand(current, start, target);
    EXPECT_NEAR(command.wz, -1.6 * y, 1e-9);
    EXPECT_GT(command.vx, 0.0);
    EXPECT_DOUBLE_EQ(command.vy, 0.0);
  }
}

TEST(SegmentController, LineHeadingAlignmentDoesNotApplyFinalMinimum)
{
  unitree_topo_nav::SegmentControllerConfig config;
  config.kp_yaw = 0.1;
  config.min_wz = 0.2;
  config.heading_align_tolerance = 0.8;
  const unitree_topo_nav::SegmentController controller(config);
  unitree_topo_nav::Pose2D start;
  unitree_topo_nav::Pose2D target;
  target.x = 5.0;
  unitree_topo_nav::Pose2D current;
  current.yaw = 1.0;

  const auto command = controller.computeLineCommand(current, start, target);
  EXPECT_NEAR(command.wz, -0.1, 1e-9);
  EXPECT_DOUBLE_EQ(command.vx, 0.0);
  EXPECT_DOUBLE_EQ(command.vy, 0.0);
}

TEST(SegmentController, LinePositionFallbackDoesNotApplyFinalMinimum)
{
  unitree_topo_nav::SegmentControllerConfig config;
  config.kp_yaw = 2.0;
  config.min_wz = 0.2;
  unitree_topo_nav::Pose2D target;
  target.x = 1.0;
  unitree_topo_nav::Pose2D current;
  current.x = 1.2;
  current.yaw = M_PI - 0.01;
  target.yaw = M_PI;

  for (const bool allow_reverse : {false, true}) {
    config.allow_reverse = allow_reverse;
    const unitree_topo_nav::SegmentController controller(config);
    for (const double start_x : {0.0, 1.0}) {
      unitree_topo_nav::Pose2D start;
      start.x = start_x;  // 分别覆盖越过终点和零长度线段。
      const auto command = controller.computeLineCommand(current, start, target);
      EXPECT_NEAR(command.wz, 0.02, 1e-9);
    }
  }
}

TEST(SegmentController, FinalAdjustmentsKeepMinimumForAllMotionModes)
{
  unitree_topo_nav::SegmentControllerConfig config;
  config.kp_yaw = 2.0;
  config.min_wz = 0.2;
  unitree_topo_nav::Pose2D current;

  for (const bool allow_reverse : {false, true}) {
    for (const bool allow_strafe : {false, true}) {
      config.allow_reverse = allow_reverse;
      config.allow_strafe = allow_strafe;
      const unitree_topo_nav::SegmentController controller(config);
      for (const double yaw : {-0.01, 0.01}) {
        unitree_topo_nav::Pose2D target;
        target.x = 0.05 * std::cos(yaw);
        target.y = 0.05 * std::sin(yaw);
        target.yaw = yaw;
        const double expected_wz = std::copysign(0.2, yaw);
        EXPECT_DOUBLE_EQ(
          controller.computeFinalPositionCommand(current, target).wz, expected_wz);
        EXPECT_DOUBLE_EQ(controller.computeYawCommand(current, target).wz, expected_wz);
      }
    }
  }
}
