#include <gtest/gtest.h>

#include "unitree_topo_nav/start_boost_controller.hpp"

namespace
{

unitree_topo_nav::Pose2D makePose(double x, double y)
{
  unitree_topo_nav::Pose2D pose;
  pose.x = x;
  pose.y = y;
  return pose;
}

}  // namespace

TEST(StartBoostController, BoostsUntilOdomMotionIsConfirmed)
{
  unitree_topo_nav::StartBoostConfig config;
  config.timeout_sec = 1.0;
  config.confirm_distance_m = 0.05;
  unitree_topo_nav::StartBoostController controller(config);

  controller.begin(makePose(0.0, 0.0));

  EXPECT_EQ(
    controller.update(makePose(0.04, 0.0), 0.5),
    unitree_topo_nav::StartBoostDecision::kBoosting);
  EXPECT_EQ(
    controller.update(makePose(0.05, 0.0), 0.5),
    unitree_topo_nav::StartBoostDecision::kMotionConfirmed);
  EXPECT_FALSE(controller.active());
}

TEST(StartBoostController, EndsBoostAtTimeoutWithoutOdomMotion)
{
  unitree_topo_nav::StartBoostConfig config;
  config.timeout_sec = 1.0;
  config.confirm_distance_m = 0.05;
  unitree_topo_nav::StartBoostController controller(config);

  controller.begin(makePose(0.0, 0.0));

  EXPECT_EQ(
    controller.update(makePose(0.0, 0.0), 0.99),
    unitree_topo_nav::StartBoostDecision::kBoosting);
  EXPECT_EQ(
    controller.update(makePose(0.0, 0.0), 1.0),
    unitree_topo_nav::StartBoostDecision::kTimedOut);
  EXPECT_FALSE(controller.active());
}

TEST(StartBoostController, CanStartAgainAfterACompletedBoost)
{
  unitree_topo_nav::StartBoostController controller({1.0, 0.05});

  controller.begin(makePose(0.0, 0.0));
  EXPECT_EQ(
    controller.update(makePose(0.05, 0.0), 0.1),
    unitree_topo_nav::StartBoostDecision::kMotionConfirmed);

  controller.begin(makePose(1.0, 1.0));
  EXPECT_TRUE(controller.active());
  EXPECT_EQ(
    controller.update(makePose(1.0, 1.0), 0.0),
    unitree_topo_nav::StartBoostDecision::kBoosting);
}

TEST(StartBoostController, YawBoostIsConfirmedWhenYawChangeReachesThreshold)
{
  unitree_topo_nav::StartYawBoostConfig config;
  config.timeout_sec = 1.0;
  config.confirm_rad = 0.5;
  unitree_topo_nav::StartBoostController controller({}, config);

  controller.beginYawBoost(0.0);

  EXPECT_EQ(
    controller.updateYawBoost(0.3, 0.2),
    unitree_topo_nav::StartYawBoostDecision::kBoosting);
  EXPECT_EQ(
    controller.updateYawBoost(0.5, 0.4),
    unitree_topo_nav::StartYawBoostDecision::kYawConfirmed);
  EXPECT_FALSE(controller.yawActive());
}

TEST(StartBoostController, YawBoostTimesOutWithoutSufficientYawChange)
{
  unitree_topo_nav::StartYawBoostConfig config;
  config.timeout_sec = 1.0;
  config.confirm_rad = 0.5;
  unitree_topo_nav::StartBoostController controller({}, config);

  controller.beginYawBoost(0.0);

  EXPECT_EQ(
    controller.updateYawBoost(0.2, 0.99),
    unitree_topo_nav::StartYawBoostDecision::kBoosting);
  EXPECT_EQ(
    controller.updateYawBoost(0.2, 1.0),
    unitree_topo_nav::StartYawBoostDecision::kTimedOut);
  EXPECT_FALSE(controller.yawActive());
}

TEST(StartBoostController, YawBoostCanStartAgainAfterCompletion)
{
  unitree_topo_nav::StartYawBoostConfig config;
  config.timeout_sec = 1.0;
  config.confirm_rad = 0.5;
  unitree_topo_nav::StartBoostController controller({}, config);

  controller.beginYawBoost(0.0);
  EXPECT_EQ(
    controller.updateYawBoost(0.5, 0.1),
    unitree_topo_nav::StartYawBoostDecision::kYawConfirmed);

  controller.beginYawBoost(1.0);
  EXPECT_TRUE(controller.yawActive());
  EXPECT_EQ(
    controller.updateYawBoost(1.0, 0.0),
    unitree_topo_nav::StartYawBoostDecision::kBoosting);
}
