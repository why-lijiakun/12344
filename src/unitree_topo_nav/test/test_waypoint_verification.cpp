#include <gtest/gtest.h>

#include "unitree_topo_nav/waypoint_verification.hpp"

namespace unitree_topo_nav
{

TEST(WaypointVerification, RejectsHardLocalizationQuality)
{
  WaypointVerificationConfig config;
  config.require_healthy_quality = true;
  config.quality_stale_timeout_sec = 2.0;
  WaypointVerification verification(config);

  WaypointEvidence evidence;
  evidence.quality_healthy = false;
  evidence.quality_fresh = true;
  evidence.pose_ready = true;

  const auto decision = verification.evaluate(evidence);
  EXPECT_FALSE(decision.allowed);
  EXPECT_EQ(decision.reason, WaypointVerificationReason::kLocalizationQualityUnhealthy);
}

TEST(WaypointVerification, AllowsFreshHealthyQualityAndCoherentPose)
{
  WaypointVerificationConfig config;
  config.require_healthy_quality = true;
  config.quality_stale_timeout_sec = 2.0;
  config.max_map_odom_translation_mismatch_m = 1.0;
  config.max_map_odom_yaw_mismatch_rad = 0.3;
  WaypointVerification verification(config);

  WaypointEvidence evidence;
  evidence.quality_healthy = true;
  evidence.quality_fresh = true;
  evidence.pose_ready = true;
  evidence.map_body = {0.0, 0.0, 0.0};
  evidence.odom_body = {0.0, 0.0, 0.0};
  evidence.source_stamp_sec = 10.0;
  evidence.steady_stamp_sec = 10.0;

  const auto decision = verification.evaluate(evidence, 10.5);
  EXPECT_TRUE(decision.allowed);
  EXPECT_EQ(decision.reason, WaypointVerificationReason::kNone);
}

TEST(WaypointVerification, RejectsStaleQualityEvenWhenStateIsHealthy)
{
  WaypointVerificationConfig config;
  config.require_healthy_quality = true;
  config.quality_stale_timeout_sec = 2.0;
  WaypointVerification verification(config);

  WaypointEvidence evidence;
  evidence.quality_healthy = true;
  evidence.quality_fresh = false;
  evidence.pose_ready = true;

  const auto decision = verification.evaluate(evidence, 12.0);
  EXPECT_FALSE(decision.allowed);
  EXPECT_EQ(decision.reason, WaypointVerificationReason::kLocalizationQualityStale);
}

}  // namespace unitree_topo_nav
