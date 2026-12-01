#include <gtest/gtest.h>

#include "unitree_topo_nav/safety_runtime_adapter.hpp"

namespace unitree_topo_nav
{
namespace
{

unitree_nav_safety::SafetyCoordinatorDecision makeDecision()
{
  unitree_nav_safety::SafetyCoordinatorDecision decision;
  decision.status.event_id = 9U;
  decision.status.route_id = 77U;
  decision.status.segment_index = 3U;
  decision.status.global_state = unitree_nav_safety::SafetyState::kProtectiveStop;
  decision.status.internal_phase = unitree_nav_safety::StopObservationPhase::kObserve;
  decision.status.q_state = unitree_nav_safety::EvidenceState::kSuspect;
  decision.status.c_state = unitree_nav_safety::EvidenceState::kHealthy;
  decision.status.g_state = unitree_nav_safety::EvidenceState::kHealthy;
  decision.status.p_state = unitree_nav_safety::EvidenceState::kHealthy;
  decision.status.o_state = unitree_nav_safety::EvidenceState::kHealthy;
  decision.status.h_state = unitree_nav_safety::EvidenceState::kHealthy;
  decision.status.speed_scale = 0.0;
  decision.status.fault_code = "SAFETY_LOCALIZATION_QUALITY_SUSPECT";
  decision.status.reason = "TRACKING_REJECTED";

  unitree_nav_safety::SafetyEventRecord event;
  event.event_id = 9U;
  event.status = decision.status;
  event.trigger_category = unitree_nav_safety::EvidenceCategory::kQ;
  event.trigger_level = unitree_nav_safety::EvidenceState::kSuspect;
  event.observed_translation = 0.12;
  event.observed_yaw = 0.21;
  event.threshold_translation = 0.35;
  event.threshold_yaw = 0.60;
  event.innovation_along = 0.01;
  event.innovation_cross = 0.02;
  event.innovation_yaw = 0.03;
  event.odom_net_translation = 0.04;
  event.odom_cumulative_path = 0.05;
  event.odom_net_yaw = 0.06;
  event.odom_cumulative_yaw = 0.07;
  event.quality_sequence = 123U;
  event.recovery_level = 0U;
  event.recovery_result = "";
  decision.event = event;
  return decision;
}

TEST(SafetyRuntimeAdapterTest, convertsStatusSnapshotToRosMessageConstants)
{
  const auto decision = makeDecision();
  const auto stamp = rclcpp::Time(10, 20, RCL_ROS_TIME);

  const auto msg = toNavigationSafetyStatusMsg(decision.status, stamp, "map");

  EXPECT_EQ("map", msg.header.frame_id);
  EXPECT_EQ(10, msg.header.stamp.sec);
  EXPECT_EQ(20U, msg.header.stamp.nanosec);
  EXPECT_EQ(9U, msg.event_id);
  EXPECT_EQ(77U, msg.route_id);
  EXPECT_EQ(3U, msg.segment_index);
  EXPECT_EQ(
    unitree_navigation_msgs::msg::NavigationSafetyStatus::GLOBAL_STATE_PROTECTIVE_STOP,
    msg.global_state);
  EXPECT_EQ(
    unitree_navigation_msgs::msg::NavigationSafetyStatus::PHASE_STOP_OBSERVE,
    msg.internal_phase);
  EXPECT_EQ(
    unitree_navigation_msgs::msg::NavigationSafetyStatus::EVIDENCE_SUSPECT,
    msg.q_state);
  EXPECT_EQ(
    unitree_navigation_msgs::msg::NavigationSafetyStatus::EVIDENCE_HEALTHY,
    msg.c_state);
  EXPECT_DOUBLE_EQ(0.0, msg.speed_scale);
  EXPECT_EQ("SAFETY_LOCALIZATION_QUALITY_SUSPECT", msg.fault_code);
  EXPECT_EQ("TRACKING_REJECTED", msg.reason);
}

TEST(SafetyRuntimeAdapterTest, convertsEventAndNestedStatus)
{
  const auto decision = makeDecision();
  const auto stamp = rclcpp::Time(11, 30, RCL_ROS_TIME);

  ASSERT_TRUE(decision.event.has_value());
  const auto msg = toSafetyEventMsg(*decision.event, stamp, "map");

  EXPECT_EQ("map", msg.header.frame_id);
  EXPECT_EQ(11, msg.header.stamp.sec);
  EXPECT_EQ(30U, msg.header.stamp.nanosec);
  EXPECT_EQ(9U, msg.event_id);
  EXPECT_EQ(9U, msg.status.event_id);
  EXPECT_EQ(
    unitree_navigation_msgs::msg::NavigationSafetyStatus::GLOBAL_STATE_PROTECTIVE_STOP,
    msg.status.global_state);
  EXPECT_EQ(
    static_cast<std::uint8_t>(unitree_nav_safety::EvidenceCategory::kQ),
    msg.trigger_category);
  EXPECT_EQ(
    unitree_navigation_msgs::msg::NavigationSafetyStatus::EVIDENCE_SUSPECT,
    msg.trigger_level);
  EXPECT_DOUBLE_EQ(0.12, msg.observed_translation);
  EXPECT_DOUBLE_EQ(0.21, msg.observed_yaw);
  EXPECT_DOUBLE_EQ(0.35, msg.threshold_translation);
  EXPECT_DOUBLE_EQ(0.60, msg.threshold_yaw);
  EXPECT_DOUBLE_EQ(0.01, msg.innovation_along);
  EXPECT_DOUBLE_EQ(0.02, msg.innovation_cross);
  EXPECT_DOUBLE_EQ(0.03, msg.innovation_yaw);
  EXPECT_DOUBLE_EQ(0.04, msg.odom_net_translation);
  EXPECT_DOUBLE_EQ(0.05, msg.odom_cumulative_path);
  EXPECT_DOUBLE_EQ(0.06, msg.odom_net_yaw);
  EXPECT_DOUBLE_EQ(0.07, msg.odom_cumulative_yaw);
  EXPECT_EQ(123U, msg.quality_sequence);
  EXPECT_EQ(0U, msg.recovery_level);
  EXPECT_TRUE(msg.recovery_result.empty());
}

TEST(SafetyRuntimeAdapterTest, buildsCoordinatorInputWithObstacleFreezingProgress)
{
  SafetyRuntimeContext context;
  context.route_id = 55U;
  context.segment_index = 4U;
  context.pose_ready = true;

  LocalizationQualityRuntimeDecision quality;
  quality.gate_decision.evidence_state = unitree_nav_safety::EvidenceState::kHealthy;
  quality.gate_decision.safety_state = unitree_nav_safety::SafetyState::kNormal;
  quality.gate_decision.command_allowed = true;
  quality.gate_decision.sequence = 88U;

  ObstacleRuntimeDecision obstacle;
  obstacle.action = ObstacleGateAction::kWaitForObstacle;
  obstacle.gate_decision.reason = unitree_nav_safety::DirectionalGateReason::kObstacleDetected;

  NavigationSessionTickOutput session;
  session.safety_state = unitree_nav_safety::SafetyState::kNormal;
  session.phase = unitree_nav_safety::StopObservationPhase::kInactive;
  session.reason = NavigationSessionReason::kNone;

  const auto input = makeSafetyCoordinatorInput(context, quality, obstacle, session);

  EXPECT_EQ(55U, input.route_id);
  EXPECT_EQ(4U, input.segment_index);
  EXPECT_EQ(88U, input.quality_sequence);
  EXPECT_EQ(unitree_nav_safety::SafetyState::kNormal, input.requested_state);
  EXPECT_EQ(unitree_nav_safety::StopObservationPhase::kInactive, input.requested_phase);

  bool obstacle_found = false;
  bool progress_found = false;
  for (const auto & evidence : input.evidence) {
    if (evidence.category == unitree_nav_safety::EvidenceCategory::kO &&
      evidence.code == "SAFETY_OBSTACLE_BLOCKED")
    {
      obstacle_found = true;
      EXPECT_EQ(unitree_nav_safety::EvidenceState::kSuspect, evidence.state);
      EXPECT_TRUE(evidence.freezes_progress);
    }
    if (evidence.category == unitree_nav_safety::EvidenceCategory::kP &&
      evidence.state == unitree_nav_safety::EvidenceState::kHealthy)
    {
      progress_found = true;
    }
  }
  EXPECT_TRUE(obstacle_found);
  EXPECT_TRUE(progress_found);
}

TEST(SafetyRuntimeAdapterTest, mapsQualityStaleToHealthEvidence)
{
  SafetyRuntimeContext context;
  context.pose_ready = true;

  LocalizationQualityRuntimeDecision quality;
  quality.action = LocalizationQualityGateAction::kFailSuspect;
  quality.failure_code = "SAFETY_LOCALIZATION_QUALITY_SUSPECT";
  quality.gate_decision.evidence_state = unitree_nav_safety::EvidenceState::kStale;
  quality.gate_decision.safety_state = unitree_nav_safety::SafetyState::kProtectiveStop;
  quality.gate_decision.reason = LocalizationQualityReason::kStaleSuspect;
  quality.gate_decision.sequence = 99U;

  ObstacleRuntimeDecision obstacle;
  obstacle.action = ObstacleGateAction::kPublishCommand;

  NavigationSessionTickOutput session;
  session.safety_state = unitree_nav_safety::SafetyState::kProtectiveStop;
  session.phase = unitree_nav_safety::StopObservationPhase::kObserve;
  session.reason = NavigationSessionReason::kWaitingForQuality;

  const auto input = makeSafetyCoordinatorInput(context, quality, obstacle, session);

  bool stale_health_found = false;
  for (const auto & evidence : input.evidence) {
    if (evidence.category == unitree_nav_safety::EvidenceCategory::kH &&
      evidence.reason == "QUALITY_STALE_SUSPECT")
    {
      stale_health_found = true;
      EXPECT_EQ(unitree_nav_safety::EvidenceState::kStale, evidence.state);
    }
  }
  EXPECT_TRUE(stale_health_found);
}

}  // namespace
}  // namespace unitree_topo_nav
