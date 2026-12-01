#include <gtest/gtest.h>

#include "unitree_nav_safety/supervisor_gate.hpp"

namespace unitree_nav_safety
{
namespace
{

SupervisorSafetySnapshot healthySafety(std::uint64_t route_id, std::uint32_t segment_index)
{
  SupervisorSafetySnapshot snapshot;
  snapshot.received = true;
  snapshot.steady_stamp_sec = 10.0;
  snapshot.route_id = route_id;
  snapshot.segment_index = segment_index;
  snapshot.global_state = SafetyState::kNormal;
  snapshot.q_state = EvidenceState::kHealthy;
  snapshot.c_state = EvidenceState::kHealthy;
  snapshot.g_state = EvidenceState::kHealthy;
  snapshot.p_state = EvidenceState::kHealthy;
  snapshot.o_state = EvidenceState::kHealthy;
  snapshot.h_state = EvidenceState::kHealthy;
  return snapshot;
}

SupervisorRouteSnapshot route(std::uint64_t route_id, std::uint32_t segment_index)
{
  SupervisorRouteSnapshot snapshot;
  snapshot.received = true;
  snapshot.steady_stamp_sec = 10.0;
  snapshot.route_id = route_id;
  snapshot.segment_index = segment_index;
  return snapshot;
}

SupervisorQualitySnapshot healthyQuality(std::uint64_t sequence)
{
  SupervisorQualitySnapshot snapshot;
  snapshot.received = true;
  snapshot.steady_stamp_sec = 10.0;
  snapshot.sequence = sequence;
  snapshot.state = EvidenceState::kHealthy;
  return snapshot;
}

SupervisorCommandSnapshot command(double vx, double vy, double wz)
{
  SupervisorCommandSnapshot snapshot;
  snapshot.received = true;
  snapshot.steady_stamp_sec = 10.0;
  snapshot.command.vx = vx;
  snapshot.command.vy = vy;
  snapshot.command.wz = wz;
  return snapshot;
}

SupervisorGateInput healthyInput()
{
  SupervisorGateInput input;
  input.now_sec = 10.1;
  input.command = command(0.2, 0.0, 0.1);
  input.safety = healthySafety(42U, 3U);
  input.route = route(42U, 3U);
  input.quality = healthyQuality(99U);
  return input;
}

}  // namespace

TEST(SupervisorGateTest, passesFreshCommandWhenAllEvidenceMatches)
{
  SupervisorGate gate;
  const auto decision = gate.evaluate(healthyInput());

  EXPECT_TRUE(decision.command_allowed);
  EXPECT_DOUBLE_EQ(0.2, decision.command.vx);
  EXPECT_DOUBLE_EQ(0.0, decision.command.vy);
  EXPECT_DOUBLE_EQ(0.1, decision.command.wz);
  EXPECT_EQ(SafetyState::kNormal, decision.status.global_state);
  EXPECT_TRUE(decision.fault_code.empty());
}

TEST(SupervisorGateTest, zerosFreshCommandWhenSafetyStatusIsProtectiveStop)
{
  SupervisorGate gate;
  auto input = healthyInput();
  input.safety.global_state = SafetyState::kProtectiveStop;
  input.safety.o_state = EvidenceState::kSuspect;
  input.safety.fault_code = "SAFETY_OBSTACLE_BLOCKED";

  const auto decision = gate.evaluate(input);

  EXPECT_FALSE(decision.command_allowed);
  EXPECT_DOUBLE_EQ(0.0, decision.command.vx);
  EXPECT_DOUBLE_EQ(0.0, decision.command.vy);
  EXPECT_DOUBLE_EQ(0.0, decision.command.wz);
  EXPECT_EQ(SafetyState::kProtectiveStop, decision.status.global_state);
  EXPECT_EQ("SAFETY_OBSTACLE_BLOCKED", decision.fault_code);
}

TEST(SupervisorGateTest, zerosFreshCommandOnRouteMismatch)
{
  SupervisorGate gate;
  auto input = healthyInput();
  input.route.segment_index = 4U;

  const auto decision = gate.evaluate(input);

  EXPECT_FALSE(decision.command_allowed);
  EXPECT_DOUBLE_EQ(0.0, decision.command.vx);
  EXPECT_DOUBLE_EQ(0.0, decision.command.wz);
  EXPECT_EQ(SafetyState::kFaultLocked, decision.status.global_state);
  EXPECT_EQ("SAFETY_ROUTE_CONTEXT_MISMATCH", decision.fault_code);
}

TEST(SupervisorGateTest, zerosFreshCommandWhenNormalSafetyStatusHasUnhealthyEvidence)
{
  SupervisorGate gate;
  auto input = healthyInput();
  input.safety.c_state = EvidenceState::kStale;

  const auto decision = gate.evaluate(input);

  EXPECT_FALSE(decision.command_allowed);
  EXPECT_DOUBLE_EQ(0.0, decision.command.vx);
  EXPECT_EQ(SafetyState::kFaultLocked, decision.status.global_state);
  EXPECT_EQ("SAFETY_STATUS_INCONSISTENT", decision.fault_code);
}

TEST(SupervisorGateTest, zerosStaleCommandWithoutLatchingFutureHealthyCommands)
{
  SupervisorGate gate;
  auto input = healthyInput();
  input.command.steady_stamp_sec = 9.0;

  const auto stale_decision = gate.evaluate(input);
  EXPECT_FALSE(stale_decision.command_allowed);
  EXPECT_EQ("SAFETY_COMMAND_TIMEOUT", stale_decision.fault_code);

  const auto recovered_decision = gate.evaluate(healthyInput());
  EXPECT_TRUE(recovered_decision.command_allowed);
  EXPECT_DOUBLE_EQ(0.2, recovered_decision.command.vx);
}

TEST(SupervisorGateTest, zerosFreshCommandWhenQualityEvidenceIsStale)
{
  SupervisorGate gate;
  auto input = healthyInput();
  input.quality.steady_stamp_sec = 7.0;

  const auto decision = gate.evaluate(input);

  EXPECT_FALSE(decision.command_allowed);
  EXPECT_EQ(SafetyState::kFaultLocked, decision.status.global_state);
  EXPECT_EQ("SAFETY_LOCALIZATION_QUALITY_STALE", decision.fault_code);
}

}  // namespace unitree_nav_safety
