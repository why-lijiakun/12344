#include <gtest/gtest.h>

#include <type_traits>

#include "unitree_nav_safety/types.hpp"

namespace unitree_nav_safety
{
namespace
{

constexpr double kPi = 3.14159265358979323846;

TEST(SafetyTypes, DefinesStableEvidenceStates)
{
  static_assert(std::is_enum<EvidenceState>::value, "EvidenceState must be an enum");
  EXPECT_EQ(static_cast<int>(EvidenceState::kUnknown), 0);
  EXPECT_EQ(static_cast<int>(EvidenceState::kHealthy), 1);
  EXPECT_EQ(static_cast<int>(EvidenceState::kWarning), 2);
  EXPECT_EQ(static_cast<int>(EvidenceState::kSuspect), 3);
  EXPECT_EQ(static_cast<int>(EvidenceState::kHardFault), 4);
  EXPECT_EQ(static_cast<int>(EvidenceState::kStale), 5);
}

TEST(SafetyTypes, DefinesStableSafetyStates)
{
  static_assert(std::is_enum<SafetyState>::value, "SafetyState must be an enum");
  EXPECT_EQ(static_cast<int>(SafetyState::kNormal), 0);
  EXPECT_EQ(static_cast<int>(SafetyState::kProtectiveStop), 1);
  EXPECT_EQ(static_cast<int>(SafetyState::kFaultLocked), 2);
  EXPECT_EQ(static_cast<int>(SafetyState::kRecovering), 3);
}

TEST(SafetyTypes, DefinesStableStopObservationPhases)
{
  static_assert(
    std::is_enum<StopObservationPhase>::value,
    "StopObservationPhase must be an enum");
  EXPECT_EQ(static_cast<int>(StopObservationPhase::kInactive), 0);
  EXPECT_EQ(static_cast<int>(StopObservationPhase::kObserve), 1);
  EXPECT_EQ(static_cast<int>(StopObservationPhase::kRecoveryCheck), 2);
}

TEST(SafetyTypes, DefinesAllEvidenceCategories)
{
  static_assert(std::is_enum<EvidenceCategory>::value, "EvidenceCategory must be an enum");
  EXPECT_EQ(static_cast<int>(EvidenceCategory::kQ), 0);
  EXPECT_EQ(static_cast<int>(EvidenceCategory::kC), 1);
  EXPECT_EQ(static_cast<int>(EvidenceCategory::kG), 2);
  EXPECT_EQ(static_cast<int>(EvidenceCategory::kP), 3);
  EXPECT_EQ(static_cast<int>(EvidenceCategory::kO), 4);
  EXPECT_EQ(static_cast<int>(EvidenceCategory::kH), 5);
}

TEST(SafetyTypes, ValueInitializationUsesSafeDefaults)
{
  EXPECT_EQ(EvidenceState{}, EvidenceState::kUnknown);
  EXPECT_EQ(SafetyState{}, SafetyState::kNormal);
  EXPECT_EQ(StopObservationPhase{}, StopObservationPhase::kInactive);
  EXPECT_EQ(EvidenceCategory{}, EvidenceCategory::kQ);
}

TEST(SafetyTypes, PlanarPoseDefaultsToZero)
{
  const PlanarPose pose;

  EXPECT_DOUBLE_EQ(pose.x, 0.0);
  EXPECT_DOUBLE_EQ(pose.y, 0.0);
  EXPECT_DOUBLE_EQ(pose.yaw, 0.0);
}

TEST(SafetyTypes, VelocityCommandDefaultsToZero)
{
  const VelocityCommand command;

  EXPECT_DOUBLE_EQ(command.vx, 0.0);
  EXPECT_DOUBLE_EQ(command.vy, 0.0);
  EXPECT_DOUBLE_EQ(command.wz, 0.0);
}

TEST(NormalizeAngle, PreservesClosedIntervalBoundaries)
{
  EXPECT_DOUBLE_EQ(normalizeAngle(kPi), kPi);
  EXPECT_DOUBLE_EQ(normalizeAngle(-kPi), -kPi);
}

TEST(NormalizeAngle, PreservesAnglesInsideClosedInterval)
{
  EXPECT_DOUBLE_EQ(normalizeAngle(0.0), 0.0);
  EXPECT_DOUBLE_EQ(normalizeAngle(0.75), 0.75);
  EXPECT_DOUBLE_EQ(normalizeAngle(-0.75), -0.75);
}

TEST(NormalizeAngle, PreservesSignAtOddThreePiBoundary)
{
  EXPECT_NEAR(normalizeAngle(3.0 * kPi), kPi, 1e-12);
  EXPECT_NEAR(normalizeAngle(-3.0 * kPi), -kPi, 1e-12);
}

TEST(NormalizeAngle, WrapsValuesJustOutsideClosedInterval)
{
  constexpr double epsilon = 1e-6;
  EXPECT_NEAR(normalizeAngle(kPi + epsilon), -kPi + epsilon, 1e-12);
  EXPECT_NEAR(normalizeAngle(-kPi - epsilon), kPi - epsilon, 1e-12);
}

}  // namespace
}  // namespace unitree_nav_safety
