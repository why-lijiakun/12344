#ifndef UNITREE_TOPO_NAV__LOCALIZATION_QUALITY_ADAPTER_HPP_
#define UNITREE_TOPO_NAV__LOCALIZATION_QUALITY_ADAPTER_HPP_

#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>

#include "rclcpp/qos.hpp"
#include "unitree_nav_safety/types.hpp"
#include "unitree_navigation_msgs/msg/localization_quality.hpp"

namespace unitree_topo_nav
{

struct LocalizationQualityGateConfig
{
  double stale_suspect_timeout_sec{1.5};
  double stale_hard_timeout_sec{2.5};
  int suspect_consecutive_failures{1};
  int hard_consecutive_failures{2};
  int recovery_consecutive_successes{2};
  int producer_lost_after_failures{2};
  int producer_recover_after_successes{2};
};

enum class LocalizationQualityReason
{
  kNone,
  kConfigurationInvalid,
  kNoTrackingEvidence,
  kInvalidEvidence,
  kRejected,
  kSuspectState,
  kLostState,
  kFailureThreshold,
  kRelocalizationBoundary,
  kSequenceGap,
  kSequenceRollback,
  kStaleSuspect,
  kStaleHard,
  kSteadyTimeRollback,
  kRecoveryPending,
  kRecoveryCheckRequired,
};

const char * localizationQualityReasonCode(LocalizationQualityReason reason);

struct LocalizationQualitySnapshot
{
  bool configuration_valid{false};
  bool tracking_received{false};
  bool evidence_valid{false};
  bool sequence_initialized{false};
  bool accepted{false};
  std::uint8_t reported_state{0U};
  std::uint64_t sequence{0U};
  std::uint32_t consecutive_failures{0U};
  std::uint32_t consecutive_successes{0U};
  double input_stamp_sec{0.0};
  double report_stamp_sec{0.0};
  double callback_steady_stamp_sec{0.0};
  bool stop_latched{false};
  bool hard_fault_latched{false};
  bool sequence_rollback_latched{false};
  std::uint32_t recovery_accepted_count{0U};
};

struct LocalizationQualityDecision
{
  unitree_nav_safety::EvidenceState evidence_state{
    unitree_nav_safety::EvidenceState::kUnknown};
  unitree_nav_safety::SafetyState safety_state{
    unitree_nav_safety::SafetyState::kFaultLocked};
  LocalizationQualityReason reason{LocalizationQualityReason::kNoTrackingEvidence};
  bool command_allowed{false};
  bool recovery_check_required{false};
  bool hard_fault_latched{false};
  bool level1_recovery_eligible{false};
  std::uint64_t sequence{0U};
  double steady_age_sec{0.0};
};

enum class LocalizationQualityGateAction
{
  kAllowCommand,
  kFailSuspect,
  kFailHard,
  kFailRecoveryCheckRequired,
};

enum class LocalizationQualityCommandCheckpoint
{
  kActionInitialization,
  kMainControlLoop,
  kObstacleWaitLoop,
  kFinalCommandPublish,
};

struct LocalizationQualityRuntimeDecision
{
  LocalizationQualityGateAction action{LocalizationQualityGateAction::kFailHard};
  LocalizationQualityCommandCheckpoint checkpoint{
    LocalizationQualityCommandCheckpoint::kActionInitialization};
  LocalizationQualityDecision gate_decision;
  std::string failure_code;
  std::string feedback_state;
};

LocalizationQualityRuntimeDecision classifyLocalizationQualityDecision(
  const LocalizationQualityDecision & decision);

rclcpp::QoS localizationQualitySubscriptionQos();

class LocalizationQualityAdapter
{
public:
  explicit LocalizationQualityAdapter(LocalizationQualityGateConfig config);

  static std::unique_ptr<LocalizationQualityAdapter> createWithSteadyClockForTest(
    LocalizationQualityGateConfig config,
    std::function<double()> steady_now);

  void update(const unitree_navigation_msgs::msg::LocalizationQuality & quality);

  void updateWithInjectedSteadyTimeForTest(
    const unitree_navigation_msgs::msg::LocalizationQuality & quality,
    double callback_steady_stamp_sec);

  LocalizationQualitySnapshot snapshot() const;

  LocalizationQualityDecision evaluate();

  LocalizationQualityDecision evaluateWithInjectedSteadyTimeForTest(
    double now_steady_stamp_sec);

  bool completeProtectiveRecovery(std::uint64_t expected_sequence);

private:
  LocalizationQualityAdapter(
    LocalizationQualityGateConfig config,
    std::function<double()> steady_now);

  void latchHardFault(LocalizationQualityReason reason);
  void resetLocalRunContinuity();
  void updateLocked(
    const unitree_navigation_msgs::msg::LocalizationQuality & quality,
    double callback_steady_stamp_sec);
  LocalizationQualityDecision evaluateLocked(double now_steady_stamp_sec);

  LocalizationQualityGateConfig config_;
  std::function<double()> steady_now_;
  mutable std::mutex mutex_;
  LocalizationQualitySnapshot snapshot_;
  LocalizationQualityReason current_reason_{LocalizationQualityReason::kNoTrackingEvidence};
  bool last_seen_sequence_initialized_{false};
  std::uint64_t last_seen_sequence_{0U};
  bool producer_continuity_known_{false};
  bool local_outcome_initialized_{false};
  bool local_last_accepted_{false};
  std::uint32_t local_consecutive_failures_{0U};
  std::uint32_t local_consecutive_successes_{0U};
  bool evaluate_time_initialized_{false};
  double last_evaluate_steady_stamp_sec_{0.0};
};

class LocalizationQualityCommandGate
{
public:
  explicit LocalizationQualityCommandGate(LocalizationQualityGateConfig config);

  void updateEvidence(const unitree_navigation_msgs::msg::LocalizationQuality & quality);

  void updateEvidenceWithInjectedSteadyTimeForTest(
    const unitree_navigation_msgs::msg::LocalizationQuality & quality,
    double callback_steady_stamp_sec);

  LocalizationQualitySnapshot snapshot() const;

  LocalizationQualityRuntimeDecision evaluate(
    LocalizationQualityCommandCheckpoint checkpoint);

  LocalizationQualityRuntimeDecision evaluateWithInjectedSteadyTimeForTest(
    LocalizationQualityCommandCheckpoint checkpoint,
    double now_steady_stamp_sec);

  bool completeProtectiveRecovery(std::uint64_t expected_sequence);

private:
  LocalizationQualityAdapter adapter_;
};

}  // namespace unitree_topo_nav

#endif  // UNITREE_TOPO_NAV__LOCALIZATION_QUALITY_ADAPTER_HPP_
