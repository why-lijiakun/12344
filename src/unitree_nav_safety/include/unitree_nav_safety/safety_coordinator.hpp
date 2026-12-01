#ifndef UNITREE_NAV_SAFETY__SAFETY_COORDINATOR_HPP_
#define UNITREE_NAV_SAFETY__SAFETY_COORDINATOR_HPP_

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "unitree_nav_safety/types.hpp"

namespace unitree_nav_safety
{

struct SafetyEvidence
{
  EvidenceCategory category{EvidenceCategory::kH};
  EvidenceState state{EvidenceState::kUnknown};
  std::string code;
  std::string reason;
  bool freezes_progress{false};

  double observed_translation{0.0};
  double observed_yaw{0.0};
  double threshold_translation{0.0};
  double threshold_yaw{0.0};
  double innovation_along{0.0};
  double innovation_cross{0.0};
  double innovation_yaw{0.0};
  double odom_net_translation{0.0};
  double odom_cumulative_path{0.0};
  double odom_net_yaw{0.0};
  double odom_cumulative_yaw{0.0};
};

struct SafetyCoordinatorInput
{
  std::uint64_t route_id{0U};
  std::uint32_t segment_index{0U};
  std::uint64_t quality_sequence{0U};
  SafetyState requested_state{SafetyState::kNormal};
  StopObservationPhase requested_phase{StopObservationPhase::kInactive};
  std::vector<SafetyEvidence> evidence;
};

struct SafetyStatusSnapshot
{
  std::uint64_t event_id{0U};
  std::uint64_t route_id{0U};
  std::uint32_t segment_index{0U};
  SafetyState global_state{SafetyState::kNormal};
  StopObservationPhase internal_phase{StopObservationPhase::kInactive};
  EvidenceState q_state{EvidenceState::kUnknown};
  EvidenceState c_state{EvidenceState::kUnknown};
  EvidenceState g_state{EvidenceState::kUnknown};
  EvidenceState p_state{EvidenceState::kUnknown};
  EvidenceState o_state{EvidenceState::kUnknown};
  EvidenceState h_state{EvidenceState::kUnknown};
  double speed_scale{1.0};
  std::string fault_code;
  std::string reason;
};

struct SafetyEventRecord
{
  std::uint64_t event_id{0U};
  SafetyStatusSnapshot status;
  EvidenceCategory trigger_category{EvidenceCategory::kH};
  EvidenceState trigger_level{EvidenceState::kUnknown};
  double observed_translation{0.0};
  double observed_yaw{0.0};
  double threshold_translation{0.0};
  double threshold_yaw{0.0};
  double innovation_along{0.0};
  double innovation_cross{0.0};
  double innovation_yaw{0.0};
  double odom_net_translation{0.0};
  double odom_cumulative_path{0.0};
  double odom_net_yaw{0.0};
  double odom_cumulative_yaw{0.0};
  std::uint64_t quality_sequence{0U};
  std::uint8_t recovery_level{0U};
  std::string recovery_result;
};

struct SafetyCoordinatorDecision
{
  SafetyStatusSnapshot status;
  bool command_allowed{false};
  bool fault_latched{false};
  bool progress_frozen{false};
  std::optional<SafetyEventRecord> event;
};

const char * evidenceCategoryCode(EvidenceCategory category);
const char * evidenceStateCode(EvidenceState state);
const char * safetyStateCode(SafetyState state);
const char * stopObservationPhaseCode(StopObservationPhase phase);

class SafetyCoordinator
{
public:
  SafetyCoordinatorDecision evaluate(const SafetyCoordinatorInput & input);

  void resetFaultLatch();

private:
  SafetyEventRecord makeEvent(
    const SafetyCoordinatorInput & input,
    const SafetyStatusSnapshot & status,
    const SafetyEvidence & trigger,
    const std::string & recovery_result = "");

  std::uint64_t next_event_id_{1U};
  std::uint64_t last_event_id_{0U};
  bool protective_stop_active_{false};
  bool fault_latched_{false};
  SafetyEvidence fault_trigger_;
};

}  // namespace unitree_nav_safety

#endif  // UNITREE_NAV_SAFETY__SAFETY_COORDINATOR_HPP_
