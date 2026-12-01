#ifndef UNITREE_NAV_SAFETY__SUPERVISOR_GATE_HPP_
#define UNITREE_NAV_SAFETY__SUPERVISOR_GATE_HPP_

#include <cstdint>
#include <string>

#include "unitree_nav_safety/safety_coordinator.hpp"
#include "unitree_nav_safety/types.hpp"

namespace unitree_nav_safety
{

struct SupervisorGateConfig
{
  double command_stale_timeout_sec{0.5};
  double safety_status_stale_timeout_sec{0.5};
  double route_context_stale_timeout_sec{1.0};
  double quality_stale_timeout_sec{2.5};
};

struct SupervisorCommandSnapshot
{
  bool received{false};
  double steady_stamp_sec{0.0};
  VelocityCommand command;
};

struct SupervisorSafetySnapshot
{
  bool received{false};
  double steady_stamp_sec{0.0};
  std::uint64_t route_id{0U};
  std::uint32_t segment_index{0U};
  std::uint64_t event_id{0U};
  SafetyState global_state{SafetyState::kFaultLocked};
  StopObservationPhase internal_phase{StopObservationPhase::kInactive};
  EvidenceState q_state{EvidenceState::kUnknown};
  EvidenceState c_state{EvidenceState::kUnknown};
  EvidenceState g_state{EvidenceState::kUnknown};
  EvidenceState p_state{EvidenceState::kUnknown};
  EvidenceState o_state{EvidenceState::kUnknown};
  EvidenceState h_state{EvidenceState::kUnknown};
  std::string fault_code;
  std::string reason;
};

struct SupervisorRouteSnapshot
{
  bool received{false};
  double steady_stamp_sec{0.0};
  std::uint64_t route_id{0U};
  std::uint32_t segment_index{0U};
};

struct SupervisorQualitySnapshot
{
  bool received{false};
  double steady_stamp_sec{0.0};
  std::uint64_t sequence{0U};
  EvidenceState state{EvidenceState::kUnknown};
};

struct SupervisorGateInput
{
  double now_sec{0.0};
  SupervisorCommandSnapshot command;
  SupervisorSafetySnapshot safety;
  SupervisorRouteSnapshot route;
  SupervisorQualitySnapshot quality;
};

struct SupervisorGateDecision
{
  VelocityCommand command;
  bool command_allowed{false};
  SafetyStatusSnapshot status;
  std::string fault_code;
  std::string reason;
};

class SupervisorGate
{
public:
  explicit SupervisorGate(SupervisorGateConfig config = SupervisorGateConfig{});

  SupervisorGateDecision evaluate(const SupervisorGateInput & input) const;

private:
  bool stale(double now_sec, double stamp_sec, double timeout_sec) const;

  SupervisorGateConfig config_;
};

}  // namespace unitree_nav_safety

#endif  // UNITREE_NAV_SAFETY__SUPERVISOR_GATE_HPP_
