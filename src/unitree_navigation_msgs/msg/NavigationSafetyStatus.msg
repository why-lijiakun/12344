uint8 GLOBAL_STATE_NORMAL=0
uint8 GLOBAL_STATE_PROTECTIVE_STOP=1
uint8 GLOBAL_STATE_FAULT_LOCKED=2
uint8 GLOBAL_STATE_RECOVERING=3

uint8 PHASE_INACTIVE=0
uint8 PHASE_STOP_OBSERVE=1
uint8 PHASE_RECOVERY_CHECK=2

uint8 EVIDENCE_UNKNOWN=0
uint8 EVIDENCE_HEALTHY=1
uint8 EVIDENCE_WARNING=2
uint8 EVIDENCE_SUSPECT=3
uint8 EVIDENCE_HARD_FAULT=4
uint8 EVIDENCE_STALE=5

std_msgs/Header header
uint64 event_id
uint64 route_id
uint32 segment_index
uint8 global_state
uint8 internal_phase
uint8 q_state
uint8 c_state
uint8 g_state
uint8 p_state
uint8 o_state
uint8 h_state
float64 speed_scale
string fault_code
string reason
