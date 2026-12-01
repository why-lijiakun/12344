uint8 MODE_RELOCALIZE=0
uint8 MODE_TRACKING=1

uint8 STATE_UNKNOWN=0
uint8 STATE_HEALTHY=1
uint8 STATE_SUSPECT=2
uint8 STATE_LOST=3

std_msgs/Header header
builtin_interfaces/Time report_stamp
uint64 sequence
uint8 mode
uint8 state
bool accepted
bool rough_converged
bool refine_converged
float64 rough_score
float64 refine_score
uint32 input_points
float64 correction_xy
float64 correction_yaw
uint32 consecutive_failures
uint32 consecutive_successes
string reason
