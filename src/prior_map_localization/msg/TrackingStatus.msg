uint8 WAIT_LIO=0
uint8 WAIT_SEED=1
uint8 TRACKING=2

string session_id
uint64 epoch
string instance_id
uint64 generation
uint64 sequence
uint8 state
string reason
int64 first_valid_ns
int64 latest_pose_ns
int64 last_correction_ns
uint64 request_id
float64 fitness
float64 rmse_m
uint32 consecutive_failures
