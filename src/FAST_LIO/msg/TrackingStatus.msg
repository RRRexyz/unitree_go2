uint8 WAIT_INPUT=0
uint8 INITIALIZING=1
uint8 TRACKING=2
uint8 LOST=3

string session_id
uint64 epoch
uint64 sequence
uint8 state
string reason
int64 first_valid_ns
int64 last_valid_ns
int64 last_lidar_ns
int64 last_imu_ns
int64 max_imu_step_ns
uint32 constraints
