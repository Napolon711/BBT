# BBT navigation executor status consumed by the rule decision process.
std_msgs/Header header
uint64 sequence
uint8 phase                 # 0 idle / 1 ordinary / 2 tunnel / 3 operator override
uint8 nav_state             # 0 idle / 1 running / 2 success / 3 failure
int32 target_point_id
uint64 generation
int32 current_region
int32 tunnel_id
bool operator_target
bool crossing_started
bool center_reached
bool exit_reached
