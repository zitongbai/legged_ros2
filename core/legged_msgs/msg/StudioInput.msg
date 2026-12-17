# Window heartbeat. Directions are held keys, other controls are one-shot events.
std_msgs/Header header
string directions
string binding
int32 linear_gear
int32 angular_gear
bool stop
bool goal
# World coordinates of the picked terrain point.
float64 x
float64 y
float64 yaw
# Nonzero until the backend confirms all motion controllers are inactive.
uint64 release_id
