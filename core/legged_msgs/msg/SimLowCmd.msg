# Motor torque = kp * position error + kd * velocity error + effort.
std_msgs/Header header
string[] joint_names
float64[] position
float64[] velocity
float64[] effort
float64[] kp
float64[] kd
