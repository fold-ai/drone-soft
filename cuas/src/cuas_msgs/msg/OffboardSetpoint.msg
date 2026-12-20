# Companion → PX4 offboard adapter. Field layout matches PX4 TrajectorySetpoint (NED).
std_msgs/Header header
float64[3] position
float64[3] velocity
float64[3] acceleration
float64 yaw
float64 yawspeed
bool position_valid
bool velocity_valid
bool acceleration_valid
uint8 frame                  # 0=NED
