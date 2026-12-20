# Interceptor ownship in site NED (SIL dynamics or PX4 estimator bridge).
std_msgs/Header header
KinematicState state
float64 yaw
float64[4] q                 # w x y z; identity if unused
bool offboard_active
uint8 frame                  # 0=NED
