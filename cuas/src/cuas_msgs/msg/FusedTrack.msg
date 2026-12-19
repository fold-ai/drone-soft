# Onboard fused state for guidance (uplink predicted to t_now, optional seeker update).
std_msgs/Header header
uint64 track_id
uint8 frame                  # 0=NED
KinematicState state
float64[36] covariance
uint8 source                 # 0 none, 1 uplink, 2 seeker, 3 fused
float64 time_to_go_s
float64 predicted_miss_m     # ZEM perpendicular miss vs disable envelope
float64 range_m
builtin_interfaces/Time t_valid
