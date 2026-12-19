# Mode machine telemetry.
# 0 IDLE, 1 DESIGNATED, 2 MIDCOURSE, 3 COAST_UPLINK, 4 TERMINAL,
# 5 ENGAGE_WINDOW, 6 ABORT, 7 RTB, 8 COAST_SEEKER, 9 REACQUIRE
std_msgs/Header header
uint8 mode
string reason
uint64 track_id
bool offboard_enabled
bool effector_arm
bool fire_ok
