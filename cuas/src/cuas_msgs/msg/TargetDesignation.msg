# Pre-launch designation. Required before arm/takeoff.
# Operator designates the target BEFORE takeoff; in-flight updates use TrackUpdate.
std_msgs/Header header
uint64 track_id
builtin_interfaces/Time designated_at
uint8 frame                  # 0=NED site, 1=ECEF, 2=ENU site
KinematicState last_state
float64[36] covariance       # 6x6 row-major [px py pz vx vy vz]
uint8 classification         # 0 unknown, 1 drone/UAS, 2 bird, 3 friendly, 4 person
bool engage_authorized
uint32 designation_seq
