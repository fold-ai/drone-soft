# In-flight uplink of the designated engage track (InterceptorTargetUpdate ICD).
# 20 Hz class. Interceptor MUST predict from t_valid to t_now — never guide as-if-now.
std_msgs/Header header

uint64 track_id              # must match TargetDesignation.track_id
uint32 seq                   # monotonic; drop stale / detect gaps

# Time sync / latency
builtin_interfaces/Time t_valid     # GPS/tracker epoch when state is valid
builtin_interfaces/Time t_sent      # ground radio transmit time
builtin_interfaces/Time t_receive   # filled onboard on receipt
uint64 uplink_latency_ns            # t_receive - t_sent (0 until filled)
int32 time_sync_quality             # 0 unknown, 1 GNSS, 2 PTP, 3 GNSS+PTP

uint8 frame                  # 0=NED site, 1=ECEF, 2=ENU site
KinematicState state
float64[36] covariance       # 6x6 row-major [p, v]

uint8 quality                # 0 confirmed, 1 coasting, 2 lost
uint8 classification         # 0 unknown, 1 drone/UAS, 2 bird, 3 friendly, 4 person
float32 snr_db
float32 age_since_plot_s     # time since last radar plot
uint32 last_radar_plot_seq
bool engage_authorized
