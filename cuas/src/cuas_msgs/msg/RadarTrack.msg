# One ground radar / operator track. Not the in-flight uplink.
# Classification: 0 unknown, 1 drone/UAS, 2 bird, 3 friendly, 4 person
std_msgs/Header header
uint64 track_id
uint8 classification
uint8 operator_class
uint8 quality                # 0 confirmed, 1 coasting, 2 lost
float32 snr_db
float32 age_since_plot_s
uint32 plot_seq
KinematicState state
float64[36] covariance
bool designated
bool engage_ok
string source                # synthetic | udp | sil_radar
