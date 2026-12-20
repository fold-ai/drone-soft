# HITL strip + seeker PIP chrome for Foxglove / ground_ui.
std_msgs/Header header
bool designated
uint64 designated_track_id
uint32 designation_seq
bool engage_authorized
bool abort_latched
bool inhibit_latched
bool inhibit_people
bool inhibit_ground
bool site_clear
bool deadman_ok
bool arm_requested
uint8 operator_class         # class of designated / selected track
string radar_source          # synthetic | udp | sil_radar
uint8 radar_track_count
uint8 air_mode               # MissionMode.mode (0 IDLE …)
string air_mode_name
float32 lock_quality         # SeekerMeasurement.quality 0..1
bool seeker_locked
uint64 seeker_track_id
float32 seeker_az_rad
float32 seeker_el_rad
string abort_note
string legal_banner          # NET/INERT — no EMP
