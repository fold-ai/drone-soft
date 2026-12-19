# EO/IR seeker measurement. Vision pipeline or mock; same topic for GNC.
std_msgs/Header header
bool locked                  # confirmed 3-of-5 association, not a one-frame box
bool associated              # gated to designated uplink track
float64 range_m
bool range_valid             # LRF/stereo/RF only; monocular bbox is NOT range
float64 range_to_go_s        # fused uplink range / closing; not bbox size
float64 az_rad               # LOS azimuth in site NED (0 = north, +east)
float64 el_rad               # LOS elevation from local horizontal, +up
float64 los_rate_az          # rad/s
float64 los_rate_el          # rad/s
float64 quality              # 0..1 lock quality
uint64 associated_track_id
float64 bbox_u               # pixel center (optional)
float64 bbox_v
float64 bbox_w
float64 bbox_h
string backend               # opencv_blob | yolox_onnx | yolox_tensorrt | mock
uint8 classification         # 0 unknown 1 uas 2 bird 3 friendly 4 person
float64 nis                  # χ² image-plane NIS
uint8 confirm_hits           # hits in the M-of-N window
bool ambiguous               # two detections in the cue gate this frame
bool in_fov                  # predicted LOS projects into the camera
float64 yaw_err_rad          # body az of predicted LOS; + = target right of boresight
