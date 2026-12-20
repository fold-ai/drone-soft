# Ground canister / tube launch status (SIL). NET/INERT — no EMP/HPM.
# phase: 0 STOWED 1 INIT 2 READY 3 HATCH_OPEN 4 EJECT 5 AIRBORNE 6 ABORT
std_msgs/Header header
uint8 phase
string phase_name
bool gps_ok
bool att_ok
bool hatch_open
bool airborne
bool launch_permitted
float32 eject_vd_mps
string reason
string legal_banner
