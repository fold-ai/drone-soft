# Black-box effector ICD. This stack never carries EM internals — arm/fire/abort/inhibit only.
std_msgs/Header header
bool arm
bool fire
bool abort
bool inhibit_people
bool inhibit_ground
bool inhibit_crowd           # unused urban hook; must stay false in v1
float64 range_to_target
