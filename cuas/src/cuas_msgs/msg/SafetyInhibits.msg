# Site safety bits. Any true inhibit blocks fire; people/ground/abort trip the mode machine.
std_msgs/Header header
bool inhibit_people
bool inhibit_ground
bool inhibit_crowd           # unused in remote-site v1
bool site_clear
bool geofence_override       # must stay false; fence is always enforced
