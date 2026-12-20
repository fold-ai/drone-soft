# Ground operator / safety processor commands.
# 0 none, 1 designate, 2 arm, 3 abort, 4 inhibit, 5 clear_inhibit, 6 fire (HITL net/inert), 7 watchdog (5 Hz dead-man), 8 RTB, 9 reset (SIL restow / idle)
std_msgs/Header header
uint8 command
uint64 track_id
string note
