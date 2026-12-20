# Stub status from the payload proxy. No vendor EM fields.
std_msgs/Header header
bool armed
bool fired
bool safed
string vendor_state
bool mcu_enable              # independent SIL MCU ENABLE discrete (fail-closed)
string mcu_reason            # people|ground|abort|stale|disconnected|ok
