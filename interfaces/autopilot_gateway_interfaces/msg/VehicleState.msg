# Observed vehicle state (I6). Positions and velocities are NED from the EKF
# origin.
bool link_up
bool armed
uint32 custom_mode
uint8 landed_state
bool custom_controller_active
geometry_msgs/Vector3 position_ned
geometry_msgs/Vector3 velocity_ned
float32[4] attitude_q
uint8 gps_fix
float32 battery_v
int8 battery_pct
uint32 autopilot_time_boot_ms
builtin_interfaces/Time received_stamp
