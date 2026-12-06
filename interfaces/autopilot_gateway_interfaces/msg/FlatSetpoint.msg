# Flat-output trajectory setpoint for the INDI outer loop (I7). NED, metres,
# relative to the autopilot's EKF origin. Forwarded only from the lease holder.
uint64 lease_id
geometry_msgs/Vector3 p
geometry_msgs/Vector3 v
geometry_msgs/Vector3 a
geometry_msgs/Vector3 j
geometry_msgs/Vector3 s
float64 yaw
float64 yaw_rate
float64 yaw_accel
