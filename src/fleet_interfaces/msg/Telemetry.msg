# Pose, battery, and status from one robot.
# OFFLINE is reserved for the monitor. Robots do not publish it.

string robot_id
builtin_interfaces/Time stamp
float64 x
float64 y
float64 yaw
float32 battery_percent
float32 linear_speed
float32 angular_speed
uint8 status
uint8 IDLE=0
uint8 MOVING=1
uint8 CHARGING=2
uint8 FAULT=3
uint8 OFFLINE=4
float64 dock_x
float64 dock_y
