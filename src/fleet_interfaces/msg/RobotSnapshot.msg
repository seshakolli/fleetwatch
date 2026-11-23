# Monitor's view of one robot. seconds_since_heartbeat is -1 until the first beat.

string robot_id
float64 x
float64 y
float64 yaw
float32 battery_percent
float32 linear_speed
uint8 status
bool heartbeat_ok
float32 seconds_since_heartbeat
bool online
bool low_battery
bool critical_battery
bool stuck
float64 dock_x
float64 dock_y
