# One edge: a condition became true, or a condition cleared.
# Recoveries use the *_RESTORED / *_CLEARED codes rather than repeating the fault.

string robot_id
builtin_interfaces/Time stamp
uint8 severity
uint8 INFO=0
uint8 WARN=1
uint8 CRITICAL=2
uint8 code
uint8 HEARTBEAT_LOST=1
uint8 LOW_BATTERY=2
uint8 CRITICAL_BATTERY=3
uint8 STUCK=4
uint8 HEARTBEAT_RESTORED=5
uint8 BATTERY_RECOVERED=6
uint8 STUCK_CLEARED=7
uint8 ANOMALY=8
uint8 ANOMALY_CLEARED=9
string message
float32 score
string features
