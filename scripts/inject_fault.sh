#!/usr/bin/env bash
# Inject a fault into one simulated robot.
# Usage: scripts/inject_fault.sh amr_02 lost_heartbeat [duration_sec]
set -euo pipefail

if [[ $# -lt 2 ]]; then
  echo "usage: scripts/inject_fault.sh <robot_id> <dead_battery|lost_heartbeat|stuck|clear|excess_drain|wheel_slip|heartbeat_jitter> [duration_sec]" >&2
  exit 2
fi

robot="$1"
name="$2"
duration="${3:-0.0}"

case "$name" in
  dead_battery) code=1 ;;
  lost_heartbeat) code=2 ;;
  stuck) code=3 ;;
  clear) code=4 ;;
  excess_drain) code=5 ;;
  wheel_slip) code=6 ;;
  heartbeat_jitter) code=7 ;;
  *)
    echo "unknown fault: $name" >&2
    exit 2
    ;;
esac

exec ros2 service call "/fleet/${robot}/inject_fault" fleet_interfaces/srv/InjectFault \
  "{fault: ${code}, duration_sec: ${duration}}"
