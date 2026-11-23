#!/bin/bash
set -euo pipefail
source /opt/ros/jazzy/setup.bash
source /workspace/install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"
exec "$@"
