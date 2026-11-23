#!/bin/bash
set -euo pipefail
source /opt/ros/jazzy/setup.bash
source /workspace/install/setup.bash
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"
exec "$@"
