SHELL := /bin/bash
ROS_SETUP ?= /opt/ros/jazzy/setup.bash
# Message generation links a small C++ program. On machines where /usr/bin/c++
# is clang and libstdc++.so lives only on the gcc path, that link fails.
export CC ?= gcc
export CXX ?= g++

.PHONY: build test test-unit test-ros run demo demo-anomaly status train eval clean

build:
	source $(ROS_SETUP) && colcon build --symlink-install

test-unit:
	PYTHONPATH=src/fleet_common:src/fleet_sim:src/fleet_monitor python3 -m pytest -q

test-ros: build
	source $(ROS_SETUP) && source install/setup.bash && colcon test --return-code-on-test-failure --event-handlers console_direct+ && colcon test-result --verbose

test: test-unit test-ros

run:
	source $(ROS_SETUP) && source install/setup.bash && ros2 launch fleet_bringup fleet.launch.py

demo:
	source $(ROS_SETUP) && source install/setup.bash && ros2 launch fleet_bringup fleet.launch.py demo_profile:=faults

demo-anomaly:
	source $(ROS_SETUP) && source install/setup.bash && ros2 launch fleet_bringup fleet.launch.py demo_profile:=anomaly

train:
	PYTHONPATH=src/fleet_common:src/fleet_sim:src/fleet_anomaly:src/fleet_monitor python3 -m fleet_anomaly.train --seed 7

eval:
	PYTHONPATH=src/fleet_common:src/fleet_sim:src/fleet_anomaly:src/fleet_monitor python3 -m fleet_anomaly.evaluate --report docs/EVALUATION.md --plot-dir docs

status:
	source $(ROS_SETUP) && source install/setup.bash && ros2 run fleet_monitor fleet_status --once

clean:
	rm -rf build install log
