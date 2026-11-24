#!/usr/bin/env python3
"""A subtle wheel-slip raises ANOMALY. A healthy patrol of the same length does not."""

import unittest

from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node
import launch_testing
import launch_testing.actions
import pytest


def _robot(robot_id: str, x0: float, fault: str) -> Node:
    return Node(
        package="fleet_sim",
        executable="robot",
        name=f"robot_{robot_id}",
        output="screen",
        parameters=[
            {
                "robot_id": robot_id,
                "x0": x0,
                "y0": 3.0,
                "yaw0": 0.0,
                "waypoints": [x0, 3.0, x0 + 10.0, 3.0, x0 + 10.0, 10.0, x0, 10.0],
                "battery_initial": 92.0,
                "charge_threshold": 12.0,
                "drain_moving_per_sec": 0.08,
                "heartbeat_hz": 1.0,
                "telemetry_hz": 10.0,
                "startup_fault": fault,
                "startup_fault_delay_sec": 0.0,
            }
        ],
    )


@pytest.mark.launch_test
def generate_test_description():
    anomaly = Node(
        package="fleet_anomaly",
        executable="anomaly",
        name="fleet_anomaly",
        output="screen",
        parameters=[
            {
                "robot_ids": ["amr_ok", "amr_slip"],
                "nominal_windows_required": 6,
            }
        ],
    )
    return LaunchDescription(
        [
            SetEnvironmentVariable("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST"),
            SetEnvironmentVariable("ROS_DOMAIN_ID", "78"),
            anomaly,
            _robot("amr_ok", 2.0, ""),
            _robot("amr_slip", 4.0, "wheel_slip"),
            launch_testing.actions.ReadyToTest(),
        ]
    ), {}


class TestAnomalyDetection(unittest.TestCase):
    def test_slip_alerts_and_nominal_does_not(self, proc_output):
        proc_output.assertWaitFor(
            "FLEET_ALERT code=ANOMALY robot=amr_slip",
            timeout=35.0,
            stream="stderr",
        )
        proc_output.assertWaitFor(
            "FLEET_NOMINAL robot=amr_ok",
            timeout=25.0,
            stream="stderr",
        )


@launch_testing.post_shutdown_test()
class TestExit(unittest.TestCase):
    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
