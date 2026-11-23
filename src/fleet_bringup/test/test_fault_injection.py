#!/usr/bin/env python3
"""Launch two robots and the monitor. One drops its heartbeat, one reports an empty battery."""

import unittest

from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node
import launch_testing
import launch_testing.actions
import pytest


@pytest.mark.launch_test
def generate_test_description():
    monitor = Node(
        package="fleet_monitor",
        executable="monitor",
        name="fleet_monitor",
        output="screen",
        parameters=[
            {
                "robot_ids": ["amr_02", "amr_04"],
                "heartbeat_timeout_sec": 1.5,
                "startup_grace_sec": 20.0,
                "stuck_timeout_sec": 30.0,
                "db_path": "/tmp/fleetwatch/launch_test.db",
                "publish_hz": 5.0,
            }
        ],
    )
    silent = Node(
        package="fleet_sim",
        executable="robot",
        name="robot_amr_02",
        output="screen",
        parameters=[
            {
                "robot_id": "amr_02",
                "x0": 2.0,
                "y0": 2.0,
                "yaw0": 0.0,
                "waypoints": [2.0, 2.0, 12.0, 2.0, 12.0, 8.0, 2.0, 8.0],
                "heartbeat_hz": 5.0,
                "telemetry_hz": 10.0,
                "startup_fault": "lost_heartbeat",
                "startup_fault_delay_sec": 4.0,
                "startup_fault_duration_sec": 4.0,
                "battery_initial": 90.0,
                "drain_moving_per_sec": 0.0,
                "charge_threshold": 5.0,
            }
        ],
    )
    drained = Node(
        package="fleet_sim",
        executable="robot",
        name="robot_amr_04",
        output="screen",
        parameters=[
            {
                "robot_id": "amr_04",
                "x0": 5.0,
                "y0": 5.0,
                "yaw0": 0.0,
                "waypoints": [5.0, 5.0, 15.0, 5.0, 15.0, 12.0, 5.0, 12.0],
                "heartbeat_hz": 5.0,
                "telemetry_hz": 10.0,
                "startup_fault": "dead_battery",
                "startup_fault_delay_sec": 2.0,
                "startup_fault_duration_sec": 0.0,
                "battery_initial": 55.0,
                "charge_threshold": 5.0,
            }
        ],
    )
    return LaunchDescription(
        [
            SetEnvironmentVariable("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST"),
            SetEnvironmentVariable("ROS_DOMAIN_ID", "77"),
            monitor,
            silent,
            drained,
            launch_testing.actions.ReadyToTest(),
        ]
    ), {"monitor": monitor}


class TestFaultInjection(unittest.TestCase):
    def test_heartbeat_and_battery_alerts(self, proc_output):
        proc_output.assertWaitFor(
            "FLEET_ALERT code=HEARTBEAT_LOST robot=amr_02",
            timeout=30.0,
            stream="stderr",
        )
        proc_output.assertWaitFor(
            "FLEET_ALERT code=HEARTBEAT_RESTORED robot=amr_02",
            timeout=20.0,
            stream="stderr",
        )
        proc_output.assertWaitFor(
            "FLEET_ALERT code=CRITICAL_BATTERY robot=amr_04",
            timeout=20.0,
            stream="stderr",
        )
        proc_output.assertWaitFor(
            "FLEET_ALERT code=LOW_BATTERY robot=amr_04",
            timeout=5.0,
            stream="stderr",
        )


@launch_testing.post_shutdown_test()
class TestExit(unittest.TestCase):
    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
