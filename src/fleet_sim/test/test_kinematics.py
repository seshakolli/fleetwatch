"""SimRobot tests. No ROS."""

import math

import pytest

from fleet_common.codes import Status
from fleet_sim.robot import RobotConfig, SimRobot, parse_waypoints, wrap_pi


def _robot(**overrides) -> SimRobot:
    config = {
        "robot_id": "amr_test",
        "x": 0.0,
        "y": 0.0,
        "yaw": 0.0,
        "waypoints": [(0.0, 0.0), (30.0, 0.0)],
        "dock": (0.0, 5.0),
        "cruise_speed": 1.0,
        "max_yaw_rate": 2.0,
        "arrive_radius": 0.4,
        "battery_percent": 80.0,
        "drain_moving_per_sec": 0.0,
        "drain_idle_per_sec": 0.0,
        "charge_per_sec": 5.0,
        "charge_threshold": 10.0,
        "charge_resume": 90.0,
        "arena_min": -5.0,
        "arena_max": 50.0,
    }
    config.update(overrides)
    return SimRobot(RobotConfig(**config))


def test_wrap_pi_stays_in_range():
    assert wrap_pi(0.0) == pytest.approx(0.0)
    assert wrap_pi(math.pi) == pytest.approx(-math.pi)
    assert wrap_pi(3.0 * math.pi) == pytest.approx(-math.pi)
    assert wrap_pi(-3.0 * math.pi / 2.0) == pytest.approx(math.pi / 2.0)


def test_straight_line_covers_about_a_meter_per_second():
    robot = _robot()
    for step in range(10):
        robot.step(0.1, step * 0.1)
    assert robot.x == pytest.approx(1.0, abs=0.15)
    assert abs(robot.y) < 0.05
    assert robot.status == Status.MOVING


def test_battery_drains_only_while_the_fault_is_clear():
    robot = _robot(drain_moving_per_sec=10.0, battery_percent=50.0)
    for step in range(10):
        robot.step(0.1, step * 0.1)
    assert robot.battery == pytest.approx(40.0, abs=0.5)


def test_dock_charges_when_the_robot_is_already_there():
    robot = _robot(
        x=0.0,
        y=5.0,
        battery_percent=12.0,
        charge_threshold=20.0,
        charge_per_sec=5.0,
        dock=(0.0, 5.0),
    )
    robot.step(1.0, 0.0)
    assert robot.status == Status.CHARGING
    assert robot.battery == pytest.approx(17.0)


def test_stuck_fault_freezes_pose_and_keeps_moving_status():
    robot = _robot(x=3.0, y=4.0)
    robot.apply_fault("stuck", now=0.0)
    robot.step(1.0, 1.0)
    assert (robot.x, robot.y) == (3.0, 4.0)
    assert robot.status == Status.MOVING
    assert robot.linear_speed == 0.0
    assert robot.heartbeat_enabled()


def test_dead_battery_pins_charge_and_clear_restores_it():
    robot = _robot(battery_percent=42.0)
    assert robot.apply_fault("dead_battery", now=0.0) == "applied dead_battery"
    robot.step(0.2, 0.2)
    assert robot.battery == 0.0
    assert robot.status == Status.FAULT
    assert robot.heartbeat_enabled()
    assert robot.apply_fault("clear", now=1.0) == "cleared"
    assert robot.battery == pytest.approx(42.0)


def test_lost_heartbeat_expires_when_the_duration_elapses():
    robot = _robot()
    robot.apply_fault("lost_heartbeat", now=0.0, duration_sec=1.0)
    robot.step(0.1, 0.5)
    assert robot.heartbeat_enabled() is False
    robot.step(0.1, 1.0)
    assert robot.heartbeat_enabled() is True


def test_parse_waypoints_rejects_a_single_number():
    with pytest.raises(ValueError):
        parse_waypoints([1.0, 2.0, 3.0])
