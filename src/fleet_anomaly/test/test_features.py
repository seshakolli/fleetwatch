"""Window features and the nominal-cloud score. No ROS."""

import numpy as np
import pytest

from fleet_anomaly.features import FEATURE_NAMES, FeatureWindow, TelemetryPoint
from fleet_anomaly.model import fit_model
from fleet_common.codes import AlertCode, Status
from fleet_monitor.logic import FleetTracker, TelemetrySample, TrackerConfig
from fleet_sim.robot import RobotConfig, SimRobot


def _point(t, x, battery, speed, status=Status.MOVING):
    return TelemetryPoint(
        t=t,
        x=x,
        y=0.0,
        battery_percent=battery,
        reported_speed=speed,
        status=int(status),
    )


def test_drain_and_residual_over_a_straight_window():
    window = FeatureWindow(10.0)
    # 1 m/s commanded, 1 m/s observed, 0.2% battery per second -> 0.2% per metre.
    for index in range(101):
        t = index * 0.1
        window.add_telemetry(_point(t, x=t, battery=80.0 - 0.2 * t, speed=1.0))
        if index % 10 == 0:
            window.add_heartbeat(t)
    values = window.features()
    assert values is not None
    assert values["battery_per_meter"] == pytest.approx(0.2, abs=0.02)
    assert values["battery_drop_per_sec"] == pytest.approx(0.2, abs=0.02)
    assert values["speed_residual"] == pytest.approx(0.0, abs=0.02)
    assert values["heartbeat_jitter_s"] == pytest.approx(0.0, abs=1e-6)


def test_speed_residual_when_the_robot_reports_more_than_it_travels():
    window = FeatureWindow(10.0)
    for index in range(101):
        t = index * 0.1
        window.add_telemetry(_point(t, x=0.4 * t, battery=90.0, speed=1.0))
        if index % 10 == 0:
            window.add_heartbeat(t)
    values = window.features()
    assert values is not None
    assert values["speed_residual"] == pytest.approx(0.6, abs=0.05)


def test_heartbeat_jitter_is_the_spread_of_intervals():
    window = FeatureWindow(10.0)
    for index in range(101):
        t = index * 0.1
        window.add_telemetry(_point(t, x=t, battery=90.0, speed=1.0))
    for beat in (0.0, 0.4, 2.8, 3.2, 5.8, 6.2, 8.8, 9.4):
        window.add_heartbeat(beat)
    values = window.features()
    assert values is not None
    assert values["heartbeat_jitter_s"] > 0.7


def test_window_is_not_ready_before_it_covers_the_duration():
    window = FeatureWindow(10.0)
    window.add_telemetry(_point(0.0, 0.0, 90.0, 1.0))
    window.add_telemetry(_point(1.0, 1.0, 89.9, 1.0))
    assert window.vector() is None


def test_gaussian_flags_a_shifted_feature_and_names_it():
    rng = np.random.default_rng(0)
    nominal = np.zeros((40, len(FEATURE_NAMES)))
    nominal[:, 0] = 0.11 + rng.normal(0.0, 0.005, size=40)
    nominal[:, 1] = 0.08
    nominal[:, 2] = rng.normal(0.0, 0.002, size=40)
    model = fit_model(nominal, seed=0, threshold=0.0, window_sec=10.0)
    healthy = model.score(nominal.mean(axis=0))
    slipped = nominal.mean(axis=0).copy()
    slipped[2] = 0.45
    fault = model.score(slipped)
    model.threshold = healthy.value + 0.5 * (fault.value - healthy.value)
    assert model.score(slipped).active
    assert not model.score(nominal.mean(axis=0)).active
    assert "speed_residual" in model.score(slipped).top_features


def _patrol(fault: str | None, duration: float = 20.0) -> tuple[SimRobot, list]:
    robot = SimRobot(
        RobotConfig(
            robot_id="amr_probe",
            x=2.0,
            y=2.0,
            yaw=0.0,
            waypoints=[(2.0, 2.0), (16.0, 2.0), (16.0, 10.0), (2.0, 10.0)],
            battery_percent=90.0,
            charge_threshold=10.0,
            drain_moving_per_sec=0.08,
        )
    )
    if fault:
        robot.apply_fault(fault, 0.0)
    tracker = FleetTracker(["amr_probe"], TrackerConfig(), 0.0)
    events = []
    for index in range(int(duration / 0.05)):
        now = index * 0.05
        robot.step(0.05, now)
        if robot.consume_heartbeat(now, 1.0):
            events.extend(tracker.on_heartbeat("amr_probe", now))
        if index % 2 == 0:
            events.extend(
                tracker.on_telemetry(
                    "amr_probe",
                    TelemetrySample(
                        x=robot.x,
                        y=robot.y,
                        yaw=robot.yaw,
                        battery_percent=robot.battery,
                        linear_speed=robot.linear_speed,
                        status=robot.status,
                    ),
                    now,
                )
            )
        events.extend(tracker.tick(now))
    return robot, events


def test_subtle_faults_do_not_trip_the_safety_rules():
    rule_codes = {
        AlertCode.HEARTBEAT_LOST,
        AlertCode.LOW_BATTERY,
        AlertCode.CRITICAL_BATTERY,
        AlertCode.STUCK,
    }
    for fault in ("excess_drain", "wheel_slip", "heartbeat_jitter"):
        robot, events = _patrol(fault)
        assert robot.battery > 25.0
        assert not any(event.code in rule_codes for event in events), fault
