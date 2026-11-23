"""FleetTracker rules. No ROS."""

import pytest

from fleet_common.codes import AlertCode, Severity, Status
from fleet_monitor.logic import FleetTracker, TelemetrySample, TrackerConfig
from fleet_monitor.table import format_fleet_table


def _config(**overrides) -> TrackerConfig:
    values = dict(
        heartbeat_timeout_sec=3.0,
        startup_grace_sec=5.0,
        telemetry_timeout_sec=3.0,
        low_battery_percent=20.0,
        low_battery_clear_percent=25.0,
        critical_battery_percent=10.0,
        critical_battery_clear_percent=15.0,
        stuck_timeout_sec=5.0,
        stuck_radius_m=0.15,
    )
    values.update(overrides)
    return TrackerConfig(**values)


def _tracker(now=0.0, robots=("amr_01",), **overrides) -> FleetTracker:
    return FleetTracker(list(robots), _config(**overrides), now)


def _sample(x=0.0, y=0.0, battery=80.0, status=Status.MOVING, speed=0.4) -> TelemetrySample:
    return TelemetrySample(
        x=x,
        y=y,
        yaw=0.0,
        battery_percent=battery,
        linear_speed=speed,
        status=status,
    )


def _codes(events):
    return [event.code for event in events]


def test_heartbeat_loss_fires_once_and_recovery_fires_once():
    tracker = _tracker(startup_grace_sec=0.0)
    assert tracker.on_heartbeat("amr_01", 0.0) == []
    assert tracker.tick(2.9) == []
    lost = tracker.tick(3.1)
    assert _codes(lost) == [AlertCode.HEARTBEAT_LOST]
    assert lost[0].severity == Severity.CRITICAL
    assert tracker.tick(4.0) == []
    restored = tracker.on_heartbeat("amr_01", 4.2)
    assert _codes(restored) == [AlertCode.HEARTBEAT_RESTORED]
    assert tracker.on_heartbeat("amr_01", 4.4) == []


def test_startup_grace_suppresses_loss_until_it_expires():
    tracker = _tracker(now=0.0, startup_grace_sec=5.0)
    assert tracker.tick(4.9) == []
    lost = tracker.tick(5.0)
    assert _codes(lost) == [AlertCode.HEARTBEAT_LOST]


def test_grace_does_not_protect_a_robot_that_already_checked_in():
    tracker = _tracker(now=0.0, startup_grace_sec=30.0, heartbeat_timeout_sec=3.0)
    tracker.on_heartbeat("amr_01", 1.0)
    assert tracker.tick(3.9) == []
    assert _codes(tracker.tick(4.1)) == [AlertCode.HEARTBEAT_LOST]


def test_unknown_robot_is_ignored():
    tracker = _tracker()
    assert tracker.on_heartbeat("nope", 1.0) == []
    assert tracker.on_telemetry("nope", _sample(), 1.0) == []


def test_low_and_critical_battery_use_hysteresis():
    tracker = _tracker()
    assert tracker.on_telemetry("amr_01", _sample(battery=21.0), 0.0) == []
    low = tracker.on_telemetry("amr_01", _sample(battery=20.0), 0.1)
    assert _codes(low) == [AlertCode.LOW_BATTERY]
    assert low[0].severity == Severity.WARN
    assert tracker.on_telemetry("amr_01", _sample(battery=21.0), 0.2) == []
    critical = tracker.on_telemetry("amr_01", _sample(battery=9.0), 0.3)
    assert _codes(critical) == [AlertCode.CRITICAL_BATTERY]
    partial = tracker.on_telemetry("amr_01", _sample(battery=16.0), 0.4)
    assert _codes(partial) == [AlertCode.BATTERY_RECOVERED]
    assert "critical" in partial[0].message
    assert tracker.snapshot(0.4).robots[0].low_battery is True
    cleared = tracker.on_telemetry("amr_01", _sample(battery=25.0), 0.5)
    assert _codes(cleared) == [AlertCode.BATTERY_RECOVERED]
    assert tracker.snapshot(0.5).robots[0].low_battery is False


def test_drop_to_empty_emits_both_battery_alerts():
    tracker = _tracker()
    events = tracker.on_telemetry("amr_01", _sample(battery=0.0), 0.0)
    assert _codes(events) == [AlertCode.CRITICAL_BATTERY, AlertCode.LOW_BATTERY]


def test_stuck_requires_moving_and_no_progress():
    tracker = _tracker(stuck_timeout_sec=5.0, stuck_radius_m=0.15)
    assert tracker.on_telemetry("amr_01", _sample(x=0.0, status=Status.IDLE), 0.0) == []
    assert tracker.on_telemetry("amr_01", _sample(x=0.0, status=Status.IDLE), 10.0) == []

    tracker.on_telemetry("amr_01", _sample(x=0.0), 20.0)
    assert tracker.on_telemetry("amr_01", _sample(x=0.05), 24.0) == []
    stuck = tracker.on_telemetry("amr_01", _sample(x=0.05), 25.0)
    assert _codes(stuck) == [AlertCode.STUCK]
    assert tracker.on_telemetry("amr_01", _sample(x=0.05), 26.0) == []
    cleared = tracker.on_telemetry("amr_01", _sample(x=1.0), 27.0)
    assert _codes(cleared) == [AlertCode.STUCK_CLEARED]


def test_leaving_moving_clears_stuck():
    tracker = _tracker(stuck_timeout_sec=1.0)
    tracker.on_telemetry("amr_01", _sample(x=0.0), 0.0)
    assert _codes(tracker.on_telemetry("amr_01", _sample(x=0.0), 1.0)) == [AlertCode.STUCK]
    cleared = tracker.on_telemetry("amr_01", _sample(x=0.0, status=Status.CHARGING), 1.2)
    assert _codes(cleared) == [AlertCode.STUCK_CLEARED]


def test_snapshot_marks_stale_telemetry_offline_without_a_false_heartbeat():
    tracker = _tracker(now=0.0, telemetry_timeout_sec=3.0, startup_grace_sec=10.0)
    view = tracker.snapshot(1.0).robots[0]
    assert view.online is False
    assert view.status == Status.OFFLINE
    assert view.heartbeat_ok is False
    assert view.seconds_since_heartbeat == -1.0
    assert view.open_conditions == 0

    tracker.on_heartbeat("amr_01", 1.0)
    tracker.on_telemetry("amr_01", _sample(x=2.0, y=3.0, battery=50.0), 1.0)
    fresh = tracker.snapshot(1.5).robots[0]
    assert fresh.online is True
    assert fresh.heartbeat_ok is True
    assert fresh.status == Status.MOVING
    assert fresh.x == pytest.approx(2.0)

    stale = tracker.snapshot(5.0).robots[0]
    assert stale.online is False
    assert stale.status == Status.OFFLINE
    assert stale.heartbeat_ok is True


def test_duplicate_robot_ids_are_rejected():
    with pytest.raises(ValueError):
        FleetTracker(["amr_01", "amr_01"], _config(), 0.0)


def test_table_shows_a_lost_heartbeat():
    tracker = _tracker(startup_grace_sec=0.0, telemetry_timeout_sec=30.0)
    tracker.on_heartbeat("amr_01", 0.0)
    tracker.on_telemetry("amr_01", _sample(battery=9.0), 0.0)
    tracker.tick(4.0)
    text = format_fleet_table(tracker.snapshot(4.0).robots)
    assert "amr_01" in text
    assert "MOVING" in text
    assert "LOST" in text
    assert "critical" in text
