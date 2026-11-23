"""SQLite store tests. No ROS."""

from fleet_common.codes import AlertCode, Severity, Status
from fleet_monitor.logic import AlertEvent, RobotView
from fleet_monitor.store import FleetStore


def _view(robot_id="amr_01", battery=80.0) -> RobotView:
    return RobotView(
        robot_id=robot_id,
        x=1.0,
        y=2.0,
        yaw=0.3,
        battery_percent=battery,
        linear_speed=0.2,
        status=Status.MOVING,
        heartbeat_ok=True,
        seconds_since_heartbeat=0.4,
        online=True,
        low_battery=False,
        critical_battery=False,
        stuck=False,
        dock_x=1.0,
        dock_y=1.0,
    )


def test_alerts_come_back_newest_first_and_snapshots_upsert(tmp_path):
    store = FleetStore(str(tmp_path / "nested" / "fleet.db"))
    store.add_alert(
        1.0,
        AlertEvent("amr_01", Severity.WARN, AlertCode.LOW_BATTERY, "low"),
    )
    store.add_alert(
        2.0,
        AlertEvent("amr_02", Severity.CRITICAL, AlertCode.HEARTBEAT_LOST, "gone"),
    )
    alerts = store.recent_alerts()
    assert [row["robot_id"] for row in alerts] == ["amr_02", "amr_01"]
    assert alerts[0]["code"] == int(AlertCode.HEARTBEAT_LOST)

    store.save_robot(1.0, _view(battery=80.0))
    store.save_robot(2.0, _view(battery=11.0))
    rows = store.load_robots()
    assert len(rows) == 1
    assert rows[0]["battery_percent"] == 11.0
    assert rows[0]["online"] is True
    store.close()
