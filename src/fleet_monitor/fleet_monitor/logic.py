"""Rule-based fleet tracker.

Time is a float in seconds, supplied by the caller. The tracker does not
read a ROS clock and does not publish anything. Alerts are edge-triggered:
each condition emits one event when it becomes true and one when it clears.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from fleet_common.codes import AlertCode, Severity, Status


@dataclass(frozen=True)
class TrackerConfig:
    heartbeat_timeout_sec: float = 3.0
    startup_grace_sec: float = 5.0
    telemetry_timeout_sec: float = 3.0
    low_battery_percent: float = 20.0
    low_battery_clear_percent: float = 25.0
    critical_battery_percent: float = 10.0
    critical_battery_clear_percent: float = 15.0
    stuck_timeout_sec: float = 6.0
    stuck_radius_m: float = 0.15

    def validate(self) -> None:
        if self.heartbeat_timeout_sec <= 0.0:
            raise ValueError("heartbeat_timeout_sec must be positive")
        if self.startup_grace_sec < 0.0:
            raise ValueError("startup_grace_sec must be >= 0")
        if self.telemetry_timeout_sec <= 0.0:
            raise ValueError("telemetry_timeout_sec must be positive")
        if self.low_battery_clear_percent < self.low_battery_percent:
            raise ValueError("low-battery clear band must be >= the trigger")
        if self.critical_battery_clear_percent < self.critical_battery_percent:
            raise ValueError("critical-battery clear band must be >= the trigger")
        if self.critical_battery_percent > self.low_battery_percent:
            raise ValueError("critical battery threshold must be <= the low threshold")
        if self.stuck_timeout_sec <= 0.0:
            raise ValueError("stuck_timeout_sec must be positive")
        if self.stuck_radius_m < 0.0:
            raise ValueError("stuck_radius_m must be >= 0")


@dataclass(frozen=True)
class TelemetrySample:
    x: float
    y: float
    yaw: float
    battery_percent: float
    linear_speed: float
    status: Status
    dock_x: float = 0.0
    dock_y: float = 0.0


@dataclass(frozen=True)
class AlertEvent:
    robot_id: str
    severity: Severity
    code: AlertCode
    message: str
    score: float = 0.0
    features: str = ""


@dataclass
class RobotTrack:
    robot_id: str
    created_at: float
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    battery_percent: float = 100.0
    linear_speed: float = 0.0
    status: Status = Status.OFFLINE
    dock_x: float = 0.0
    dock_y: float = 0.0
    seen_telemetry: bool = False
    last_heartbeat_at: float | None = None
    last_telemetry_at: float | None = None
    heartbeat_lost: bool = False
    low_battery: bool = False
    critical_battery: bool = False
    stuck: bool = False
    anchor_x: float = 0.0
    anchor_y: float = 0.0
    anchor_at: float | None = None


@dataclass(frozen=True)
class RobotView:
    robot_id: str
    x: float
    y: float
    yaw: float
    battery_percent: float
    linear_speed: float
    status: Status
    heartbeat_ok: bool
    seconds_since_heartbeat: float
    online: bool
    low_battery: bool
    critical_battery: bool
    stuck: bool
    dock_x: float
    dock_y: float

    @property
    def open_conditions(self) -> int:
        count = 0
        if (not self.heartbeat_ok) and self.seconds_since_heartbeat >= 0.0:
            count += 1
        if self.critical_battery or self.low_battery:
            count += 1
        if self.stuck:
            count += 1
        return count


@dataclass(frozen=True)
class FleetSnapshot:
    robots: tuple[RobotView, ...]

    @property
    def robot_count(self) -> int:
        return len(self.robots)

    @property
    def online_count(self) -> int:
        return sum(1 for robot in self.robots if robot.online)

    @property
    def active_alert_count(self) -> int:
        return sum(robot.open_conditions for robot in self.robots)


class FleetTracker:
    def __init__(self, robot_ids: list[str], config: TrackerConfig, now: float):
        config.validate()
        if not robot_ids:
            raise ValueError("robot_ids must not be empty")
        if len(set(robot_ids)) != len(robot_ids):
            raise ValueError("robot_ids must be unique")
        self.config = config
        self.robots: dict[str, RobotTrack] = {
            robot_id: RobotTrack(robot_id=robot_id, created_at=now) for robot_id in robot_ids
        }

    def on_heartbeat(self, robot_id: str, now: float) -> list[AlertEvent]:
        robot = self.robots.get(robot_id)
        if robot is None:
            return []
        robot.last_heartbeat_at = now
        if not robot.heartbeat_lost:
            return []
        robot.heartbeat_lost = False
        return [
            AlertEvent(
                robot_id,
                Severity.INFO,
                AlertCode.HEARTBEAT_RESTORED,
                "heartbeat restored",
            )
        ]

    def on_telemetry(
        self, robot_id: str, sample: TelemetrySample, now: float
    ) -> list[AlertEvent]:
        robot = self.robots.get(robot_id)
        if robot is None:
            return []
        robot.x = sample.x
        robot.y = sample.y
        robot.yaw = sample.yaw
        robot.battery_percent = sample.battery_percent
        robot.linear_speed = sample.linear_speed
        robot.status = Status(int(sample.status))
        robot.dock_x = sample.dock_x
        robot.dock_y = sample.dock_y
        robot.seen_telemetry = True
        robot.last_telemetry_at = now
        alerts: list[AlertEvent] = []
        alerts.extend(self._update_battery(robot))
        alerts.extend(self._update_stuck(robot, now))
        return alerts

    def tick(self, now: float) -> list[AlertEvent]:
        alerts: list[AlertEvent] = []
        for robot in self.robots.values():
            alerts.extend(self._update_heartbeat(robot, now))
        return alerts

    def snapshot(self, now: float) -> FleetSnapshot:
        views = []
        timeout = self.config.telemetry_timeout_sec
        for robot in self.robots.values():
            fresh = (
                robot.seen_telemetry
                and robot.last_telemetry_at is not None
                and (now - robot.last_telemetry_at) <= timeout
            )
            if robot.last_heartbeat_at is None:
                age = -1.0
            else:
                age = max(0.0, now - robot.last_heartbeat_at)
            heartbeat_ok = robot.last_heartbeat_at is not None and not robot.heartbeat_lost
            views.append(
                RobotView(
                    robot_id=robot.robot_id,
                    x=robot.x,
                    y=robot.y,
                    yaw=robot.yaw,
                    battery_percent=robot.battery_percent,
                    linear_speed=robot.linear_speed,
                    status=robot.status if fresh else Status.OFFLINE,
                    heartbeat_ok=heartbeat_ok,
                    seconds_since_heartbeat=age,
                    online=fresh,
                    low_battery=robot.low_battery,
                    critical_battery=robot.critical_battery,
                    stuck=robot.stuck,
                    dock_x=robot.dock_x,
                    dock_y=robot.dock_y,
                )
            )
        return FleetSnapshot(robots=tuple(views))

    def _update_heartbeat(self, robot: RobotTrack, now: float) -> list[AlertEvent]:
        if robot.last_heartbeat_at is None:
            waited = now - robot.created_at
            if waited < self.config.startup_grace_sec:
                return []
            return self._raise_heartbeat_lost(robot, waited)
        age = now - robot.last_heartbeat_at
        if age > self.config.heartbeat_timeout_sec:
            return self._raise_heartbeat_lost(robot, age)
        return []

    def _raise_heartbeat_lost(self, robot: RobotTrack, age: float) -> list[AlertEvent]:
        if robot.heartbeat_lost:
            return []
        robot.heartbeat_lost = True
        return [
            AlertEvent(
                robot.robot_id,
                Severity.CRITICAL,
                AlertCode.HEARTBEAT_LOST,
                f"no heartbeat for {age:.1f}s",
            )
        ]

    def _update_battery(self, robot: RobotTrack) -> list[AlertEvent]:
        alerts: list[AlertEvent] = []
        battery = robot.battery_percent
        cfg = self.config
        if battery <= cfg.critical_battery_percent and not robot.critical_battery:
            robot.critical_battery = True
            alerts.append(
                AlertEvent(
                    robot.robot_id,
                    Severity.CRITICAL,
                    AlertCode.CRITICAL_BATTERY,
                    f"battery {battery:.1f}% is at or below {cfg.critical_battery_percent:.0f}%",
                )
            )
        if battery <= cfg.low_battery_percent and not robot.low_battery:
            robot.low_battery = True
            alerts.append(
                AlertEvent(
                    robot.robot_id,
                    Severity.WARN,
                    AlertCode.LOW_BATTERY,
                    f"battery {battery:.1f}% is at or below {cfg.low_battery_percent:.0f}%",
                )
            )
        if robot.critical_battery and battery >= cfg.critical_battery_clear_percent:
            robot.critical_battery = False
            alerts.append(
                AlertEvent(
                    robot.robot_id,
                    Severity.INFO,
                    AlertCode.BATTERY_RECOVERED,
                    f"battery {battery:.1f}% left the critical band",
                )
            )
        if robot.low_battery and battery >= cfg.low_battery_clear_percent:
            robot.low_battery = False
            alerts.append(
                AlertEvent(
                    robot.robot_id,
                    Severity.INFO,
                    AlertCode.BATTERY_RECOVERED,
                    f"battery {battery:.1f}% left the low band",
                )
            )
        return alerts

    def _update_stuck(self, robot: RobotTrack, now: float) -> list[AlertEvent]:
        if robot.status != Status.MOVING:
            return self._clear_stuck(robot)
        if robot.anchor_at is None:
            self._reset_anchor(robot, now)
            return []
        dist = math.hypot(robot.x - robot.anchor_x, robot.y - robot.anchor_y)
        if dist >= self.config.stuck_radius_m:
            alerts = self._clear_stuck(robot)
            self._reset_anchor(robot, now)
            return alerts
        if robot.stuck:
            return []
        elapsed = now - robot.anchor_at
        if elapsed < self.config.stuck_timeout_sec:
            return []
        robot.stuck = True
        return [
            AlertEvent(
                robot.robot_id,
                Severity.WARN,
                AlertCode.STUCK,
                f"moved {dist:.2f} m in {elapsed:.1f}s while MOVING",
            )
        ]

    def _clear_stuck(self, robot: RobotTrack) -> list[AlertEvent]:
        robot.anchor_at = None
        if not robot.stuck:
            return []
        robot.stuck = False
        return [
            AlertEvent(
                robot.robot_id,
                Severity.INFO,
                AlertCode.STUCK_CLEARED,
                "motion resumed",
            )
        ]

    @staticmethod
    def _reset_anchor(robot: RobotTrack, now: float) -> None:
        robot.anchor_x = robot.x
        robot.anchor_y = robot.y
        robot.anchor_at = now
