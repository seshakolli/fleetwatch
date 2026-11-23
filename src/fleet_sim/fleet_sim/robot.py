"""Unicycle patrol robot with a battery and three injectable faults.

The node in robot_node.py is a clock and a publisher. Everything a test
cares about is in SimRobot.step.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from fleet_common.codes import Status


def wrap_pi(angle: float) -> float:
    """Wrap an angle to (-pi, pi]."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def parse_waypoints(flat: list[float]) -> list[tuple[float, float]]:
    if len(flat) < 4 or len(flat) % 2 != 0:
        raise ValueError(
            "waypoints must be an even-length list of x,y pairs, at least two points"
        )
    points = [(float(flat[i]), float(flat[i + 1])) for i in range(0, len(flat), 2)]
    return points


@dataclass
class RobotConfig:
    robot_id: str
    x: float = 2.0
    y: float = 2.0
    yaw: float = 0.0
    waypoints: list[tuple[float, float]] = field(
        default_factory=lambda: [(2.0, 2.0), (16.0, 2.0), (16.0, 10.0), (2.0, 10.0)]
    )
    dock: tuple[float, float] = (1.0, 1.0)
    cruise_speed: float = 0.8
    max_yaw_rate: float = 1.4
    arrive_radius: float = 0.4
    battery_percent: float = 100.0
    drain_moving_per_sec: float = 0.08
    drain_idle_per_sec: float = 0.015
    charge_per_sec: float = 8.0
    charge_threshold: float = 18.0
    charge_resume: float = 90.0
    arena_min: float = 0.0
    arena_max: float = 20.0

    def __post_init__(self) -> None:
        if len(self.waypoints) < 2:
            raise ValueError("at least two waypoints are required")
        if self.charge_resume < self.charge_threshold:
            raise ValueError("charge_resume must be >= charge_threshold")
        if self.arena_max <= self.arena_min:
            raise ValueError("arena_max must be greater than arena_min")


class SimRobot:
    """One robot. Call step(dt, now) from whatever clock you have."""

    def __init__(self, config: RobotConfig):
        self.config = config
        self.x = float(config.x)
        self.y = float(config.y)
        self.yaw = wrap_pi(float(config.yaw))
        self.battery = float(config.battery_percent)
        self.linear_speed = 0.0
        self.angular_speed = 0.0
        self.status = Status.IDLE
        self.fault = ""
        self.fault_until: float | None = None
        self._battery_hold: float | None = None
        self._waypoint_index = 0
        self._going_to_dock = False

    def heartbeat_enabled(self) -> bool:
        return self.fault != "lost_heartbeat"

    def apply_fault(self, fault: str, now: float, duration_sec: float = 0.0) -> str:
        if fault == "clear":
            self._clear_fault()
            return "cleared"
        if fault not in ("dead_battery", "lost_heartbeat", "stuck"):
            raise ValueError(f"unknown fault {fault!r}")
        if self.fault == "dead_battery" and fault != "dead_battery":
            self._restore_held_battery()
        if fault == "dead_battery" and self.fault != "dead_battery":
            self._battery_hold = self.battery
        self.fault = fault
        self.fault_until = None if duration_sec <= 0.0 else now + duration_sec
        return f"applied {fault}"

    def step(self, dt: float, now: float) -> None:
        if dt < 0.0:
            raise ValueError("dt must be >= 0")
        self._expire_fault(now)
        if self.fault == "dead_battery" or self.battery <= 0.0:
            self.battery = 0.0 if self.fault == "dead_battery" else max(0.0, self.battery)
            self.linear_speed = 0.0
            self.angular_speed = 0.0
            self.status = Status.FAULT
            return
        if self.fault == "stuck":
            self.linear_speed = 0.0
            self.angular_speed = 0.0
            self.status = Status.MOVING
            self._drain(dt, moving=False)
            return

        target, docking = self._select_target()
        self._drive_toward(target, dt, docking)

    def _clear_fault(self) -> None:
        if self.fault == "dead_battery":
            self._restore_held_battery()
        self.fault = ""
        self.fault_until = None

    def _restore_held_battery(self) -> None:
        if self._battery_hold is not None:
            self.battery = self._battery_hold
            self._battery_hold = None

    def _expire_fault(self, now: float) -> None:
        if self.fault and self.fault_until is not None and now >= self.fault_until:
            self._clear_fault()

    def _select_target(self) -> tuple[tuple[float, float], bool]:
        cfg = self.config
        if self._going_to_dock and self.battery < cfg.charge_resume:
            return cfg.dock, True
        self._going_to_dock = self.battery <= cfg.charge_threshold
        if self._going_to_dock:
            return cfg.dock, True
        return cfg.waypoints[self._waypoint_index], False

    def _drive_toward(
        self, target: tuple[float, float], dt: float, docking: bool
    ) -> None:
        cfg = self.config
        dx = target[0] - self.x
        dy = target[1] - self.y
        dist = math.hypot(dx, dy)
        if dist <= cfg.arrive_radius:
            if docking:
                self.linear_speed = 0.0
                self.angular_speed = 0.0
                self.status = Status.CHARGING
                self.battery = min(100.0, self.battery + cfg.charge_per_sec * dt)
                return
            self._waypoint_index = (self._waypoint_index + 1) % len(cfg.waypoints)
            target = cfg.waypoints[self._waypoint_index]
            dx = target[0] - self.x
            dy = target[1] - self.y
            dist = math.hypot(dx, dy)

        desired = math.atan2(dy, dx) if dist > 1e-6 else self.yaw
        err = wrap_pi(desired - self.yaw)
        ang = clamp(2.2 * err, -cfg.max_yaw_rate, cfg.max_yaw_rate)
        # Creep while turning. A full stop on every corner looks like a stuck robot.
        if abs(err) > 0.7:
            lin = min(0.25, cfg.cruise_speed)
        else:
            lin = cfg.cruise_speed * max(0.4, 1.0 - abs(err) / 1.4)
        self.yaw = wrap_pi(self.yaw + ang * dt)
        self.x += lin * math.cos(self.yaw) * dt
        self.y += lin * math.sin(self.yaw) * dt
        self._contain()
        self.linear_speed = lin
        self.angular_speed = ang
        self.status = Status.MOVING
        self._drain(dt, moving=lin > 0.05)

    def _drain(self, dt: float, moving: bool) -> None:
        rate = (
            self.config.drain_moving_per_sec
            if moving
            else self.config.drain_idle_per_sec
        )
        self.battery = max(0.0, self.battery - rate * dt)

    def _contain(self) -> None:
        lo = self.config.arena_min
        hi = self.config.arena_max
        if self.x < lo or self.x > hi or self.y < lo or self.y > hi:
            self.x = min(max(self.x, lo), hi)
            self.y = min(max(self.y, lo), hi)
            self.yaw = wrap_pi(self.yaw + math.pi)
