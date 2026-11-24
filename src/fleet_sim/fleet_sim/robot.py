"""Unicycle patrol robot with injectable faults.

Hard faults (dead battery, lost heartbeat, stuck) are what the rule monitor
is for. Subtle faults (excess drain, wheel slip, heartbeat jitter) keep the
robot inside those thresholds so a model has something to find.


The node in robot_node.py is a clock and a publisher. Everything a test
cares about is in SimRobot.step.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from fleet_common.codes import Status

# Multipliers of the nominal heartbeat period. The long gaps stay under the
# 3 second rule timeout when the nominal period is 1 second.
JITTER_FACTORS = (0.35, 2.4, 0.40, 2.6, 0.50, 2.1)
SUBTLE_FAULTS = ("excess_drain", "wheel_slip", "heartbeat_jitter")
HARD_FAULTS = ("dead_battery", "lost_heartbeat", "stuck")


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
    excess_drain_scale: float = 4.5
    wheel_slip: float = 0.55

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
        self._last_heartbeat_at: float | None = None
        self._jitter_index = 0

    def heartbeat_enabled(self) -> bool:
        return self.fault != "lost_heartbeat"

    def consume_heartbeat(self, now: float, nominal_interval: float) -> bool:
        """Return true when a beat should be published at `now`.

        Nominal beats are periodic. `heartbeat_jitter` stretches and compresses
        the period but keeps every gap inside the rule timeout at 1 Hz.
        `lost_heartbeat` publishes nothing.
        """
        if nominal_interval <= 0.0:
            raise ValueError("nominal_interval must be positive")
        if self.fault == "lost_heartbeat":
            return False
        if self._last_heartbeat_at is None:
            self._last_heartbeat_at = now
            return True
        interval = nominal_interval
        if self.fault == "heartbeat_jitter":
            interval = nominal_interval * JITTER_FACTORS[self._jitter_index]
        if now - self._last_heartbeat_at + 1e-9 < interval:
            return False
        self._last_heartbeat_at = now
        if self.fault == "heartbeat_jitter":
            self._jitter_index = (self._jitter_index + 1) % len(JITTER_FACTORS)
        return True

    def apply_fault(self, fault: str, now: float, duration_sec: float = 0.0) -> str:
        if fault == "clear":
            self._clear_fault()
            return "cleared"
        if fault not in HARD_FAULTS + SUBTLE_FAULTS:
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
        slip = self.config.wheel_slip if self.fault == "wheel_slip" else 0.0
        realized = lin * (1.0 - slip)
        self.x += realized * math.cos(self.yaw) * dt
        self.y += realized * math.sin(self.yaw) * dt
        self._contain()
        # linear_speed stays the commanded speed. Slip shows up as a residual
        # between this value and distance travelled, not as a status change.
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
        if moving and self.fault == "excess_drain":
            rate *= self.config.excess_drain_scale
        self.battery = max(0.0, self.battery - rate * dt)

    def _contain(self) -> None:
        lo = self.config.arena_min
        hi = self.config.arena_max
        if self.x < lo or self.x > hi or self.y < lo or self.y > hi:
            self.x = min(max(self.x, lo), hi)
            self.y = min(max(self.y, lo), hi)
            self.yaw = wrap_pi(self.yaw + math.pi)
