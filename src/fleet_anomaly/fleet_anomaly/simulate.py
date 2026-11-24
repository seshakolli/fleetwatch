"""Headless rollouts of SimRobot. The same step the ROS node clocks.

Training and evaluation both call this, so the features the forest sees are
the features the live node will compute. Seeds fix the route, not a global
numpy state inside the controller.
"""

from __future__ import annotations

from fleet_anomaly.features import WINDOW_SEC, FeatureWindow, TelemetryPoint
from fleet_sim.robot import RobotConfig, SimRobot

STEP_DT = 0.05
TELEMETRY_DT = 0.1
HEARTBEAT_PERIOD = 1.0


def _route(seed: int) -> RobotConfig:
    column = seed % 5
    row = (seed // 5) % 4
    x0 = 2.0 + column * 1.2
    y0 = 2.0 + row * 1.4
    cruise = 0.7 + (seed % 4) * 0.05
    span = 8.0 + (seed % 3)
    return RobotConfig(
        robot_id=f"roll_{seed}",
        x=x0,
        y=y0,
        yaw=(seed % 7) * 0.2,
        waypoints=[
            (x0, y0),
            (min(18.0, x0 + span), y0),
            (min(18.0, x0 + span), min(18.0, y0 + span * 0.7)),
            (x0, min(18.0, y0 + span * 0.7)),
        ],
        dock=(1.0, 1.0),
        cruise_speed=cruise,
        battery_percent=90.0 + (seed % 5),
        drain_moving_per_sec=0.08,
        drain_idle_per_sec=0.015,
        charge_threshold=12.0,
        charge_resume=95.0,
        arena_min=0.0,
        arena_max=20.0,
    )


def collect_windows(
    seed: int,
    *,
    duration_sec: float = 40.0,
    fault: str | None = None,
    fault_at: float = 0.0,
    stride_sec: float = 5.0,
    window_sec: float = WINDOW_SEC,
) -> list[list[float]]:
    """Non-overlapping-enough windows. `stride_sec` is the time between emits."""
    robot = SimRobot(_route(seed))
    window = FeatureWindow(window_sec)
    rows: list[list[float]] = []
    next_emit = window_sec
    ticks = int(round(duration_sec / STEP_DT))
    next_telemetry = 0.0
    for index in range(ticks):
        now = index * STEP_DT
        if fault and robot.fault != fault and now >= fault_at:
            robot.apply_fault(fault, now)
        robot.step(STEP_DT, now)
        if robot.consume_heartbeat(now, HEARTBEAT_PERIOD):
            window.add_heartbeat(now)
        if now + 1e-9 >= next_telemetry:
            window.add_telemetry(
                TelemetryPoint(
                    t=now,
                    x=robot.x,
                    y=robot.y,
                    battery_percent=robot.battery,
                    reported_speed=robot.linear_speed,
                    status=int(robot.status),
                )
            )
            next_telemetry += TELEMETRY_DT
        if now + 1e-9 >= next_emit:
            vector = window.vector()
            if vector is not None:
                rows.append(vector)
                next_emit = now + stride_sec
            else:
                next_emit = now + 1.0
    return rows


def collect_trace(
    seed: int,
    *,
    duration_sec: float = 40.0,
    fault: str | None = None,
    fault_at: float = 12.0,
    window_sec: float = WINDOW_SEC,
) -> list[tuple[float, list[float]]]:
    """One window per second once the buffer is full, for latency measurement."""
    robot = SimRobot(_route(seed))
    window = FeatureWindow(window_sec)
    trace: list[tuple[float, list[float]]] = []
    ticks = int(round(duration_sec / STEP_DT))
    next_telemetry = 0.0
    next_score = window_sec
    for index in range(ticks):
        now = index * STEP_DT
        if fault and robot.fault != fault and now >= fault_at:
            robot.apply_fault(fault, now)
        robot.step(STEP_DT, now)
        if robot.consume_heartbeat(now, HEARTBEAT_PERIOD):
            window.add_heartbeat(now)
        if now + 1e-9 >= next_telemetry:
            window.add_telemetry(
                TelemetryPoint(
                    t=now,
                    x=robot.x,
                    y=robot.y,
                    battery_percent=robot.battery,
                    reported_speed=robot.linear_speed,
                    status=int(robot.status),
                )
            )
            next_telemetry += TELEMETRY_DT
        if now + 1e-9 >= next_score:
            vector = window.vector()
            if vector is not None:
                trace.append((now, vector))
            next_score = now + 1.0
    return trace
