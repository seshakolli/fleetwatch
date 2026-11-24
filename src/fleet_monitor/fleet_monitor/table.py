"""Plain-text fleet table shared by the CLI and the README sample."""

from __future__ import annotations

from fleet_monitor.logic import RobotView


def format_fleet_table(
    robots: list[RobotView] | tuple[RobotView, ...],
    extra_flags: dict[str, list[str]] | None = None,
) -> str:
    header = (
        f"{'robot':<8} {'status':<10} {'batt':>7} {'x':>7} {'y':>7} "
        f"{'yaw':>7} {'heartbeat':<14} flags"
    )
    lines = [header]
    for robot in robots:
        if robot.seconds_since_heartbeat < 0.0:
            heartbeat = "waiting"
        elif robot.heartbeat_ok:
            heartbeat = f"ok {robot.seconds_since_heartbeat:.1f}s"
        else:
            heartbeat = f"LOST {robot.seconds_since_heartbeat:.1f}s"
        flags: list[str] = []
        if (not robot.heartbeat_ok) and robot.seconds_since_heartbeat >= 0.0:
            flags.append("hb")
        if robot.critical_battery:
            flags.append("critical")
        elif robot.low_battery:
            flags.append("low")
        if robot.stuck:
            flags.append("stuck")
        if not robot.online:
            flags.append("offline")
        if extra_flags and robot.robot_id in extra_flags:
            flags.extend(extra_flags[robot.robot_id])
        flag_text = ",".join(flags) if flags else "-"
        lines.append(
            f"{robot.robot_id:<8} {robot.status.name:<10} {robot.battery_percent:6.1f}% "
            f"{robot.x:7.2f} {robot.y:7.2f} {robot.yaw:7.2f} {heartbeat:<14} {flag_text}"
        )
    return "\n".join(lines)
