"""Print the latched fleet snapshot as a table."""

from __future__ import annotations

import argparse
import sys

from fleet_common.codes import Status
from fleet_common.qos import state_qos
from fleet_common.topics import FLEET_ANOMALY, FLEET_STATE
from fleet_interfaces.msg import FleetAnomaly, FleetState
from fleet_monitor.logic import RobotView
from fleet_monitor.table import format_fleet_table

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class _Once(Node):
    def __init__(self) -> None:
        super().__init__("fleet_status")
        self.snapshot: FleetState | None = None
        self.anomaly: FleetAnomaly | None = None
        self.create_subscription(FleetState, FLEET_STATE, self._on_state, state_qos())
        self.create_subscription(FleetAnomaly, FLEET_ANOMALY, self._on_anomaly, state_qos())

    def _on_state(self, msg: FleetState) -> None:
        self.snapshot = msg

    def _on_anomaly(self, msg: FleetAnomaly) -> None:
        self.anomaly = msg


def _views(msg: FleetState) -> list[RobotView]:
    views = []
    for robot in msg.robots:
        views.append(
            RobotView(
                robot_id=robot.robot_id,
                x=float(robot.x),
                y=float(robot.y),
                yaw=float(robot.yaw),
                battery_percent=float(robot.battery_percent),
                linear_speed=float(robot.linear_speed),
                status=Status(int(robot.status)),
                heartbeat_ok=bool(robot.heartbeat_ok),
                seconds_since_heartbeat=float(robot.seconds_since_heartbeat),
                online=bool(robot.online),
                low_battery=bool(robot.low_battery),
                critical_battery=bool(robot.critical_battery),
                stuck=bool(robot.stuck),
                dock_x=float(robot.dock_x),
                dock_y=float(robot.dock_y),
            )
        )
    return views


def main(args=None) -> None:
    parser = argparse.ArgumentParser(description="Print the current Fleetwatch snapshot.")
    parser.add_argument(
        "--once",
        action="store_true",
        help="Print one table and exit. This is the default.",
    )
    parser.add_argument("--timeout", type=float, default=8.0)
    parsed, ros_args = parser.parse_known_args(args)
    rclpy.init(args=ros_args)
    node = _Once()
    exit_code = 0
    try:
        end = node.get_clock().now().nanoseconds / 1e9 + parsed.timeout
        while rclpy.ok() and node.snapshot is None:
            rclpy.spin_once(node, timeout_sec=0.2)
            if node.get_clock().now().nanoseconds / 1e9 > end:
                break
        if node.snapshot is None:
            print("no fleet state received", file=sys.stderr)
            exit_code = 1
        else:
            extra: dict[str, list[str]] = {}
            if node.anomaly is not None:
                for robot in node.anomaly.robots:
                    if robot.active:
                        extra[robot.robot_id] = [f"anomaly {robot.score:.2f}"]
            print(format_fleet_table(_views(node.snapshot), extra))
            if node.anomaly is not None:
                for robot in node.anomaly.robots:
                    if robot.active:
                        detail = robot.top_features or robot.message
                        print(f"anomaly {robot.robot_id} score={robot.score:.2f} {detail}")
            if node.snapshot.recent_alerts:
                print("")
                for alert in node.snapshot.recent_alerts[-5:]:
                    print(f"alert {alert.robot_id}: {alert.message}")
    except (KeyboardInterrupt, ExternalShutdownException):
        exit_code = 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(exit_code)
