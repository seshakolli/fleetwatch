"""Subscribe to the configured robots, run FleetTracker, publish alerts and state."""

from __future__ import annotations

from collections import deque

from fleet_common.codes import Status
from fleet_common.qos import alert_qos, heartbeat_qos, state_qos, telemetry_qos
from fleet_common.topics import FLEET_ALERTS, FLEET_STATE, heartbeat_topic, telemetry_topic
from fleet_interfaces.msg import Alert, FleetState, Heartbeat, RobotSnapshot, Telemetry
from fleet_monitor.logic import (
    AlertEvent,
    FleetTracker,
    TelemetrySample,
    TrackerConfig,
)
from fleet_monitor.store import FleetStore

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


def _now_seconds(node: Node) -> float:
    return node.get_clock().now().nanoseconds / 1e9


class MonitorNode(Node):
    def __init__(self) -> None:
        super().__init__("fleet_monitor")
        self.declare_parameter("robot_ids", ["amr_01"])
        self.declare_parameter("heartbeat_timeout_sec", 3.0)
        self.declare_parameter("startup_grace_sec", 5.0)
        self.declare_parameter("telemetry_timeout_sec", 3.0)
        self.declare_parameter("low_battery_percent", 20.0)
        self.declare_parameter("low_battery_clear_percent", 25.0)
        self.declare_parameter("critical_battery_percent", 10.0)
        self.declare_parameter("critical_battery_clear_percent", 15.0)
        self.declare_parameter("stuck_timeout_sec", 6.0)
        self.declare_parameter("stuck_radius_m", 0.15)
        self.declare_parameter("db_path", "/tmp/fleetwatch/fleet.db")
        self.declare_parameter("publish_hz", 5.0)

        robot_ids = [str(robot_id) for robot_id in self.get_parameter("robot_ids").value if robot_id]
        if not robot_ids:
            raise RuntimeError("fleet_monitor requires at least one robot_ids entry")
        config = TrackerConfig(
            heartbeat_timeout_sec=float(self.get_parameter("heartbeat_timeout_sec").value),
            startup_grace_sec=float(self.get_parameter("startup_grace_sec").value),
            telemetry_timeout_sec=float(self.get_parameter("telemetry_timeout_sec").value),
            low_battery_percent=float(self.get_parameter("low_battery_percent").value),
            low_battery_clear_percent=float(self.get_parameter("low_battery_clear_percent").value),
            critical_battery_percent=float(self.get_parameter("critical_battery_percent").value),
            critical_battery_clear_percent=float(
                self.get_parameter("critical_battery_clear_percent").value
            ),
            stuck_timeout_sec=float(self.get_parameter("stuck_timeout_sec").value),
            stuck_radius_m=float(self.get_parameter("stuck_radius_m").value),
        )
        now = _now_seconds(self)
        self.tracker = FleetTracker(robot_ids, config, now)
        self.store = FleetStore(str(self.get_parameter("db_path").value))
        self._recent: deque[Alert] = deque(maxlen=20)

        self._alert_pub = self.create_publisher(Alert, FLEET_ALERTS, alert_qos())
        self._state_pub = self.create_publisher(FleetState, FLEET_STATE, state_qos())
        for robot_id in robot_ids:
            self.create_subscription(
                Telemetry,
                telemetry_topic(robot_id),
                lambda msg, robot_id=robot_id: self._on_telemetry(robot_id, msg),
                telemetry_qos(),
            )
            self.create_subscription(
                Heartbeat,
                heartbeat_topic(robot_id),
                lambda msg, robot_id=robot_id: self._on_heartbeat(robot_id, msg),
                heartbeat_qos(),
            )

        period = 1.0 / max(1.0, float(self.get_parameter("publish_hz").value))
        self.create_timer(period, self._on_tick)
        self.get_logger().info(
            "watching " + ", ".join(robot_ids) + f" db={self.store.path}"
        )

    def _on_telemetry(self, robot_id: str, msg: Telemetry) -> None:
        sample = TelemetrySample(
            x=float(msg.x),
            y=float(msg.y),
            yaw=float(msg.yaw),
            battery_percent=float(msg.battery_percent),
            linear_speed=float(msg.linear_speed),
            status=Status(int(msg.status)),
            dock_x=float(msg.dock_x),
            dock_y=float(msg.dock_y),
        )
        self._emit(self.tracker.on_telemetry(robot_id, sample, _now_seconds(self)))

    def _on_heartbeat(self, robot_id: str, msg: Heartbeat) -> None:
        del msg
        self._emit(self.tracker.on_heartbeat(robot_id, _now_seconds(self)))

    def _on_tick(self) -> None:
        now = _now_seconds(self)
        self._emit(self.tracker.tick(now))
        self._publish_state(now)

    def _emit(self, events: list[AlertEvent]) -> None:
        if not events:
            return
        stamp = self.get_clock().now().to_msg()
        now = _now_seconds(self)
        for event in events:
            msg = Alert()
            msg.robot_id = event.robot_id
            msg.stamp = stamp
            msg.severity = int(event.severity)
            msg.code = int(event.code)
            msg.message = event.message
            msg.score = float(event.score)
            msg.features = event.features
            self._alert_pub.publish(msg)
            self._recent.append(msg)
            self.store.add_alert(now, event)
            self.get_logger().warning(
                f"FLEET_ALERT code={event.code.name} robot={event.robot_id} {event.message}"
            )

    def _publish_state(self, now: float) -> None:
        snap = self.tracker.snapshot(now)
        msg = FleetState()
        msg.stamp = self.get_clock().now().to_msg()
        msg.robot_count = snap.robot_count
        msg.online_count = snap.online_count
        msg.active_alert_count = snap.active_alert_count
        for robot in snap.robots:
            item = RobotSnapshot()
            item.robot_id = robot.robot_id
            item.x = robot.x
            item.y = robot.y
            item.yaw = robot.yaw
            item.battery_percent = float(robot.battery_percent)
            item.linear_speed = float(robot.linear_speed)
            item.status = int(robot.status)
            item.heartbeat_ok = robot.heartbeat_ok
            item.seconds_since_heartbeat = float(robot.seconds_since_heartbeat)
            item.online = robot.online
            item.low_battery = robot.low_battery
            item.critical_battery = robot.critical_battery
            item.stuck = robot.stuck
            item.dock_x = robot.dock_x
            item.dock_y = robot.dock_y
            msg.robots.append(item)
            self.store.save_robot(now, robot)
        for previous in self._recent:
            copy = Alert()
            copy.robot_id = previous.robot_id
            copy.stamp = previous.stamp
            copy.severity = previous.severity
            copy.code = previous.code
            copy.message = previous.message
            copy.score = previous.score
            copy.features = previous.features
            msg.recent_alerts.append(copy)
        self._state_pub.publish(msg)

    def destroy_node(self):
        self.store.close()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MonitorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
