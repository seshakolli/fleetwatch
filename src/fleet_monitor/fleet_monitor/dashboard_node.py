"""Small operator page. Subscribes to the latched fleet snapshot and serves it as JSON."""

from __future__ import annotations

import copy
import json
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse

from fleet_common.codes import STATUS_NAMES, AlertCode, Severity, Status
from fleet_common.qos import alert_qos, state_qos
from fleet_common.topics import FLEET_ALERTS, FLEET_ANOMALY, FLEET_STATE
from fleet_interfaces.msg import Alert, FleetAnomaly, FleetState

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


def _load_page() -> bytes:
    path = Path(__file__).with_name("dashboard.html")
    return path.read_text(encoding="utf-8").encode("utf-8")


def _stamp_seconds(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def _state_payload(msg: FleetState) -> dict:
    robots = []
    for robot in msg.robots:
        status = int(robot.status)
        robots.append(
            {
                "robot_id": robot.robot_id,
                "x": robot.x,
                "y": robot.y,
                "yaw": robot.yaw,
                "battery_percent": robot.battery_percent,
                "linear_speed": robot.linear_speed,
                "status": status,
                "status_name": STATUS_NAMES.get(Status(status), str(status)),
                "heartbeat_ok": bool(robot.heartbeat_ok),
                "seconds_since_heartbeat": robot.seconds_since_heartbeat,
                "online": bool(robot.online),
                "low_battery": bool(robot.low_battery),
                "critical_battery": bool(robot.critical_battery),
                "stuck": bool(robot.stuck),
                "dock_x": robot.dock_x,
                "dock_y": robot.dock_y,
            }
        )
    alerts = []
    for alert in msg.recent_alerts:
        code = int(alert.code)
        severity = int(alert.severity)
        try:
            code_name = AlertCode(code).name
        except ValueError:
            code_name = str(code)
        try:
            severity_name = Severity(severity).name
        except ValueError:
            severity_name = str(severity)
        alerts.append(
            {
                "robot_id": alert.robot_id,
                "severity": severity,
                "severity_name": severity_name,
                "code": code,
                "code_name": code_name,
                "message": alert.message,
                "features": alert.features,
                "score": alert.score,
                "stamp": _stamp_seconds(alert.stamp),
            }
        )
    return {
        "waiting": False,
        "stamp": _stamp_seconds(msg.stamp),
        "robot_count": int(msg.robot_count),
        "online_count": int(msg.online_count),
        "active_alert_count": int(msg.active_alert_count),
        "robots": robots,
        "recent_alerts": alerts,
    }


class DashboardNode(Node):
    def __init__(self) -> None:
        super().__init__("fleet_dashboard")
        self.declare_parameter("host", "0.0.0.0")
        self.declare_parameter("port", 8765)
        self._lock = threading.Lock()
        self._payload = {
            "waiting": True,
            "stamp": 0.0,
            "robot_count": 0,
            "online_count": 0,
            "active_alert_count": 0,
            "robots": [],
            "recent_alerts": [],
        }
        self._by_robot: dict[str, dict] = {}
        self._anomaly_alerts: list[dict] = []
        self.create_subscription(FleetState, FLEET_STATE, self._on_state, state_qos())
        self.create_subscription(FleetAnomaly, FLEET_ANOMALY, self._on_anomaly, state_qos())
        self.create_subscription(Alert, FLEET_ALERTS, self._on_alert, alert_qos())

        host = str(self.get_parameter("host").value)
        port = int(self.get_parameter("port").value)
        handler = self._make_handler()
        self._httpd = ThreadingHTTPServer((host, port), handler)
        self._thread = threading.Thread(target=self._httpd.serve_forever, name="dashboard-http", daemon=True)
        self._thread.start()
        shown = "127.0.0.1" if host in ("0.0.0.0", "::") else host
        self.get_logger().info(f"dashboard http://{shown}:{port}")

    def _on_state(self, msg: FleetState) -> None:
        payload = _state_payload(msg)
        with self._lock:
            self._payload = payload

    def _on_anomaly(self, msg: FleetAnomaly) -> None:
        by_robot = {
            robot.robot_id: {
                "score": float(robot.score),
                "active": bool(robot.active),
                "top_features": robot.top_features,
            }
            for robot in msg.robots
        }
        with self._lock:
            self._by_robot = by_robot

    def _on_alert(self, msg: Alert) -> None:
        if int(msg.code) not in (int(AlertCode.ANOMALY), int(AlertCode.ANOMALY_CLEARED)):
            return
        try:
            code_name = AlertCode(int(msg.code)).name
        except ValueError:
            code_name = str(int(msg.code))
        item = {
            "robot_id": msg.robot_id,
            "severity": int(msg.severity),
            "severity_name": Severity(int(msg.severity)).name,
            "code": int(msg.code),
            "code_name": code_name,
            "message": msg.message,
            "features": msg.features,
            "score": float(msg.score),
            "stamp": _stamp_seconds(msg.stamp),
        }
        with self._lock:
            self._anomaly_alerts.append(item)
            del self._anomaly_alerts[:-40]

    def snapshot(self) -> dict:
        with self._lock:
            payload = copy.deepcopy(self._payload)
            by_robot = dict(self._by_robot)
            extra = list(self._anomaly_alerts)
        for robot in payload["robots"]:
            info = by_robot.get(robot["robot_id"])
            robot["anomaly"] = bool(info and info["active"])
            robot["anomaly_score"] = float(info["score"]) if info else 0.0
            robot["anomaly_features"] = info["top_features"] if info else ""
        seen = {(alert["robot_id"], alert["code"], alert["message"]) for alert in payload["recent_alerts"]}
        for alert in extra:
            key = (alert["robot_id"], alert["code"], alert["message"])
            if key not in seen:
                payload["recent_alerts"].append(alert)
                seen.add(key)
        return payload

    def _make_handler(self):
        node = self

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):  # noqa: N802
                path = urlparse(self.path).path
                if path == "/":
                    self._send(200, "text/html; charset=utf-8", _load_page())
                    return
                if path == "/api/health":
                    body = json.dumps({"ok": True}).encode("utf-8")
                    self._send(200, "application/json", body)
                    return
                if path == "/api/state":
                    body = json.dumps(node.snapshot()).encode("utf-8")
                    self._send(200, "application/json", body)
                    return
                self._send(404, "text/plain; charset=utf-8", b"not found")

            def _send(self, status: int, content_type: str, body: bytes) -> None:
                self.send_response(status)
                self.send_header("Content-Type", content_type)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)

            def log_message(self, fmt: str, *args) -> None:
                return

        return Handler

    def destroy_node(self):
        self._httpd.shutdown()
        self._httpd.server_close()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DashboardNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
