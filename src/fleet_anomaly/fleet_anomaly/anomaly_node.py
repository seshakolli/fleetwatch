"""Score each robot's recent window and publish ANOMALY beside the rule monitor.

This node does not import FleetTracker. A heartbeat timeout is still the
monitor's job. The model only speaks when a window is far from the nominal cloud.
"""

from __future__ import annotations

from pathlib import Path

from fleet_anomaly.features import FeatureWindow, TelemetryPoint
from fleet_anomaly.model import AnomalyModel, load_model
from fleet_common.codes import AlertCode, Severity
from fleet_common.qos import alert_qos, heartbeat_qos, state_qos, telemetry_qos
from fleet_common.topics import FLEET_ALERTS, FLEET_ANOMALY, heartbeat_topic, telemetry_topic
from fleet_interfaces.msg import Alert, AnomalyStatus, FleetAnomaly, Heartbeat, Telemetry

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


def _now_seconds(node: Node) -> float:
    return node.get_clock().now().nanoseconds / 1e9


def _default_model_path() -> str:
    return str(Path(__file__).resolve().parent / "models" / "anomaly.joblib")


class _RobotScore:
    def __init__(self, window: FeatureWindow):
        self.window = window
        self.active = False
        self.quiet_windows = 0
        self.clear_windows = 0
        self.max_score = 0.0
        self.latest_score = 0.0
        self.latest_features = ""
        self.latest_message = ""
        self.announced_clear = False


class AnomalyNode(Node):
    def __init__(self) -> None:
        super().__init__("fleet_anomaly")
        self.declare_parameter("robot_ids", ["amr_01"])
        self.declare_parameter("model_path", "")
        self.declare_parameter("quiet_windows_to_clear", 2)
        self.declare_parameter("nominal_windows_required", 8)

        robot_ids = [str(robot_id) for robot_id in self.get_parameter("robot_ids").value if robot_id]
        if not robot_ids:
            raise RuntimeError("fleet_anomaly requires at least one robot_ids entry")
        model_path = str(self.get_parameter("model_path").value).strip() or _default_model_path()
        self.model: AnomalyModel = load_model(model_path)
        self._quiet_needed = int(self.get_parameter("quiet_windows_to_clear").value)
        self._nominal_needed = int(self.get_parameter("nominal_windows_required").value)
        self._robots = {
            robot_id: _RobotScore(FeatureWindow(self.model.window_sec)) for robot_id in robot_ids
        }
        self._alert_pub = self.create_publisher(Alert, FLEET_ALERTS, alert_qos())
        self._state_pub = self.create_publisher(FleetAnomaly, FLEET_ANOMALY, state_qos())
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
        self.create_timer(1.0, self._on_score)
        self.get_logger().info(
            f"anomaly model {self.model.version} threshold={self.model.threshold:.3f} "
            f"window={self.model.window_sec:.0f}s robots={', '.join(robot_ids)}"
        )

    def _on_telemetry(self, robot_id: str, msg: Telemetry) -> None:
        track = self._robots.get(robot_id)
        if track is None:
            return
        track.window.add_telemetry(
            TelemetryPoint(
                t=_now_seconds(self),
                x=float(msg.x),
                y=float(msg.y),
                battery_percent=float(msg.battery_percent),
                reported_speed=float(msg.linear_speed),
                status=int(msg.status),
            )
        )

    def _on_heartbeat(self, robot_id: str, msg: Heartbeat) -> None:
        del msg
        track = self._robots.get(robot_id)
        if track is None:
            return
        track.window.add_heartbeat(_now_seconds(self))

    def _on_score(self) -> None:
        for robot_id, track in self._robots.items():
            vector = track.window.vector()
            if vector is None:
                continue
            scored = self.model.score(vector)
            track.latest_score = scored.value
            track.latest_features = scored.top_features
            track.max_score = max(track.max_score, scored.value)
            if scored.active:
                track.quiet_windows = 0
                track.announced_clear = False
                if not track.active:
                    track.active = True
                    message = f"anomaly score {scored.value:.2f}"
                    if scored.top_features:
                        message = f"{message}; {scored.top_features}"
                    track.latest_message = message
                    self._publish_alert(
                        robot_id,
                        AlertCode.ANOMALY,
                        Severity.WARN,
                        message,
                        scored.value,
                        scored.top_features,
                    )
            else:
                track.clear_windows += 1
                if track.active:
                    track.quiet_windows += 1
                    if track.quiet_windows >= self._quiet_needed:
                        track.active = False
                        message = f"anomaly cleared at score {scored.value:.2f}"
                        track.latest_message = message
                        self._publish_alert(
                            robot_id,
                            AlertCode.ANOMALY_CLEARED,
                            Severity.INFO,
                            message,
                            scored.value,
                            scored.top_features,
                        )
                elif (
                    not track.announced_clear
                    and track.clear_windows >= self._nominal_needed
                ):
                    track.announced_clear = True
                    self.get_logger().info(
                        f"FLEET_NOMINAL robot={robot_id} windows={track.clear_windows} "
                        f"max_score={track.max_score:.3f} threshold={self.model.threshold:.3f}"
                    )
        self._publish_state()

    def _publish_alert(
        self,
        robot_id: str,
        code: AlertCode,
        severity: Severity,
        message: str,
        score: float,
        features: str,
    ) -> None:
        msg = Alert()
        msg.robot_id = robot_id
        msg.stamp = self.get_clock().now().to_msg()
        msg.severity = int(severity)
        msg.code = int(code)
        msg.message = message
        msg.score = float(score)
        msg.features = features
        self._alert_pub.publish(msg)
        self.get_logger().warning(
            f"FLEET_ALERT code={code.name} robot={robot_id} score={score:.3f} {features}".rstrip()
        )

    def _publish_state(self) -> None:
        msg = FleetAnomaly()
        msg.stamp = self.get_clock().now().to_msg()
        for robot_id, track in self._robots.items():
            if track.clear_windows == 0 and not track.active:
                continue
            item = AnomalyStatus()
            item.robot_id = robot_id
            item.score = float(track.latest_score)
            item.active = track.active
            item.top_features = track.latest_features
            item.message = track.latest_message
            msg.robots.append(item)
        self._state_pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = AnomalyNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
