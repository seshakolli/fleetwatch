"""ROS 2 wrapper around SimRobot. One process per robot."""

from __future__ import annotations

from fleet_common.codes import FAULT_NAMES, FaultKind
from fleet_common.qos import heartbeat_qos, telemetry_qos
from fleet_common.topics import heartbeat_topic, inject_fault_service, telemetry_topic
from fleet_interfaces.msg import Heartbeat, Telemetry
from fleet_interfaces.srv import InjectFault
from fleet_sim.robot import RobotConfig, SimRobot, parse_waypoints

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


def _now_seconds(node: Node) -> float:
    return node.get_clock().now().nanoseconds / 1e9


class RobotNode(Node):
    def __init__(self) -> None:
        super().__init__("robot")
        self.declare_parameter("robot_id", "amr_01")
        self.declare_parameter("x0", 2.0)
        self.declare_parameter("y0", 2.0)
        self.declare_parameter("yaw0", 0.0)
        self.declare_parameter("waypoints", [2.0, 2.0, 16.0, 2.0, 16.0, 10.0, 2.0, 10.0])
        self.declare_parameter("dock_x", 1.0)
        self.declare_parameter("dock_y", 1.0)
        self.declare_parameter("cruise_speed", 0.8)
        self.declare_parameter("max_yaw_rate", 1.4)
        self.declare_parameter("battery_initial", 100.0)
        self.declare_parameter("drain_moving_per_sec", 0.08)
        self.declare_parameter("drain_idle_per_sec", 0.015)
        self.declare_parameter("charge_per_sec", 8.0)
        self.declare_parameter("charge_threshold", 18.0)
        self.declare_parameter("charge_resume", 90.0)
        self.declare_parameter("telemetry_hz", 10.0)
        self.declare_parameter("heartbeat_hz", 1.0)
        self.declare_parameter("startup_fault", "")
        self.declare_parameter("startup_fault_delay_sec", 0.0)
        self.declare_parameter("startup_fault_duration_sec", 0.0)

        robot_id = str(self.get_parameter("robot_id").value)
        waypoints = parse_waypoints([float(v) for v in self.get_parameter("waypoints").value])
        config = RobotConfig(
            robot_id=robot_id,
            x=float(self.get_parameter("x0").value),
            y=float(self.get_parameter("y0").value),
            yaw=float(self.get_parameter("yaw0").value),
            waypoints=waypoints,
            dock=(
                float(self.get_parameter("dock_x").value),
                float(self.get_parameter("dock_y").value),
            ),
            cruise_speed=float(self.get_parameter("cruise_speed").value),
            max_yaw_rate=float(self.get_parameter("max_yaw_rate").value),
            battery_percent=float(self.get_parameter("battery_initial").value),
            drain_moving_per_sec=float(self.get_parameter("drain_moving_per_sec").value),
            drain_idle_per_sec=float(self.get_parameter("drain_idle_per_sec").value),
            charge_per_sec=float(self.get_parameter("charge_per_sec").value),
            charge_threshold=float(self.get_parameter("charge_threshold").value),
            charge_resume=float(self.get_parameter("charge_resume").value),
        )
        self.robot_id = robot_id
        self.robot = SimRobot(config)
        self._seq = 0
        self._last_step = _now_seconds(self)
        self._started_at = self._last_step
        self._startup_fault = str(self.get_parameter("startup_fault").value).strip()
        self._startup_delay = float(self.get_parameter("startup_fault_delay_sec").value)
        self._startup_duration = float(self.get_parameter("startup_fault_duration_sec").value)
        self._startup_applied = self._startup_fault == ""

        self._telemetry_pub = self.create_publisher(
            Telemetry, telemetry_topic(robot_id), telemetry_qos()
        )
        self._heartbeat_pub = self.create_publisher(
            Heartbeat, heartbeat_topic(robot_id), heartbeat_qos()
        )
        self.create_service(
            InjectFault,
            inject_fault_service(robot_id),
            self._on_inject,
        )

        telemetry_hz = max(1.0, float(self.get_parameter("telemetry_hz").value))
        heartbeat_hz = max(0.2, float(self.get_parameter("heartbeat_hz").value))
        self._heartbeat_interval = 1.0 / heartbeat_hz
        self.create_timer(0.05, self._on_step)
        self.create_timer(1.0 / telemetry_hz, self._on_telemetry)
        self.get_logger().info(
            f"{robot_id} online at ({config.x:.1f}, {config.y:.1f}) "
            f"battery {config.battery_percent:.0f}%"
        )

    def _on_step(self) -> None:
        now = _now_seconds(self)
        dt = min(0.2, max(0.0, now - self._last_step))
        self._last_step = now
        self._maybe_startup_fault(now)
        self.robot.step(dt, now)
        if self.robot.consume_heartbeat(now, self._heartbeat_interval):
            self._on_heartbeat()

    def _maybe_startup_fault(self, now: float) -> None:
        if self._startup_applied:
            return
        if now < self._started_at + self._startup_delay:
            return
        message = self.robot.apply_fault(self._startup_fault, now, self._startup_duration)
        self._startup_applied = True
        self.get_logger().warning(f"{self.robot_id} startup fault: {message}")

    def _on_telemetry(self) -> None:
        robot = self.robot
        msg = Telemetry()
        msg.robot_id = self.robot_id
        msg.stamp = self.get_clock().now().to_msg()
        msg.x = robot.x
        msg.y = robot.y
        msg.yaw = robot.yaw
        msg.battery_percent = float(robot.battery)
        msg.linear_speed = float(robot.linear_speed)
        msg.angular_speed = float(robot.angular_speed)
        msg.status = int(robot.status)
        msg.dock_x = robot.config.dock[0]
        msg.dock_y = robot.config.dock[1]
        self._telemetry_pub.publish(msg)

    def _on_heartbeat(self) -> None:
        if not self.robot.heartbeat_enabled():
            return
        self._seq += 1
        msg = Heartbeat()
        msg.robot_id = self.robot_id
        msg.stamp = self.get_clock().now().to_msg()
        msg.sequence = self._seq
        self._heartbeat_pub.publish(msg)

    def _on_inject(self, request: InjectFault.Request, response: InjectFault.Response):
        try:
            kind = FaultKind(int(request.fault))
        except ValueError:
            response.success = False
            response.message = f"unknown fault code {request.fault}"
            return response
        if kind == FaultKind.NONE:
            response.success = False
            response.message = "fault NONE is not an injection"
            return response
        try:
            response.message = self.robot.apply_fault(
                FAULT_NAMES[kind], _now_seconds(self), float(request.duration_sec)
            )
        except Exception as exc:  # a bad injection must not take the robot down
            response.success = False
            response.message = str(exc)
            self.get_logger().error(f"{self.robot_id} inject failed: {exc}")
            return response
        response.success = True
        self.get_logger().warning(f"{self.robot_id} {response.message}")
        return response


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RobotNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
