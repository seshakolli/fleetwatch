"""Kinematic robot simulator. SimRobot itself does not import rclpy."""

from fleet_sim.robot import RobotConfig, SimRobot, parse_waypoints

__all__ = ["RobotConfig", "SimRobot", "parse_waypoints"]
