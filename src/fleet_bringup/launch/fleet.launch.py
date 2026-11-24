"""Start N kinematic robots, the fleet monitor, and the operator dashboard."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


PRESETS = [
    {
        "robot_id": "amr_01",
        "x0": 2.0,
        "y0": 2.0,
        "yaw0": 0.0,
        "battery_initial": 96.0,
        "waypoints": [2.0, 2.0, 16.0, 2.0, 16.0, 10.0, 2.0, 10.0],
        "dock_x": 1.0,
        "dock_y": 1.0,
    },
    {
        "robot_id": "amr_02",
        "x0": 8.0,
        "y0": 4.0,
        "yaw0": 1.0,
        "battery_initial": 88.0,
        "waypoints": [8.0, 4.0, 18.0, 6.0, 12.0, 16.0, 4.0, 14.0],
        "dock_x": 1.0,
        "dock_y": 1.0,
    },
    {
        "robot_id": "amr_03",
        "x0": 14.0,
        "y0": 14.0,
        "yaw0": -1.2,
        "battery_initial": 73.0,
        "waypoints": [14.0, 14.0, 6.0, 16.0, 4.0, 6.0, 14.0, 4.0],
        "dock_x": 18.5,
        "dock_y": 18.5,
    },
    {
        "robot_id": "amr_04",
        "x0": 5.0,
        "y0": 16.0,
        "yaw0": 0.4,
        "battery_initial": 64.0,
        "waypoints": [5.0, 16.0, 16.0, 16.0, 16.0, 8.0, 5.0, 8.0],
        "dock_x": 18.5,
        "dock_y": 18.5,
    },
]

# demo_profile:=anomaly is a fault the rules do not see: the battery drains
# several times too fast, but it stays well above the 20% warning.
ANOMALY_PROFILE = {
    "amr_02": {
        "startup_fault": "excess_drain",
        "startup_fault_delay_sec": 8.0,
        "battery_initial": 94.0,
        "charge_threshold": 12.0,
    },
}

# demo_profile:=faults is a scripted bad day: one silent robot, one stuck,
# and one whose charge policy is set below the critical battery line.
FAULT_PROFILE = {
    "amr_02": {
        "startup_fault": "lost_heartbeat",
        "startup_fault_delay_sec": 6.0,
        "startup_fault_duration_sec": 0.0,
    },
    "amr_03": {
        "startup_fault": "stuck",
        "startup_fault_delay_sec": 8.0,
        "startup_fault_duration_sec": 0.0,
    },
    "amr_04": {
        "battery_initial": 16.0,
        "drain_moving_per_sec": 0.45,
        "charge_threshold": 6.0,
    },
}


def _robot_preset(index: int) -> dict:
    if index < len(PRESETS):
        return dict(PRESETS[index])
    slot = index - len(PRESETS)
    x = 3.0 + (slot % 3) * 5.0
    y = 3.0 + (slot // 3) * 5.0
    return {
        "robot_id": f"amr_{index + 1:02d}",
        "x0": x,
        "y0": y,
        "yaw0": 0.3,
        "battery_initial": 80.0,
        "waypoints": [x, y, min(18.0, x + 8.0), y, min(18.0, x + 8.0), min(18.0, y + 6.0), x, min(18.0, y + 6.0)],
        "dock_x": 1.0,
        "dock_y": 1.0,
    }


def _launch_setup(context, *args, **kwargs):
    del args, kwargs
    count = int(LaunchConfiguration("robot_count").perform(context))
    count = max(1, min(8, count))
    profile = LaunchConfiguration("demo_profile").perform(context).strip()
    if profile not in ("healthy", "faults", "anomaly"):
        raise RuntimeError("demo_profile must be 'healthy', 'faults', or 'anomaly'")
    port = int(LaunchConfiguration("dashboard_port").perform(context))
    db_path = LaunchConfiguration("db_path").perform(context)
    heartbeat_timeout = float(LaunchConfiguration("heartbeat_timeout_sec").perform(context))
    stuck_timeout = float(LaunchConfiguration("stuck_timeout_sec").perform(context))

    robots = [_robot_preset(index) for index in range(count)]
    if profile == "faults":
        for robot in robots:
            robot.update(FAULT_PROFILE.get(robot["robot_id"], {}))
    elif profile == "anomaly":
        for robot in robots:
            robot.update(ANOMALY_PROFILE.get(robot["robot_id"], {}))

    actions = []
    robot_ids = []
    for robot in robots:
        robot_id = robot["robot_id"]
        robot_ids.append(robot_id)
        params = {
            "robot_id": robot_id,
            "x0": float(robot["x0"]),
            "y0": float(robot["y0"]),
            "yaw0": float(robot["yaw0"]),
            "battery_initial": float(robot["battery_initial"]),
            "waypoints": [float(value) for value in robot["waypoints"]],
            "dock_x": float(robot["dock_x"]),
            "dock_y": float(robot["dock_y"]),
            "startup_fault": str(robot.get("startup_fault", "")),
            "startup_fault_delay_sec": float(robot.get("startup_fault_delay_sec", 0.0)),
            "startup_fault_duration_sec": float(robot.get("startup_fault_duration_sec", 0.0)),
        }
        if "drain_moving_per_sec" in robot:
            params["drain_moving_per_sec"] = float(robot["drain_moving_per_sec"])
        if "charge_threshold" in robot:
            params["charge_threshold"] = float(robot["charge_threshold"])
        actions.append(
            Node(
                package="fleet_sim",
                executable="robot",
                name=f"robot_{robot_id}",
                output="screen",
                parameters=[params],
            )
        )

    actions.append(
        Node(
            package="fleet_monitor",
            executable="monitor",
            name="fleet_monitor",
            output="screen",
            parameters=[
                {
                    "robot_ids": robot_ids,
                    "db_path": db_path,
                    "heartbeat_timeout_sec": heartbeat_timeout,
                    "stuck_timeout_sec": stuck_timeout,
                }
            ],
        )
    )
    actions.append(
        Node(
            package="fleet_anomaly",
            executable="anomaly",
            name="fleet_anomaly",
            output="screen",
            parameters=[{"robot_ids": robot_ids}],
        )
    )
    actions.append(
        Node(
            package="fleet_monitor",
            executable="dashboard",
            name="fleet_dashboard",
            output="screen",
            parameters=[{"host": "0.0.0.0", "port": port}],
        )
    )
    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("robot_count", default_value="4"),
            DeclareLaunchArgument("demo_profile", default_value="healthy"),
            DeclareLaunchArgument("dashboard_port", default_value="8765"),
            DeclareLaunchArgument("db_path", default_value="/tmp/fleetwatch/fleet.db"),
            DeclareLaunchArgument("heartbeat_timeout_sec", default_value="3.0"),
            DeclareLaunchArgument("stuck_timeout_sec", default_value="6.0"),
            DeclareLaunchArgument("localhost_only", default_value="true"),
            SetEnvironmentVariable(
                "ROS_AUTOMATIC_DISCOVERY_RANGE",
                "LOCALHOST",
                condition=IfCondition(LaunchConfiguration("localhost_only")),
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )
