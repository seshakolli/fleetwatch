"""Absolute topic and service names. Robot ids are restricted so they are safe in a name."""

import re

FLEET_ALERTS = "/fleet/alerts"
FLEET_STATE = "/fleet/state"
FLEET_ANOMALY = "/fleet/anomaly"

_ROBOT_ID = re.compile(r"^[A-Za-z_][A-Za-z0-9_]*$")


def check_robot_id(robot_id: str) -> str:
    if not isinstance(robot_id, str) or _ROBOT_ID.match(robot_id) is None:
        raise ValueError(
            f"invalid robot id {robot_id!r}; use [A-Za-z_][A-Za-z0-9_]*"
        )
    return robot_id


def telemetry_topic(robot_id: str) -> str:
    return f"/fleet/{check_robot_id(robot_id)}/telemetry"


def heartbeat_topic(robot_id: str) -> str:
    return f"/fleet/{check_robot_id(robot_id)}/heartbeat"


def inject_fault_service(robot_id: str) -> str:
    return f"/fleet/{check_robot_id(robot_id)}/inject_fault"
