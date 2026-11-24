"""Numeric codes that must match fleet_interfaces.

The message definitions are the wire contract. These enums are the same
numbers, so the tracker can be tested without generating messages. A sourced
workspace test checks the two copies against each other.
"""

from enum import IntEnum


class Status(IntEnum):
    IDLE = 0
    MOVING = 1
    CHARGING = 2
    FAULT = 3
    OFFLINE = 4


class Severity(IntEnum):
    INFO = 0
    WARN = 1
    CRITICAL = 2


class AlertCode(IntEnum):
    HEARTBEAT_LOST = 1
    LOW_BATTERY = 2
    CRITICAL_BATTERY = 3
    STUCK = 4
    HEARTBEAT_RESTORED = 5
    BATTERY_RECOVERED = 6
    STUCK_CLEARED = 7
    ANOMALY = 8
    ANOMALY_CLEARED = 9


class FaultKind(IntEnum):
    NONE = 0
    DEAD_BATTERY = 1
    LOST_HEARTBEAT = 2
    STUCK = 3
    CLEAR = 4
    EXCESS_DRAIN = 5
    WHEEL_SLIP = 6
    HEARTBEAT_JITTER = 7


FAULT_NAMES = {
    FaultKind.DEAD_BATTERY: "dead_battery",
    FaultKind.LOST_HEARTBEAT: "lost_heartbeat",
    FaultKind.STUCK: "stuck",
    FaultKind.CLEAR: "clear",
    FaultKind.EXCESS_DRAIN: "excess_drain",
    FaultKind.WHEEL_SLIP: "wheel_slip",
    FaultKind.HEARTBEAT_JITTER: "heartbeat_jitter",
}

NAME_TO_FAULT = {name: kind for kind, name in FAULT_NAMES.items()}

STATUS_NAMES = {status: status.name for status in Status}
SEVERITY_NAMES = {severity: severity.name for severity in Severity}
