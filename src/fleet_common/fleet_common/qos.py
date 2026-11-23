"""QoS profiles for the fleet graph.

rclpy is imported inside each function so the rest of fleet_common can be
unit-tested on a machine that does not have ROS installed.
"""


def _qos_types():
    from rclpy.qos import (
        DurabilityPolicy,
        HistoryPolicy,
        QoSProfile,
        ReliabilityPolicy,
    )

    return QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy


def telemetry_qos():
    """Best effort. The next pose replaces a dropped one; do not retransmit it."""
    QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy = _qos_types()
    return QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT,
        history=HistoryPolicy.KEEP_LAST,
        depth=10,
        durability=DurabilityPolicy.VOLATILE,
    )


def heartbeat_qos():
    """Best effort. A reliable writer would hide the loss this signal exists to show."""
    QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy = _qos_types()
    return QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT,
        history=HistoryPolicy.KEEP_LAST,
        depth=5,
        durability=DurabilityPolicy.VOLATILE,
    )


def alert_qos():
    """Reliable, volatile. Missed alerts are a product failure; stale replay is not helpful."""
    QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy = _qos_types()
    return QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        history=HistoryPolicy.KEEP_LAST,
        depth=50,
        durability=DurabilityPolicy.VOLATILE,
    )


def state_qos():
    """Reliable keep-last 1, transient local, so a late operator UI renders immediately."""
    QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy = _qos_types()
    return QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )
