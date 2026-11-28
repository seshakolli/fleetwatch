"""The Python enums and the generated messages are one contract.

Skipped when the workspace has not been built and sourced.

A module-level pytest.importorskip() is unsafe here: ROS 2's launch_testing
pytest plugin imports every test module while looking for
generate_test_description, and it only catches Exception. importorskip raises
Skipped (a BaseException), which aborts collection of the rest of the suite
and makes pytest exit 5 with "1 skipped".
"""

import pytest

from fleet_common.codes import AlertCode, FaultKind, Severity, Status

try:
    from fleet_interfaces.msg import Alert, Telemetry
    from fleet_interfaces.srv import InjectFault
except ImportError:
    Alert = Telemetry = InjectFault = None  # type: ignore[misc, assignment]

pytestmark = pytest.mark.skipif(
    Alert is None,
    reason="fleet_interfaces is not built yet",
)


def test_status_and_alert_codes_match_the_messages():
    assert Telemetry.IDLE == int(Status.IDLE)
    assert Telemetry.MOVING == int(Status.MOVING)
    assert Telemetry.CHARGING == int(Status.CHARGING)
    assert Telemetry.FAULT == int(Status.FAULT)
    assert Telemetry.OFFLINE == int(Status.OFFLINE)

    assert Alert.INFO == int(Severity.INFO)
    assert Alert.WARN == int(Severity.WARN)
    assert Alert.CRITICAL == int(Severity.CRITICAL)
    assert Alert.HEARTBEAT_LOST == int(AlertCode.HEARTBEAT_LOST)
    assert Alert.LOW_BATTERY == int(AlertCode.LOW_BATTERY)
    assert Alert.CRITICAL_BATTERY == int(AlertCode.CRITICAL_BATTERY)
    assert Alert.STUCK == int(AlertCode.STUCK)
    assert Alert.HEARTBEAT_RESTORED == int(AlertCode.HEARTBEAT_RESTORED)
    assert Alert.BATTERY_RECOVERED == int(AlertCode.BATTERY_RECOVERED)
    assert Alert.STUCK_CLEARED == int(AlertCode.STUCK_CLEARED)
    assert Alert.ANOMALY == int(AlertCode.ANOMALY)
    assert Alert.ANOMALY_CLEARED == int(AlertCode.ANOMALY_CLEARED)

    request = InjectFault.Request
    assert request.NONE == int(FaultKind.NONE)
    assert request.DEAD_BATTERY == int(FaultKind.DEAD_BATTERY)
    assert request.LOST_HEARTBEAT == int(FaultKind.LOST_HEARTBEAT)
    assert request.STUCK == int(FaultKind.STUCK)
    assert request.CLEAR == int(FaultKind.CLEAR)
    assert request.EXCESS_DRAIN == int(FaultKind.EXCESS_DRAIN)
    assert request.WHEEL_SLIP == int(FaultKind.WHEEL_SLIP)
    assert request.HEARTBEAT_JITTER == int(FaultKind.HEARTBEAT_JITTER)
