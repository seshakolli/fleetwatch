"""Topic names stay safe to put on the graph."""

import pytest

from fleet_common.codes import FAULT_NAMES, NAME_TO_FAULT
from fleet_common.topics import (
    check_robot_id,
    heartbeat_topic,
    inject_fault_service,
    telemetry_topic,
)


def test_topic_names_are_absolute():
    assert telemetry_topic("amr_01") == "/fleet/amr_01/telemetry"
    assert heartbeat_topic("amr_01") == "/fleet/amr_01/heartbeat"
    assert inject_fault_service("amr_01") == "/fleet/amr_01/inject_fault"


def test_fault_names_round_trip():
    assert set(NAME_TO_FAULT) == {
        "dead_battery",
        "lost_heartbeat",
        "stuck",
        "clear",
        "excess_drain",
        "wheel_slip",
        "heartbeat_jitter",
    }
    for kind, name in FAULT_NAMES.items():
        assert NAME_TO_FAULT[name] is kind


def test_robot_ids_reject_path_characters():
    with pytest.raises(ValueError):
        check_robot_id("amr/01")
    with pytest.raises(ValueError):
        telemetry_topic("amr 01")
