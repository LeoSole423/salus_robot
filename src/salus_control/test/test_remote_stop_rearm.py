from dataclasses import replace

import pytest

from salus_control.remote_stop_rearm import RearmEvidence, rearm_block_reason


READY = RearmEvidence(
    stop_active=True,
    telemetry_fresh=True,
    measured_speed_mps=0.0,
    navigation_idle=True,
    manual_neutral=True,
)


@pytest.mark.parametrize(
    "changes, reason",
    [
        ({}, None),
        ({"stop_active": False}, "STOP_NOT_ACTIVE"),
        ({"telemetry_fresh": False}, "TELEMETRY_UNAVAILABLE"),
        ({"measured_speed_mps": None}, "TELEMETRY_UNAVAILABLE"),
        ({"measured_speed_mps": float("nan")}, "TELEMETRY_UNAVAILABLE"),
        ({"measured_speed_mps": -0.2}, "VEHICLE_MOVING"),
        ({"navigation_idle": False}, "NAVIGATION_NOT_IDLE"),
        ({"manual_neutral": False}, "MANUAL_NOT_NEUTRAL"),
    ],
)
def test_rearm_requires_positive_evidence(changes, reason):
    assert rearm_block_reason(replace(READY, **changes), stationary_limit_mps=0.02) == reason


@pytest.mark.parametrize("limit", [-0.01, float("inf"), float("nan")])
def test_invalid_stationary_limit_cannot_authorize_rearm(limit):
    with pytest.raises(ValueError):
        rearm_block_reason(READY, stationary_limit_mps=limit)
