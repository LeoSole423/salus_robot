"""Evaluate the evidence required to release a latched remote stop."""

from dataclasses import dataclass
from math import isfinite


SIM_STATIONARY_LIMIT_MPS = 0.02


@dataclass(frozen=True, slots=True)
class RearmEvidence:
    stop_active: bool
    telemetry_fresh: bool
    measured_speed_mps: float | None
    navigation_idle: bool
    manual_neutral: bool


def rearm_block_reason(
    evidence: RearmEvidence, *, stationary_limit_mps: float,
) -> str | None:
    """Return the first condition preventing rearm, or None if all are met."""
    if not isfinite(stationary_limit_mps) or stationary_limit_mps < 0.0:
        raise ValueError("stationary limit must be finite and nonnegative")
    if not evidence.stop_active:
        return "STOP_NOT_ACTIVE"
    speed = evidence.measured_speed_mps
    if not evidence.telemetry_fresh or speed is None or not isfinite(speed):
        return "TELEMETRY_UNAVAILABLE"
    if abs(speed) > stationary_limit_mps:
        return "VEHICLE_MOVING"
    if not evidence.navigation_idle:
        return "NAVIGATION_NOT_IDLE"
    if not evidence.manual_neutral:
        return "MANUAL_NOT_NEUTRAL"
    return None
