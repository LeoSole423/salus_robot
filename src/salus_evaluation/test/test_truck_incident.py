import pytest

from salus_evaluation.truck_incident import (
    PROFILES, SEEDS, Vehicle, emergency_stop_is_clear, sensitivity_trials,
    stopping_distance, trial,
)


@pytest.mark.parametrize("seed", SEEDS)
def test_combined_blocks_advancement_until_validated_and_improves_stopping(seed):
    base = trial("truck", PROFILES["base"], seed)
    improved = trial("truck", PROFILES["combined"], seed)
    assert base["pre_validation_advance_commands"] > 0
    assert improved["pre_validation_advance_commands"] == 0
    assert improved["brake_samples"] > 0
    assert improved["stop_distance_m"] < base["stop_distance_m"]
    assert improved["minimum_clearance_m"] > base["minimum_clearance_m"]
    assert improved["intervention"] and not improved["contact"]


@pytest.mark.parametrize("variant", ("stop", "combined"))
def test_bypass_requires_fresh_inputs_and_clear_prediction(variant):
    profile = PROFILES[variant]
    valid = trial("bypass", profile, 29)
    stale = trial("bypass", profile, 29, stale=True)
    blocked = trial("blocked", profile, 29)
    assert valid["bypass_speed_mps"] == 1.2
    assert valid["auto_resumed"] and valid["completed"] and not valid["contact"]
    assert stale["intervention"] and not stale["auto_resumed"]
    assert blocked["intervention"] and not blocked["auto_resumed"]


def test_open_route_and_braking_calibration():
    times = {trial("clear", p, 29)["elapsed_s"] for p in PROFILES.values()}
    assert len(times) == 1
    assert stopping_distance(.8, 1.1) < stopping_distance(1.2, 1.1)
    assert stopping_distance(1.2, 1.1) < stopping_distance(1.6, 1.1)


def test_sensitivity_matrix_keeps_latched_profiles_safe_across_braking_rates():
    rows = sensitivity_trials()
    assert len(rows) == 180
    for row in rows:
        if row["variant"] not in ("stop", "combined"):
            continue
        assert row["pre_validation_advance_commands"] == 0
        assert not row["contact"]
        if row["stale"] or row["scene"] == "blocked":
            assert row["intervention"] and not row["auto_resumed"]
        elif row["scene"] == "bypass":
            assert row["completed"] and row["auto_resumed"]


def test_emergency_stop_rejects_straight_approach_without_braking_room():
    assert emergency_stop_is_clear(Vehicle(x=10, speed=1.2), 0, 14, 1.25, 0, .8)
    assert not emergency_stop_is_clear(Vehicle(x=12, speed=1.2), 0, 14, 1.25, 0, .8)
