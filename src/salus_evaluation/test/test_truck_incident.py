import pytest

from salus_evaluation.truck_incident import PROFILES, SEEDS, stopping_distance, trial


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
    assert valid["auto_resumed"] and valid["completed"] and not valid["contact"]
    assert stale["intervention"] and not stale["auto_resumed"]
    assert blocked["intervention"] and not blocked["auto_resumed"]


def test_open_route_and_braking_calibration():
    times = {trial("clear", p, 29)["elapsed_s"] for p in PROFILES.values()}
    assert len(times) == 1
    assert stopping_distance(.8, 1.1) < stopping_distance(1.2, 1.1)
    assert stopping_distance(1.2, 1.1) < stopping_distance(1.6, 1.1)
