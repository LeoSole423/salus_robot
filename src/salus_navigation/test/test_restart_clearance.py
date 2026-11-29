"""Exercise restart clearance with occupied, unknown and stale costmaps."""

from dataclasses import replace
import math

import pytest

from salus_navigation.path_health import CostmapView
from salus_navigation.restart_clearance import RestartEnvelope, restart_arc_is_clear


def grid(*cells, stamp=10.):
    data = bytearray(60 * 60)
    for x, y, value in cells:
        col, row = math.floor((x + 3.) / .1), math.floor((y + 3.) / .1)
        data[row * 60 + col] = value
    return CostmapView(.1, 60, 60, -3., -3., stamp, data)


def check(costmap, **kwargs):
    settings = {"x": 0., "y": 0., "yaw": 0., "curvature": 0., "now_s": 10.}
    return restart_arc_is_clear(costmap, **{**settings, **kwargs})


def test_restart_distance_covers_reaction_and_braking_at_1_2_mps():
    assert RestartEnvelope().distance_m == pytest.approx(1.2)
    assert check(grid())
    assert not check(grid((2.35, 0., 254)))
    assert check(grid((2.35, 0., 254)), envelope=RestartEnvelope(deceleration_mps2=1.5))
    assert not check(grid(), envelope=RestartEnvelope(speed_mps=.8))


def test_turn_checks_swept_outer_edge_instead_of_straight_ribbon():
    obstacle = grid((2.05, 1.05, 254))
    assert check(obstacle)
    assert not check(obstacle, curvature=.35)
    assert check(obstacle, curvature=-.35)


@pytest.mark.parametrize("value", [253, 254, 255])
def test_inscribed_lethal_and_unknown_cells_veto_restart(value):
    assert not check(grid((1.8, .15, value)))


def test_invalid_map_inputs_fail_closed():
    assert not check(grid(stamp=8.))
    assert not check(grid(stamp=10.1))
    assert not check(grid(), x=2.5)
    assert not check(replace(grid(), data=[]))
    assert not check(grid(), curvature=float("nan"))
