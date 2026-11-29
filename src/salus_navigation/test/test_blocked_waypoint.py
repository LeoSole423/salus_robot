from dataclasses import replace

from salus_navigation.blocked_waypoint import WaypointOccupancy
from salus_navigation.route_model import RouteWaypoint
from test_restart_clearance import grid


def test_requires_distinct_lethal_maps_and_fresh_receipt():
    evidence = WaypointOccupancy()
    point = RouteWaypoint(0., 0., 0., 36, map_x=0., map_y=0.)
    key = ("mission", 1, 36)
    evidence.observe(key, point, grid((1.35, .1, 254)), received_at=10.)
    evidence.observe(key, point, grid((1.35, .1, 254)), received_at=11.)
    assert not evidence.confirmed(key, now=11.)
    evidence.observe(key, point, grid((1.35, .1, 254), stamp=11.), received_at=11.)
    assert evidence.confirmed(key, now=11.5)
    assert not evidence.confirmed(key, now=12.)
    assert not evidence.confirmed(("mission", 2, 36), now=11.5)


def test_inflation_and_protected_checkpoints_do_not_confirm():
    point = RouteWaypoint(0., 0., 0., 36, map_x=0., map_y=0.)
    for target, cost in ((point, 253), (replace(point, role="hard"), 254),
                         (replace(point, action_json="{}"), 254),
                         (replace(point, yaw_explicit=True), 254),
                         (replace(point, key=False), 254)):
        evidence = WaypointOccupancy()
        for stamp in (10., 11.):
            evidence.observe(0, target, grid((1.35, .1, cost), stamp=stamp), received_at=stamp)
        assert not evidence.confirmed(0, now=11.)


def test_free_update_breaks_confirmation_sequence():
    evidence = WaypointOccupancy()
    point = RouteWaypoint(0., 0., 0., 36, map_x=0., map_y=0.)
    evidence.observe(0, point, grid((1.35, .1, 254), stamp=10.), received_at=10.)
    evidence.observe(0, point, grid(stamp=11.), received_at=11.)
    evidence.observe(0, point, grid((1.35, .1, 254), stamp=12.), received_at=12.)
    assert not evidence.confirmed(0, now=12.)
