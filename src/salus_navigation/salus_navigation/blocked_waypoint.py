"""Conservative occupancy evidence for a single pending patrol checkpoint."""

import math

from .restart_clearance import footprint_cells


def eligible_checkpoint(point):
    return point.key and point.role == "normal" and not point.action_json and not point.yaw_explicit


class WaypointOccupancy:
    """Require consecutive lethal observations for the same checkpoint occurrence."""

    def __init__(self):
        self._key = None
        self._first_stamp = None
        self._last_stamp = None
        self._received_at = None

    def observe(self, key, point, grid, *, received_at):
        if key != self._key:
            self._key = key
            self._first_stamp = None
            self._last_stamp = None
            self._received_at = None
        if not math.isfinite(grid.stamp_s) or grid.stamp_s <= 0:
            self._first_stamp = None
            return
        if self._last_stamp is not None and grid.stamp_s <= self._last_stamp:
            return
        if self._received_at is not None and received_at - self._received_at > 2.0:
            self._first_stamp = None
        self._last_stamp = grid.stamp_s
        self._received_at = received_at
        values = (point.map_x, point.map_y, point.yaw_deg, grid.resolution,
                  grid.origin_x, grid.origin_y)
        if (not eligible_checkpoint(point) or grid.resolution <= 0
                or any(value is None or not math.isfinite(value) for value in values)
                or len(grid.data) != grid.width * grid.height):
            self._first_stamp = None
            return
        cells = footprint_cells(grid, point.map_x, point.map_y, math.radians(point.yaw_deg), .35)
        if cells is None or 255 in cells or 254 not in cells:
            self._first_stamp = None
        elif self._first_stamp is None:
            self._first_stamp = grid.stamp_s

    def confirmed(self, key, *, now):
        return (self._key == key and self._first_stamp is not None
                and self._last_stamp - self._first_stamp >= 1.0
                and 0 <= now - self._received_at < 1.0)
