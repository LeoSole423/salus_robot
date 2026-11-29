"""Evaluate the space needed to restart and brake on a commanded steering arc."""

from dataclasses import dataclass
import math
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from .path_health import CostmapView


@dataclass(frozen=True)
class RestartEnvelope:
    """Conservative simulation bounds tied to the Ackermann footprint."""

    speed_mps: float = 1.2
    reaction_s: float = .25
    deceleration_mps2: float = .8
    separation_m: float = .35

    @property
    def distance_m(self) -> float:
        return self.speed_mps * self.reaction_s + self.speed_mps**2 / (2 * self.deceleration_mps2)


def footprint_cells(grid, x, y, yaw, separation):
    # The footprint extends farther forward of base_footprint than backward.
    cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
    center_x = x + .465 * cos_yaw
    center_y = y + .465 * sin_yaw
    half_length, half_width = .635 + separation, .43 + separation
    reach_x = half_length * abs(cos_yaw) + half_width * abs(sin_yaw)
    reach_y = half_length * abs(sin_yaw) + half_width * abs(cos_yaw)
    left = math.floor((center_x - reach_x - grid.origin_x) / grid.resolution)
    right = math.floor((center_x + reach_x - grid.origin_x) / grid.resolution)
    bottom = math.floor((center_y - reach_y - grid.origin_y) / grid.resolution)
    top = math.floor((center_y + reach_y - grid.origin_y) / grid.resolution)
    if not (0 <= left <= right < grid.width and 0 <= bottom <= top < grid.height):
        return None

    # Test the footprint axes against occupied grid squares in the bounding box.
    cell_projection = grid.resolution * (abs(cos_yaw) + abs(sin_yaw)) / 2
    cells = []
    for row in range(bottom, top + 1):
        dy = grid.origin_y + (row + .5) * grid.resolution - center_y
        for col in range(left, right + 1):
            dx = grid.origin_x + (col + .5) * grid.resolution - center_x
            if (abs(dx * cos_yaw + dy * sin_yaw) <= half_length + cell_projection
                    and abs(-dx * sin_yaw + dy * cos_yaw) <= half_width + cell_projection):
                cells.append(grid.data[row * grid.width + col])
    return cells


def _rectangle_is_free(grid, x, y, yaw, separation):
    cells = footprint_cells(grid, x, y, yaw, separation)
    return cells is not None and all(cost < 253 for cost in cells)


def restart_arc_is_clear(
    grid: "CostmapView", *, x: float, y: float, yaw: float, curvature: float,
    now_s: float, max_age_s: float = 1.0, envelope: RestartEnvelope = RestartEnvelope(),
) -> bool:
    """Check the actual starting pose and full steering arc at restart speed.

    The caller supplies a pose and curvature in the map frame. Outside-map and
    unknown cells veto restart. Inflated soft costs are left to path admission.
    """
    values = (x, y, yaw, curvature, now_s, max_age_s, grid.resolution,
              grid.origin_x, grid.origin_y, grid.stamp_s, envelope.speed_mps,
              envelope.reaction_s, envelope.deceleration_mps2, envelope.separation_m)
    if not all(map(math.isfinite, values)):
        return False
    if (grid.resolution <= 0 or grid.width <= 0 or grid.height <= 0
            or len(grid.data) != grid.width * grid.height
            or not 0 <= now_s - grid.stamp_s <= max_age_s
            or not 0 <= max_age_s or abs(curvature) > .4
            or envelope.speed_mps < 1.2 or envelope.reaction_s < 0
            or envelope.deceleration_mps2 <= 0 or envelope.separation_m < 0):
        return False

    distance = envelope.distance_m
    # Bound movement at the footprint edge between samples, including rotation.
    radius = math.hypot(1.10 + envelope.separation_m, .43 + envelope.separation_m)
    step = min(.05, grid.resolution / 2) / (1 + abs(curvature) * radius)
    segments = math.ceil(distance / step)
    for index in range(segments + 1):
        travel = index * distance / segments
        heading = yaw + curvature * travel
        if abs(curvature) < 1e-6:
            px, py = x + travel * math.cos(yaw), y + travel * math.sin(yaw)
        else:
            px = x + (math.sin(heading) - math.sin(yaw)) / curvature
            py = y + (math.cos(yaw) - math.cos(heading)) / curvature
        # Pad by half the bounded inter-sample motion to cover the sweep.
        separation = envelope.separation_m + step * (1 + abs(curvature) * radius) / 2
        if not _rectangle_is_free(grid, px, py, heading, separation):
            return False
    return True


def candidate_start_curvature(path, x, y, yaw, lookahead_m=2.3):
    """Estimate the initial RPP arc for a plan newly generated from this pose."""
    for item in path.poses:
        point = item.pose.position
        dx, dy = point.x - x, point.y - y
        distance_sq = dx * dx + dy * dy
        if distance_sq >= lookahead_m**2:
            forward = dx * math.cos(yaw) + dy * math.sin(yaw)
            if forward <= 0.:
                return None
            side = -dx * math.sin(yaw) + dy * math.cos(yaw)
            return 2 * side / distance_sq
    return None
