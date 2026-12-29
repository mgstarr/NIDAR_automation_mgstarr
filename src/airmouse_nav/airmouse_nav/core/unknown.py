"""Large unknown areas left in the arena, and where to fly to look into them (owner, 2026-12-29).

The explorer may only finish while no large part of the arena is still unknown. If the viewpoint
search finds nothing (for example because noise on the map closes a door), the nearest large
unknown area is approached: the drone flies to the reachable cell nearest to it (never with less
than the minimum safety margin) and looks at it, so that the LiDAR and the camera map it.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from scipy import ndimage

from airmouse_nav.core.grid_utils import GridInfo, cell_to_world, world_to_cell


@dataclass(frozen=True)
class UnknownArea:
    """A connected unknown area inside the arena."""

    area: float                    # m^2
    centre: tuple[float, float]    # m, map frame (mean of its cells)
    mask: np.ndarray               # bool (rows, cols)


def large_unknown_areas(grid: np.ndarray, info: GridInfo, bounds: list[float], min_area: float,
                        min_width: float) -> list[UnknownArea]:
    """Unknown areas inside `bounds` of at least `min_area` m^2 that are at least `min_width` m wide
    somewhere (thin strips along walls and the inside of walls do not count). Largest first."""
    rows, cols = np.ogrid[0:info.rows, 0:info.cols]
    cx = info.origin_x + (cols + 0.5) * info.resolution
    cy = info.origin_y + (rows + 0.5) * info.resolution
    xa, xb, ya, yb = bounds
    inside = (cx > xa) & (cx < xb) & (cy > ya) & (cy < yb)
    unknown = (grid < 0) & inside
    k = max(1, int(round(min_width / info.resolution)))
    wide = ndimage.binary_opening(unknown, structure=np.ones((k, k), bool))
    labels, n = ndimage.label(unknown)
    out = []
    for i in range(1, n + 1):
        m = labels == i
        area = float(m.sum()) * info.resolution ** 2
        if area < min_area or not (wide & m).any():
            continue
        r, c = np.nonzero(m)
        out.append(UnknownArea(area, cell_to_world(info, float(r.mean()), float(c.mean())), m))
    return sorted(out, key=lambda a: -a.area)


def approach_point(area: UnknownArea, costs: np.ndarray, blocked: np.ndarray, info: GridInfo,
                   max_reach: float = 2.5) -> tuple[float, float, float] | None:
    """Reachable, safe cell from which to look into `area`: within `max_reach` of the area, cheapest
    travel + 2 x distance to the area. Returns (x, y, yaw towards the area's nearest cell) or None."""
    dist, (ri, ci) = ndimage.distance_transform_edt(~area.mask, return_indices=True)
    dist = dist * info.resolution
    ok = np.isfinite(costs) & ~blocked & (dist <= max_reach)
    if not ok.any():
        return None
    score = np.where(ok, costs + 2.0 * dist, np.inf)
    r, c = np.unravel_index(int(np.argmin(score)), score.shape)
    x, y = cell_to_world(info, int(r), int(c))
    tx, ty = cell_to_world(info, int(ri[r, c]), int(ci[r, c]))
    return x, y, math.atan2(ty - y, tx - x)


def area_id(area: UnknownArea, info: GridInfo, size: float = 1.0) -> tuple[int, int]:
    """Coarse cell of the area's centre: the same area keeps its id while it shrinks a little."""
    r, c = world_to_cell(info, *area.centre)
    k = max(1, int(round(size / info.resolution)))
    return r // k, c // k
