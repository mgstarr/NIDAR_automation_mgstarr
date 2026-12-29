"""Where to look from to confirm a half-seen survivor (owner, 2026-12-29).

The tagger needs min_sightings pictures of a survivor before it tags it. When it has fewer and the
drone has moved on, the explorer flies back to a spot at a good distance for the detector (it
recognises a person in 45-89 % of the pictures taken from 1 to 3.4 m, in 0-37 % from closer), with
a clear line of sight, faces the survivor and waits there for the missing sightings.
"""

from __future__ import annotations

import math

import numpy as np

from airmouse_nav.core.grid_utils import OCCUPIED_THRESHOLD, GridInfo, cell_to_world, world_to_cell


def line_of_sight(grid: np.ndarray, info: GridInfo, a: tuple[float, float], b: tuple[float, float],
                  stop_short: float = 0.3) -> bool:
    """No occupied cell on the straight line from a to b (the last `stop_short` m, the person, excluded)."""
    d = math.dist(a, b)
    n = max(2, int(d / (info.resolution / 2)))
    for k in range(n):
        t = k / n
        if t * d > d - stop_short:
            break
        r, c = world_to_cell(info, a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))
        if not (0 <= r < info.rows and 0 <= c < info.cols) or grid[r, c] >= OCCUPIED_THRESHOLD:
            return False
    return True


def confirm_view(grid: np.ndarray, info: GridInfo, costs: np.ndarray, blocked: np.ndarray,
                 target: tuple[float, float], near: float = 1.2, far: float = 2.5,
                 best: float = 1.6) -> tuple[float, float, float] | None:
    """Safe, reachable spot `near`..`far` m from `target` with a clear view of it. Cheapest travel, plus
    1 m of travel per metre away from the `best` distance. Returns (x, y, yaw facing target) or None."""
    r0, c0 = world_to_cell(info, *target)
    k = int(math.ceil(far / info.resolution))
    ra, rb = max(0, r0 - k), min(info.rows, r0 + k + 1)
    ca, cb = max(0, c0 - k), min(info.cols, c0 + k + 1)
    rr, cc = np.mgrid[ra:rb, ca:cb]
    x = info.origin_x + (cc + 0.5) * info.resolution
    y = info.origin_y + (rr + 0.5) * info.resolution
    d = np.hypot(x - target[0], y - target[1])
    ok = (d >= near) & (d <= far) & ~blocked[ra:rb, ca:cb] & np.isfinite(costs[ra:rb, ca:cb])
    if not ok.any():
        return None
    score = np.where(ok, costs[ra:rb, ca:cb] + np.abs(d - best), np.inf)
    for i in np.argsort(score, axis=None)[:200]:
        if not np.isfinite(score.flat[i]):
            break
        r, c = int(rr.flat[i]), int(cc.flat[i])
        px, py = cell_to_world(info, r, c)
        if line_of_sight(grid, info, (px, py), target):
            return px, py, math.atan2(target[1] - py, target[0] - px)
    return None
