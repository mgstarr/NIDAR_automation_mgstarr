"""Camera coverage: which free cells the camera has seen (no ROS imports).

Public API (explorer_node, viewpoint, grid_sim):

    cov = Coverage(info)                        # seen-grid with the same size/origin as /map
    cov.match(info)                             # follow a /map that grew or moved (keeps overlap)
    n_new = cov.update(grid, x, y, yaw, hfov, max_range, min_range)    # mark free cells as seen
    clusters = cov.view_frontiers(grid, min_size)          # free cells not yet seen, clustered
    rows, cols = ray_cells(grid, info, x, y, yaw, hfov, max_range, min_range=0.0)

Ray casting: rays fan across `hfov` (one ray per cell width at max range), sampled every half
cell from the camera position (the drone's x, y). A ray stops at the first occupied cell (the
wall cell itself is returned too: it is "visible"), at max range, or at the grid edge. Unknown
cells do not stop a ray unless `stop_at_unknown` is set: the camera itself sees through
space the map has not filled in yet. Cells nearer than `min_range` are left out: they are in the
picture, but the detector does not recognise a person that close (see explorer.yaml).
"""

from __future__ import annotations

import math

import numpy as np

from airmouse_nav.core import fast
from airmouse_nav.core.frontier import Cluster, cluster_cells, free_mask
from airmouse_nav.core.grid_utils import OCCUPIED_THRESHOLD, GridInfo


def ray_cells(grid: np.ndarray, info: GridInfo, x: float, y: float, yaw: float, hfov: float,
              max_range: float, stop_at_unknown: bool = False, coarse: bool = False,
              min_range: float = 0.0) -> tuple[np.ndarray, np.ndarray]:
    """Unique cells visible from (x, y, yaw): (rows, cols) arrays. See the module docstring.

    `coarse` halves the ray count and sample density (used to score many candidate poses).
    """
    res = info.resolution
    if fast.HAVE_NUMBA:
        mask, r_min, c_min, size = fast.trace(grid, info, x, y, yaw, hfov, max_range, stop_at_unknown,
                                              coarse, OCCUPIED_THRESHOLD)
        return _cells(mask, r_min, c_min, size, info, x, y, min_range)
    spacing = 2.0 if coarse else 1.0
    n_rays = max(3, int(math.ceil(hfov * max_range / (res * spacing))) + 1)
    angles = yaw + np.linspace(-hfov / 2, hfov / 2, n_rays)
    steps = np.arange(0.0, max_range + 1e-9, res / 2 * spacing)
    # Work on the part of the grid within range, with a one-cell frame that stops rays at the
    # grid edge. Positions are in cells from the corner of that part, so they are never negative
    # and converting to int rounds down.
    reach = int(math.ceil(max_range / res)) + 2
    r_min = int(math.floor((y - info.origin_y) / res)) - reach
    c_min = int(math.floor((x - info.origin_x) / res)) - reach
    size = 2 * reach + 1
    r0, r1 = max(0, r_min), min(info.rows, r_min + size)
    c0, c1 = max(0, c_min), min(info.cols, c_min + size)
    empty = np.zeros(0, dtype=np.intp)
    if r0 >= r1 or c0 >= c1:
        return empty, empty
    part = np.full(size * size, 2, dtype=np.int8)          # 0 see through, 1 obstacle, 2 stop (not seen)
    view = part.reshape(size, size)[r0 - r_min:r1 - r_min, c0 - c_min:c1 - c_min]
    cells = grid[r0:r1, c0:c1]
    view[...] = cells >= OCCUPIED_THRESHOLD
    if stop_at_unknown:
        view[cells < 0] = 2
    cols = ((x - info.origin_x) / res - c_min + np.outer(np.cos(angles), steps / res)).astype(np.intp)
    rows = ((y - info.origin_y) / res - r_min + np.outer(np.sin(angles), steps / res)).astype(np.intp)
    flat = rows * size + cols
    vals = part[flat]
    # Keep each ray's samples up to its first stopping one, and that one too if it is an obstacle.
    stop = vals != 0
    first = np.where(stop.any(axis=1), stop.argmax(axis=1), stop.shape[1])
    idx = np.arange(stop.shape[1])
    keep = idx[None, :] < first[:, None]
    ray = np.flatnonzero(first < stop.shape[1])
    hit = vals[ray, first[ray]] == 1
    keep[ray[hit], first[ray[hit]]] = True
    # Unique cells via a mask (much faster than sorting the samples).
    mask = np.zeros(size * size, dtype=bool)
    mask[flat[keep]] = True
    return _cells(mask, r_min, c_min, size, info, x, y, min_range)


def _cells(mask: np.ndarray, r_min: int, c_min: int, size: int, info: GridInfo, x: float, y: float,
           min_range: float) -> tuple[np.ndarray, np.ndarray]:
    """(rows, cols) on the grid of a window mask, without those nearer than min_range."""
    res = info.resolution
    cell = np.flatnonzero(mask)
    rows, cols = cell // size + r_min, cell % size + c_min
    if min_range > 0.0:
        far = np.hypot(info.origin_x + (cols + 0.5) * res - x,
                       info.origin_y + (rows + 0.5) * res - y) >= min_range
        rows, cols = rows[far], cols[far]
    return rows, cols


class Coverage:
    """Grid of cells the camera has seen."""

    def __init__(self, info: GridInfo) -> None:
        self.info = info
        self.seen = np.zeros((info.rows, info.cols), dtype=bool)

    def match(self, info: GridInfo) -> None:
        """Re-grid to a new map size/origin (same resolution), keeping what overlaps."""
        if info == self.info:
            return
        new = np.zeros((info.rows, info.cols), dtype=bool)
        dr = int(round((self.info.origin_y - info.origin_y) / info.resolution))
        dc = int(round((self.info.origin_x - info.origin_x) / info.resolution))
        r0, c0 = max(0, dr), max(0, dc)
        r1 = min(info.rows, dr + self.info.rows)
        c1 = min(info.cols, dc + self.info.cols)
        if r1 > r0 and c1 > c0:
            new[r0:r1, c0:c1] = self.seen[r0 - dr:r1 - dr, c0 - dc:c1 - dc]
        self.info, self.seen = info, new

    def update(self, grid: np.ndarray, x: float, y: float, yaw: float, hfov: float,
               max_range: float, min_range: float = 0.0) -> int:
        """Mark free cells in the camera view as seen; returns how many were new."""
        rows, cols = ray_cells(grid, self.info, x, y, yaw, hfov, max_range, min_range=min_range)
        free = free_mask(grid)[rows, cols]
        rows, cols = rows[free], cols[free]
        new = int((~self.seen[rows, cols]).sum())
        self.seen[rows, cols] = True
        return new

    def unseen_free(self, grid: np.ndarray) -> np.ndarray:
        """Free cells not seen yet."""
        return free_mask(grid) & ~self.seen

    def view_frontiers(self, grid: np.ndarray, min_size: int = 6) -> list[Cluster]:
        """Clusters of free cells the camera has not seen yet."""
        return cluster_cells(self.unseen_free(grid), self.info, min_size)
