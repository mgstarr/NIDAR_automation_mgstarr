"""Compiled inner loops for the Raspberry Pi (no ROS imports). Same results as the numpy code.

Numba turns these functions into machine code the first time they run and keeps the result on disk
(`cache=True`); `warm_up()` does that before take-off. Without Numba (`HAVE_NUMBA` False, or
AIRMOUSE_NO_NUMBA=1) the callers use their numpy/scipy versions: slower, same results
(test_fast.py compares the two).

    trace(...)       cells seen from a point (coverage.ray_cells)
    gain_cells(...)  how many target cells a view shows (viewpoint.view_gain)
    travel(...)      Dijkstra travel cost to every cell (viewpoint.dijkstra_costs)
    search(...)      A* (astar._search)
    distance2(...)   squared distance to the nearest obstacle (grid_utils.clearance_map)
    warm_up()        compile everything (or load it from disk) before take-off
"""

from __future__ import annotations

import heapq
import math
import os
from functools import lru_cache

import numpy as np

try:
    if os.environ.get('AIRMOUSE_NO_NUMBA'):
        raise ImportError
    from numba import njit
    HAVE_NUMBA = True
except ImportError:
    HAVE_NUMBA = False

    def njit(*_args, **_kwargs):
        """Stand-in: leaves the function as it is (the callers do not use it then)."""
        return lambda f: f


@lru_cache(maxsize=32)
def fan(hfov: float, max_range: float, res: float, spacing: float) -> tuple[np.ndarray, np.ndarray]:
    """Ray angles (relative to the heading) and sample distances in cells, as in ray_cells."""
    n_rays = max(3, int(math.ceil(hfov * max_range / (res * spacing))) + 1)
    return (np.linspace(-hfov / 2, hfov / 2, n_rays),
            np.arange(0.0, max_range + 1e-9, res / 2 * spacing) / res)


@njit(cache=True)
def _trace(grid, fx, fy, r_min, c_min, size, ca, sa, steps, occupied, stop_at_unknown, mask):
    rows, cols = grid.shape
    for a in range(ca.size):
        for s in range(steps.size):
            i, j = int(fy + sa[a] * steps[s]), int(fx + ca[a] * steps[s])
            r, c = i + r_min, j + c_min
            if r < 0 or c < 0 or r >= rows or c >= cols:
                break
            v = grid[r, c]
            if v < 0 and stop_at_unknown:
                break
            mask[i * size + j] = True
            if v >= occupied:
                break


def trace(grid, info, x, y, yaw, hfov, max_range, stop_at_unknown, coarse, occupied):
    """Mask of seen cells in a square window: (mask, first row, first column, window size)."""
    res = info.resolution
    offsets, steps = fan(hfov, max_range, res, 2.0 if coarse else 1.0)
    angles = yaw + offsets
    reach = int(math.ceil(max_range / res)) + 2
    r_min = int(math.floor((y - info.origin_y) / res)) - reach
    c_min = int(math.floor((x - info.origin_x) / res)) - reach
    size = 2 * reach + 1
    mask = np.zeros(size * size, dtype=np.bool_)
    _trace(grid, (x - info.origin_x) / res - c_min, (y - info.origin_y) / res - r_min, r_min, c_min,
           size, np.cos(angles), np.sin(angles), steps, occupied, stop_at_unknown, mask)
    return mask, r_min, c_min, size


@njit(cache=True)
def gain_cells(mask, r_min, c_min, size, target, x, y, ox, oy, res, min_range):
    """Number of target cells in the mask that are at least min_range from (x, y)."""
    n = 0
    for k in range(mask.size):
        if mask[k]:
            r, c = k // size + r_min, k % size + c_min
            if target[r, c] and math.hypot(ox + (c + 0.5) * res - x, oy + (r + 0.5) * res - y) >= min_range:
                n += 1
    return n


@njit(cache=True)
def nearest_views(mask, r_min, c_min, size, blocked, costs, ar, ac, res, near, far, edges, directions):
    """Of the cells in the mask that are safe and reachable: the one nearest to (ar, ac) in each
    direction sector and distance band. Returns (rows, cols), -1 where a sector and band is empty."""
    bands = edges.size + 1
    rows, cols = np.full(directions * bands, -1), np.full(directions * bands, -1)
    best = np.full(directions * bands, np.inf)
    for k in range(mask.size):                      # row by row: ties keep the lowest (row, col)
        if not mask[k]:
            continue
        r, c = k // size + r_min, k % size + c_min
        if blocked[r, c] or not np.isfinite(costs[r, c]):
            continue
        dx, dy = (c - ac) * res, (r - ar) * res
        d = math.hypot(dx, dy)
        if d < near or d > far:
            continue
        sector = min(int((math.atan2(dy, dx) + math.pi) / (2 * math.pi) * directions), directions - 1)
        band = 0
        while band < edges.size and d >= edges[band]:
            band += 1
        key = sector * bands + band
        if d < best[key]:
            best[key], rows[key], cols[key] = d, r, c
    return rows, cols, best


@njit(cache=True)
def travel(blocked, mult, r0, c0, res):
    """Travel cost [m] from cell (r0, c0) to every cell; entering a cell costs step x mult[cell]."""
    rows, cols = blocked.shape
    dist = np.full((rows, cols), np.inf)
    dist[r0, c0] = 0.0
    done = np.zeros((rows, cols), dtype=np.bool_)
    diag = res * math.sqrt(2.0)
    heap = [(0.0, r0, c0)]
    while heap:
        d, r, c = heapq.heappop(heap)
        if done[r, c]:
            continue
        done[r, c] = True
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                a, b = r + dr, c + dc
                if (dr == 0 and dc == 0) or a < 0 or b < 0 or a >= rows or b >= cols:
                    continue
                if blocked[a, b] or done[a, b]:
                    continue
                if dr != 0 and dc != 0:
                    if blocked[a, c] or blocked[r, b]:
                        continue
                    n = d + diag * mult[a, b]
                else:
                    n = d + res * mult[a, b]
                if n < dist[a, b]:
                    dist[a, b] = n
                    heapq.heappush(heap, (n, a, b))
    return dist


@njit(cache=True)
def search(blocked, mult, start, goal, cols, res):
    """A* on a padded, flattened grid; see astar._search. Returns (cells goal..start, cost, expanded)."""
    n = blocked.size
    g = np.full(n, np.inf)
    parent = np.full(n, -1)
    closed = np.zeros(n, dtype=np.bool_)
    gr, gc = goal // cols, goal % cols
    d_diag = (math.sqrt(2.0) - 2.0) * res
    diag_len = math.sqrt(2.0) * res
    straight = (-cols, cols, -1, 1)
    diagonal = ((-cols - 1, -cols, -1), (-cols + 1, -cols, 1), (cols - 1, cols, -1), (cols + 1, cols, 1))
    g[start] = 0.0
    dx, dy = abs(start % cols - gc), abs(start // cols - gr)
    h0 = res * (dx + dy) + d_diag * min(dx, dy)
    heap = [(h0, h0, start)]
    expanded = 0
    while heap:
        cur = heapq.heappop(heap)[2]
        if closed[cur]:
            continue
        if cur == goal:
            break
        closed[cur] = True
        expanded += 1
        for off in straight:
            nb = cur + off
            if blocked[nb] or closed[nb]:
                continue
            ng = g[cur] + res * mult[nb]
            if ng < g[nb]:
                g[nb], parent[nb] = ng, cur
                dx, dy = abs(nb % cols - gc), abs(nb // cols - gr)
                h = res * (dx + dy) + d_diag * min(dx, dy)
                heapq.heappush(heap, (ng + h, h, nb))
        for off, side_a, side_b in diagonal:
            nb = cur + off
            if blocked[nb] or closed[nb] or blocked[cur + side_a] or blocked[cur + side_b]:
                continue
            ng = g[cur] + diag_len * mult[nb]
            if ng < g[nb]:
                g[nb], parent[nb] = ng, cur
                dx, dy = abs(nb % cols - gc), abs(nb // cols - gr)
                h = res * (dx + dy) + d_diag * min(dx, dy)
                heapq.heappush(heap, (ng + h, h, nb))
    path = [goal]
    if g[goal] < np.inf:
        while path[-1] != start:
            path.append(parent[path[-1]])
    return path, g[goal], expanded


@njit(cache=True)
def distance2(obstacles):
    """Squared distance [cells^2] of every cell to the nearest obstacle cell (exact; there must be one).

    Down and up each column first, then along each row the lowest of the parabolas that stand on
    the column distances (Felzenszwalb and Huttenlocher)."""
    rows, cols = obstacles.shape
    far = rows + cols
    d = np.empty((rows, cols), dtype=np.int64)
    for c in range(cols):
        k = far
        for r in range(rows):
            k = 0 if obstacles[r, c] else k + 1
            d[r, c] = k
        k = far
        for r in range(rows - 1, -1, -1):
            k = 0 if obstacles[r, c] else k + 1
            d[r, c] = min(d[r, c], k)
    foot, start = np.empty(cols, dtype=np.int64), np.empty(cols + 1)
    line = np.empty(cols, dtype=np.int64)
    for r in range(rows):
        for c in range(cols):
            line[c] = d[r, c] * d[r, c]
        n = 0
        foot[0], start[0], start[1] = 0, -np.inf, np.inf
        for c in range(1, cols):
            while True:
                q = foot[n]
                s = ((line[c] + c * c) - (line[q] + q * q)) / (2.0 * (c - q))
                if s > start[n]:
                    break
                n -= 1
            n += 1
            foot[n], start[n], start[n + 1] = c, s, np.inf
        n = 0
        for c in range(cols):
            while start[n + 1] < c:
                n += 1
            d[r, c] = (c - foot[n]) ** 2 + line[foot[n]]
    return d


def warm_up() -> None:
    """Run one small exploration step, so that no compiling (seconds) happens in flight."""
    if not HAVE_NUMBA:
        return
    from airmouse_nav.core.grid_utils import GridInfo
    from airmouse_nav.core.viewpoint import ExplorationPlanner, ExplorerParams
    grid = np.full((60, 90), -1, np.int8)
    grid[10:50, 10:50] = 100
    grid[12:48, 12:50] = 0
    ExplorationPlanner(ExplorerParams()).replan(grid, GridInfo(0.05, 0.0, 0.0, 60, 90), (1.5, 1.5, 0.0), 0.0,
                                                np.zeros(grid.shape, bool))
