"""The compiled loops (core/fast.py) must give exactly the results of the numpy/scipy code."""

import math

import numpy as np
import pytest

from airmouse_nav.core import fast
from airmouse_nav.core.astar import plan
from airmouse_nav.core.coverage import ray_cells
from airmouse_nav.core.frontier import cluster_cells
from airmouse_nav.core.grid_utils import GridInfo, build_planning_grid
from airmouse_nav.core.viewpoint import (ExplorationPlanner, ExplorerParams, dijkstra_costs,
                                         sample_candidates, view_gain)

pytestmark = pytest.mark.skipif(not fast.HAVE_NUMBA, reason='Numba is not installed')


def both(monkeypatch, call):
    """(compiled result, numpy result) of the same call."""
    monkeypatch.setattr(fast, 'HAVE_NUMBA', True)
    a = call()
    monkeypatch.setattr(fast, 'HAVE_NUMBA', False)
    return a, call()


def random_map(rng):
    """Rooms and corridors of 0.05 m cells with some unknown areas."""
    grid = np.zeros((160, 170), np.int8)
    grid[::40, :] = grid[:, ::34] = 100
    for _ in range(60):                                     # doors
        r, c = rng.integers(2, 140), rng.integers(2, 150)
        grid[r:r + 20, c:c + 20][grid[r:r + 20, c:c + 20] == 100] = 0
    for _ in range(5):
        r, c = rng.integers(0, 130), rng.integers(0, 140)
        grid[r:r + 25, c:c + 25] = -1
    return grid, GridInfo(0.05, -1.3, -4.1, *grid.shape)


@pytest.mark.parametrize('seed', range(12))
def test_same_results(monkeypatch, seed):
    rng = np.random.default_rng(seed)
    grid, info = random_map(rng)
    seen = rng.random(grid.shape) < 0.5
    target = (grid < 0) | ((grid == 0) & ~seen)
    p = ExplorerParams(coverage_min_range=0.7)
    pg = build_planning_grid(grid, info)
    a, b = both(monkeypatch, lambda: build_planning_grid(grid, info))
    assert np.array_equal(a.clearance, b.clearance) and np.array_equal(a.blocked, b.blocked)
    free = np.argwhere(~pg.blocked)

    def spot():
        r, c = free[rng.integers(len(free))]
        return info.origin_x + (c + rng.random()) * 0.05, info.origin_y + (r + rng.random()) * 0.05

    for _ in range(15):
        (x, y), yaw = spot(), rng.uniform(-7, 7)
        for unknown, coarse, near in ((False, False, 0.7), (True, False, 0.0), (False, True, 0.3)):
            a, b = both(monkeypatch, lambda: ray_cells(grid, info, x, y, yaw, 1.5, 2.5, unknown, coarse, near))
            assert np.array_equal(a[0], b[0]) and np.array_equal(a[1], b[1])
        a, b = both(monkeypatch, lambda: view_gain(grid, info, target, x, y, yaw, p))
        assert math.isclose(a, b, abs_tol=1e-9)
        a, b = both(monkeypatch, lambda: dijkstra_costs(pg, (x, y)))
        assert np.array_equal(a, b)
        costs, goal = a, spot()
        a, b = both(monkeypatch, lambda: plan(pg, (x, y), goal))
        assert a == b
    for cluster in cluster_cells((grid == 0) & (rng.random(grid.shape) < 0.02), info, 1)[:20]:
        a, b = both(monkeypatch, lambda: sample_candidates(cluster, info, pg, costs, p, grid))
        assert a == b
    a, b = both(monkeypatch, lambda: ExplorationPlanner(p).replan(grid, info, (x, y, yaw), 0.0, seen))
    assert a.goal == b.goal and a.plan == b.plan and a.done == b.done


def test_warm_up():
    """Compiles the loops without a map from the drone."""
    fast.warm_up()
