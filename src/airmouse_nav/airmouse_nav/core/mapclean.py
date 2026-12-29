"""Remove single-pixel noise from the live map before planning (owner, 2026-12-29).

On the live map (RTAB-Map, 5 cm cells) a wall face is often drawn with one-cell spikes, and loose
occupied cells appear in free space: LiDAR range noise (+-3 cm), the drone's own position error
painting the same wall a few centimetres apart, and depth-camera speckle. One such cell in a 1 m
door is enough to close it for a 0.6 m drone. This module only removes noise that cannot be a real
obstacle:

  - occupied specks: groups of at most `speck_cells` occupied cells with no other occupied cell
    around them (a person is 0.4 m across = about 50 cells; a wall is long),
  - one-cell spikes: an occupied cell with free floor on three or four of its four sides (the end
    of a real wall, two cells thick, has free floor on at most two sides),
  - unknown holes: single unknown cells with free floor on all four sides (they break a frontier
    into pieces too small to count).

Real walls, wall ends and people are kept (test_mapclean.py). The cleaned grid is used only for
planning; the map itself is not changed.
"""

from __future__ import annotations

import numpy as np
from scipy import ndimage

from airmouse_nav.core.grid_utils import OCCUPIED_THRESHOLD

SPECK_CELLS = 3     # occupied groups up to this size (0.0075 m^2) are noise


def _free_sides(free: np.ndarray) -> np.ndarray:
    """Number of free 4-neighbours of every cell (outside the grid counts as not free)."""
    p = np.pad(free, 1, constant_values=False).astype(np.int8)
    return p[:-2, 1:-1] + p[2:, 1:-1] + p[1:-1, :-2] + p[1:-1, 2:]


def clean_noise(grid: np.ndarray, speck_cells: int = SPECK_CELLS) -> np.ndarray:
    """Copy of an occupancy grid (-1, 0..100) with specks, spikes and unknown holes removed."""
    out = grid.copy()
    occ = out >= OCCUPIED_THRESHOLD
    free = (out >= 0) & ~occ
    # Specks: small 8-connected groups of occupied cells.
    labels, n = ndimage.label(occ, structure=np.ones((3, 3), int))
    if n:
        sizes = np.bincount(labels.ravel())
        speck = (sizes <= speck_cells)
        speck[0] = False
        out[speck[labels]] = 0
    occ = out >= OCCUPIED_THRESHOLD
    free = (out >= 0) & ~occ
    # Spikes: occupied cells sticking out of a wall face by one cell.
    out[occ & (_free_sides(free) >= 3)] = 0
    free = (out >= 0) & (out < OCCUPIED_THRESHOLD)
    # Unknown holes in free floor.
    out[(out < 0) & (_free_sides(free) == 4)] = 0
    return out
