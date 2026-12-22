"""What the walls on the drone's map tell the tagger (no ROS).

arena_on_map    where the arena lies on the map; the 1 m grid is laid along it
straight_walls  which cells of the map are wall; depth points there do not belong to a person

The map is accurate in itself, but as a whole it is turned by up to about one degree and shifted by a
few centimetres. Ten metres from the start that is 0.2 m, enough to put a survivor into the next cell.
The walls show both: every wall is parallel to a side of the arena, so at the right angle they are
sharpest (a histogram of the wall cells along x and along y has the highest peaks), and the outer
walls must lie on the sides of the arena. The angle is right to 0.1 degree, the shift to 0.02 m; about
10 ms.
"""

from __future__ import annotations

import math

import cv2
import numpy as np

OCCUPIED = 50
MIN_WALL_CELLS = 3000       # fewer (about a quarter of a full map): the angle is not reliable yet
MAX_TURN = 4.0              # degrees searched on both sides
NEAR_WALL = 0.35            # m around an outer wall where its cells are expected
MIN_SIDE_CELLS = 300        # wall cells needed there to call that side of the arena seen
WALL_LENGTH = 1.0           # m: a straight line of cells this long is a wall; a person makes a spot of 0.3-0.6 m
WALL_PLAY = 0.10            # m on both sides of a wall: errors of depth and own position


def in_arena(point, arena: tuple[float, tuple[float, float]], bounds) -> tuple[float, float]:
    """Map position -> position in the arena [m]: x and y from the start point, along the walls.
    `arena` is a result of arena_on_map."""
    yaw, corner = arena
    dx, dy, c, s = point[0] - corner[0], point[1] - corner[1], math.cos(yaw), math.sin(yaw)
    return float(bounds[0] + c * dx + s * dy), float(bounds[2] - s * dx + c * dy)


def arena_on_map(data, width: int, height: int, resolution: float, origin_xy,
                 bounds) -> tuple[float, tuple[float, float]] | None:
    """Direction and corner of the arena on the map.

    Args:
        data, width, height, resolution, origin_xy: the map, as in nav_msgs/OccupancyGrid.
        bounds: [xmin, xmax, ymin, ymax], the arena measured from the start point [m].

    Returns:
        (direction of the arena's x axis on the map [rad], map position of its corner (xmin, ymin) [m]),
        or None while too few walls are mapped. A side that is not mapped yet is taken as not shifted.
    """
    occ = np.asarray(data, np.int8).reshape(height, width) >= OCCUPIED
    rows, cols = np.nonzero(occ)
    if rows.size < MIN_WALL_CELLS:
        return None
    # A random point in each cell instead of its centre: the lattice of the cells would look like
    # perfectly sharp walls at exactly 0 degrees.
    jitter = np.random.default_rng(0).random((2, rows.size))
    x = origin_xy[0] + (cols + jitter[0]) * resolution
    y = origin_xy[1] + (rows + jitter[1]) * resolution

    def turned(degrees: float) -> tuple[np.ndarray, np.ndarray]:
        c, s = math.cos(math.radians(degrees)), math.sin(math.radians(degrees))
        return c * x - s * y, s * x + c * y

    def sharpness(degrees: float) -> float:
        return sum(float((np.bincount(((v - v.min()) / resolution).astype(int)).astype(float) ** 2).sum())
                   for v in turned(degrees))

    def best(angles: np.ndarray) -> float:
        q = [sharpness(a) for a in angles]
        k = int(np.argmax(q))
        if 0 < k < len(q) - 1 and q[k - 1] - 2 * q[k] + q[k + 1] < 0:      # top of the parabola
            return float(angles[k] + (angles[1] - angles[0]) * 0.5 * (q[k - 1] - q[k + 1])
                         / (q[k - 1] - 2 * q[k] + q[k + 1]))
        return float(angles[k])

    turn = best(best(np.arange(-MAX_TURN, MAX_TURN + 0.01, 0.25)) + np.arange(-0.4, 0.41, 0.1))

    def shift(v: np.ndarray, low: float, high: float) -> float:
        """Move that puts the two opposite outer walls onto the sides of the arena."""
        sides = [v[np.abs(v - side) < NEAR_WALL] - side for side in (low, high)]
        if min(s.size for s in sides) < MIN_SIDE_CELLS:
            return 0.0
        return -0.5 * float(np.median(sides[0]) + np.median(sides[1]))

    tx, ty = turned(turn)
    corner = np.array([bounds[0] - shift(tx, bounds[0], bounds[1]), bounds[2] - shift(ty, bounds[2], bounds[3])])
    yaw = -math.radians(turn)
    c, s = math.cos(yaw), math.sin(yaw)
    return yaw, (float(c * corner[0] - s * corner[1]), float(s * corner[0] + c * corner[1]))


def straight_walls(data, width: int, height: int, resolution: float) -> np.ndarray:
    """Cells of the map (height x width, True or False) that belong to a straight wall, a little widened.

    People are on the map too (the laser scanner sees them), but as small spots; only lines of WALL_LENGTH
    along x or y count. A wall turned by one degree is still covered.
    """
    occ = (np.asarray(data, np.int8).reshape(height, width) >= OCCUPIED).astype(np.uint8)
    occ = cv2.morphologyEx(occ, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))          # small gaps
    n, play = round(WALL_LENGTH / resolution), 2 * round(WALL_PLAY / resolution) + 1
    lines = (cv2.morphologyEx(occ, cv2.MORPH_OPEN, np.ones((1, n), np.uint8))
             | cv2.morphologyEx(occ, cv2.MORPH_OPEN, np.ones((n, 1), np.uint8)))
    return cv2.dilate(lines, np.ones((play, play), np.uint8)) > 0
