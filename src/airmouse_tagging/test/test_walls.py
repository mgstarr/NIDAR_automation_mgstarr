"""What the tagger reads from the walls on a turned and shifted map: grid position, wall cells."""

import math

import numpy as np

from airmouse_tagging.walls import arena_on_map, in_arena, straight_walls

BOUNDS = [-0.6, 13.8, -7.2, 7.2]
RES, SIZE, ORIGIN = 0.05, 340, (-2.0, -8.6)


def turned_map(degrees: float, move: tuple[float, float], share: float = 1.0) -> tuple[np.ndarray, tuple]:
    """Occupancy data of a walled arena (outer walls and a few inner ones) drawn by a drone whose map is
    turned and shifted; `share` < 1 maps only the part near the entry. Also returns the true corner."""
    xa, xb, ya, yb = BOUNDS
    walls = [((xa, ya), (xb, ya)), ((xa, yb), (xb, yb)), ((xa, ya), (xa, yb)), ((xb, ya), (xb, yb)),
             ((3.8, -5.0), (3.8, 4.0)), ((3.8, 0.5), (10.0, 0.5)), ((8.2, -7.2), (8.2, -2.0)),
             ((6.0, 3.0), (6.0, 7.2)), ((10.4, 2.5), (13.8, 2.5))]
    c, s = math.cos(math.radians(degrees)), math.sin(math.radians(degrees))
    to_map = lambda p: (c * p[..., 0] - s * p[..., 1] + move[0], s * p[..., 0] + c * p[..., 1] + move[1])  # noqa: E731
    data = np.zeros((SIZE, SIZE), np.int8)
    rng = np.random.default_rng(1)
    for a, b in np.array(walls):
        n = int(np.linalg.norm(b - a) / 0.01)
        p = a + np.linspace(0, 1, n)[:, None] * (b - a) + rng.normal(0, 0.03, (n, 2))      # rough walls
        p = p[p[:, 0] < xa + share * (xb - xa)]
        x, y = to_map(p)
        data[((y - ORIGIN[1]) / RES).astype(int), ((x - ORIGIN[0]) / RES).astype(int)] = 100
    x, y = to_map(np.array([xa, ya]))
    return data.ravel(), (float(x), float(y))


def test_turn_and_shift_are_found() -> None:
    """0.15 degree and 3 cm, also for a map that is not turned."""
    for degrees, move in ((1.1, (0.07, -0.03)), (-0.8, (-0.04, 0.05)), (0.0, (0.0, 0.0))):
        data, corner = turned_map(degrees, move)
        yaw, found = arena_on_map(data, SIZE, SIZE, RES, ORIGIN, BOUNDS)
        assert abs(math.degrees(yaw) - degrees) < 0.15
        assert math.dist(found, corner) < 0.05
        c, s = math.cos(math.radians(degrees)), math.sin(math.radians(degrees))
        x, y = c * 9.0 - s * 5.0 + move[0], s * 9.0 + c * 5.0 + move[1]     # a survivor at (9, 5)
        assert math.dist(in_arena((x, y), (yaw, found), BOUNDS), (9.0, 5.0)) < 0.04


def test_waits_until_enough_walls_are_mapped() -> None:
    """The first corner of the maze says nothing reliable about the direction of the arena."""
    data, _ = turned_map(1.0, (0.0, 0.0), share=0.15)
    assert arena_on_map(data, SIZE, SIZE, RES, ORIGIN, BOUNDS) is None


def test_walls_are_told_from_people() -> None:
    """Wall: the middle and the free end of a wall, on a turned map. Not wall: a person standing free, and
    the front of a person who leans against a wall (0.25 m in front of it)."""
    degrees, move = 1.0, (0.05, 0.02)
    data, _ = turned_map(degrees, move)
    c, s = math.cos(math.radians(degrees)), math.sin(math.radians(degrees))

    def cell(x: float, y: float) -> tuple[int, int]:
        return (int((s * x + c * y + move[1] - ORIGIN[1]) / RES), int((c * x - s * y + move[0] - ORIGIN[0]) / RES))

    occ = data.reshape(SIZE, SIZE)
    for px, py in ((2.0, 2.0), (3.62, -2.0)):                    # two people, each 0.5 x 0.25 m on the map
        for dx in np.arange(-0.12, 0.13, 0.03):
            for dy in np.arange(-0.25, 0.26, 0.03):
                occ[cell(px + dx, py + dy)] = 100
    wall = straight_walls(occ.ravel(), SIZE, SIZE, RES)
    assert wall[cell(3.8, -1.0)] and wall[cell(3.8, 3.95)] and wall[cell(3.8, 0.5)]
    assert not wall[cell(1.88, 2.0)] and not wall[cell(3.5, -2.0)]
