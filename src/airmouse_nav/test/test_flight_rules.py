"""Owner's flight rules of 2026-12-29: map clean-up, unknown areas, confirm views, margin floor,
slow and straight flight in tight spots."""

import math

import numpy as np

from airmouse_nav.core.confirm import confirm_view, line_of_sight
from airmouse_nav.core.grid_utils import GridInfo, build_planning_grid
from airmouse_nav.core.mapclean import clean_noise
from airmouse_nav.core.pure_pursuit import Pose, PurePursuit, PursuitParams
from airmouse_nav.core.unknown import approach_point, large_unknown_areas
from airmouse_nav.core.viewpoint import dijkstra_costs, relaxed_margins

RES = 0.05


def room() -> tuple[np.ndarray, GridInfo]:
    """4 m x 3 m room, walls two cells thick, a 1 m wall stub inside."""
    g = np.zeros((60, 80), np.int8)
    g[:2, :] = g[-2:, :] = g[:, :2] = g[:, -2:] = 100
    g[2:22, 40:42] = 100                                  # stub from the bottom wall, two cells thick
    return g, GridInfo(RES, 0.0, 0.0, *g.shape)


def test_clean_removes_specks_spikes_and_holes() -> None:
    g, _ = room()
    noisy = g.copy()
    noisy[30, 20] = 100                                   # loose speck
    noisy[30:32, 60] = 100                                # two-cell speck
    noisy[2, 10] = 100                                    # one-cell spike on the bottom wall face
    noisy[40, 70] = -1                                    # unknown hole
    out = clean_noise(noisy)
    assert out[30, 20] == 0 and (out[30:32, 60] == 0).all() and out[2, 10] == 0 and out[40, 70] == 0
    assert (out == g).all()


def test_clean_keeps_walls_ends_and_people() -> None:
    g, _ = room()
    person = g.copy()
    person[30:38, 20:28] = 100                            # 0.4 m person
    out = clean_noise(person)
    assert (out == person).all()                          # walls, the stub's end and the person stay


def test_margins_never_below_the_floor() -> None:
    assert relaxed_margins(0.05) == (0.05, 0.025, 0.015)
    assert relaxed_margins(0.02) == (0.02, 0.015)
    assert relaxed_margins(0.01) == (0.01,)
    assert min(relaxed_margins(0.10)) == 0.015


def test_large_unknown_areas_and_approach() -> None:
    g, info = room()
    g[30:50, 50:75] = -1                                  # 1.25 m x 1 m unknown
    g[10:12, 5:35] = -1                                   # thin unknown strip: not an area
    areas = large_unknown_areas(g, info, [0.0, 4.0, 0.0, 3.0], 0.5, 0.4)
    assert len(areas) == 1 and abs(areas[0].area - 1.25) < 0.01
    assert not large_unknown_areas(g, info, [0.0, 2.0, 0.0, 3.0], 0.5, 0.4)   # outside the bounds
    pg = build_planning_grid(np.where(g < 0, 0, g), info, 0.303, 0.05)
    costs = dijkstra_costs(pg, (0.6, 0.6))
    x, y, yaw = approach_point(areas[0], costs, pg.blocked, info)
    assert not pg.blocked[int(y / RES), int(x / RES)]
    assert math.cos(yaw - math.atan2(2.0 - y, 3.1 - x)) > 0.5          # looks towards the area


def test_confirm_view_distance_and_sight() -> None:
    g, info = room()
    pg = build_planning_grid(g, info, 0.303, 0.05)
    costs = dijkstra_costs(pg, (1.0, 1.5))
    target = (3.2, 0.5)                                   # behind the stub, seen from the right side
    x, y, yaw = confirm_view(g, info, costs, pg.blocked, target)
    assert 1.2 <= math.dist((x, y), target) <= 2.5
    assert line_of_sight(g, info, (x, y), target)
    assert abs(math.remainder(yaw - math.atan2(target[1] - y, target[0] - x), 2 * math.pi)) < 1e-6
    assert not line_of_sight(g, info, (1.0, 0.5), target)                 # through the stub


def test_speed_cap_and_turn_lock() -> None:
    pp = PurePursuit(PursuitParams(max_speed=0.6, max_accel=0.5))
    pp.set_path([(0.0, 0.0, 1.2), (5.0, 0.0, 1.2)], math.pi / 2)
    pp.speed_cap, pp.yaw_locked = 0.3, True
    pose, top = Pose(0.0, 0.0, 1.2, 0.0), 0.0
    for _ in range(400):
        c = pp.update(pose, 0.05)
        top = max(top, math.hypot(c.vx, c.vy))
        assert c.yaw_rate == 0.0
        pose = Pose(pose.x + c.vx * 0.05, pose.y + c.vy * 0.05, 1.2, pose.yaw)
    assert top <= 0.3 + 1e-9
    assert c.reached                                      # arrives without turning to the goal yaw
