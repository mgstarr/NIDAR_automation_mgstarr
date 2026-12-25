"""Unit tests for airmouse_nav.core.viewpoint."""

import math

import numpy as np

from airmouse_nav.core.astar import plan
from airmouse_nav.core.coverage import ray_cells
from airmouse_nav.core.grid_utils import GridInfo, build_planning_grid, wide_places, world_to_cell
from airmouse_nav.core.viewpoint import (ExplorationPlanner, ExplorerParams, dijkstra_costs, joined,
                                         way_ahead)

RES = 0.05
P = ExplorerParams()


def corridor_with_unknown_room() -> tuple[np.ndarray, GridInfo]:
    """Known 1 m corridor along x (0..4 m); an unknown 2 x 2 m area beyond its open end."""
    g = np.full((60, 140), -1, np.int8)
    g[20:41, 0:81] = 100
    g[21:40, 1:81] = 0          # corridor, open at x = 4 m into unknown space
    return g, GridInfo(RES, 0.0, 0.0, 60, 140)


def test_dijkstra_matches_astar_cost() -> None:
    """One Dijkstra search gives the same travel cost as A* to a goal."""
    g, info = corridor_with_unknown_room()
    pg = build_planning_grid(g, info)
    costs = dijkstra_costs(pg, (0.5, 1.5))
    res = plan(pg, (0.5, 1.5), (3.5, 1.5), simplify=False)
    r, c = world_to_cell(info, 3.5, 1.5)
    assert res.success and abs(costs[r, c] - res.cost) < 1e-6
    assert np.isinf(costs[0, 0])


def test_chosen_viewpoint_sees_its_cluster() -> None:
    """The chosen goal faces the frontier at the corridor end and sees target cells."""
    g, info = corridor_with_unknown_room()
    ex = ExplorationPlanner(P)
    d = ex.replan(g, info, (0.5, 1.5, 0.0), 0.0, g == 0)   # corridor already seen
    assert not d.done and d.goal is not None and d.plan.success
    rows, cols = ray_cells(g, info, d.goal.x, d.goal.y, d.goal.yaw, P.camera_hfov,
                           P.coverage_range)
    assert ((g[rows, cols] < 0)).sum() > 50              # it sees the unknown area
    assert d.goal.gain > 0 and d.goal.score == d.goal.gain - d.goal.cost


def test_commitment_keeps_goal() -> None:
    """Replanning from the same state keeps the same goal."""
    g, info = corridor_with_unknown_room()
    ex = ExplorationPlanner(P)
    seen = np.zeros(g.shape, bool)
    a = ex.replan(g, info, (0.5, 1.5, 0.0), 0.0, seen).goal
    b = ex.replan(g, info, (0.6, 1.5, 0.0), 1.0, seen).goal
    assert (a.x, a.y) == (b.x, b.y)


def test_stuck_goal_is_blacklisted() -> None:
    """No progress for stuck_timeout -> goal blacklisted, a different goal is chosen."""
    g, info = corridor_with_unknown_room()
    ex = ExplorationPlanner(P)
    seen = np.zeros(g.shape, bool)
    first = ex.replan(g, info, (0.5, 1.5, 0.0), 0.0, seen).goal
    ex.replan(g, info, (0.5, 1.5, 0.0), 5.0, seen)
    d = ex.replan(g, info, (0.5, 1.5, 0.0), 11.0, seen)
    assert ex.blacklist and (first.x, first.y) in ex.blacklist
    assert d.goal is None or math.hypot(d.goal.x - first.x, d.goal.y - first.y) >= 0.3


def test_done_when_everything_known_and_seen() -> None:
    """A closed, fully known room that has been fully seen leaves nothing to explore."""
    g = np.full((40, 40), 100, np.int8)
    g[1:39, 1:39] = 0
    info = GridInfo(RES, 0.0, 0.0, 40, 40)
    seen = g == 0
    d = ExplorationPlanner(P).replan(g, info, (1.0, 1.0, 0.0), 0.0, seen)
    assert d.done and d.goal is None


def test_unreachable_clusters_wait_before_done() -> None:
    """Clusters that exist but cannot be reached do not end exploration at once."""
    g = np.full((40, 80), -1, np.int8)
    g[10:31, 0:41] = 100
    g[11:30, 1:40] = 0                     # closed room ...
    g[11:30, 50:70] = 0                    # ... and a separate known pocket next to unknown
    info = GridInfo(RES, 0.0, 0.0, 40, 80)
    seen = g == 0
    seen[11:30, 50:70] = False
    ex = ExplorationPlanner(P)
    d1 = ex.replan(g, info, (1.0, 1.0, 0.0), 0.0, seen)
    assert not d1.done and d1.goal is None and 'waiting' in d1.reason
    d2 = ex.replan(g, info, (1.0, 1.0, 0.0), P.stuck_timeout + 1.0, seen)
    assert d2.done


def test_reached_viewpoint_is_not_picked_again() -> None:
    """After goal_reached(), the same pose is not chosen even if its gain did not materialise."""
    g, info = corridor_with_unknown_room()
    ex = ExplorationPlanner(P)
    seen = g == 0
    a = ex.replan(g, info, (0.5, 1.5, 0.0), 0.0, seen).goal
    ex.goal_reached()
    b = ex.replan(g, info, (a.x, a.y, a.yaw), 1.0, seen).goal
    assert b is None or math.hypot(b.x - a.x, b.y - a.y) >= 0.3 or \
        abs(math.remainder(b.yaw - a.yaw, 2 * math.pi)) >= math.radians(30)


def test_small_leftovers_are_not_worth_a_flight() -> None:
    """A 0.2 x 0.2 m unseen spot is a goal by default, but not when a view must gain 0.1 m^2."""
    g = np.full((40, 160), 100, np.int8)
    g[1:39, 1:159] = 0
    info = GridInfo(RES, 0.0, 0.0, 40, 160)
    seen = g == 0
    seen[18:22, 150:154] = False
    d = ExplorationPlanner(P).replan(g, info, (1.0, 1.0, 0.0), 0.0, seen)
    assert d.goal is not None and d.goal.gain < 0.05
    ex = ExplorationPlanner(ExplorerParams(min_gain=0.1))
    assert ex.replan(g, info, (1.0, 1.0, 0.0), 0.0, seen).goal is None
    assert ex.replan(g, info, (1.0, 1.0, 0.0), P.stuck_timeout + 1.0, seen).done


def tight_passage(rows: slice, crumb: bool = False) -> tuple[np.ndarray, GridInfo, np.ndarray]:
    """A room that has been seen, and an unknown area behind a passage 3 m long. The full safety margin
    needs 16 rows (0.80 m). With `crumb`, 0.06 m^2 of the room are still unseen (min_gain is 0.1)."""
    g = np.full((80, 220), -1, np.int8)
    g[0:80, 0:142] = 100
    g[1:79, 1:80] = 0                               # room, 4 m x 3.9 m
    g[rows, 80:142] = 0                             # passage, x = 4 .. 7.1 m
    seen = g == 0
    if crumb:
        seen[20:25, 20:25] = False
    return g, GridInfo(RES, 0.0, 0.0, 80, 220), seen


TIGHT, WIDE = slice(32, 47), slice(31, 48)          # 0.75 m, 0.85 m


def test_crumbs_do_not_hide_a_tight_passage() -> None:
    """What is behind a passage too tight for the full margin is explored, crumbs or not (2026-12-22:
    crumbs ended a mission with a sixth of the maze unseen)."""
    for crumb in (False, True):
        g, info, seen = tight_passage(TIGHT, crumb)
        ex = ExplorationPlanner(ExplorerParams(min_gain=0.1))
        d = ex.replan(g, info, (3.0, 2.0, 0.0), 0.0, seen)
        assert d.goal is not None and d.goal.x > 4.0 and d.goal.gain > 1.0 and d.plan.success
        assert ex.margin_used == P.safety_margin / 2


def test_goal_is_kept_when_its_passage_closes_and_opens() -> None:
    """A passage that is wide enough on one map and too tight on the next does not change the goal."""
    wide, info, seen = tight_passage(WIDE, True)
    tight = tight_passage(TIGHT)[0]
    ex = ExplorationPlanner(ExplorerParams(min_gain=0.1))
    first = ex.replan(wide, info, (3.0, 2.0, 0.0), 0.0, seen).goal
    assert first.x > 4.0 and ex.margin_used == P.safety_margin
    for k, g in enumerate((tight, wide, tight, wide), 1):
        goal = ex.replan(g, info, (3.0 + 0.1 * k, 2.0, 0.0), float(k), seen).goal
        assert (goal.x, goal.y) == (first.x, first.y)
    ex.goal_reached()
    ex.replan(wide, info, (3.4, 2.0, 0.0), 6.0, seen)
    assert ex.margin_used == P.safety_margin        # the next goal starts with the full margin again


def test_looks_from_far_enough_to_recognise_a_person() -> None:
    """An unseen spot is looked at from coverage_min_range or more, facing it."""
    g = np.full((60, 80), 100, np.int8)
    g[1:59, 1:79] = 0
    info = GridInfo(RES, 0.0, 0.0, 60, 80)
    seen = g == 0
    seen[26:34, 36:44] = False                     # 0.4 x 0.4 m around (2.0, 1.5)
    ex = ExplorationPlanner(ExplorerParams(coverage_min_range=1.0, min_gain=0.1))
    goal = ex.replan(g, info, (1.4, 1.5, 0.0), 0.0, seen).goal      # the drone is 0.6 m away
    assert goal is not None and math.hypot(goal.x - 2.0, goal.y - 1.5) >= 0.95
    assert abs(math.remainder(math.atan2(1.5 - goal.y, 2.0 - goal.x) - goal.yaw, 2 * math.pi)) < 0.3


def test_new_path_leaves_the_old_one_where_the_drone_can_turn() -> None:
    """The new path starts with the 0.42 m the drone still flies while planning and braking."""
    g, info = np.zeros((80, 80), np.int8), GridInfo(RES, 0.0, 0.0, 80, 80)
    path = [(1.0, 2.0, 1.2), (2.0, 2.0, 1.2), (2.0, 3.0, 1.2)]

    def ahead(x, y, length=0.42, grid=g):
        return [(round(a, 2), round(b, 2)) for a, b in way_ahead(path, (x, y), length, grid, info, 0.3)]

    assert ahead(1.2, 2.0, 0.0) == [(1.2, 2.0)]                         # hovering: turn at once
    assert ahead(1.2, 2.0) == [(1.2, 2.0), (1.62, 2.0)]                 # moving: go on that far
    assert ahead(1.8, 2.0) == [(1.8, 2.0), (2.0, 2.0), (2.0, 2.22)]     # round the corner
    assert ahead(1.95, 2.0) == [(1.95, 2.0), (2.0, 2.37)]               # the corner is here
    assert ahead(2.0, 2.9) == [(2.0, 2.9), (2.0, 3.0)]                  # the path ends there
    assert ahead(1.2, 2.5) == [(1.2, 2.5)]                              # not on the path
    assert way_ahead([], (1.2, 2.0), 0.42, g, info, 0.3) == [(1.2, 2.0)]
    wall = g.copy()
    wall[:, 37:39] = 100                                                # new on the map, at x = 1.85 m
    assert ahead(1.2, 2.0, grid=wall) == [(1.2, 2.0)]


def test_joined_path_starts_with_the_way_ahead() -> None:
    """Old stretch, then the new plan, without the plan's own first point (the middle of a cell)."""
    pg = build_planning_grid(np.zeros((80, 80), np.int8), GridInfo(RES, 0.0, 0.0, 80, 80))
    lead = [(1.2, 2.01), (1.62, 2.01)]
    path = joined(lead, plan(pg, lead[-1], (1.62, 3.0)))
    assert path[:2] == lead and len(path) == 3 and math.dist(path[-1], (1.62, 3.0)) < 0.04
    assert joined([(1.0, 1.0)], plan(pg, (1.0, 1.0), (1.01, 1.01)))[0] == (1.0, 1.0)      # already there


def room_and_corridor() -> tuple[np.ndarray, GridInfo]:
    """A 2 m x 2 m room (x 0..2 m) with a 1 m corridor (x 2..5 m); all known, walls 2 cells thick."""
    g = np.full((60, 120), 100, np.int8)
    g[10:50, 5:45] = 0
    g[20:40, 45:105] = 0
    return g, GridInfo(RES, 0.0, 0.0, *g.shape)


def test_wide_places_are_rooms() -> None:
    """The room counts, the corridor does not; a person or smeared walls do not change that."""
    g, info = room_and_corridor()
    wide = wide_places(g, info, 1.3)
    assert wide[12:48, 7:43].all() and not wide[20:40, 50:105].any()
    person = g.copy()
    person[26:34, 21:29] = 100                      # 0.4 m, in the middle of the room
    assert wide_places(person, info, 1.3)[12:48, 7:20].all()
    thick = g.copy()
    thick[10:13, 5:45] = thick[47:50, 5:45] = 100   # walls 3 cells too thick on both sides
    assert wide_places(thick, info, 1.3)[15:45, 7:43].all()


def test_unknown_places_can_be_rooms() -> None:
    """Unknown floor next to a corridor is not written off as a corridor."""
    g, info = room_and_corridor()
    g[:, 60:] = -1
    assert wide_places(g, info, 1.3)[20:40, 65:].all()


def test_rooms_only_leaves_corridors_unchecked() -> None:
    """With the room seen and everything mapped, only room_min_width = 0 flies on into the corridor."""
    g, info = room_and_corridor()
    seen = np.zeros(g.shape, bool)
    seen[:, :48] = True                             # up to a step into the corridor
    all_floor = ExplorationPlanner(P).replan(g, info, (1.2, 1.5, 0.0), 0.0, seen)
    rooms = ExplorationPlanner(ExplorerParams(room_min_width=1.3)).replan(g, info, (1.2, 1.5, 0.0), 0.0, seen)
    assert all_floor.goal is not None and not all_floor.done
    assert rooms.goal is None and rooms.done
