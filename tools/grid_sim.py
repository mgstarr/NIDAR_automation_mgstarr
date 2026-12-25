#!/usr/bin/env python3
"""Fast pure-Python mission simulator (Phase 5): no Gazebo, no ROS.

The ground-truth maze comes from the maze generator (same seed = same maze as in Gazebo).
A simulated camera (camera_hfov, 0.3-3.0 m) and, optionally, a 360-degree LiDAR (0.05-3.0 m)
reveal it into a map (-1 unknown, 0 free, 100 occupied). The same core modules as in flight then
run the mission: take-off, look-around, EXPLORE (viewpoints + A*), RETURN_HOME, LAND. The real
path follower (PurePursuit, 30 Hz) steers a drone that answers its commands as late as the one in
Gazebo does (class Drone). Not simulated: position errors, height. The map is perfect, unless --smear
draws the walls up to 0.15 m too thick in places that change with time, as a SLAM map does: 1 m
corridors then close for the full safety margin now and then.

The command line uses the settings the drone flies with (airmouse_bringup/config/*.yaml).

Usage:
    python3 tools/grid_sim.py --seeds 1-50 [--lidar false] [--smear] [--quiet]
    python3 tools/grid_sim.py --seeds 3 --plot /tmp/seed3.png      # map + coverage + track

Checks per run: every room >= 95% seen (of the room cells the camera can see from some pose
the drone may fly to: World.seeable; the raw share of all room cells is reported too), every
survivor hit by a camera ray, ends at home (within 0.3 m) and landed, and never closer to a
wall, a survivor or unknown space than guarded_radius (the drone's own radius).
"""

from __future__ import annotations

import argparse
import importlib.util
import math
import sys
import time
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / 'src' / 'airmouse_nav'))

from airmouse_nav.core.astar import plan  # noqa: E402
from airmouse_nav.core.coverage import Coverage, ray_cells  # noqa: E402
from airmouse_nav.core.grid_utils import (GridInfo, build_planning_grid,  # noqa: E402
                                          clear_unknown_around, world_to_cell)
from airmouse_nav.core.mission import Mission, State, Trigger, should_return  # noqa: E402
from airmouse_nav.core.pure_pursuit import Pose, PurePursuit, PursuitParams  # noqa: E402
from airmouse_nav.core.viewpoint import (BRAKE_TIME, ExplorationPlanner,  # noqa: E402
                                         ExplorerParams, dijkstra_costs, joined, relaxed_margins,
                                         way_ahead)

_spec = importlib.util.spec_from_file_location(
    'generate_maze', REPO / 'src' / 'airmouse_description' / 'scripts' / 'generate_maze.py')
gm = importlib.util.module_from_spec(_spec)
sys.modules['generate_maze'] = gm
_spec.loader.exec_module(gm)

CONFIG = REPO / 'src' / 'airmouse_bringup' / 'config'
MARGIN = 1.0              # m of open floor simulated around the arena (outside the entry)
SURVIVOR_RADIUS = 0.20
CAMERA_MIN_RANGE = 0.4    # m, depth camera (D455, spec tables 2026-12-25)
SENSOR_RANGE = 3.0        # depth / LiDAR range used for mapping (Grid/RangeMax)
DT = 0.2                  # s per simulation step (sensing, mission logic)
CONTROL_STEPS = 6         # controller steps per simulation step (30 Hz)
LANDING_TIME = 15.0       # s (owner approved)
ALTITUDE = 1.2            # m
# How late the Gazebo drone follows its commands (fitted to a recorded flight, 2026-12-21):
SPEED_DELAY, SPEED_LAG, TURN_LAG = 0.16, 0.45, 0.55     # s
PLAN_TIME = 0.15          # s a replan takes in explorer_node, at least; here it costs no time


def flight_settings() -> tuple[ExplorerParams, PursuitParams, float]:
    """What the drone flies with (config/*.yaml): explorer, path follower, time limit in s."""
    import yaml
    values = {}
    for name, node in (('planner', '/**'), ('controller', '/**'), ('explorer', 'explorer_node')):
        values |= yaml.safe_load((CONFIG / f'{name}.yaml').read_text())[node]['ros__parameters']
    for name in ('camera_hfov', 'goal_tolerance_yaw'):      # the files use degrees
        values[name] = math.radians(values[name])

    def pick(cls):
        return cls(**{k: v for k, v in values.items() if k in cls.__dataclass_fields__})
    return pick(ExplorerParams), pick(PursuitParams), values['mission_time_limit']


@dataclass
class SimResult:
    """Outcome of one simulated mission."""

    seed: int
    use_lidar: bool
    state: str = ''
    time: float = 0.0
    path_length: float = 0.0
    rooms_seen: int = 0
    rooms: int = 0
    room_raw: list[float] = field(default_factory=list)     # seen / all free room cells
    room_seeable: list[float] = field(default_factory=list)  # seen / seeable room cells
    survivors_seen: int = 0
    survivors: int = 0
    looks: list[float] = field(default_factory=list)    # s each survivor was well in view
    spots: list[float] = field(default_factory=list)    # sightings to expect of a person at each spot in the rooms
    coverage: float = 0.0           # seen fraction of true free cells inside the arena
    home_error: float = math.inf
    violations: list[str] = field(default_factory=list)
    min_clearance: float = math.inf
    close_time: float = 0.0         # s spent within 5 cm of touching something
    wall_time: float = 0.0
    track: list[tuple[float, float]] = field(default_factory=list)

    @property
    def ok(self) -> bool:
        """All Phase 5 checks passed."""
        return (self.state == 'DONE' and self.rooms_seen == self.rooms
                and self.survivors_seen == self.survivors and self.home_error <= 0.3
                and not self.violations)


class World:
    """Ground truth: walls, survivors, rooms on a grid with a margin around the arena."""

    def __init__(self, seed: int) -> None:
        self.maze = gm.generate(gm.MazeConfig(seed=seed))
        occ, (x0, y0) = gm.rasterize(self.maze)
        res = self.maze.config.resolution
        m = int(round(MARGIN / res))
        self.occ = np.pad(occ, m)
        self.info = GridInfo(res, x0 - MARGIN, y0 - MARGIN, *self.occ.shape)
        rows, cols = np.mgrid[0:self.info.rows, 0:self.info.cols]
        cx = self.info.origin_x + (cols + 0.5) * res
        cy = self.info.origin_y + (rows + 0.5) * res
        self.walls = np.where(self.occ, 100, 0).astype(np.int8)      # the maze without the survivors
        self.survivor_id = np.full(self.occ.shape, -1, int)
        for k, s in enumerate(self.maze.survivors):
            disc = (cx - s['x']) ** 2 + (cy - s['y']) ** 2 <= SURVIVOR_RADIUS ** 2
            self.occ |= disc
            self.survivor_id[disc] = k
        self.truth = np.where(self.occ, 100, 0).astype(np.int8)
        self.bounds = self.maze.bounds()
        self.spots = np.zeros(self.occ.shape, bool)       # where the generator can put a survivor
        edge = self.maze.config.survivor_margin
        for k in range(len(self.maze.rooms)):
            xa, xb, ya, yb = self.maze.room_box(k)
            self.spots |= (cx >= xa + edge) & (cx <= xb - edge) & (cy >= ya + edge) & (cy <= yb - edge)
        self.rooms = []
        for k in range(len(self.maze.rooms)):
            xa, xb, ya, yb = self.maze.room_box(k)
            self.rooms.append(((cx >= xa) & (cx <= xb) & (cy >= ya) & (cy <= yb)) & ~self.occ)
        xa, xb, ya, yb = self.bounds
        self.arena = (cx >= xa) & (cx <= xb) & (cy >= ya) & (cy <= yb)
        from scipy import ndimage
        self.clearance = ndimage.distance_transform_edt(~self.occ) * res - res / 2
        self._seeable = None

    def seeable(self, p: ExplorerParams) -> np.ndarray:
        """Free cells an ideal explorer could ever see under the drone's own safety rules.

        Grown from the start, as the real drone must: at first only what is visible from home
        (any heading, within coverage_range) is known. Then, repeatedly: unknown space is
        inflated like a wall; from every safe cell reachable from home the camera looks around;
        whatever it sees becomes known. This stops when nothing new is seen. Cells outside the
        result (e.g. the shadow behind a survivor who blocks the way round) cannot be required
        of any explorer that keeps the safety band around unknown space.
        """
        if self._seeable is not None:
            return self._seeable
        base = np.where(self.occ | ~self.arena, 100, 0).astype(np.int8)
        free = ~self.occ & self.arena
        step = 3   # every 3rd cell (0.15 m) in each direction is a viewing position
        visible = np.zeros(self.occ.shape, bool)
        checked = np.zeros(self.occ.shape, bool)   # seen from coverage_min_range or more
        known_occ = np.zeros(self.occ.shape, bool)
        used = np.zeros(self.occ.shape, bool)      # viewing positions already cast from

        def look(x: float, y: float) -> None:
            rows, cols = ray_cells(base, self.info, x, y, 0.0, 2 * math.pi, p.coverage_range)
            hit = base[rows, cols] >= 50
            known_occ[rows[hit], cols[hit]] = True
            visible[rows[~hit], cols[~hit]] = True
            far = np.hypot(self.info.origin_x + (cols + 0.5) * self.info.resolution - x,
                           self.info.origin_y + (rows + 0.5) * self.info.resolution - y) \
                >= p.coverage_min_range
            checked[rows[far], cols[far]] = True

        look(0.0, 0.0)
        for _ in range(200):
            g = np.full(self.occ.shape, -1, np.int8)
            g[visible & free] = 0
            g[known_occ | ~self.arena] = 100
            g = clear_unknown_around(g, self.info, (0.0, 0.0), p.clear_radius)
            pg = build_planning_grid(g, self.info, p.guarded_radius, p.safety_margin,
                                     p.wall_cost_range)
            costs = dijkstra_costs(pg, (0.0, 0.0), p.wall_cost_weight)
            new = np.isfinite(costs) & ~used
            new[np.arange(self.occ.shape[0]) % step != 0, :] = False
            new[:, np.arange(self.occ.shape[1]) % step != 0] = False
            if not new.any():
                break
            for r, c in np.argwhere(new):
                look(self.info.origin_x + (c + 0.5) * self.info.resolution,
                     self.info.origin_y + (r + 0.5) * self.info.resolution)
            used |= new
        self._seeable = checked & free
        return self._seeable

    def sense(self, grid: np.ndarray, x: float, y: float, yaw: float, hfov: float,
              lidar: bool) -> None:
        """Reveal truth into `grid` from the camera (and LiDAR)."""
        for fov, nearest in [(hfov, CAMERA_MIN_RANGE)] + [(2 * math.pi, 0.0)] * lidar:
            rows, cols = ray_cells(self.truth, self.info, x, y, yaw, fov, SENSOR_RANGE,
                                   min_range=nearest)
            grid[rows, cols] = self.truth[rows, cols]

    def in_view(self, x: float, y: float, yaw: float, p: ExplorerParams) -> set[int]:
        """Survivors the detector can recognise from here (same view as for the coverage)."""
        ids = self.survivor_id[ray_cells(self.truth, self.info, x, y, yaw, p.camera_hfov,
                                         p.coverage_range, min_range=p.coverage_min_range)]
        return {int(i) for i in ids[ids >= 0]}


def sightings(w: World, x: float, y: float, yaw: float, hfov: float, seconds: float,
              into: np.ndarray) -> None:
    """Add the sightings the detector would have, in `seconds`, of a person on each cell in view: 5
    pictures a second x its measured hit rate (docs/handoff/tagging.md: 25-37 % from 0.7 to 1 m,
    45-89 % from 1 to 3.4 m; the lower ends are used here, and nothing beyond 3 m)."""
    for near, rate in ((0.7, 0.25), (1.0, 0.20)):       # 0.25 from 0.7 m on, 0.45 from 1 m on
        cells = ray_cells(w.walls, w.info, x, y, yaw, hfov, SENSOR_RANGE, min_range=near)
        into[cells] += 5.0 * rate * seconds


class Smear:
    """Walls drawn too thick, like on a SLAM map: 0 to 3 cells, different from place to place, slowly
    changing. Two such walls opposite each other leave 0.70 m or more of a 1 m corridor."""

    PERIOD = 20.0       # s from one pattern to the next
    LEVELS = (0.5, 0.8, 0.95)       # share of the places with less than 1, 2, 3 extra cells

    def __init__(self, w: World) -> None:
        from scipy import ndimage
        self.near = np.ceil(ndimage.distance_transform_cdt(~w.occ, 'chessboard'))      # cells to a wall
        self.rng, self.filter = np.random.default_rng(w.maze.config.seed), ndimage.gaussian_filter
        self.patterns: list[np.ndarray] = []

    def pattern(self, k: int) -> np.ndarray:
        """Smooth random field no. k with values spread evenly over 0..1."""
        while len(self.patterns) <= k:
            f = self.filter(self.rng.standard_normal(self.near.shape), 8)
            self.patterns.append(np.argsort(np.argsort(f, axis=None)).reshape(f.shape) / f.size)
        return self.patterns[k]

    def draw(self, grid: np.ndarray, t: float) -> np.ndarray:
        """Copy of the map with the walls smeared as they are at time t."""
        k, part = int(t // self.PERIOD), (t % self.PERIOD) / self.PERIOD
        extra = np.digitize((1 - part) * self.pattern(k) + part * self.pattern(k + 1), self.LEVELS)
        out = grid.copy()
        out[(grid == 0) & (self.near <= extra)] = 100
        return out


class Drone:
    """The path follower and a drone that answers it like the one in Gazebo."""

    def __init__(self, params: PursuitParams) -> None:
        self.p, self.pp = params, PurePursuit(params)
        self.x = self.y = self.yaw = 0.0
        self.vx = self.vy = self.turn = 0.0
        self.on_the_way = deque([(0.0, 0.0)] * round(SPEED_DELAY * CONTROL_STEPS / DT))
        self.reached = False

    def lead(self, grid: np.ndarray, info: GridInfo, radius: float) -> list[tuple[float, float]]:
        """What is still flown of the current path (as explorer_node does)."""
        length = math.hypot(self.vx, self.vy) * (BRAKE_TIME + PLAN_TIME)
        return way_ahead(self.pp.points, (self.x, self.y), length, grid, info, radius)

    def go(self, points: list[tuple[float, float]], yaw: float | None) -> None:
        """New path (one point = turn on the spot)."""
        points = points if len(points) > 1 else points * 2
        self.pp.set_path([(x, y, ALTITUDE) for x, y in points], yaw)
        self.reached = False

    def fly(self) -> float:
        """Fly for DT; returns the distance flown."""
        dt, flown = DT / CONTROL_STEPS, 0.0
        for _ in range(CONTROL_STEPS):
            c = self.pp.update(Pose(self.x, self.y, ALTITUDE, self.yaw), dt)
            self.reached = self.reached or c.reached
            k = min(1.0, self.p.max_speed / max(1e-9, math.hypot(c.vx, c.vy)))   # safety hook
            self.on_the_way.append((c.vx * k, c.vy * k))
            ux, uy = self.on_the_way.popleft()
            self.vx += (ux - self.vx) * dt / SPEED_LAG
            self.vy += (uy - self.vy) * dt / SPEED_LAG
            self.turn += (c.yaw_rate - self.turn) * dt / TURN_LAG
            self.x += self.vx * dt
            self.y += self.vy * dt
            self.yaw += self.turn * dt
            flown += math.hypot(self.vx, self.vy) * dt
        return flown


def run(seed: int, use_lidar: bool = True, params: ExplorerParams | None = None,
        control: PursuitParams | None = None, time_limit: float = 1800.0,
        record: bool = False, stop_after: float = math.inf, smear: bool = False) -> SimResult:
    """Simulate one mission: a full one, or its first `stop_after` seconds (quick comparisons)."""
    t_wall = time.time()
    p = params or ExplorerParams()
    w = World(seed)
    info = w.info
    grid = np.full(w.truth.shape, -1, np.int8)
    cov = Coverage(info)
    ex = ExplorationPlanner(p)
    mission = Mission()
    res = SimResult(seed, use_lidar, rooms=len(w.rooms), survivors=len(w.maze.survivors))
    smeared = Smear(w) if smear else None
    drone = Drone(control or PursuitParams())
    t, home = 0.0, (0.0, 0.0)
    looks = [0.0] * len(w.maze.survivors)
    expect = np.zeros(w.truth.shape)
    next_look = next_replan = 0.0
    known_at_plan = 0
    look_left = 4                         # look-around: four 90-degree turns
    turning = False                       # no-LiDAR mode: turning to the view after arriving
    home_costs, home_costs_t = None, -math.inf

    def around(center: tuple[float, float], g: np.ndarray, margin: float):
        return build_planning_grid(clear_unknown_around(g, info, center, p.clear_radius), info,
                                   p.guarded_radius, margin, p.wall_cost_range)

    mission.handle(Trigger.START)
    while t < min(stop_after, time_limit + 600) and mission.state != State.DONE:
        st, x, y, yaw = mission.state, drone.x, drone.y, drone.yaw
        if st in (State.TAKEOFF, State.LAND):
            t += 5.0                      # 1.2 m at 0.3 m/s (+ margin)
            mission.handle(Trigger.ALTITUDE_REACHED if st == State.TAKEOFF else Trigger.LANDED)
            continue
        if t >= next_look:                # the map is updated twice a second in flight
            next_look = t + 0.4
            w.sense(grid, x, y, yaw, p.camera_hfov, use_lidar)
            sightings(w, x, y, yaw, p.camera_hfov, 0.4, expect)
            for k in w.in_view(x, y, yaw, p):
                looks[k] += 0.4
            cov.update(grid, x, y, yaw, p.camera_hfov, p.coverage_range, p.coverage_min_range)
            g = outside_blocked(smeared.draw(grid, t) if smeared else grid, w)
            known = int(np.count_nonzero(g >= 0))
        r, c = world_to_cell(info, x, y)
        if st == State.EXPLORE and look_left > 0:
            if not drone.pp.points or drone.reached:
                look_left -= bool(drone.pp.points)
                if look_left:
                    drone.go([(x, y)], yaw + math.pi / 2)
        elif st == State.EXPLORE:
            if drone.reached and ex.goal is not None:
                if use_lidar or turning:
                    ex.goal_reached()
                    turning, next_replan = False, 0.0
                else:
                    turning = True
                    drone.go([(x, y)], ex.goal.yaw)
            if not turning and (t >= next_replan or known > 1.02 * known_at_plan):
                next_replan, known_at_plan = t + 1.0, known
                lead = drone.lead(g, info, p.guarded_radius)
                d = ex.replan(g, info, (*lead[-1], yaw), t, cov.seen)
                if d.done:
                    mission.handle(Trigger.EXPLORATION_DONE)
                    next_replan = 0.0
                    continue
                if d.goal is not None and d.plan is not None and d.plan.success:
                    drone.go(joined(lead, d.plan), d.goal.yaw if use_lidar else None)
                elif drone.reached or not drone.pp.points:
                    drone.go([(x, y)], yaw + math.pi / 4)      # nothing to go to: look around
                # Return budget (Dijkstra from home, refreshed every 10 s, or at once when the
                # drone is in a cell the last search did not reach).
                if (home_costs is None or t - home_costs_t > 10.0
                        or not np.isfinite(home_costs[r, c])):
                    home_costs = dijkstra_costs(around(home, g, p.safety_margin), home,
                                                p.wall_cost_weight)
                    home_costs_t = t
                hc = home_costs[r, c]
                if not np.isfinite(hc):      # e.g. drone inside inflation: straight line x 2
                    hc = 2.0 * math.hypot(x - home[0], y - home[1])
                if should_return(t, time_limit, hc, drone.p.max_speed, 1.5, LANDING_TIME, 120.0):
                    mission.handle(Trigger.BUDGET_LOW)
                    next_replan = 0.0
                    continue
        elif st == State.RETURN_HOME:
            if math.hypot(x - home[0], y - home[1]) <= 0.15 and drone.reached:
                mission.handle(Trigger.AT_HOME)
                continue
            if t >= next_replan:
                next_replan = t + 1.0
                lead = drone.lead(g, info, p.guarded_radius)
                gg = clear_unknown_around(g, info, home, p.clear_radius)
                for margin in relaxed_margins(p.safety_margin):      # as explorer_node does
                    back = plan(around((x, y), gg, margin), lead[-1], home,
                                wall_cost_weight=p.wall_cost_weight)
                    if back.success:
                        break
                if back.success:         # if not: try again on the next map, as explorer_node does
                    drone.go(joined(lead, back) + [home], None)
        res.path_length += drone.fly()
        t += DT
        r, c = world_to_cell(info, drone.x, drone.y)
        clearance = float(w.clearance[r, c])
        res.min_clearance = min(res.min_clearance, clearance)
        res.close_time += DT * (clearance < p.guarded_radius + 0.05)
        k = int(p.guarded_radius / info.resolution)       # own radius in cells: all of it known?
        around_me = np.concatenate((g[r - k:r + k + 1, c], g[r, c - k:c + k + 1]))
        blind = clearance > p.guarded_radius and (around_me < 0).any()
        if clearance < p.guarded_radius - 0.03 or blind:
            res.violations.append(f't={t:.0f}s at ({drone.x:.2f},{drone.y:.2f}): {clearance:.2f} m '
                                  f'from a wall' + (', next to unknown space' if blind else ''))
        if record:
            res.track.append((drone.x, drone.y))

    x, y = drone.x, drone.y
    res.state = mission.state.value
    res.time = t
    res.home_error = math.hypot(x - home[0], y - home[1])
    res.looks = looks
    res.spots = expect[w.spots].tolist()
    res.survivors_seen = sum(s > 0 for s in looks)
    seen = cov.seen
    seeable = w.seeable(p)
    for room in w.rooms:
        res.room_raw.append(float((seen & room).sum()) / max(1, int(room.sum())))
        target = room & seeable
        res.room_seeable.append(float((seen & target).sum()) / max(1, int(target.sum())))
    res.rooms_seen = sum(1 for f in res.room_seeable if f >= 0.95)
    true_free = w.arena & ~w.occ
    res.coverage = float((seen & true_free).sum()) / max(1, int(true_free.sum()))
    res.wall_time = time.time() - t_wall
    if record:
        res.map, res.seen, res.world = grid, seen, w
    return res


def outside_blocked(grid: np.ndarray, w: World) -> np.ndarray:
    """Map copy with everything outside the arena marked occupied (never explore outside)."""
    g = grid.copy()
    g[~w.arena] = 100
    return g


def parse_seeds(text: str) -> list[int]:
    """'1-50' or '3,5,7' -> list of ints."""
    out = []
    for part in text.split(','):
        if '-' in part:
            a, b = part.split('-')
            out += list(range(int(a), int(b) + 1))
        else:
            out.append(int(part))
    return out


def main() -> int:
    """Run missions over seeds and print a summary."""
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--seeds', default='1-10')
    ap.add_argument('--lidar', default='true')
    ap.add_argument('--smear', action='store_true', help='walls drawn too thick in places')
    ap.add_argument('--quiet', action='store_true')
    ap.add_argument('--plot', help='PNG of the last seed: map, coverage and track')
    args = ap.parse_args()
    lidar = args.lidar.lower() == 'true'
    params, control, time_limit = flight_settings()
    results = []
    for seed in parse_seeds(args.seeds):
        r = run(seed, lidar, params, control, time_limit, record=bool(args.plot), smear=args.smear)
        results.append(r)
        if not args.quiet or not r.ok:
            print(f'seed {seed:3d} lidar={lidar!s:5} {r.state:5} {"OK  " if r.ok else "FAIL"} '
                  f'time {r.time:6.0f} s  path {r.path_length:6.1f} m  rooms {r.rooms_seen}/{r.rooms} '
                  f'survivors {r.survivors_seen}/{r.survivors}  coverage {100 * r.coverage:5.1f}%  '
                  f'(raw min {100 * min(r.room_raw):.0f}%)  '
                  f'weakly seen spots {100 * np.mean(np.array(r.spots) < 5):.0f}%  '
                  f'home {r.home_error:.2f} m  min clear {r.min_clearance:.2f} m  close {r.close_time:.0f} s  '
                  f'({r.wall_time:.0f} s wall)' + (f'  {r.violations[:2]}' if r.violations else ''),
                  flush=True)
    ok = sum(r.ok for r in results)
    print(f'SUMMARY {ok}/{len(results)} OK; mean time {np.mean([r.time for r in results]):.0f} s, '
          f'mean coverage {100 * np.mean([r.coverage for r in results]):.1f}%')
    if args.plot and results:
        plot(results[-1], args.plot)
    return 0 if ok == len(results) else 1


def plot(r: SimResult, out: str) -> None:
    """Map (grey unknown, black walls), seen cells (green) and the track (blue)."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    info = r.world.info
    img = np.where(r.map < 0, 0.6, np.where(r.map >= 50, 0.0, 1.0))
    rgb = np.dstack([img, img, img])
    rgb[r.seen] = [0.75, 1.0, 0.75]
    ext = (info.origin_x, info.origin_x + info.cols * info.resolution,
           info.origin_y, info.origin_y + info.rows * info.resolution)
    fig, ax = plt.subplots(figsize=(8, 8))
    ax.imshow(rgb, origin='lower', extent=ext)
    xs, ys = zip(*r.track)
    ax.plot(xs, ys, '-', color='tab:blue', lw=1)
    for s in r.world.maze.survivors:
        ax.plot(s['x'], s['y'], 'o', color='orange', ms=6)
    ax.set_title(f'seed {r.seed}: {r.state}, {r.time:.0f} s, rooms {r.rooms_seen}/{r.rooms}, '
                 f'survivors {r.survivors_seen}/{r.survivors}')
    fig.savefig(out, dpi=100)


if __name__ == '__main__':
    sys.exit(main())
