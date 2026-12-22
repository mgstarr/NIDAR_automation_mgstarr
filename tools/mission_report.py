#!/usr/bin/env python3
"""Score a recorded Gazebo mission against ground truth (Phase 5).

Replays the ground-truth poses from a mission bag (/ground_truth/odom, /mission/state) through
the same camera model as grid_sim (camera_hfov, coverage_range, rays stop at walls and survivors)
on the true maze, and reports: mission time (take-off to DONE, sim time), path length,
survivors that fell inside camera coverage, coverage of the arena's free cells, per-room
coverage of the seeable cells (grid_sim.World.seeable), and how far from home it landed. With
--tags it also scores the survivor list of the tagger: tagged survivors, right 1 m cells, false tags.

Usage:
    python3 tools/mission_report.py --bag /tmp/mission_bag_1_true --seed 1 [--tags results/<date_time>/survivors.json]
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import grid_sim as G  # noqa: E402
from airmouse_nav.core.coverage import ray_cells  # noqa: E402


def read_bag(path: str):
    """Ground-truth poses (t, x, y, z, yaw) and state changes (t, state) from a mission bag."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id='mcap'),
           rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    poses, states, dets = [], [], []
    while r.has_next():
        topic, data, t = r.read_next()
        if topic not in ('/ground_truth/odom', '/mission/state', '/detection/survivors'):
            continue
        m = deserialize_message(data, get_message(types[topic]))
        if topic == '/detection/survivors':
            if m.detections:
                dets.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                             len(m.detections)))
        elif topic == '/ground_truth/odom':
            p, q = m.pose.pose.position, m.pose.pose.orientation
            stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            poses.append((stamp, p.x, p.y, p.z, yaw))
        else:
            states.append((t * 1e-9, m.data))
    poses.sort()
    return poses, states, dets


def score_tags(tags: list[dict], survivors: list[tuple[float, float]], corner: tuple[float, float],
               near: float = 1.0) -> str:
    """Compare tags with the true survivors (each tag takes the nearest free one within `near` m).

    `corner` is the map position of the corner of cell (0, 0) of the 1 m reference grid.
    """
    pairs = sorted((math.hypot(t['x'] - sx, t['y'] - sy), i, k) for i, t in enumerate(tags)
                   for k, (sx, sy) in enumerate(survivors))
    match: dict[int, tuple[int, float]] = {}
    used: set[int] = set()
    for d, i, k in pairs:
        if d <= near and i not in used and k not in match:
            match[k] = (i, d)
            used.add(i)
    right, lines = 0, []
    for k, (sx, sy) in enumerate(survivors):
        cell = [math.floor(sx - corner[0]), math.floor(sy - corner[1])]
        if k not in match:
            lines.append(f'  survivor at ({sx:.2f}, {sy:.2f}), cell {cell}: MISSED')
            continue
        i, d = match[k]
        ok = tags[i]['cell'] == cell
        right += ok
        fx, fy = (sx - corner[0]) % 1.0, (sy - corner[1]) % 1.0
        border = min(fx, 1 - fx, fy, 1 - fy)
        lines.append(f"  survivor at ({sx:.2f}, {sy:.2f}), cell {cell}: tag {tags[i]['id']} {tags[i]['cell']}, "
                     f"{100 * d:.0f} cm off, {tags[i]['sightings']} sightings, {'right cell' if ok else 'NEXT CELL'}"
                     + (f' ({100 * border:.0f} cm from the border)' if border < 0.15 else ''))
    lines += [f"  FALSE tag {t['id']} at ({t['x']:.2f}, {t['y']:.2f}), {t['sightings']} sightings"
              for i, t in enumerate(tags) if i not in used]
    errors = [d for _, d in match.values()] or [math.nan]
    return '\n'.join([f'TAGS {len(match)}/{len(survivors)} survivors tagged, {right} in the right cell, '
                      f'{len(tags) - len(used)} false; position error mean {100 * np.mean(errors):.0f} cm, '
                      f'max {100 * max(errors):.0f} cm'] + ['TAGS' + q for q in lines])


def main() -> int:
    """Print the mission report."""
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--bag', required=True)
    ap.add_argument('--seed', type=int, required=True)
    ap.add_argument('--tags', type=Path, help='survivors.json written by the tagger')
    args = ap.parse_args()
    p = G.flight_settings()[0]
    w = G.World(args.seed)
    poses, states, dets = read_bag(args.bag)
    flying = [q for q in poses if q[3] > 0.5]
    seen = np.zeros(w.occ.shape, bool)
    survivors: set[int] = set()
    last_t = -1.0
    for t, x, y, z, yaw in flying:
        if t - last_t < 0.2:          # 5 Hz is plenty at <= 0.6 m/s and 0.8 rad/s
            continue
        last_t = t
        rows, cols = ray_cells(w.truth, w.info, x, y, yaw, p.camera_hfov, p.coverage_range,
                               min_range=p.coverage_min_range)
        survivors |= w.in_view(x, y, yaw, p)
        free = ~w.occ[rows, cols]
        seen[rows[free], cols[free]] = True
    # Detected survivors: at each detection frame, the survivors the camera could see then
    # (ground-truth pose at the frame's stamp, same ray model, out to SENSOR_RANGE x 2).
    detected: set[int] = set()
    false_frames = 0
    pt = np.array([q[0] for q in poses])
    for t, _n in dets:
        k = int(np.clip(np.searchsorted(pt, t), 0, len(poses) - 1))
        _, x, y, z, yaw = poses[k]
        rows, cols = ray_cells(w.truth, w.info, x, y, yaw, p.camera_hfov, 6.0)
        ids = w.survivor_id[rows, cols]
        in_view = {int(i) for i in ids[ids >= 0]}
        detected |= in_view
        false_frames += not in_view
    length = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(poses, poses[1:])
                 if b[3] > 0.3)
    t_takeoff = next((q[0] for q in poses if q[3] > 0.3), poses[0][0])
    t_end = next((q[0] for q in reversed(poses) if q[3] > 0.3), poses[-1][0])
    seeable = w.seeable(p)
    rooms = []
    for room in w.rooms:
        target = room & seeable
        rooms.append(float((seen & target).sum()) / max(1, int(target.sum())))
    true_free = w.arena & ~w.occ
    # Landing place: 2 s after the last moment in the air. Later poses do not count, the simulated
    # motors never stop and make the drone creep along the ground (3 mm/s).
    final = next((q for q in poses if q[0] >= t_end + 2.0), poses[-1])
    print(f'seed {args.seed}: final state {states[-1][1] if states else "?"}; '
          f'flight time {t_end - t_takeoff:.0f} s; path {length:.1f} m; '
          f'survivors in coverage {len(survivors)}/{len(w.maze.survivors)}; '
          f'survivors DETECTED {len(detected)}/{len(w.maze.survivors)} '
          f'({len(dets)} frames with detections, {false_frames} with no survivor in view); '
          f'arena coverage {100 * (seen & true_free).sum() / true_free.sum():.1f}%; '
          f'rooms >= 95% of seeable {sum(f >= 0.95 for f in rooms)}/{len(rooms)} '
          f'(min {100 * min(rooms):.0f}%); landed '
          f'{math.hypot(final[1], final[2]):.2f} m from home')
    if args.tags is not None:
        tags = json.loads(args.tags.read_text())['survivors'] if args.tags.exists() else []
        print(score_tags(tags, [(s['x'], s['y']) for s in w.maze.survivors], (w.bounds[0], w.bounds[2])))
    return 0


if __name__ == '__main__':
    sys.exit(main())
