#!/usr/bin/env python3
"""Minimum wall clearance during a run, from the ground-truth pose and the maze layout (Phase 4).

Clearance = horizontal distance from the drone's centre to the nearest wall surface (wall cells
of the ground-truth layout.pgm, as exact squares) or survivor (disc, radius 0.20 m, from
layout.json). Gap = the same for the drone's outline, a 0.606 m x 0.518 m rectangle turned with the
drone (owner, 2026-12-29). Wall contact if the gap is 0 or less.

Usage (sim running with use_ground_truth:=true):
    python3 tools/clearance.py --layout src/airmouse_description/worlds/generated/seed_3_plain \
        [--duration 120] [--min-altitude 0.5]
Prints the running minimum every 10 s and a summary at the end (Ctrl+C or --duration).
Library use: Clearance(layout_dir).at(x, y) -> metres.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, str(Path(__file__).resolve().parent))
from map_io import load  # noqa: E402

SURVIVOR_RADIUS = 0.20
GUARDED_RADIUS = 0.303  # planner.yaml guarded_radius (half the drone's length)
DRONE_LENGTH, DRONE_WIDTH = 0.606, 0.518     # planner.yaml drone_length, drone_width


def outline(x: float, y: float, yaw: float, step: float = 0.02) -> np.ndarray:
    """Points on the drone's rectangular outline, every `step` metres."""
    a, b = DRONE_LENGTH / 2, DRONE_WIDTH / 2
    pts = []
    for (x0, y0), (x1, y1) in (((-a, -b), (a, -b)), ((a, -b), (a, b)), ((a, b), (-a, b)), ((-a, b), (-a, -b))):
        n = max(2, int(math.hypot(x1 - x0, y1 - y0) / step))
        t = np.linspace(0.0, 1.0, n, endpoint=False)
        pts.append(np.column_stack([x0 + t * (x1 - x0), y0 + t * (y1 - y0)]))
    p = np.vstack(pts)
    c, s = math.cos(yaw), math.sin(yaw)
    return np.column_stack([x + c * p[:, 0] - s * p[:, 1], y + s * p[:, 0] + c * p[:, 1]])


class Clearance:
    """Exact distance to the nearest wall cell square or survivor disc."""

    def __init__(self, layout_dir: str | Path) -> None:
        layout_dir = Path(layout_dir)
        m = load(layout_dir / 'layout.yaml')
        self.res = m.resolution
        rows, cols = np.nonzero(m.grid == 100)
        self.centres = np.column_stack([m.origin[0] + (cols + 0.5) * m.resolution,
                                        m.origin[1] + (rows + 0.5) * m.resolution])
        self.tree = cKDTree(self.centres)
        info = json.loads((layout_dir / 'layout.json').read_text())
        self.survivors = [tuple(s['position'][:2]) for s in info.get('survivors', [])]

    def gap(self, x: float, y: float, yaw: float) -> float:
        """Distance (m) from the drone's outline to the nearest wall or survivor; <= 0 = contact."""
        pts = outline(x, y, yaw)
        _, idx = self.tree.query(pts, k=min(8, len(self.centres)))
        c = self.centres[idx]                                   # (n, k, 2)
        h = self.res / 2
        dx = np.maximum(np.abs(pts[:, None, 0] - c[..., 0]) - h, 0.0)
        dy = np.maximum(np.abs(pts[:, None, 1] - c[..., 1]) - h, 0.0)
        best = float(np.hypot(dx, dy).min())
        for sx, sy in self.survivors:
            best = min(best, float(np.hypot(pts[:, 0] - sx, pts[:, 1] - sy).min()) - SURVIVOR_RADIUS)
        return best

    def at(self, x: float, y: float) -> float:
        """Clearance (m) at map-frame point (x, y)."""
        _, idx = self.tree.query((x, y), k=min(16, len(self.centres)))
        h = self.res / 2
        c = self.centres[np.atleast_1d(idx)]
        dx = np.maximum(np.abs(x - c[:, 0]) - h, 0.0)
        dy = np.maximum(np.abs(y - c[:, 1]) - h, 0.0)
        best = float(np.hypot(dx, dy).min())
        for sx, sy in self.survivors:
            best = min(best, math.hypot(x - sx, y - sy) - SURVIVOR_RADIUS)
        return best


def main() -> int:
    """Watch /ground_truth/odom and report the minimum clearance."""
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--layout', required=True, help='generated maze folder (layout.yaml/.json)')
    ap.add_argument('--duration', type=float, default=0.0, help='stop after this (s, wall); 0 = Ctrl+C')
    ap.add_argument('--min-altitude', type=float, default=0.5,
                    help='ignore samples below this height (on the floor)')
    args = ap.parse_args()

    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node

    cl = Clearance(args.layout)
    worst = {'c': math.inf, 'where': None, 'n': 0, 'g': math.inf, 'gwhere': None}

    def on_odom(msg: Odometry) -> None:
        p = msg.pose.pose.position
        if p.z < args.min_altitude:
            return
        c = cl.at(p.x, p.y)
        q = msg.pose.pose.orientation
        g = cl.gap(p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
        worst['n'] += 1
        if c < worst['c']:
            worst['c'], worst['where'] = c, (round(p.x, 2), round(p.y, 2))
        if g < worst['g']:
            worst['g'], worst['gwhere'] = g, (round(p.x, 2), round(p.y, 2))

    rclpy.init()
    node = Node('clearance_monitor')
    node.create_subscription(Odometry, '/ground_truth/odom', on_odom, 50)
    t0 = last = time.time()
    try:
        while rclpy.ok() and (not args.duration or time.time() - t0 < args.duration):
            rclpy.spin_once(node, timeout_sec=0.1)
            if time.time() - last > 10:
                print(f'min clearance so far {worst["c"]:.3f} m at {worst["where"]}, '
                      f'min gap {worst["g"]:.3f} m at {worst["gwhere"]}', flush=True)
                last = time.time()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    verdict = 'OK' if worst['g'] > 0.0 else 'WALL CONTACT'
    print(f'MIN CLEARANCE {worst["c"]:.3f} m at {worst["where"]} over {worst["n"]} samples (centre)')
    print(f'MIN GAP {worst["g"]:.3f} m at {worst["gwhere"]} (outline {DRONE_LENGTH} x {DRONE_WIDTH} m): {verdict}')
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
