#!/usr/bin/env python3
"""Is this computer fast enough? Times the planner and the detector (no ROS, no Gazebo, no drone).

    python3 tools/pi_bench.py                       # idle computer
    python3 tools/pi_bench.py --load 3              # with 3 cores kept busy, like RTAB-Map, odometry, EKF
    AIRMOUSE_NO_NUMBA=1 python3 tools/pi_bench.py   # planner without the compiled loops
    python3 tools/pi_bench.py --export              # also make the NCNN model and compare (needs ncnn, pnnx)

Limits: `grid_sim` flown with a slower computer (docs/handoff/optimization.md). Every plan that takes
longer makes the mission longer, and from 0.8 s on the drone comes too close to walls.
"""

from __future__ import annotations

import argparse
import multiprocessing
import platform
import sys
import time
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(REPO / 'tools'), str(REPO / 'src' / 'airmouse_detection')]
MODEL = REPO / 'external' / 'NIDAR-Automation' / 'models' / 'survivor_yolo11n_demo.pt'
PLAN_GOOD, PLAN_LIMIT = 200.0, 800.0        # ms, slowest 5 % of the plans


def busy() -> None:
    """Keep one core busy."""
    a = np.random.default_rng(0).random((200, 200))
    while True:
        a = np.sin(a @ a)


def line(name: str, ms: list[float]) -> str:
    """Median, slowest 5 % and maximum."""
    return f'{name:34s} median {np.median(ms):6.0f} ms   95% {np.percentile(ms, 95):6.0f} ms   max {max(ms):6.0f} ms'


def planner(seconds: float) -> float:
    """Fly the first part of maze 1 in grid_sim (SLAM-like map) and time every replan."""
    import grid_sim
    from airmouse_nav.core import fast
    from airmouse_nav.core.viewpoint import ExplorationPlanner
    fast.warm_up()
    took, replan = [], ExplorationPlanner.replan

    def timed(self, *args):
        t = time.perf_counter()
        result = replan(self, *args)
        took.append((time.perf_counter() - t) * 1e3)
        return result
    ExplorationPlanner.replan = timed
    grid_sim.run(1, True, *grid_sim.flight_settings(), stop_after=seconds, smear=True)
    ExplorationPlanner.replan = replan
    print(line(f'planner ({"compiled" if fast.HAVE_NUMBA else "numpy"}, {len(took)} plans)', took))
    return float(np.percentile(took, 95))


def detector(model: Path, runs: int, size: int) -> None:
    """Time the detector on a camera-sized picture."""
    from airmouse_detection.detector import SurvivorDetector
    det = SurvivorDetector(str(model), imgsz=size)
    picture = np.random.default_rng(0).integers(0, 255, (240, 424, 3), dtype=np.uint8)
    took = []
    for k in range(runs + 3):
        det.detect(picture)
        if k >= 3:                              # the first ones load and optimise the model
            took.append(det.last_inference_ms)
    print(line(f'detector {model.name[:24]}', took) + f'   -> at most {1e3 / np.median(took):.1f} pictures/s')


def main() -> int:
    """Print the timings and a verdict."""
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--load', type=int, default=0, help='cores kept busy meanwhile')
    ap.add_argument('--seconds', type=float, default=300.0, help='simulated flight time for the planner')
    ap.add_argument('--runs', type=int, default=40, help='pictures per detector model')
    ap.add_argument('--image-size', type=int, default=416)
    ap.add_argument('--export', action='store_true', help='make the NCNN model next to the .pt file')
    ap.add_argument('--no-detector', action='store_true')
    args = ap.parse_args()
    print(f'{platform.machine()}, {multiprocessing.cpu_count()} cores, {args.load} kept busy')
    if args.export:
        from ultralytics import YOLO
        # 256 x 416, the shape of the camera picture. A square 416 x 416 model would work on 60 % more pixels.
        YOLO(str(MODEL)).export(format='ncnn', imgsz=(args.image_size * 240 // 424 // 32 * 32 + 32, args.image_size))
    others = [multiprocessing.Process(target=busy, daemon=True) for _ in range(args.load)]
    for p in others:
        p.start()
    slow = planner(args.seconds)
    if not args.no_detector:
        try:
            for model in (MODEL, MODEL.with_name(MODEL.stem + '_ncnn_model')):
                if model.exists():
                    detector(model, args.runs, args.image_size)
        except ImportError as exc:
            print(f'detector skipped: {exc}')
    for p in others:
        p.terminate()
    zone = Path('/sys/class/thermal/thermal_zone0/temp')
    if zone.exists():
        print(f'temperature {int(zone.read_text()) / 1000:.0f} C (a Raspberry Pi 5 slows down from 80 C on)')
    print('PLANNER ' + ('OK' if slow <= PLAN_GOOD else 'SLOW: longer missions' if slow <= PLAN_LIMIT
                        else 'TOO SLOW: fix this before flying'))
    return 0 if slow <= PLAN_LIMIT else 1


if __name__ == '__main__':
    sys.exit(main())
