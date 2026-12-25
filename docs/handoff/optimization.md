# Optimization: faster planner, less work in flight, tools for the Raspberry Pi (2026-12-26)

Branch `optimization-and-tools`, on top of `654dee4`. The drone flies the **same missions** as before: `grid_sim` gives
the same time, path and survivors as `main` (mazes 1 and 2, with and without `--smear`). Checked with `grid_sim` and
the unit tests. **Not yet run in Gazebo or on a Raspberry Pi.**

## What changed

| Change | Where | Effect |
|---|---|---|
| Inner loops of the planner compiled with Numba, exactly the same results (`test_fast.py`). Without Numba the old code runs | `core/fast.py`, used by `astar`, `coverage`, `grid_utils`, `viewpoint` | one replan 38 -> 14 ms (median, one PC, `pi_bench.py`), 2.7 times faster |
| **Fault fixed:** `next_replan` was counted from the start of planning. A computer that needs more than about 0.7 s per plan replanned without a pause, `reached` never counted, and the drone could hover at home for ever | `explorer_node.py` | lands even with 1.4 s per plan (`grid_sim`) |
| Not computed any more when nobody subscribes (RViz closed): detector picture, frontier markers, coverage grid | detector and explorer node | less CPU in flight (not measured yet) |
| Walls for the tagger computed once per map, not once per detection | `survivor_tagger_node.py` | less CPU (not measured yet) |
| Unused code removed: `seen_fraction`, `anchor_xy`, `airborne_states`, `grid_version`, a pattern listed three times in `kill_sim.sh` | | |

## New tools

| Tool | Use |
|---|---|
| `tools/pi_bench.py` | Is this computer fast enough? Times the planner and the detector, no ROS needed |
| `mission.launch.py sim:=false` | The whole stack without Gazebo, which then runs on another computer |
| `grid_sim.py --plan-time 0.8` | Flies with a computer that needs 0.8 s per plan |
| `cpu_usage.py` | Now counts the tagger too |

## How much slower is the Pi?

The drone does not fly slower on a slow computer. It flies longer on *old plans*. `grid_sim --smear --plan-time`,
mazes 1-6, 8 and 9 (in maze 7 the drone gives up after 90 s, on `main` too):

| One replan takes | Mission time | Survivors seen | Closest to a wall |
|---|---|---|---|
| 0.15 s | 731 s | 48 of 48 | 0.36 m |
| 0.4 s | 752 s | 48 of 48 | 0.36 m |
| 0.8 s | 834 s | 48 of 48 | 0.33 m (the guard is 0.35 m) |
| 1.4 s | 874 s | 44 of 48 | 0.34 m |

So the target is **a replan under 0.2 s while everything else is running**; from 0.8 s on it is a safety problem.

## Testing on the Pi, in this order

**1. Speed alone** (no ROS, no drone). The detector part also needs `ultralytics`:

    pip install --break-system-packages "numpy<2" scipy pyyaml numba ncnn pnnx ultralytics
    python3 tools/pi_bench.py --export
    python3 tools/pi_bench.py --load 3

`--export` makes an NCNN model of 256 x 416, the shape of the camera picture (a default export is square: 60 % more
pixels). It found the same boxes as the `.pt` file on 40 crops of two photos (253 of 253). On the Pi, set `model_path` in
`detection.yaml` to the `..._ncnn_model` folder.

**2. The whole stack on the Pi, Gazebo on the PC**, joined by a network cable, same `ROS_DOMAIN_ID` on both:

    # PC
    ros2 launch airmouse_bringup sim.launch.py seed:=1
    # Pi
    ros2 launch airmouse_bringup mission.launch.py seed:=1 sim:=false
    ros2 service call /mission/start std_srvs/srv/Trigger
    python3 tools/cpu_usage.py --duration 60        # another terminal on the Pi

Limits: total CPU below 300 % of the Pi's 400 %, temperature below 75 C.

## If the Pi is still too slow

1. Detector on the Hailo accelerator, if it is fitted.
2. `rgbd_odometry` at half the rate. Do not remove it: it keeps the position alive when the LiDAR fails.
3. Detector `rate` 5 -> 3 pictures/s. Fewer sightings: survivors are already missed for too few of them (drone-specs.md).
