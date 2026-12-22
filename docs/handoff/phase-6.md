# Handoff: Phase 6 → Phase 7 (status: NOT closed)

Phase 6 (Real Localization) removes ground truth from the stack. With `use_ground_truth:=false`
the drone localizes with RTAB-Map odometry + EKF, and ground truth is recorded for scoring only.

**Status on 2026-12-22: the drone always flies on camera + LiDAR (owner: camera-only flight is
dropped) with loop closure off. Every mission flown this way returned and landed by itself. Three faults
of the explorer that showed on the way (one mission ended early, one hovered before landing, some passed
wall ends too closely) are fixed, see [phase-5.md](phase-5.md). The owner looks at every mission separately (no long batch) and brings
an own fix for the remaining drift.** Do not tag `phase-6` before that.

## Exit criteria

- [~] 10 of 10 missions complete with LiDAR (plain and textured walls): 16 of 16 flights since 2026-12-21 returned and landed by themselves (mazes 1–3 only; one ended its exploration early, fault fixed), one mission at
  a time with `tools/batch/mission_run.sh` or `tools/demo.sh`
- [x] ~~Missions without LiDAR complete on textured walls~~: dropped by the owner (2026-12-21)
- [~] Position error under 0.10 m RMS: met on some flights, not on all (table below)
- [~] Map agreement ≥ the Phase 2 target (90%): met except when the map is turned (below)
- [x] Localization-loss failsafe: seen working in the camera-only runs (odometry lost → hover →
  recovered → resume; lost for 3 s → ABORT → landed). Scripted sensor-drop test
  `DROP_AFTER=<s> bash tools/batch/mission_run.sh ...`, run 2026-12-22 (maze 1, both odometry programs
  stopped after 2 minutes): hovering 1 s later, ABORT 3 s after that, landed 5 s later. With no
  position source left (the EKF runs on the IMU alone) the drone drifted 0.43 m while hovering and
  landing and touched down 0.30 m from a wall, i.e. at the guard radius. (A zero speed command does
  not help in Gazebo: the drone drifts on it too.) On the real drone the flight controller's own
  position hold decides this drift: worth a bench test.
- [ ] Handoff complete, tagged `phase-6`

## Update 2026-12-22: loop closure off, and what the drift really is

Loop closure is off completely (`localization.launch.py`): not by picture, and since now also not by
geometry (`RGBD/ProximityBySpace false`). The map frame therefore never jumps.

| Flight | Settings | Mission time | Position error RMS / max [m] | after turning the map back [m] | Map: walls right / false walls | Floor seen | Closest to a wall [m] | Landed from home [m] |
|---|---|---|---|---|---|---|---|---|
| maze 1, textured | camera level, slower controller | 17:55 | 0.075 / 0.220 | 0.048 | 99.9% / 6% | 99.9% | 0.300 | 0.21 |
| maze 1, plain | same | 20:26 | 0.120 / 0.265 | 0.059 | 96.8% / 17% | 99.8% | 0.299 | 0.24 |
| maze 1, plain | camera 30° down | 19:18 | 0.082 / 0.164 | 0.033 | 99.9% / 4% | 99.8% | 0.299 | 0.06 |
| maze 1, plain | + new controller settings | 14:56 | 0.068 / 0.148 | 0.046 | 99.8% / 4% | 99.7% | 0.335 | 0.03 |
| maze 2, textured | same | 12:30 | 0.163 / 0.305 | 0.047 | 84.3% / 32% | 98.3% | 0.302 | 0.10 |
| maze 2, textured | + floor counts from 0.7 m, sighting_sigma | 12:56 | 0.094 / 0.251 | 0.071 | 97.4% / 11% | 99.0% | 0.374 | 0.12 |
| maze 1, plain (demo) | same | 13:44 | 0.090 / 0.202 | 0.042 | 99.9% / 4% | 99.5% | 0.321 | 0.14 |
| maze 2, textured | + person measured without wall and floor | 12:58 | 0.110 / 0.394 | 0.093 | 93.8% / 14% | 99.0% | 0.303 | 0.15 |
| maze 3, plain | same | 14:12 | 0.085 / 0.168 | 0.056 | 100.0% / 3% | 98.3% | 0.356 | 0.12 |
| maze 1, plain (demo) | + `ignore_walls`; **explorer gave up early** | 11:38 | 0.084 / 0.183 | 0.058 | 99.5% / 10% | 83.2% | 0.367 | 0.01 |
| maze 1, plain (demo) | + explorer fixed | 14:16 | 0.074 / 0.125 | 0.035 | 99.8% / 7% | 99.4% | 0.311 | 0.07 |
| maze 2, textured | same | 13:38 | 0.091 / 0.167 | 0.052 | 99.1% / 12% | 98.8% | 0.300 | 0.13 |
| maze 2, textured | same, but loop closure ON | 12:38 | 0.109 / 0.253 | 0.061 | 98.8% / 7% | 98.8% | 0.345 | 0.09 |
| maze 2, textured | final code (+ paths turn off ahead), flown with 3 sightings | 12:55 | 0.072 / 0.149 | 0.033 | 100.0% / 1% | 98.8% | 0.360 | 0.18 |
| maze 3, plain | same, flown with 3 sightings | 16:25 | 0.089 / 0.197 | 0.042 | 99.0% / 9% | 98.9% | 0.338 | 0.29 |
| maze 1, plain (demo) | **final** (5 sightings) | 12:59 | 0.159 / 0.299 | 0.038 | 90.1% / 22% | 99.3% | 0.388 | 0.50 |
The last row (the filmed demo, `results/2026-12-22_03-40-32/`, video `flight.mp4`) is taken from the score printed during the live run. The recordings the rows above were measured from were lost for this flight when the computer restarted, so its numbers may not be measured in exactly the same way, and the map turn is not known ("–°").

- **Loop closure on or off makes no measurable difference here.** Every flight with it on also records
  the position without its corrections:

  | Flight with loop closure on (by geometry) | Position error with its corrections | without them |
  |---|---|---|
  | 2026-12-11, maze 1 plain, full mission, LiDAR only | 0.123 m | 0.126 m |
  | 2026-12-12, maze 1 textured, full mission | 0.159 m | 0.157 m |
  | 2026-12-22, maze 2 textured, full mission (matching tried 1530 times, nothing accepted) | 0.109 m | 0.109 m |

  Replaying the laser scans of six more flights with loop closure on, not one closure was accepted. By
  appearance one false match moved the map by 4.5 m (below). So switching it off loses nothing and
  removes a risk, but it is not the cure for the drift either: single flights with the same settings
  drift by anything between 0.07 and 0.16 m.
- **Most of the remaining error is one thing: the map as a whole is turned**, by up to 1.1° depending
  on the flight, and shifted by a few centimetres. Turned and moved back, 0.03–0.09 m remain (0.03–0.06 m on eight of ten
  flights).
  It does not simply grow with distance: the heading error wanders by about 1° up and down, on one
  flight up to 2°.
- The walls on the map show the turn to 0.1° (`airmouse_tagging/walls.py`, 10 ms). Today only the
  survivor grid uses it. The same angle could correct the drone's heading in the EKF (one more input,
  `pose1`, in `ekf.yaml`); that is left to the owner's fix.
- The controller now takes into account that the drone follows a speed command 0.16 s late and with
  a 0.45 s lag (measured in Gazebo), and new paths turn off where the drone can turn
  ([phase-5.md](phase-5.md)). Closest distance to a wall with both: 0.338–0.388 m (before: 0.299 m,
  contact).

## Update 2026-12-12: camera + LiDAR together (owner decision)

The drone has an Intel RealSense D435i and a LiDAR, and both are used:

- **Odometry:** LiDAR scan matching (`icp_odometry` → `/rtabmap/odom`, absolute x, y, yaw) and
  camera visual odometry (`rgbd_odometry` → `/rtabmap/vis_odom`, velocities only) are both
  fused by the EKF. Position counts as lost only when **both** stop.
- **Failsafe values (owner):** `odometry_timeout 1.0 s`, `max_position_std 0.5 m`.
- **No appearance-based loop closure** (`Kp/MaxFeatures -1`, `RGBD/OptimizeMaxError 1.0`):
  the maze repeats the same wall look. One false "been here before" match moved the map 4.5 m;
  a stricter version (400 words, 25 inliers, error 1.0) still accepted one and put the map
  frame 137 m below the floor. (Matching revisits by geometry was still on then; it is off now, too.)

| Run (seed 1, LiDAR + camera) | Pose RMS | Max | Map wall agreement | Result |
|---|---|---|---|---|
| 7 min, plain walls | 0.049 m | 0.184 | n/a | exploring (time limit of the trial) |
| 7 min, textured walls | 0.036 m | 0.103 | n/a | exploring |
| **Full mission, textured walls** | **0.159 m** | 0.339 | **85.1%** | **DONE**, 6/6 survivors in view, 5/6 detected, home 0.18 m |

The detector gave false detections on the textured walls (75 of 95 detection frames had no
survivor in view): report to the detection team. The interim filter (`wall_filter`) is described in
[tagging.md](tagging.md).

## How to run

```bash
# Full mission on the drone's own localization (LiDAR ICP odometry + EKF + RTAB-Map)
ros2 launch airmouse_bringup mission.launch.py seed:=1            # use_ground_truth defaults to false
ros2 service call /mission/start std_srvs/srv/Trigger
#   wall_texture:=textured
#   use_ground_truth:=true -> Phase 5 behaviour

python3 tools/pose_error.py                 # estimated vs true pose (Ctrl+C prints the result)
python3 tools/check_contract.py             # contract topics + TF map -> odom -> base_link
python3 tools/cpu_usage.py --duration 60    # CPU per node
AIRMOUSE_SIM_TESTS=1 python3 -m pytest src/airmouse_bringup/test/test_slam_launch.py -s
GT=false bash tools/batch/mission_run.sh <seed> <lidar> [texture] [rtf] [timeout_s]
bash tools/batch/slam_trial.sh <label> <seed> <lidar> <texture> <seconds> ["Key=value,..."]
```

## What runs with ground truth off (`localization.launch.py`)

| Node | Role |
|---|---|
| `rtabmap_odom/icp_odometry` | scan matching on `/scan` → `/rtabmap/odom` |
| `rtabmap_odom/rgbd_odometry` | visual odometry on colour + depth → `/rtabmap/vis_odom` (speeds only) |
| `range_to_z_node` | `/range/down` → `/range/down/pose` (z; offset 0.06 m; −inf = on the floor) |
| `robot_localization/ekf_node` (`ekf.yaml`) | fuses `/rtabmap/odom` (x, y, yaw, vx, vy, vyaw), `/camera/imu` (roll, pitch, rates, ax, ay), `/range/down/pose` (z) → `/odom` + TF `odom → base_link` at 50 Hz |
| `rtabmap_slam/rtabmap` | mapping on `/odom`; publishes `/map` and TF `map → odom` |

## First results (2026-12-11, LiDAR only)

Full mission, seed 1, plain walls, LiDAR, own localization, detector on:

| Metric | Value |
|---|---|
| Final state | DONE (flight time 1512 s, path 443 m) |
| Arena seen / rooms | 99.9% / 7 of 7 |
| Survivors in camera coverage / detected | 6 of 6 / 5 of 6 (59 detection frames, 1 with no survivor in view) |
| Pose error (map → base_link vs truth) | 0.123 m RMS, max 0.232, final 0.143 (0.074 after rigid alignment) |
| Odometry-only error (odom → base_link) | 0.126 m RMS |
| Map: wall agreement / false wall cells / free seen | 96.5% / 16.6% / 99.5% |
| Landing error | 0.17 m |
| Min wall clearance | 0.299 m (**contact**) |

Seven-minute tuning runs (seed 1, LiDAR):

| RTAB-Map setting | Map-frame RMS | Odometry-only RMS |
|---|---|---|
| ICP neighbour-link refining on (first try) | 0.209 m (0.293 m over a full mission) | 0.019 m |
| Refining off, `Icp/CorrespondenceRatio 0.4` (**adopted**) | 0.063 m | 0.062 m |
| Refining off, visual registration only, no proximity | 0.045 m | 0.045 m |

CPU per node during a LiDAR mission (dev machine, shared with a 10-process batch, so upper
bounds; % of one core): rtabmap 52, icp_odometry 22, ekf_node 15, range_to_z_node 21,
explorer_node 50, controller_node 30, safety_hook_node 28, survivor_detector_node 46;
onboard total ≈ 264% (2.6 cores). To be re-measured unloaded and scaled to the Pi in Phase 7.

## Final parameters and why

- **ICP odometry** (`rtabmap.yaml` `icp_odometry`): `Reg/Force3DoF true` (a 2D scan gives x, y,
  yaw), frame-to-map, 5 cm voxels, point-to-plane, `Odom/ResetCountdown 1`.
- **RGB-D odometry** (`rgbd_odometry`): frame-to-map, `Vis/MaxFeatures 600`, `Vis/MinInliers 12`.
- **EKF** (`ekf.yaml`): 50 Hz, 3D mode; the sim IMU's roll/pitch are fused.
- **RTAB-Map SLAM** (set in `localization.launch.py`): `Kp/MaxFeatures -1` and
  `RGBD/ProximityBySpace false` (no loop closure), `Reg/Strategy 1` with LiDAR,
  **`RGBD/NeighborLinkRefining false`** (ICP on flat 2D scans in 6 DoF moved the map frame,
  0.14 m in height), `Icp/CorrespondenceRatio 0.4`. Tuning hook:
  `AIRMOUSE_SLAM_OVERRIDES="Key=value,..."`.
- **Localization loss** (`explorer.yaml`): `odometry_timeout 1.0 s`, `max_position_std 0.5 m` (owner).

## Changes outside localization made in this phase

- **Altitude comes from the odom frame** (EKF rangefinder height) in `controller_node` and
  `explorer_node`, not from the map frame, which SLAM corrections can shift.
- **Stepwise safety-margin fallback** (`viewpoint.relaxed_margins`): 0.10 → 0.05 → 0.00 m, used
  only when no view worth a flight (0.75 m² of new floor) or no way home exists at the larger margin.
  SLAM maps draw walls 3–4 cells thick instead of 2, which closes 1 m corridors at the full 0.40 m
  inflation. The rule was changed on 2026-12-22, see [phase-5.md](phase-5.md).
- **Landing point:** the nearest safe cell within 0.6 m when the home cell is blocked on the map.
- **Turn-on-arrival (camera-only mode)** is dropped after 8 s or when localization is lost.

## Known weaknesses and open issues

1. **Camera-only (visual odometry) does not complete missions:** near walls and during turns on the
   spot the camera loses its reference for more than 3 s. Dropped by the owner; the LiDAR is always on.
2. **The map is turned by up to about 1°** (see the update of 2026-12-22): the owner's fix.
3. **Walls are 3–4 cells thick on SLAM maps**, hence the margin fallback. Distance to walls is tight:
   0.338–0.388 m between the drone's centre and the wall at the closest point of a mission, with a
   0.30 m guard radius.
4. **The real D435i IMU has no orientation output:** `imu_filter_madgwick` must run before the
   EKF on the drone (the simulated IMU provides orientation).
5. `range_to_z_node` does not correct for tilt (under 2% at 10°).
6. The detector raised false detections on textured walls (8 frames in one ground-truth run).
