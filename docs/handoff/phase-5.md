# Handoff: Phase 5 → Phase 6

Phase 5 (Exploration and Mission State Machine) delivers the autonomous mission on ground-truth
pose: take-off, 360° look-around, frontier / next-best-view exploration, return home, landing,
with abort and recall.

## Exit criteria

- [x] All tests pass (unit tests: frontier, coverage, viewpoint, mission table, return budget)
- [~] `grid_sim` on 50 seeds: **every mission completes and every survivor is seen in 100/100
  runs**; the strict "every room ≥ 95% seen" check passes 48/50 with LiDAR and 33/50 camera
  only (table below; open issue 1)
- [~] 10 of 10 random mazes in Gazebo: on ground truth seed 1 completed 3 times (table below).
  Since then missions are flown on the drone's own position, one at a time, and each is looked at
  by the owner; they count for this item too ([phase-6.md](phase-6.md))
- [~] Every survivor fell inside camera coverage in every completed run, except one of 2026-12-22
  (4 of 6; fault found and fixed, see "Changes since then")
- [x] Abort and recall mid-mission in Gazebo (2026-12-22, maze 1, after 2 and 2.5 minutes): abort ->
  stopped within 1 s, hovered 4 s, landed on the spot (moved under 1 cm); recall -> flew home in 54 s,
  landed 0.15 m from the take-off point, DONE. Command:
  `CALL_SRV=abort CALL_AFTER=120 bash tools/batch/mission_run.sh ...` (or `return_home`)
- [x] Mission times recorded (baseline below)
- [x] Owner's visual check: the owner ran the mission demo; the owner asked Claude to verify
  the result, which the Gazebo runs below do
- [ ] Tagged `phase-5` (after the ten missions)

## Commands

```bash
# Full mission, one command (Gazebo + RViz + mapping + explorer + controller + safety + detector)
ros2 launch airmouse_bringup mission.launch.py use_ground_truth:=true seed:=1
#   options: use_lidar:=false  wall_texture:=textured  gui:=false rviz:=false
#            real_time_factor:=2.0  detection:=false
ros2 service call /mission/start std_srvs/srv/Trigger
ros2 service call /mission/return_home std_srvs/srv/Trigger    # emergency recall
ros2 service call /mission/abort std_srvs/srv/Trigger          # hover, then land in place
ros2 topic echo /mission/state

# Fast simulator, no Gazebo (same core code as the explorer node)
python3 tools/grid_sim.py --seeds 1-50 [--lidar false] [--smear] [--plot /tmp/seed.png]
bash tools/batch/grid_sim_batch.sh 1 50 true 12      # parallel; results in /tmp/gridsim_true.log

# One headless Gazebo mission with scoring; log in /tmp/mission_<seed>_<lidar>.log
bash tools/batch/mission_run.sh <seed> <lidar> [texture] [rtf] [timeout_s]
python3 tools/mission_report.py --bag /tmp/mission_bag_<seed>_<lidar> --seed <seed>
```

## Changes since then (December 2026)

- **Time limit 20 minutes** (`mission_time_limit 1200`, owner); the competition allows 30 and gives a
  bonus below 15.
- **Small leftovers are skipped** (`min_gain 0.1` m²): a corner that shows less new floor than that
  cannot hide a person, but flying to all of them cost minutes at the end of every mission.
- **Fault found and fixed on 2026-12-22: the explorer stopped at passages that look too narrow.** SLAM
  maps draw some walls too thick, which can close a 1 m corridor at the full safety margin; the
  explorer is then meant to try a smaller margin. It did so only when there was nothing else to look
  at, and since `min_gain` came in, leftovers too small to fly to still counted as "something". So a
  demonstration flight in maze 1 ended after 11:38 with a sixth of the arena unexplored and two of six
  survivors missing. Now the smaller margins are tried as soon as the full one leaves no view of
  `TIGHT_GAIN` (`core/viewpoint.py`) or more, and only for views of that size. `grid_sim` could not
  show the fault because its maps were perfect: the new option `--smear` draws walls too thick in places.

  | `grid_sim`, smeared maps | Survivors seen | Floor seen, mean (worst) | Mission time, mean (worst) |
  |---|---|---|---|
  | mazes 1–5, before | 28 of 30 | 89.6% (77%) | 661 s (853) |
  | mazes 1–5, now (0.75 m²) | 30 of 30 | 98.9% (98%) | 790 s (867) |
  | mazes 1–10, `TIGHT_GAIN` 0.5 m² | 60 of 60 | 99.5% (99%) | 827 s (1014) |
  | mazes 1–10, **0.75 m²** (chosen) | 60 of 60 | 99.1% (98%) | 805 s (867) |
  | mazes 1–10, 1.0 m² | 60 of 60 | 98.8% (97%) | 793 s (850) |

  A whole unseen 1 m cell shows at least 0.95 m² from the cell in front of it, so 0.75 m² never skips
  one. On perfect maps nothing changes (42 of 42 survivors, 734 s before, 724 s with 1.0 m²).
- **Floor counts as checked only from 0.7 m on** (`coverage_min_range`, before: 0.3 m): closer than
  that the detector hardly ever recognises a person. Costs no time (725 s against 724 s, six mazes).
- **`grid_sim` flies like the Gazebo drone now:** it uses the drone's settings files, the real path
  follower and the measured delay of the drone. Gazebo missions take about 1.3 times its time
  (before: twice).
- **Replanning takes 53 ms instead of 69 ms** (median of 30 recorded situations; slowest 96 instead of
  112 ms): view calculation and candidate search work on whole arrays.
- **Fault found and fixed on 2026-12-22: long hovering before the landing.** The explorer sends a new
  path every second and accepted the controller's "reached" only after a "following" for the same path.
  When the drone arrived in the same instant as a new path, "following" never came back: 90 s of
  hovering above the entry in one flight, 16 s at a viewpoint in another. Now "reached"
  counts from 0.3 s after a new path on (`ExplorerNode.arrived`, `test_explorer_node.py`).
- **Fault found and fixed on 2026-12-22: touching wall ends.** The explorer often changes its goal in
  flight, and the new path started where the drone was at that moment. At 0.5 m/s it cannot turn on the
  spot: it swung up to 0.4 m beside the new path, over floor nobody had checked. That was behind the
  closest passes of the recorded flights, one of them a touch (0.300 m). Now a new path first follows the
  old one for the time the drone needs to plan (measured) and brake (0.55 s), and turns off there
  (`way_ahead` in `core/viewpoint.py`). Where that is not possible, the path follower brakes straight ahead before a
  sharp turn (`core/pure_pursuit.py`).

  | `grid_sim` (its drone answers like the one in Gazebo) | Closest to a wall | Time closer than 0.35 m | Missions with a touch | Mission time, mean (worst) |
  |---|---|---|---|---|
  | mazes 1–10, smeared maps, before | 0.21 m | 5 s | 1 | 798 s (881) |
  | mazes 1–10, smeared maps, **now** | 0.31 m | 1 s | 0 | 785 s (829) |
  | mazes 1–7, perfect maps, before | 0.23 m | 4 s | 1 | 738 s (781) |
  | mazes 1–7, perfect maps, **now** | 0.38 m | 0 s | 0 | 737 s (822) |

  Every survivor was seen in all 34 missions.
- `mission_run.sh` logs state changes exactly (`mission_watch.py`), no longer every 5 s.

## Baseline results

**grid_sim, 50 seeds per mode** (kinematic drone at 0.5 m/s; camera 87°, 0.3–3.0 m; LiDAR 3.0 m):

| | LiDAR on | Camera only |
|---|---|---|
| Missions DONE (explored, at home ≤ 0.15 m, landed) | 50/50 | 50/50 |
| All survivors hit by a camera ray | 50/50 | 50/50 |
| Arena free cells seen | mean 99.8% (min 99.3%) | mean 99.7% (min 99.1%) |
| Every room ≥ 95% of its seeable cells | 48/50 | 33/50 |
| Mission time | mean 674 s (590–795) | mean 829 s (722–968) |
| Path length | mean 284 m | mean 289 m |
| Min wall clearance | ≥ 0.40 m | ≥ 0.39 m |
| Entered a blocked/unknown cell | never | never |

**Gazebo, ground truth, seed 1, LiDAR, plain walls** (`tools/mission_report.py`):

| Run | State | Flight time | Path | Survivors in coverage | Arena seen | Rooms | Home error | Min clearance |
|---|---|---|---|---|---|---|---|---|
| first full run | DONE | 1138 s | 325 m | 6/6 | 99.8% | 7/7 | 0.13 m | 0.300 m |
| with detector, CPU shared with a 10-job batch | DONE | 1307 s | 354 m | 6/6 (5/6 detected) | 99.8% | 7/7 | 0.11 m | 0.300 m (contact) |

Gazebo missions took about twice the time of this older grid_sim: the real controller slows for
corners and turns to each viewpoint heading.

## Explorer parameters (`config/explorer.yaml`) and why

PLAN.md defaults kept: `replan_period 1.0`, `camera_hfov 87`, `coverage_range 2.5`,
`gain_weight 1.0`, `goal_switch_margin 0.2`, `stuck_timeout 10`, `mission_time_limit 1800`,
`return_reserve 120`, `return_safety_factor 1.5`, `localization_lost_timeout 3`.
Owner-approved additions: `min_cluster_size 6` cells (0.3 m), `landing_time 15` s,
`large_map_change 0.02`. Gain is in m² and cost in m (+ 0.2 m per radian of turn).

How the explorer differs from the phase document, and why:

- **Candidates need a line of sight.** Viewpoints are safe, reachable cells that can see a
  cluster anchor within `coverage_range` (one per direction sector and distance band out to
  2.5 m). Sampling by distance alone put candidates behind walls (zero gain) and left rooms
  under-covered.
- **Bounded search.** Candidates are scored in order of rising cost and the search stops when a
  full-field-of-view gain could no longer win. Same choice, about 5× less work (median replan
  ≈ 195 ms on a loaded dev machine, 70–90 ms unloaded with the older sampler).
- **A reached viewpoint is never taken again** (within 0.3 m and 30°), and cells nearer than the
  camera's 0.3 m minimum range give no gain. Without this the drone re-picked its own position
  forever (27 of 50 seeds stalled).
- **"Done" needs no clusters left, or clusters unreachable for `stuck_timeout`.** A momentary
  "no reachable viewpoint" (drone inside inflation on a noisy map) used to end exploration
  at 26% coverage in Gazebo. While waiting, the node turns the drone in place.
- **Look-around first:** four 90° turns after take-off (RTAB-Map adds data only when moving).
- **Never explore outside the arena:** cells outside `arena_bounds` count as occupied.
- **Unknown cells within 0.5 m of the drone count as free** when planning (camera blind zone).
- **Room metric:** a room is "seen" at ≥ 95% of its *seeable* cells: cells an ideal explorer
  could see when grown from the start under the same safety rules (`grid_sim.World.seeable`).

## Ground-truth dependencies (Phase 6 must replace each)

| Where | Dependency | Replacement |
|---|---|---|
| `sim.launch.py` | bridges Gazebo's pose to TF `odom → base_link` when `use_ground_truth` | EKF publishes it |
| `localization.launch.py` | RTAB-Map takes odometry from `/ground_truth/odom` | RTAB-Map odometry → EKF → `/odom` |
| `controller_node`, `safety_hook_node`, `explorer_node`, `goal_planner_node` | read TF `map → base_link` (indirect) | nothing to change: the TF source changes |
| `explorer_node` | assumes the pose is always valid | hover / ABORT on bad localization |
| `tools/takeoff.py`, `tools/survey_flight.py` | fly on `/ground_truth/odom` (test tools) | not part of the stack; use `fly_path.py` |
| `tools/clearance.py`, `mission_report.py`, `pose_error.py` | ground truth for **scoring only** | allowed |

## Open issues

1. **Rooms under 95%** (2/50 with LiDAR, 17/50 camera only, one or two rooms each): mostly the
   shadow behind a survivor seen from the door. Every survivor is still seen.
2. **Wall clearance** was at the limit in Gazebo (0.300–0.304 m, contact) until the fix of
   2026-12-22 (new paths leave the current one ahead, see above); 0.34–0.36 m in the flights since.
   Still open: a Phase 4 recording showed a *planned* path
   0.24 m from a true wall near a wall end: the map can lack the last cells of a thin wall seen
   end-on. Phase 7 should measure this over 20+ mazes; knobs: `safety_margin`, corner speed, the
   RTAB-Map noise filter.
3. **Replan time** ≈ 0.1 s in a mission on the dev machine; the Raspberry Pi will need fewer candidates or
   a slower replan (Phase 7).
4. Solved: state times in the mission log are exact now.
5. **The way home keeps the full safety margin even when that way is much longer.** Maze 3,
   2026-12-22: halfway home the map closed a 1 m wide corner at the full margin, and the planner took
   a 34 m way round instead of the 17 m way at the reduced margin (smaller margins only when there is
   no way at all). The flight home took 142 s, about 40 s more than needed. Option: accept the
   smaller margin when the way round is more than about 1.5 times longer.
