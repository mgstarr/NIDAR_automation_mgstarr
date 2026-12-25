# tools

Offline helper scripts that are not ROS nodes. Added phase by phase (see `docs/PLAN.md`):

| Script | Phase | Purpose |
|---|---|---|
| `demo.sh` | all | **Watch a full mission:** `bash tools/demo.sh [seed] [plain\|textured]` on the PC opens Gazebo and RViz, starts the mission and lists the survivors as they are tagged |
| `takeoff.py` | 1 | Sim test tool: climb to 1.2 m on `/cmd_vel` using ground truth, then hover |
| `map_io.py` | 2 | Read/write maps as PGM + YAML (map_server format) |
| `save_map.py` | 2 | Save the live `/map` into `src/airmouse_nav/test/data/maps/` |
| `score_map.py` | 2 | Compare a saved map with the maze generator's ground truth |
| `survey_flight.py` | 2 | Sim test tool: fly a tour of every maze cell (true layout + pose) |
| `plot_plan.py` | 3 | Plot a map with its inflation, wall cost and planned path |
| `fly_path.py` | 4 | Take off / land through a vertical `/nav/path` |
| `clearance.py` | 4 | Minimum wall clearance during a run (ground truth + layout) |
| `batch/goal_run.sh`, `goal_batch.sh`, `goal_driver.py` | 4 | Automated goal test: take-off, look-around, N goals, landing |
| `grid_sim.py` | 5 | Fast pure-Python mission simulator (no Gazebo): flies with the drone's own settings files and the measured response of the Gazebo drone; `--smear` draws walls too thick in places, as a SLAM map does |
| `mission_watch.py` | 5 | Print every mission state change with its time; exits when the mission is over |
| `mission_report.py` | 5 | Score a recorded Gazebo mission against ground truth (coverage, survivors seen and detected; with `--tags` also the survivor tags) |
| `batch/mission_run.sh`, `grid_sim_batch.sh`, `slam_trial.sh` | 5–6 | One headless mission with its scores; many quick simulator runs; SLAM tuning trials |
| `check_contract.py` | 6 | Contract topics alive + TF chain complete |
| `cpu_usage.py` | 6 | CPU and memory per stack node |
| `pi_bench.py` | 7 | Is this computer fast enough? Times the planner and the detector without ROS; `--load 3` with busy cores, `--export` makes the NCNN model |
| `pose_error.py` | 6 | Estimated pose vs ground truth (drift) |
| `benchmark.py` | 7 | Headless Gazebo runs over many seeds and modes |
