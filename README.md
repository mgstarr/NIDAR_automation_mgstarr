# AirMouse Navigation

Autonomous navigation for the NIDAR AirMouse drone: it explores an unknown indoor maze, builds a
live 2D map, makes sure its camera sees every room, finds the survivors and tags them on the map,
returns to the entry and lands. Everything is developed and tested in Gazebo first.

- Master plan (single source of truth): [docs/PLAN.md](docs/PLAN.md)
- Phase documents: [docs/phases/](docs/phases/) · Handoff notes: [docs/handoff/](docs/handoff/)

This folder is both the git root and the ROS 2 workspace root.

## 1. One-time host setup

Ubuntu with an NVIDIA GPU, plus:

- Docker Engine, with your user in the `docker` group (log out and in after adding it);
- NVIDIA Container Toolkit (`docker run --rm --gpus all ubuntu nvidia-smi` must work);
- VS Code with the **Dev Containers** extension (optional; plain `docker compose` also works).

## 2. Open the dev container

The container is Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic, with GPU access and
windows forwarded to your screen. The repo is mounted at `/ws` inside it.

**VS Code:** open this folder, then *Ctrl+Shift+P → Dev Containers: Reopen in Container*.
The first build downloads about 5 GB.

**Without VS Code:**

```bash
xhost +SI:localuser:$(id -un)        # allow the container to open windows (once per login)
echo RENDER_GID=$(getent group render | cut -d: -f3) > .devcontainer/.env   # host GPU group id
docker compose -f .devcontainer/docker-compose.yml up -d --build
docker compose -f .devcontainer/docker-compose.yml exec dev bash
# when done:
docker compose -f .devcontainer/docker-compose.yml down
```

## 3. Build and test (inside the container)

```bash
cd /ws
colcon build --symlink-install
source install/setup.bash
pytest src/airmouse_nav/test -v
ros2 pkg list | grep airmouse        # shows the five packages
```

## 4. Check graphics

```bash
gz sim shapes.sdf     # a Gazebo window with a few shapes
rviz2                 # an RViz window
```

## Run a full mission: fly, explore, map, find and tag survivors

One command, on the PC (not inside the container):

```bash
cd ~/Desktop/NIDAR/codes/codes
bash tools/demo.sh              # maze 1, plain walls
bash tools/demo.sh 2 textured   # another maze, textured walls
```

It starts the container, opens Gazebo (the drone in the maze) on the left half of the screen and RViz
(the map) on the right half, starts the mission by itself and prints one line per event, e.g.
`SURVIVOR S1 TAGGED in cell (4, 9)` and, at the end, `MISSION DONE 13:44 - 6 survivors tagged` with
the list.
Ctrl+C stops everything. A mission takes 12-16 minutes; the limit is 20 (`mission_time_limit`).
If two PCs in the same network run it at the same time, their drones hear each other. Give the second
PC a channel of its own: `ROS_DOMAIN_ID=1 bash tools/demo.sh`.

What to look at in RViz:

| You see | Meaning |
|---|---|
| line at the top | mission state, mission time, number of survivors tagged |
| black / white / grey-green | walls / free floor / nothing known yet |
| pink | floor on the map that the camera has not looked at yet |
| red arrow, light blue line, thin blue line | the drone, its planned path, where it has flown |
| green square with a green dot, e.g. `S3 (4,7)` | survivor no. 3, standing in cell (4, 7) of the 1 m grid (numbers at the edge) |
| orange square with `?` | something seen fewer than 5 times; it turns green or disappears |
| picture below the map | what the camera sees: green box = person found, thin grey box = a pattern on a wall, ignored |

The Gazebo window shows the same maze from above, the same way round. Right-click on the drone >
*Follow* makes its view fly along. In RViz the small arrow at the left edge opens the list of displays
(paths, sensors, ...) to switch on or off. When you close RViz it asks about saving: *Discard* keeps the
standard layout.

After landing, `results/<date and time>/` holds `survivor_map.png` (the map with all tags) and
`survivors.json` (the list).

The same by hand, inside the container:

```bash
ros2 launch airmouse_bringup mission.launch.py seed:=1       # terminal 1
ros2 service call /mission/start std_srvs/srv/Trigger        # terminal 2
```

`use_ground_truth:=true` flies on the simulator's perfect position instead of the drone's own;
`tagging:=false` and `detection:=false` switch those layers off.

## Project structure

```
.devcontainer/            Docker dev container (ROS 2 Jazzy, Gazebo Harmonic, PyTorch CPU, Ultralytics)
docs/
  PLAN.md                 master plan (single source of truth)
  phases/phase-N.md       the phase documents
  handoff/                what each phase delivered, results, open issues; tagging.md = survivor tags
external/                 other teams' repositories, copied unchanged
  NIDAR-Automation/       detection team (YOLO11n model, training, evaluation); origin:
                          github.com/AryanGoyal17/NIDAR-Automation at a49d362
  NIDAR-Tagging/          tagging team (where is the survivor, which cell); origin: SNAPSHOT.md
src/
  airmouse_description/   the simulated world: maze generator (human-shaped survivors), drone model
  airmouse_bringup/       all launch files, all settings (config/*.yaml), the RViz layout
  airmouse_nav/           navigation
    core/                 algorithms without ROS: A* (astar), pure pursuit, frontiers, camera
                          coverage, viewpoints, mission states
    nodes/                explorer, controller, safety hook, goal planner (RViz click test tool)
    bridges/              Gazebo adapter, rangefinder -> height
  airmouse_detection/     camera picture -> people (runs the detection team's model)
  airmouse_tagging/       people + depth + position -> tags on the map (runs the tagging team's
                          library), result picture and list
tools/                    demo, simulator, scoring and test scripts (tools/README.md)
```

Data flow:

```
LiDAR, camera, IMU, height --> localization --> /odom --+--> explorer --> controller --> safety hook --> drone
                                    |                   |       ^
                                    +------> /map ------+-------+
                                                        |
camera picture --> detector --> /detection/survivors ---+--> survivor tagger --> /survivor_tagging/tags,
camera depth --------------------------------------------^                       RViz pins, results/
```
