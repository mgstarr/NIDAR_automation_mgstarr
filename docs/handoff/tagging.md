# Survivor tagging on the map (added 2026-12-21, outside the phase plan)

The drone now finds survivors while it explores and puts each one on the map with its 1 m × 1 m
grid cell. The method comes from the tagging team's repository
([github.com/jazyt5006/NIDAR](https://github.com/jazyt5006/NIDAR), commit `c471f06`), copied unchanged
to `external/NIDAR-Tagging`. Our package `src/airmouse_tagging` connects it to the drone.

## How a survivor gets a tag

1. The detector draws a box around a person in the camera picture (5 pictures per second).
2. The depth picture taken at the same moment gives the distance to the person inside the box.
3. The drone's own position at that moment turns box and distance into a point on the map.
4. All sightings of the same person are averaged. Sightings from different directions count more
   than many from the same spot.
5. The point falls into a cell of the 1 m grid. From 5 sightings on the tag is green ("tagged");
   with fewer it is orange, and it disappears after 60 s without another sighting.
6. When the drone has landed, `results/<date_time>/` gets `survivor_map.png` and `survivors.json`.

![Result of a mission: map, flown track and six tagged survivors](tagging_example.png)

*Result picture of the demonstration flight of 22 December 2026 (maze 1): all six survivors in the
right cell. The number in brackets is the cell; the blue line is the way the drone flew.*

## What the repository had, and what was missing

| Part | State when we got it | Now |
|---|---|---|
| Method: distance in the box, averaging, grid, final list | complete and well tested: 473 of 478 tests pass here. The other 5 compare fingerprints of their own simulator's random numbers, not the tagging | used as it is |
| ROS messages and services | written, never built | build on Jazzy without changes, used |
| ROS node | written, but never built or run by its authors | replaced by one node, `survivor_tagger_node.py`, around their runtime |
| Boxes from the detector | not connected (other message type, no picture time) | connected |
| Own position in the map | not connected | `/odom` + TF `map → odom` |
| Camera position on the drone, picture size, clock, grid | left open as "to be set" | read from TF, the camera and the launch files |
| Lining up the grid with the walls | present, switched off; assumes that every wall stands on a 1 m line | own version (`walls.py`), see below |
| Forgetting false hits | only when the next survivor came into view | runs all the time |
| Picture in RViz, result files, start with the mission | none | done |
| Proof on a simulated drone | none | flights below |

## What had to change for good tags

| Finding | Change |
|---|---|
| **The map is turned as a whole**, by up to 1°. Inside the map distances are right to 3–6 cm, but 10 m from the start 1° is 17 cm | The tagger finds the direction of the walls on the map every 10 s and lays the grid along them. Error of the drone's position measured this way, ten flights: 7–16 cm before, 3–9 cm after (3–6 cm on eight of them) |
| With a level camera the detector found a person in 5% of the pictures in which one was in view, looking 30° down in 43–45% (that is how the model was trained) | **Camera mounted 30° nose-down** in the simulated drone. The real drone needs the same mount |
| Closer than 0.7 m the detector finds a person in 0–4% of the pictures, from 0.7 to 1 m in 25–37%, from 1 to 3.4 m in 45–89% | The explorer counts floor as "checked" only from 0.7 m on (`coverage_min_range`). 36 survivors in simulated missions: the least seen one gets 9 sightings instead of 5, same mission time |
| The library trusts a single sighting to 5 cm. Near the edge of the picture only half the person is visible and the point is 20 cm off | `sighting_sigma` 0.2 m: average tag error 12 → 7 cm (three recorded flights replayed) |
| A survivor seen briefly was forgotten after 5 s, before the drone came back | `candidate_timeout` 60 s |
| Next to a wall the library can measure the wall instead of the person: one 0.5 m behind the person (tag 36 cm off), or the end of a wall in front that hides half of the person (0.5 m off) | The drone's own map knows the walls (LiDAR). Inside the box, floor and walls are removed from the depth picture before the library gets it (`person_only`, switch `ignore_walls`). Worst tag of five recorded flights: 34 → 16 cm |
| On painted walls the detector takes patterns and the ends of walls for people: in three flights 298 such hits, against 398 on people | Two filters that complete each other. `wall_filter` in the detector: a hit whose outline does not stand out from the surface around it is dropped; one third of the false hits gets through. `ignore_walls` in the tagger: if nothing but wall and floor is left in the box, the hit is ignored. Together 2 of 298 get through, and all 36 survivors of six flights stay tagged |

## Topics, services, settings

- Out: `/survivor_tagging/tags` (all tags), `/survivor_tagging/markers` (RViz),
  `/survivor_tagging/telemetry` (25 bytes per survivor, for the radio link).
- Services: `/survivor_tagging/set_grid_registration` moves the grid to the official origin and puts
  every tag into its cell again; `/survivor_tagging/commit_final_tags` asks for the final list.
- Settings: `src/airmouse_bringup/config/tagging.yaml`. Every setting we do not list there has the
  tagging team's default value.
- Switches: `mission.launch.py tagging:=false`; `align_to_walls: false` and `ignore_walls: false`
  (tagging.yaml); `wall_filter: false` (detection.yaml).

## Results

| Flight | Settings | Mission time | Tagged | Right cell | False tags | Position error mean / max | Map turned by | Detector: people found, pictures with a hit and nobody in view |
|---|---|---|---|---|---|---|---|---|
| maze 1, plain | + new controller settings | 14:56 | 6 of 6 | 6 | 0 | 8 / 12 cm | –° | 6/6, 0 of 166 |
| maze 2, textured | same | 12:30 | 5 of 6 | 1 | 0 | 25 / 31 cm | –° | 6/6, 22 of 151 |
| maze 2, textured | + floor counts from 0.7 m, sighting_sigma | 12:56 | 6 of 6 | 3 | 0 | 13 / 36 cm | +0.5° | 6/6, 42 of 132 |
| maze 1, plain (demo) | same | 13:44 | 6 of 6 | 5 | 0 | 10 / 15 cm | +0.4° | 6/6, 0 of 140 |
| maze 2, textured | + person measured without wall and floor | 12:58 | 6 of 6 | 5 | 1 | 9 / 15 cm | +0.3° | 6/6, 34 of 137 |
| maze 3, plain | same | 14:12 | 6 of 6 | 6 | 0 | 8 / 13 cm | -0.4° | 6/6, 2 of 112 |
| maze 1, plain (demo) | + `ignore_walls`; **explorer gave up early** | 11:38 | 4 of 6 | 3 | 0 | 8 / 15 cm | +0.4° | 4/6, 1 of 80 |
| maze 1, plain (demo) | + explorer fixed | 14:16 | 6 of 6 | 6 | 0 | 7 / 17 cm | -0.0° | 6/6, 0 of 177 |
| maze 2, textured | same | 13:38 | 5 of 6 | 4 | 0 | 11 / 18 cm | +0.5° | 6/6, 37 of 122 |
| maze 2, textured | same, but loop closure ON | 12:38 | 6 of 6 | 5 | 0 | 10 / 19 cm | +0.0° | 6/6, 25 of 146 |
| maze 2, textured | final code (+ paths turn off ahead), flown with 3 sightings | 12:55 | 6 of 6 | 5 | 1 | 10 / 18 cm | -0.2° | 6/6, 26 of 147 |
| maze 3, plain | same, flown with 3 sightings | 16:25 | 6 of 6 | 6 | 0 | 5 / 7 cm | -0.8° | 6/6, 1 of 106 |
| maze 1, plain (demo) | **final** (5 sightings) | 12:59 | 6 of 6 | 6 | 0 | 6 / 13 cm | –° | 6/6, 0 of 143 |
The last row (the filmed demo, `results/2026-12-22_03-40-32/`, video `flight.mp4`) is taken from the score printed during the live run. The recordings the rows above were measured from were lost for this flight when the computer restarted, so its numbers may not be measured in exactly the same way, and the map turn is not known ("–°").

The two flights marked "flown with 3 sightings" ran while `min_sightings` was briefly 3. Replayed with
5 (the setting kept), each picture against the map as it was at that moment: maze 2 gives 6 of 6, 5 in
the right cell and no false tag (the false one had 4 sightings); maze 3 the same 6 of 6, all in the right
cell.

## Open points

1. **Official grid.** The rulebook does not say where the 1 m grid starts or how cells are named. We
   assume that cell (0, 0) is the arena corner on the right-hand side of the entry, i counts away
   from the entry and j to the left. When the organisers publish theirs, change it with the service
   above; nothing else changes.
2. **Someone standing on a cell border** can end up in the neighbouring cell even with a 6 cm error
   (the simulator places people anywhere in the maze). `cell_probability` in the result tells which
   tags these are: of 39 tags in seven flights (all whose results were kept), 28 had `cell_probability` 0.7 or more and 26 of them were in the right cell; 5 between 0.5 and 0.7, all right; 6 below 0.5, 4 right. All 4 wrong tags were within 11 cm of a cell border. So a tag below about 0.75 means "check the neighbouring cell too".
3. **`wall_filter` and `ignore_walls` are interim**, until the owner's own method against false hits
   replaces them. Each is one function behind one switch (`free_standing` in
   `airmouse_detection/detector.py`, `person_only` in `airmouse_tagging/inputs.py`).
4. **The wall alignment corrects only the tag grid**, not the drone's own position. The same angle
   could correct the drone's heading and with it the whole map; left to the owner's drift fix.
5. **Five sightings make a tag** (`min_sightings`). In one flight a survivor was seen only 3 times and
   missed, so 3 was tried. Nine recorded flights replayed with the map as it was at each moment: with 3 no
   survivor more is found (53 of 54 either way), but 3 false tags appear, all at ends of painted walls 2–3 m
   away that were not on the map yet. (A replay with the final map knows every wall and showed none: such
   filters have to be replayed with the map of the moment.)
6. **Licence:** the tagging repository says "licence not decided". Its authors should choose one
   before the code is shared outside the team.

## Tests

```bash
pytest src/airmouse_tagging/test        # inputs, walls on the map, and the node with real messages
pytest tools/test                       # scoring of tags against the true positions
python3 tools/mission_report.py --bag <bag> --seed <seed> --tags results/<date_time>/survivors.json
```
