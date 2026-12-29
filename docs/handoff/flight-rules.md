# Flight rules of 2026-12-29: drone size, margins, tight spots, way home, unknown areas, half-seen survivors

Owner's decisions of 29 Dec 2026, after the maze 1 flight on `reduce-mission-time` (problems: a big area
left unexplored, the way home planned again and again, a survivor seen but not tagged). Built on `main`.
Every rule has a setting that switches it off (`explorer.yaml`, `planner.yaml`).

## What changed

| Rule | Where | Setting |
|---|---|---|
| Drone 0.606 m x 0.518 m with propellers: plans with half its length (0.303 m) instead of a 0.35 m disc. Gazebo guard is a box of that size | `planner.yaml`, `model.sdf` | `guarded_radius`, `drone_length`, `drone_width` |
| Safety margin 5 cm (was 10 cm); halved, then 1.5 cm at the least, never 0 | `planner.yaml`, `viewpoint.relaxed_margins` | `safety_margin`, `min_safety_margin` |
| Slow (0.3 m/s) where the next 1.2 m of path is narrower than 0.303 + 0.05 m | explorer -> `/nav/limits` -> controller | `tight_speed` (0 = off) |
| No turning where a corner could touch a wall: the corners are 0.399 m from the centre, so the drone does not turn where it is closer than 0.414 m to a wall (it flies on sideways; a goal heading is then given up) | same | `drone_length`, `drone_width` |
| Way home, every passage closed: the shortest way for a smaller and smaller drone (0.303, 0.259, 0.20, 0.10 m), no margin, at 0.15 m/s | `explorer_node.return_step` | `emergency_speed` |
| No way home at all for 20 s: land where it is (no hovering until the battery is empty) | same | `no_path_land_after` |
| Map noise removed before planning: specks of 1-3 cells, one-cell spikes on wall faces, single unknown holes | `core/mapclean.py` | `clean_map` |
| No finish while an unknown area of 1 m2 or more (0.6 m wide somewhere) is left in the arena: fly to the nearest reachable spot within 2.5 m of it (margin 1.5 cm at the least) and look; twice per area | `core/unknown.py`, explorer | `large_unknown_area`, `large_unknown_width`, `unknown_tries` (0 = off) |
| Half-seen survivor (fewer than 5 sightings, none new for 3 s): fly to a spot 1.2-2.5 m from it with a clear view, face it, wait up to 6 s; twice per survivor | tagger `/survivor_tagging/candidates`, `core/confirm.py`, explorer | `confirm_tries` (0 = off), `confirm_hold`, `confirm_quiet` |
| Motor: 2807 1300 KV with 9.5 inch propellers (modelled; see drone-specs.md) | `model.sdf`, `battery.yaml` | |
| Wall contact is judged on the drone's rectangle, turned with the drone | `tools/clearance.py` (`MIN GAP`) | |

`grid_sim` uses the new size and margins, but not the map clean-up, the tight-spot limits or the side trips.

## Not changed yet (owner to choose)

The way home is still planned again every second and every new plan is taken. Options for a rule against
flip-flopping are in the reply of 29 Dec (keep the route while it is still free; switch only for a clearly
shorter one; choose by length across margins, not by margin first).

## Gazebo, maze 1 (own localization, 2807 + 9.5 inch, on screen)

| | `reduce-mission-time` (28 Dec) | rules, run 1 | rules, run 2 (turn check looks 0.8 m ahead) |
|---|---|---|---|
| Mission time | 608 s | 885 s | 945 s |
| Path | 212 m | 302 m | 297 m |
| Floor on the map (known_free) | 92.4 % | **99.8 %** | 97.3 % |
| Survivors tagged (right cell) | 5 (4) | **6 (6)** | 5 (5) |
| Half-seen survivor trips | - | 3 (1 tagged, 1 false twice) | 1 (tagged: the one missed on 28 Dec) |
| Way home | 102 s, changed route 7 times | 48 s | 32 s |
| Battery left | 56 % | 39 % | 35 % |
| Outline touched a wall | - | yes, while turning | yes, not turning, but held 27 degrees off the corridor direction |

**Open problem: the drone is a rectangle, the planner thinks in circles.** Planning with half the length
(0.303 m) is right only while the drone is lined up with the corridor; turned, a corner reaches 0.399 m.
The no-turning rule does not solve it (it can freeze the drone at a slant, and the camera then cannot turn to
look into rooms: run 2 missed a room). Options are in the reply of 29 Dec; owner to choose.
