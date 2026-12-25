# Shorter missions: the camera checks rooms only (2026-12-26)

Branch `reduce-mission-time`, on top of `654dee4`. Checked with `grid_sim` and the unit tests.
**Not yet flown in Gazebo.**

## What changed (`explorer.yaml`)

| Setting | Before | Now | Why |
|---|---|---|---|
| `room_min_width` | - | 1.3 m (0 = off) | The camera has to check only places at least 1.3 m wide in both directions: the 2 m rooms, not the 1 m corridors. Corridors are still flown through and mapped |
| `gain_weight` | 1.0 | 0.75 | Finish what is near before flying to a big area far away. Alone, `room_min_width` made one flight give up early (maze 10) |

The top speed is the same. Two things keep a room from being skipped: unknown places count as wide, and
things standing free (up to 0.8 m, a person) are ignored when the width is measured.

**Rulebook 2.2:** survivors are "placed in different rooms" (AirMouse brief, 1), and all six are in rooms in the reference
drawing (Annexure 5). Section 6 says "within the maze / room-like sections", so ask the organisers. If corridors
are possible: `room_min_width: 0`.

## Result

`grid_sim`, mazes 1-24, new 0.70 m drone. Mazes 9-24 were not used to choose the settings.

| | SLAM-like maps (`--smear`) before | now | Perfect maps before | now |
|---|---|---|---|---|
| Mission time, mean | 714 s * | **602 s * (-16 %)** | 721 s | **617 s (-14 %)** |
| Mission time, worst | 820 s | 707 s | 803 s | 713 s |
| Survivors seen | 138 of 144 | 144 of 144 | 144 of 144 | 144 of 144 |
| Weakly seen room spots, mazes 9-24 | 6.4 % | 7.6 % | 3.2 % | 3.5 % |
| Closest to a wall | 0.36 m | 0.33 m | 0.38 m | 0.36 m |

\* Without maze 7: there the old settings gave up after 90 s with no survivor seen. The new ones finished it.

"Weakly seen spots" is a new check in `grid_sim`: for *every* spot in the rooms where a survivor could stand, how many
sightings can the detector be expected to get (5 pictures/s x the hit rates in tagging.md)? Fewer than 5 counts as weak,
since a tag needs 5. The hit rates were measured with the old 87 degree camera.

## Open points

1. **Weakly seen spots go up a little** (6.4 to 7.6 %). drone-specs.md already reports survivors missed for too few
   sightings, so compare the number of *tagged* survivors in Gazebo, not only the time.
2. **0.33 m is inside the 0.35 m guard** (one flight of 48). It comes from the tight-passage rule
   (safety margin dropped to zero), flown at full speed. Idea: 0.3 m/s while `margin_used` is below `safety_margin`.
3. Compare in Gazebo with the missions in drone-specs.md (mazes 1-3: 11.4, 7.4 and 11.1 minutes).
