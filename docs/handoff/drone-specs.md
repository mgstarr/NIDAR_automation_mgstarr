# Simulation with the new drone specifications (2026-12-25)

Source: [the owner's spec tables](../specs/airmouse_spec_tables_2026-12-25.pdf). Nothing has been
weighed or flown yet; values marked ASSUMED stand in until the motor is chosen.

## What the simulated drone is now

| Item | Value | Basis |
|---|---|---|
| Take-off weight | 3.0 kg (body 2.949 kg, 4 rotors × 12 g, sensors 3 g) | estimate (spec) |
| Size | body 0.30 × 0.15 × 0.056 m; guard circle 0.35 m radius (0.70 m across), 0.18 m tall | spec |
| Frame | quad X, motors at (±0.171, ±0.1305, +0.03) m, 0.43 m diagonal | spec |
| Inertia | 0.020 / 0.033 / 0.040 kg·m² (roll / pitch / yaw) | estimate (spec) |
| Propeller | 9 inch (0.114 m radius) | spec (9 or 9.5) |
| Thrust | 14.7 N per motor at 1320 rad/s (≈ 12,600 RPM): thrust-to-weight 2.0; hover at 71% of full speed | **ASSUMED** |
| Yaw moment, motor time constants | 0.016 N·m per N; 0.03 s up / 0.05 s down | **ASSUMED** |
| Battery | 4S3P Li-ion 216 Wh; 650 W at hover (avionics 15 W of it); land with 20% left | spec; avionics ASSUMED |
| Camera | D455: 90° wide, 424×240 at 15 fps, depth 0.4–6 m, 30° nose-down | spec (position placeholder) |
| LiDAR | RPLIDAR C1: 10 scans/s, 500 points, 0.05–12 m, ±3 cm | spec |
| Height sensor | TFmini-S: 100 Hz, 0.1–12 m, ±6 cm (σ 3 cm), 2° cone; no ceiling sensor | spec |
| Flight settings | 1.2 m, 0.6 m/s, 0.3 m/s vertical, 1.0 m/s², 0.8 rad/s, wall gap 0.10 m | kept |

Changes in the code: `model.sdf`, `planner.yaml` (guarded_radius 0.35), `explorer.yaml` (camera_hfov
90, battery), `sim_bridge.yaml`, `bridge.yaml`, `battery.yaml` (new), `battery_sim_node` (new),
`grid_sim.py` (camera from 0.4 m), `clearance.py` (contact below 0.35 m).

- **Battery model** (`airmouse_nav/core/battery.py`): power from the four rotor speeds, growing with
  thrust^1.5 and calibrated to 650 W at hover; counted only in the air. Published on `/battery`. The
  explorer's return budget now also counts it: home and landed before 20% is reached.
- **Flight-controller gains scaled**: Gazebo's controller divides its gains by mass and inertia, so the
  3 kg drone first reacted three times slower (lag 0.8 s, 0.50 m to stop). Gains scaled by the same
  ratios: lag 0.26 s and 0.27 m to stop, as the old model (spec #19 "keep").
- **No sliding before take-off**: the simulated controller now stays off until the first command (the
  real drone is disarmed on the floor). Before, the drone slid about 0.15 m on the floor; with the 0.35 m
  guard that was enough to touch the wall 0.50 m ahead of the start in maze 3 and stick there.

## Single checks

| Check | Result |
|---|---|
| Hover power | 649 W (stated 650 W); rotors at 920 rad/s (calculated 934) |
| Climb to 1.2 m | 4.4 s |
| Speed change: delay / lag | 0.33–0.49 s / 0.26 s (old model, same test: 0.33 / 0.24–0.28 s) |
| Stopping from 0.52 m/s | 0.27 m |
| Power while flying at 0.5 m/s, turning | 647–693 W: motion costs almost nothing extra |

## Missions (one each, own localization, loop closure off)

| Maze | Flight time | Energy | Battery at landing | Floor seen | Survivors tagged | Right cell | Closest to a wall | Ended |
|---|---|---|---|---|---|---|---|---|
| 1, plain | 11.4 min | 124 Wh | 43% | 96.8% | 5 of 6 | 4 | 0.383 m | landed 0.26 m from home |
| 2, painted | 7.4 min | 81 Wh | 63% | 68.1% | 4 of 6 | 3 | 0.356 m | **gave up at 70% of the arena** |
| 3, plain | 11.1 min | 120 Wh | 45% | 95.0% | 5 of 6 | 5 | 0.352 m | landed 0.12 m from home |

No false tags, no wall contact (the guard is 0.35 m). Energy = 651 W × flight time; the battery node
logs it every minute. Mazes 1 and 2 were flown before the sliding fix (start 0.14 m forward).

## Findings

1. **Flight time:** 650 W from 216 Wh gives **15.9 min of flight until 20% is left** (19.9 min to empty).
   Missions take 7–11.5 min, so 43–63% is left at landing. Speed barely changes the power: time in the
   air is what costs energy (≈ 0.54 Wh per metre at 0.6 m/s, 10.8 Wh per minute).
2. **Efficiency:** 3000 g / 650 W = **4.6 g/W at hover**, which is low for 9 inch propellers (good
   setups reach 7–9 g/W at this load). With a well-matched motor, hover could be 350–450 W, i.e. 23–30 min
   to 20%. The motor choice decides this more than anything else.
3. **The 0.70 m drone in 1 m passages:** 0.15 m spare on each side. Most likely cause (not yet proven by a
   test with a smaller radius): on the live map the walls are drawn a few centimetres thick, so some
   passages look too narrow even with the wall gap dropped to zero. In
   maze 2 the explorer stopped at 70% ("none reachable") and never reached 2 survivors. The fast grid
   simulator, which draws walls exactly, did not show it. Options: a narrower guard, the real arena's
   passage width (if wider than 1 m), or allowing the planner to use passages down to the guard width.
4. **Survivors missed in mazes 1 and 3** were each seen, but fewer than the 5 sightings a tag needs. The
   bigger drone gets less close into corners, and the D455 measures depth only from 0.4 m.

## Not modelled / to check

- Body air drag, wind, ground effect and battery voltage sag are not simulated. At 0.6 m/s drag is tiny.
- 45 A from a 4S3P pack is 15 A per cell (3C): check the cell type can deliver it (some 5000 mAh 21700
  cells are rated only ~10 A) and expect a few percent less usable energy at that load.
- The Raspberry Pi 5 is not simulated: detection runs at 5 Hz on the PC; measure what the Pi reaches.
- The detector was trained on D435i pictures (69° view); the D455 (90°) makes people look smaller.
