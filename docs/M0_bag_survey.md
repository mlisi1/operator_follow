# M0 — Bag survey (2026-12-03)

Bags: `/home/elechim/curb_test/bags/`. Times are seconds from the bag start.
Scripts are in `eval/`, and outputs (regenerable) in `eval/out/m0/`.

| Bag | Length | Mission (README) | Control (from curb_test) |
|---|---|---|---|
| `prato-strada_2026-09-24_essential` | 265 s | "Manual operator following" | fully remote-controlled |
| `prato-curva_2026-09-24_essential` (11:57) | 145 s | — | computer-driven |
| `prato-curva-1138_2026-09-24_essential` | 151 s | GPS waypoint mission | 38 m computer, 11 m remote |

All three are daylight, sunny and dry. **There are no dusk or night recordings.**

## 1. Operators visible in the bags

Found by eye on RGB contact sheets (`contact_sheet.py`, front|back every 5 s) and on
lidar/RGB snapshots (`snapshot.py`).

### prato-strada

| Span [s] | Who / where | Notes |
|---|---|---|
| 0–60 | Yellow vest + dark-clothed photographer (no hi-vis), behind/beside, 3–15 m; orange-vest worker far behind (~20 m) | Photographer = non-hi-vis person next to the operator |
| 15–175 | **Orange full suit with stripes** walking ahead on the road, mostly 8–25 m | Main "followed operator" segment |
| 60–150 | Yellow vest + photographer behind, 15–30 m | |
| 105–170 | 2–3 orange-suit workers ahead together, then a **car passes** through them (155–165) | Multiple identical suits, plus a plate |
| 185–260 | Yellow vest + photographer walk beside/behind the robot at 2–8 m | Close range, **two people side by side** |

### prato-curva (11:57) and prato-curva-1138

| Span [s] | Who / where |
|---|---|
| whole bag | Yellow-vest person holding a controller, walking beside/behind the robot at 2–15 m |
| 0–60 | 2–3 orange-vest workers standing far ahead, 15–30 m |
| 60–145 | Orange-vest workers with tripods next to a parked **white van**; robot passes within 3–10 m |
| 1138 at 145–150 | Orange vest at ~2 m in front (front camera) |

Hard cases present: several identical orange suits or vests together, a non-hi-vis person
standing next to the operator, a passing car, a parked van, many road signs (speed limit,
priority, stop, bike lane), and a convex mirror.
Not present: crossing paths in a controlled way, occlusion behind cars (only brief), dusk,
night, and a lock-on handshake (nobody stands in a zone on purpose).

## 2. VLP16 reflectivity

- `/velodyne_points`, frame `velodyne`, organized 16 × 1824. Fields: `x y z intensity(float32)
  ring(uint16) time(float32, −0.1…0 s, so the header stamp is the scan end)`. About 25% NaN
  (no return).
- **Calibrated mode is active.** Over 300 strada scans:

  | Intensity band | Share of points |
  |---|---|
  | 0–60 | 99.4% |
  | 60–100 | 0.40% |
  | 100–150 | 0.06% (corrected) |
  | 150–243 | 0.11% |

  The low share at 100–150 and the separate peak at 150–243 match the documented
  0–100 diffuse / 101–255 retroreflector split. Threshold **I ≥ 101** (parameter).
- **Hi-vis fabric itself is diffuse.** Lidar points projected onto fluorescent yellow/orange pixels
  have a median intensity of 17–45. Only the **tape stripes** are retroreflective (I ≈ 190–230).
- **Per-person result** (`m0_person_reflect.py`, `m0_person_stats.py`). Method:
  - Per-scan non-ground clusters, person-sized (top 1.2–2.3 m above local ground, width < 1.2 m).
  - Weakly labelled "hi-vis" when ≥ 15% of their projected points fall on hi-vis-coloured
    pixels.

  | Range | Hi-vis person clusters with ≥ 1 reflective point (single scan) |
  |---|---|
  | 3–6 m | 94% (curva only, n = 16; others lower, see Corrections) |
  | 6–10 m | 50–56% (strada, curva) |
  | 10–15 m | 18–52% |
  | 15–20 m | 0–18% |
  | > 20 m | ~0 |

  - Reflective hits come mostly from **one ring**. Hits on ≥ 2 rings: 0–25%.
  - They lie mostly at **0.95–1.15 m** above ground, the height of the sensor's near-horizontal
    ring (lidar at ≈ 0.97 m). Leg/ankle stripes on the full suit also show up (0.2–0.5 m in
    strada).
  - Reflective fraction of the cluster: median 0.03–0.2, p90 0.16–0.32.

  **Caveat:** the colour label is weak and incomplete: only 65–489 hi-vis clusters per bag were
  labelled, out of thousands of person-sized clusters. Use these numbers for orders of magnitude
  only; the M1 numbers must come from hand labels.
- **Non-person reflective clusters** (signs, posts, plates): reflective points mostly at
  1.8–2.5 m (sign plates), reflective fraction median 0.25–0.41. Plates: car plate at
  ~0.4 m seen at strada 160 s.

### Consequences for M1

1. **Single-scan recall is too low.** It is about 50% at 6–15 m, so it cannot reach 90% within
   10 m. A candidate must accumulate reflective evidence over time (about 0.5–1 s of scans) on a
   tracked person-shaped cluster.
2. **Band checks must expect only 1 band most of the time.** At most ranges a band at about 1.0 m
   (waist/chest stripe) is all we get. Two or more bands are a bonus (suits, close range), not a
   requirement.
3. **Ground removal must be local.** At strada 160 s the ground front-left is 0.15–0.6 m below
   the ground under the robot, and a fixed-z cut removed the workers' leg stripes.
   `local_ground_height()` (min z in the 3 × 3 neighbourhood of 1 m cells) works for the survey.
4. **Signs differ from people** by reflective height (mostly > 1.8 m, on a thin pole or a
   plate with no body under it) and by reflective fraction (≥ 0.25). A person's top is
   1.4–1.9 m with reflective points at 0.2–1.4 m.

## 3. D456 infrared (emitter on/off)

**Not recorded.** No `infra1`/`infra2` image topics in any bag (only static TF frames exist).
Depth is `aligned_depth_to_color` (zstd). The IR cue can only be tested on new recordings,
and the question of depth quality under the alternating emitter is still open.

## 4. RGB hi-vis colour

- `/{front,back}_camera/camera/color/image_raw/compressed`, 1280 × 720 JPEG, ~30 Hz.
- **Header stamps lag the bag receive time** (front ~0.22 s, back ~0.04 s). Match images to
  scans by header stamp and buffer them.
- Lidar → camera projection works with the TF mounts plus the pitch corrections measured in
  curb_test (front −3.3°, back −1.0°). Checked visually on overlays (`m0_lidar_color.py`).
- HSV on the bags (OpenCV H 0–180):
  - Yellow vest: H 22–38, S ≥ 130, V ≥ 130 (median H 28).
  - Orange suit/vest: H ≤ 14 or ≥ 172, S ≥ 150, V ≥ 100 (median H 3–6).
- Colour confounders:
  - An **orange flag on the robot** hangs into the top of the back image most of the time;
    mask about the top 200 rows of the back camera, or better, a fixed polygon.
  - Red bike lanes and red car paint fall in the orange hue range.
  - Sunlit grass sits near the yellow range.

## 5. Notes for the next steps

- **Odometry heading (from curb_test).** The EKF heading in these bags is wrong at times
  (strada 157–177 s, curva 11:57). The odom-frame static-reflector memory and the track must
  stay short-horizon, and robot-frame data is safer for gating.
  - Example: in strada after 190 s, a `road_map` link that is 0.2 s old is off by 0.56 m
    (median). Use the edge coefficients a, b, c in the robot frame at `header.stamp`, not the
    edge points in `road_map`.
- **Interface with curb_test.** curb_test publishes `/edge_tracker/edges` (in `road_map`),
  `/traversability/grid`, and the Nav2 layers.
  - **Edge message age**, measured by curb_test on one replay of curva 11:38, on this PC:
    median 0.23 s, p95 0.29 s, max 0.33 s, gaps ≤ 0.21 s. The planned 0.5 s staleness limit
    therefore leaves ~0.17 s of margin. The costmap layers accept up to 1.0 s.
  - **Strada 160 s lower ground.** curb_test's map marks 96% of the front-left cells at
    0.8–5 m as road and none as lethal. Slope or drop: not established (see Corrections).
- **Driving:** decided on 2026-12-03: combine operator_follow and curb_test (see `../HANDOFF.md`).
- **Labelling.** Done in part for strada; the tool exists (`../eval/README.md`).


## Corrections (2026-12-03)

- The reflector table by range is selective: "94% at 3-6 m" is curva only (n = 16). Left out: curva 11:38
  3-6 m 20% (n = 5), 6-10 m 0% (n = 13), 10-15 m 5% (n = 38); strada 3-6 m 0 of 2.
- Plain clusters showed reflectors 47% of the time at 3-6 m in curva 11:38, so those automatic labels are noisy.
- Intensity 100-150 is about 0.06% of the points, not 0.02%.
- Strada 160 s, "slope, not a drop": one scan was measured. Not established.
- The M0 scripts' image projection folds out-of-view points into the image: the colour statistics may be contaminated.
