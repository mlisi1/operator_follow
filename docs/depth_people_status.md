# People from D456 depth, front and back (2026-12-04)

Michele confirmed on 2026-12-04 that the blind wedge behind-left (~150 deg, 9-26 deg wide) is the **flag and its
pole**, and approved the rear-camera depth work. Whether the flag was moved or new bags exist: not said.

## Survey (`eval/rear_depth_survey.py`)
- `/back_camera/camera/aligned_depth_to_color/image_raw/zstd` is in all three bags, ~30 Hz, 1280x720.
  **The format is not zstd**: 4-byte height, 4-byte width, two more 4-byte fields, `16UC1`, then **gzip**. Values in mm,
  0 and 65535 invalid. ~90 % of pixels valid.
- Curva 11:38, 107-133 s: both orange-vest workers in the wedge at 4-7 m appear as clean silhouettes in depth
  (1100-2000 sampled points in the sector); the lidar has 19-47 points there.
- The **orange flag hangs into the back image**. Depth puts it at 0.7-0.8 m (strada 4.6, 5.1, 8.5 s). It does not
  reach the ground, which is how the detector rejects it.

## Detector (`src/depth_person_detector`, one instance per camera: `front_depth`, `back_depth`)
Depth -> base_link (every 4th pixel) -> ground from depth -> points 0.15-2.4 m above it in the sector 130-175 deg,
1-8 m -> 0.15 m grid clusters -> standing person: height 1.3-2.1 m (or 0.9 m when the top is cut off by the image),
lowest point < 0.4 m, 0.2-0.9 m wide -> vest colour from the cluster's **own** pixels at 0.5-1.8 m (HSV as
hivis_color_detector). Output: `OperatorCandidateArray` with the new `FLAG_FROM_DEPTH` (64) and `CandidateColors`
with the same stamp. All thresholds are in `config/back_depth.yaml` and `config/front_depth.yaml`. 17 unit tests on ray-cast depth.
Runtime: ~6 ms per frame (p95 < 10 ms) at 10 Hz.

## Rules downstream (fail safe)
- Depth candidates carry **no tape**. They can keep an existing track alive through vest colour (the existing rules:
  colour may stand in for tape for 15 s on the operator lock and refreshes the 5 s cue timer of a confirmed person).
  They can never confirm a new person, start a lock, or resume one.
- Merged into the lidar scan only when no lidar candidate lies within 0.8 m (`rear.dedup_dist`). Otherwise one
  person would give two observations and the operator tracker would stop as AMBIGUOUS.
- Their height is never compared with the lidar signature (`height_ok = false`).
- The same merging is in `operator_tracker_node` (`use_depth`, `depth.*`, a list of cameras) and in
  `eval/tracker_input.py` (`--depth=front,back|none`). Depth candidates are also dropped near an earlier depth one.

## Back camera results (replays in `eval/out/depth/`, numbers first measured in `eval/out/rear/`)
| | without rear | with rear |
|---|---|---|
| Curva 11:38, 100-140 s: orange worker standing in the wedge at ~7 m | confirmed until 106.6 s | confirmed 100.1-120.5 s, one id |
| Curva 11:38, whole bag: confirmed tracks | 12 | 13 (new one: yellow-vest worker at 5-6 m, 42-47 s, seen on the rear photo) |
| Strada, people recall (Michele's full labels, not the cleaned ones), 0-6 m | 11/13 | 12/13 |
| Strada, 6-10 m | 42/65 | 44/65 |
| Strada, confirmed tracks | 19 | 19 |

Review sheets: `eval/out/depth/<bag>/review_{front,back}.jpg` (`eval/depth_review.py --cam=`). Coloured depth candidates are almost all real
vest wearers. Colourless shape candidates include fence posts, close walls and a plain-clothed photographer. Those
give no cue: at worst a fail-safe stop, the same as plain lidar clusters.

## Front camera (Michele, 2026-12-04: "include also the front camera, so we have redundancy")
- Sector: the whole front field of view (310-50 deg, wrapping through 0), 1-8 m. No flag in front (`near_mask` off).
- On these bags the lidar already sees what the front camera sees: in curva 11:38, 115 of 147 front depth people
  matched a lidar cluster. With front depth added, people tracking is unchanged (strada recall identical; confirmed
  tracks 19/23/12 in strada/curva/11:38 with or without it).
- Only ~15 depth people per bag matched a lidar cluster that failed the lidar shape test, so "depth supplies the
  shape" was not added.
- **Simulated lidar outage** (`tracker_input.py --drop-lidar=141,151`, curva 11:38, workers 4-9 m ahead): confirmed
  person-seconds in the 10 s: 28.3 with lidar, 1.5 without lidar, 5.2 without lidar but with front depth (8.7 before
  the colour gate below). The orange-vest worker stays confirmed 3.8 s longer; the yellow-vest worker is lost at once
  (his vest has no colour in this camera, see Limits).

## Fixes (2026-12-04, second round)
1. **Depth-only people need vest colour** (`depth.require_color: true` in operator_tracker; `--depth-any` in
   `tracker_input.py` for the old behaviour). Front plain shapes (fence posts with vines, van flanks, lamp posts,
   bushes) no longer enter the tracker and cannot cause false AMBIGUOUS stops. Depth people added: strada back 146 -> 43,
   front 41 -> 3; curva front 44 -> 0. People results unchanged except curva confirmed tracks 24 -> 23 and curva 11:38
   person-seconds 335.6 -> 334.1. Cost: a plain-clothed person seen only by depth (e.g. next to the operator in the
   blind wedge) is not seen by the tracker.
2. **No goal while the operator is unseen** (`goal_max_unseen` 0.3 s): FOLLOWING without an observation for longer
   publishes no operator pose (offline: state `FOLLOWING_UNSEEN`). The predicted velocity decays after 0.3 s unseen
   (`coast_after`, `coast_tau` 0.5 s), so the prediction no longer runs off. Strada 184 s scenario: 20.5 s following
   with a goal and 2.7 s unseen without one (before: 16.8 s, or 23.2 s with depth). The run is now the same with and
   without depth. Two labelled instants >1 m remain (203.1 s 1.3 m, 209.5 s 1.7 m), with lidar observations and also
   without depth. On the photos the track is on the yellow-vest worker at both, and the label is on the photographer
   beside him: a label issue, not a tracking error (labels not edited; for Michele to confirm).
3. Tried and removed: a "pale yellow" rule (H 22-38, S >= 45, V >= 230). The washed-out yellow vest turned out to be
   near white (S ~20) in the front camera, so the rule did not find it, and it made orange vests with bright stripes
   ambiguous (curva 11:38 front orange 65 -> 30).

## Limits
- **A sunlit yellow vest looks white to the front camera** (curva 11:38, 141-144 s: saturation ~20, depth valid).
  Colour cannot separate it from a white shirt. Tape (lidar) or the coming infrared cue must cover it.
- Colour is still needed by the depth path, so this vest is invisible to depth-only tracking.

## Known problems
- **Flag fringes colour a person orange** (orange vs yellow is not a priority now). Strada 218.4 s: a yellow-vest worker read as orange through the flag's
  thin fringes, which have no near-depth reading, so `near_mask` does not catch them. Single frames. The trackers need
  a 3:1 colour majority, and a wrong colour stops the robot rather than misleading it.
- Not measured on the operator lock: there are no labels for curva 11:38 and no lock that walks through the wedge.
- The live node does not wait for rear-depth frames; a late frame is simply not merged into that scan.
- Live robot: the D456 normally publishes raw depth (`depth_format: raw`). Only the bag format was tested.
- Back sector widened to the whole camera view (110-250 deg, was 130-175) on 2026-12-07: Michele says the flag may
  move between bags, so the wedge may be anywhere behind. Re-run on all three bags: back depth people added
  48/37/103 (strada/curva/11:38; were 43/33/107); the extra ones fall on lidar people and are dropped as duplicates
  (201/60/50, were 89/26/31). Strada recall, confirmed tracks and the strada mission are unchanged; curva -0.8 and
  curva 11:38 -0.8 person-seconds (one 0.5 s yellow track at 42 s gone; replays are not exactly deterministic).
  `near_mask` (flag colour) still applies to the whole view. `eval/lidar_blind.py` still shows where the wedge is.
