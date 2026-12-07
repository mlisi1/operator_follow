# HANDOFF (2026-12-07)

Start here. Rules are in `CLAUDE.md`: no machine learning, bags only, never command the robot, stop when unsure.

## Where we are

| Milestone | State | Details |
|---|---|---|
| M0 bag survey | done, with corrections | `docs/M0_bag_survey.md` |
| M1 lidar detector | built; target (90% within 10 m) **not proven** | `docs/M1_status.md` |
| M2 operator tracker | built; works on parts of all 3 bags; **not finished** (people: photo re-check 2026-12-07) | `docs/M2_M3_status.md` |
| M3 vest colour | built; precision gain **not measured**; IR cue waits for new bags | `docs/M2_M3_status.md` |
| Track every hi-vis person (Michele's request) | works; **not everyone yet** | `docs/M2_M3_status.md` |
| People from D456 depth (back: blind wedge; front: redundancy) | built; back keeps the wedge worker in curva 11:38 confirmed 14 s longer; front helps only when the lidar fails | `docs/depth_people_status.md` |
| Videos | 2 narrated videos (curva 11:38 mission; whole strada mission) | `eval/make_video.py`, `eval/make_mission_video.py` |
| M4 Nav2 goals | built: goal + speed limit + standoff gate; replay check and closed-loop simulation on strada pass; **not run inside Nav2 yet** | `docs/M4_status.md` |

## Done on 2026-12-04 (commits on `main`)
- `f08f397` Git set up; private repo https://github.com/mlisi1/operator_follow.
- Flag/pole confirmed by Michele as the cause of the lidar blind wedge (~150 deg). Back-depth person detector built,
  then generalised to both cameras (`src/depth_person_detector`, nodes `front_depth`, `back_depth`).
- `a460a72` Fixes: depth-only people need vest colour (fences/vans/posts no longer cause false stops); no operator pose
  or goal after 0.3 s unseen, prediction velocity decays (`goal_max_unseen`, `coast_after`, `coast_tau`).
- `6156113` Video 1: how it works + full mission in curva 11:38 (50-103 s: handshake, 30 s following, hold, resume, stop).
- `c2fb74b` Video 2: whole strada bag at 2.75x with 4 manual lock requests (48, 104 s orange suit; 184, 245 s yellow
  vest). 109 s following; error vs labels median 0.04 m. Offline tracker accepts a zone per lock request
  (`L t x0 x1 y0 y1`) and `R t` (release); `eval/mission.py` replays a bag with such requests.
- Determinism checked: the offline tracker gives byte-identical output; two ROS replays of strada gave identical lidar
  (2625 scans) and back-depth (2616 frames) detections. Live nodes pair messages with wall-clock waits, so under heavy
  load they are near-deterministic, not guaranteed.
- Videos are in `eval/out/video/` (not in git; regenerate with the commands below).

## Done on 2026-12-07
- Freeze/tag asked again: no answer (Michele: the IR bags do not exist yet). No tag made. Behaviour baseline =
  `16dc2f7`; commits since then are listed here so a frozen run can be compared.
- `2dd633e` PeopleParams -> `people.*` in `config/operator_tracker.yaml` (output byte-identical).
- `074f33b` Photo re-check of all 55 confirmed tracks: 3 false (taped static objects at 13-17 m in curva). Motion
  now from averaged observations; 52 tracks, strada recall unchanged. Regression tests from real data
  (`test/data/`). Rejected: range-scaled motion threshold (lost real workers). Details in `docs/M2_M3_status.md`.
- `fc925da` Strada 92.5 s explained: the operator walked past `max_range` 15 m of a robot that was not following
  (also 151.7 s). LOST_HOLD reason now gives the last range.
- `dfc8f08` Back depth uses the whole camera view (flag may move between bags, Michele). No effect where the lidar
  sees; strada unchanged.

- Michele labelled curva-1219 (4 people). First numbers on unseen data: confirmed recall 396/405 within 10 m,
  546/578 overall. Id switch found (orange worker -> yellow operator) and fixed (`994e0e9`: new id when a track
  loses confirmation). Operator lock: no switch, correct stop beside a second worker (the >1 m errors are label/photo mismatch).
- Michele: no freeze needed; colour-only restart left to us: kept off (a wrong lock-on is worse than a stop).
- New bag `prato-curva-1219_2026-09-24_essential` (12:19, 311 s, autonomous mission with operators) stripped for both
  sessions; zips deleted (11:57 zip = existing prato-curva). No IR images, emitter always on. First run on unseen
  data: see `docs/M2_M3_status.md` (end). Detections in `eval/out/depth/prato-curva-1219/`, cache in `eval/out/labels/`.

- M4 (`src/follow_goal_updater`, see `docs/M4_status.md`):
  - What it does: goal on the corridor 0.79 m from the reference edge, `follow_dist` 2.5 m behind the operator;
    standoff 1.5 m; never on lethal or unknown cells; hold when the operator is behind; speed limit = operator + 0.3.
  - Gate: `cmd_vel_in` -> `cmd_vel_gated`, zero unless FOLLOWING. The tracker now publishes `~/operator_velocity`.
  - Tests: 24 gtests plus a ROS smoke test, which found the YAML not applied under a namespace (fixed: `/**/` key).
  - Strada replay check: 0 violations. Closed-loop simulation: never below the standoff, never over the speed
    limit, never on lethal cells, about 0.8 m from the edge.
  - Limit found: the 10 m traversability window keeps goals within about 5 m ahead.

## Next session
0. **Use case (Michele, 2026-12-07):** the robot follows an operator walking IN FRONT; in the bags the hi-vis
   person behind the robot is a safety technician. Front handshake zone stays; locks on the technician are only a
   stress test. Real-scenario recordings are needed (ask Michele).
1. (Checked 2026-12-07: the "lock on a sign pole" at curva-1219 35.6-37.1 s was a label/photo mismatch: no lidar
   points at the labels, the track had them.)
2. Ask Michele about curva-1219 labels: id 1 at 153.1/161.5 s and id 2 at 58.6 s look like other people (orange
   vest + jeans = id 3?); and classes for the 4 ids (meta file has none). Never edit labels ourselves.
3. Photographer false track (curva-1219 70-75 s, tape-only) and track-end drift onto plain people (strada 262 s,
   curva-1219 175 s). An early unconfirm after 2.5 s seen without a cue was tried and rejected: it splits still
   workers. See the end of `docs/M2_M3_status.md`. Displacement from the last tape position was measured too: it trims only strada 262 s and
   may hit real walkers; not built.
4. **When bags with infrared images arrive** (alternating emitter + infra1 image topic): M0-style checks, then the
   pipeline, then the IR emitter on/off cue (M3). Strip new bags with curb_test's `tools/filter_bag.py` +
   `essential_topics.txt` plus our metadata topics (list: `bags/prato-curva-1219_2026-09-24_essential.topics.txt`),
   ask the curb_test session first, `ros2 bag reindex`, check counts, then delete the zip (Michele's rule).
5. Look at the people markers in RViz (`eval/run_demo.sh 3`) - Michele.
6. M4 inside Nav2 on a replay: curb_test's costmaps plus the follow-point tree, with the MPPI output into
   `/follow/cmd_vel_in`. Ask the curb_test session first; they own the Nav2 replay stack. See the
   "Not done / next" section of `docs/M4_status.md`.

## Open questions for Michele
- M4 inside Nav2 (a replay with curb_test's costmaps and the follow-point tree): curb_test will not set it up or OK
  it on their domains until Michele decides the balance between following and the edge layers. Ask Michele. If
  agreed: use our own ROS_DOMAIN_ID with ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST, never a real cmd_vel. Read
  curb_test's `tools/mppi_replay.sh` and `src/nav2_road_layers/launch/costmaps.launch.py` first.
- curb_test's new edges (curb foot; paint/gutter no longer the edge): M4 checks re-run on the new strada runs,
  0 violations (`docs/M4_status.md`). New reference runs: `runs/elevation_20261207_{115647_strada_paint,
  121229_strada_paintb,115136_c1157_paint,115409_c1138_paint,120120_c1219_paint}`. Open for Michele (curb_test):
  on 11:57 107-131 s the right edge is the far side of a flush footpath, so the corridor would be on the footpath.
- Is Nav2 the place to combine with curb_test? That is our reading. Michele only said to combine both.

## What Michele said on 2026-12-07
- IR bags: not ready yet.
- Strada labels at 203.1 / 209.5 s: "I may have mislabeled them" (labels still not edited by us; the clean copy
  leaves them out).
- The flag may have moved between one bag and another.

## What Michele said this session (2026-12-04)
- Blind wedge = flag/pole. Rear-camera depth work approved.
- New bags with infrared topics will come. Orange vs yellow is not a priority now (nice to have later).
- Use the front camera depth too, for redundancy.
- Commit without the Co-Authored-By line; push to the private GitHub repo.
- Wanted videos of full missions (done: curva 11:38 and the whole strada mission). "The longer mission with manual
  commands where we follow multiple operators" was read as the strada bag (remote-controlled, 265 s); not confirmed.

## Decisions and why
- Robot motion comes from GLIM, not the EKF: the EKF heading is wrong in strada.
- Colour never starts or resumes the operator lock. It can replace tape for 15 s, and a wrong colour stops the robot.
- Two people with tape near the lost operator: no automatic restart.
- "Confirmed" people need tape. Colour alone took plants for yellow vests (215 tracks, then 52).
- People tracking is separate from the operator lock and never chooses who to follow.
- Depth (front and back) has no tape: it can only keep an existing track alive (via colour), never confirm, lock or
  resume. Depth candidates within 0.8 m of a lidar (or earlier depth) candidate are dropped: one person, one observation.
- Depth-only people need vest colour: plain depth shapes caused false stops; a plain person seen only by depth is the
  accepted cost. Lidar-outage test (curva 11:38, 141-151 s): confirmed person-seconds 28.3 lidar, 1.5 none,
  5.2 front depth (8.7 before this rule).
- No operator pose / goal after 0.3 s without an observation; the prediction slows down (no chasing a prediction).
- Orange vs yellow is not a priority (Michele); colour safety rules stay as they are.

## Tried and rejected
- Early unconfirm of people after 25 observations within 10 m with no cue (drift fix): it split still workers
  whose tape was hidden for 4.4 s (2026-12-07).
- "Pale yellow" HSV rule for sunlit vests: the vest is near white (S ~20); the rule made orange vests ambiguous.
- "Depth supplies the shape" for lidar clusters that fail the shape test: only ~15 cases per bag, not worth it.
- Fixed torso box for colour: camera aim was about 1 degree off, so it missed yellow vests. Now the largest patch.
- Camera clicks in the label tool with a guessed distance: they caused most bad labels. Now refused.

## Known problems and limits
- **Generality not shown.** Colour thresholds, the tape rule, camera aim corrections and today's colour gate were
  chosen on the same three bags they are scored on (one site, one sunny day). The demo handshake zones and times
  were picked per bag (strada 48/104 s from a search for the longest clean follow). The default handshake zone was
  tried once on a bag and failed (nobody stood there).
- Sunlit yellow vests look white to the front camera: colour cannot find them; tape or IR must.
- Flag fringes can colour a yellow vest orange in the back camera (single frames).
- Front plain shapes are ignored by the tracker now, but still published by the detector.
- Static reflectors: rule in the tracker (GLIM frame, 2026-12-07); tested on synthetic data only. The detector's EKF
  static memory is unused.
- No real recording with two hi-vis people crossing. No dusk/night data.
- Not measured: an operator lock walking through the blind wedge. Live `depth_format: raw` untested.
- The M0 scripts' image projection still has the fold bug (`camgeom.py` is fixed). M0 colour statistics are suspect.
- `m1_eval.py` precision is valid only where everyone is labelled.

## Labels (`eval/labels/`): Michele's work, never edit
- `prato-strada.csv` (backup: `prato-strada.original.csv`) and `prato-strada-2.csv` are Michele's. Their meta files
  have no classes; `people_eval.py` reports class "?" for them.
- `*.clean.csv` are our filtered copies. They leave out labels with no lidar object, so scores on them are optimistic.
- `clean_strada_labels.py` builds the first one. The second was built by a one-off command (no object at the spot, plus
  203.1, 208.0 and 209.5 s removed; class set to yellow).

## Commands
```
cd /home/elechim/operator_follow && source /opt/ros/jazzy/setup.bash && colcon build && source install/setup.bash
./build/reflective_cluster_detector/test_detector; ./build/hivis_color_detector/test_color   # 19, 8 tests
./build/operator_tracker/test_tracker; ./build/operator_tracker/test_people                  # 34, 14 tests
./build/follow_goal_updater/test_follow_goal                                                 # 24 tests (build with curb_test/install sourced for corridor goals)
./build/depth_person_detector/test_depth_person                                              # 17 tests
cd eval && python3 -m pytest -q test                                                         # 12 tests
./run_demo.sh 1|2|3 [rviz=true] [rate]           # RViz replay (ROS domain 62)
./run_detector.sh <bag_dir> out/depth/<name> 1.0 64   # lidar + colour + front/back depth (one domain per parallel run; ~bag length)
python3 tracker_input.py <bag_dir> out/depth/<name>/candidates out/depth/<name>/in_front_back.txt [--depth=front,back|none] [--depth-any] [--drop-lidar=t0,t1]
python3 people_eval.py <in.txt> out/labels/<name>_cache.npz [labels.csv ...] [--sheet out.jpg]
python3 m2_eval.py <in.txt> <cache.npz> <labels.csv> <id> <t_lock> [zone_x_min=..]
python3 mission.py prato-strada out/depth/prato-strada/in_front_back.txt out/mission/strada "48:12,16,-1.9,1.1" "104:12,16,-0.7,2.3" "184:5,8,2,5" "245:-3,-1,1,3"
python3 m4_eval.py /home/elechim/curb_test/runs/elevation_20261207_104118_strada_curb10 prato-strada out/depth/prato-strada/in_front_back.txt out/m4/strada.states out/m4/strada_goals
python3 m4_sim.py  /home/elechim/curb_test/runs/elevation_20261207_104118_strada_curb10 prato-strada out/depth/prato-strada/in_front_back.txt out/m4/strada.states out/m4/strada_sim
#   (out/m4/strada.states: mission.py ... out/m4/strada with the 4 strada locks above)
python3 make_video.py out/video/operator_follow_mission.mp4                   # ~105 s, piper voice en_US-lessac
python3 make_mission_video.py out/video/operator_follow_strada_mission.mp4    # ~117 s
python3 depth_review.py <bag_dir> <cand_bag> <out.jpg> [n] --cam=front|back; python3 rear_depth_survey.py <bag_dir> <out> t...
python3 lidar_blind.py <bag_dir> t1 t2 ...; python3 people_missed.py <in.txt> <cache.npz> <out.jpg>
```
Bags: `/home/elechim/curb_test/bags/` (`<name>_2026-09-24_essential`; new: prato-curva-1219, unlabelled). Detections with front/back depth:
`eval/out/depth/{prato-strada,prato-curva,prato-curva-1138}/` (older: `eval/out/m3/`, `eval/out/rear/`, `eval/out/m1/`).
Everything in `eval/out/` can be regenerated.

## Running jobs
None of ours at handoff. Replays and road_edge_perception nodes on ROS domain 73 belong to the curb_test session:
leave them alone.

## Git
Branch `main`, private remote https://github.com/mlisi1/operator_follow. `build/`, `install/`, `log/`, `eval/out/` are
not in git. Commit messages without a Co-Authored-By line (Michele's request).
