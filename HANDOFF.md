# HANDOFF (2026-12-11)

Start here. Rules are in `CLAUDE.md`: no machine learning, bags only, never command the robot, stop when unsure.

## Where we are

| Milestone | State | Details |
|---|---|---|
| M0 bag survey | done, with corrections | `docs/M0_bag_survey.md` |
| M1 lidar detector | built; target (90% within 10 m) **not proven** | `docs/M1_status.md` |
| M2 operator tracker | built; works on parts of all 4 bags (curva-1219 unseen: no operator switch); **not finished** | `docs/M2_M3_status.md` |
| M3 vest colour | built; precision gain **not measured**; IR on/off cue untestable so far (Crosslab: emitter always on) | `docs/M2_M3_status.md`, `docs/crosslab_2026-12-11.md` |
| Track every hi-vis person (Michele's request) | works; fixture ghosts fixed (2026-12-11); walkers close beside the robot still get new ids | `docs/M2_M3_status.md` |
| People from D456 depth (back: blind wedge; front: redundancy) | built; back keeps the wedge worker in curva 11:38 confirmed 14 s longer; front helps only when the lidar fails | `docs/depth_people_status.md` |
| Videos | 4 narrated videos (curva 11:38 mission; whole strada mission; Nav2 standalone, open loop; Crosslab replay) | `eval/make_video.py`, `eval/make_mission_video.py`, `eval/make_nav2_video.py`, `eval/make_crosslab_video.py` |
| M4 Nav2 goals | two modes (standalone default, corridor) + `operator_behind` turn/hold. Standalone inside Nav2 on the whole strada replay (open loop): gate 0 violations; 6 plans on inscribed cells not explained yet. Corridor: offline check + simulation pass; balanced mode is built higher up with curb_test | `docs/M4_status.md` |
| Live tests (lab: robot still; field: robot moving) | **Lab test ran at Crosslab 2026-12-11** (robot still, 3 hi-vis people, our stack live via jo-zotac at `660cd8f`): detections fine, **no lock request reached the tracker**. Replayed here: locks and holds correctly; a still operator cannot lock in the first 24 s (open fix). Field test: not yet | `docs/crosslab_2026-12-11.md`, `docs/live_test_2026-12-09.md` |

## Done on 2026-12-11 (all pushed)
- Crosslab bag (47.9 GB zip on OneDrive, downloaded by Michele): stripped inside the zip into
  `/home/elechim/curb_test/bags/crosslab-1130_2026-12-11_essential/` (8.27 GB, all topics, colour as JPEG), zip deleted
  with Michele's OK. Freed disk first with Michele's OK (old curb_test runs, caches, `~/.cache/jo_sim_media`).
  Survey, replay, sweep and findings: `docs/crosslab_2026-12-11.md`.
- `5d4c683` Raw colour input (`color_format` raw|compressed, `hivis_color_detector/color_input.hpp`, 4 gtests); live
  defaults raw colour and `wheel_odom_topic` `/odometry/filtered`. `eval/replay_live.sh` (live.launch.py on a new-stack
  bag, domain 64, timed lock calls, `RAW_COLOR=1`). Recorder stopped with SIGTERM (background jobs ignore SIGINT).
- `6fb69bb` `eval/make_crosslab_video.py` (narrated, cameras + top view + state).
- `02b1c84` People tracker fixture memory (shapeless taped spots). Checked on all 5 bags with the same parameters
  (`eval/people_all.sh`): labelled bags identical. Re-joining tracks and a near-robot car-like exemption were tried and
  dropped. Michele: "implement them only if they hold for the general case and are not tailored for this bags".
- jo-zotac: adapter `experiments/operator_follow/launch/jo.launch.py` rewritten for their rule 6 (every argument
  explicit; overrides only as `operator_follow_<arg>`); their maintainer committed it with ref `5d4c683` (c51ef92).
  The ref bump `5d4c683` -> `02b1c84` in `experiment.yaml` is **uncommitted in `~/jo-zotac`** (check: OK); the
  jo-zotac session has ended, so tell the next one.
- Found (not fixed, waiting for Michele): a standing operator can't lock on the new robot (head above the top lidar
  ring in the zone, height discarded). See "Next session" 1.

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

## Done on 2026-12-10 (pushed)
- `660cd8f` MPPI publishes on the absolute `/trajectories` even with `visualize: false`. Remapped on the
  controller_server: `live.launch.py` -> `/follow/trajectories`; `nav2_standalone_replay.launch.py` (root nodes) ->
  `/follow/trajectories` explicitly. Checked on a private domain: only `/follow/trajectories`; no node of ours
  publishes on an absolute name. Asked by jo-zotac (note `JO_ZOTAC_NOTES.md`, now deleted).
- jo-zotac (branch `dev`, f8d8e33) now takes algorithms as **experiments**: `experiments/<name>/experiment.yaml`
  (handbook `jo-zotac/docs/stack/experiments.md`). Our manifest was then a git-excluded draft pinned at `660cd8f`;
  it is now committed in jo-zotac as `experiments/operator_follow/` (924ba13, then c51ef92 at `5d4c683`). apt deps come from our package.xml via rosdep (MPPI covered).
  - Their adapter does NOT wrap our launch in `/follow`: only our Nav2 is under `/follow`; detector/tracker topics
    are listed at their root names (`/operator_tracker/state`, `/front_depth/obstacles`, ...).
  - `road_edge_msgs` is optional in our build (`find_package QUIET`). Without it: straight-line goals only, no
    corridor. The draft notes: add `after: [curb_test]` once curb_test has a manifest.
  - Rule: any change to our topics, deps or launch args -> push, then send jo-zotac the commit and what changed.

## Done on 2026-12-09 (all pushed)
- Michele answered the open questions:
  - Two modes. **Standalone**: follow the operator at a safe distance with our own obstacle avoidance.
    **Balanced** with curb_test.
  - The packages stay **separate nodes**; the balance is made at a higher level; the sessions only coordinate the
    interfaces.
  - Reference side: curb_test owns it. Zone rule for several people: right as it is. Footpath on 11:57: curb_test's
    problem.
  - Operator behind the robot: **the user chooses**; default turn in standalone, hold in corridor.
  - The KINGSTON new-stack bags hold nothing useful for us. The new-stack lidar intensity (many returns at exactly
    100) is the scene (lab, buildings), not a fault: the 2026-09 bags were outdoors in strong sun.
- `b31f3c0` `follow_goal_updater` `mode: standalone` (default: straight-line goal, edges ignored) or `corridor`.
  Depth nodes: optional obstacle cloud. Standalone Nav2 replay (`eval/m4_nav2.sh`, driver, eval; domain 63).
  `m4_eval.py` inputs at full precision (a 0.1 mm rounding had hidden one artefact).
- `50703b4` `operator_behind: turn|hold`; corridor mode reads curb_test's `/road_edge/reference_side`. 31 gtests.
- `e67a2b8`, `27ade06`, `ff99260`, `ccf11be` live tests:
  - `src/operator_tracker/launch/live.launch.py`: the whole chain with our own Nav2 in `/follow`; every topic is a
    launch argument; `follow_nav_starter.py` starts and restarts the Nav2 follow task.
  - `profile:=new_stack` (`live_new_stack.yaml`): the new URDF moved base_link (ground -0.454, velodyne x 0.251);
    camera optical centres from the new /tf_static; footprint with the belt; inflation 0.80.
  - The tracker skips the imu offset when the odometry's child frame is base_link (`/glim_ros/odometry/local`).
  - `eval/live_smoke.sh`: the live launch on a strada replay locks and follows; gated <= 0.20 m/s.
  - `docs/live_test_2026-12-09.md`: needs for the integration, lab scenarios 0-10, go/no-go, field-test limits,
    record list.
- `8b76159` The 2026-09 flag (pole and fabric 0.75-1.3 m behind the lidar) is marked lethal in Nav2 and made every
  turn in place fail ("Controller patience exceeded"). Replays use `lidar_min_range` 1.3; live default 0 (set 1.3 if
  the flag is mounted). Whole strada replay now: 3 Nav2 tasks (was 18), gate 0 violations.
- `8b76159` Video 3, `eval/make_nav2_video.py` (85 s): Nav2 standalone, open loop, strada 52-100 s and 244-264 s.
- Coordination:
  - curb_test: `edge_guard` interface agreed (see "Decisions").
  - jo-zotac: topic names, camera transforms and footprint of the new stack; they integrate only after Michele
    confirms to them.

## Done on 2026-12-07 (all pushed; behaviour baseline before this day = `16dc2f7`)
- No freeze/tag: Michele said none is needed.
- Tracker and people:
  - `2dd633e` PeopleParams -> `people.*` in `config/operator_tracker.yaml` (output byte-identical).
  - `074f33b` Photo re-check of all 55 confirmed tracks: 3 false (taped static objects). Motion is now measured from
    averaged observations; 52 tracks remain. Real-data regression tests in `test/data/`.
  - `fc925da` LOST_HOLD reason gives the last range (strada 92.5 s: operator past `max_range`).
  - `dfc8f08` Back depth uses the whole camera view (the flag may move between bags).
  - `994e0e9` A people track gets a new id when it loses confirmation (curva-1219 id switch fixed).
  - `765c8c8` Resume only with the candidate in front of the robot; vest colour may separate two taped people.
  - `81b3335` Static taped objects (posts) never resume the lock and are not rivals.
  - `18c895d` Standing handshake: an operator who does not move may lock with tape + vest colour + person height.
  - `7c52cfe` The tracker publishes `~/operator_velocity`.
  - `492f846`, `c3b3495` Track-end drift: two rules measured, both rejected (see "Tried and rejected").
- New unseen bag `prato-curva-1219` (`045beea`), labelled by Michele (`062411d`):
  - confirmed recall 396/405 within 10 m;
  - operator lock: no switch.
  - `a258416`, `cca4a20` Labels with no lidar points under them are reported apart: photo/lidar mismatch, not
    tracker errors.
- `f1972f6` Use case corrected by Michele: the operator walks IN FRONT; the hi-vis person behind the robot in the
  bags is a safety technician.
- `4545fe7` Label tool shows a reference photo per id.
- M4 (`src/follow_goal_updater`, `docs/M4_status.md`):
  - `2711b0b` Goal on the corridor 0.79 m from the reference edge, 2.5 m behind the operator.
    - Standoff 1.5 m; never on lethal or unknown cells; hold when the operator is behind.
    - Speed limit = operator speed + 0.3 m/s.
    - Gate: `cmd_vel_in` -> `cmd_vel_gated`, zero unless FOLLOWING.
  - Checks: 24 gtests; a ROS smoke test; a replay check (`eval/m4_eval.py`); a closed-loop simulation
    (`eval/m4_sim.py`). 0 violations.
  - `19e66cd` Re-run on curb_test's new edges (curb foot): still 0 violations.
  - Limit: curb_test's 10 m grid keeps goals within about 5 m ahead.

## Next session
1. **Standing handshake fix (asked, no answer yet).** Michele was asked whether a top-truncated height >= 1.4 m may
   count as a person's height for the standing check (`tracker.hpp` `locking()`, `n_height` / `height_ok`). If yes:
   implement it, then re-run the lock sweep (a request every 2.5 s, like the one in `docs/crosslab_2026-12-11.md`) on
   all bags and check no new lock on a post/sign (Michele's rule: only if it holds generally). Add a gtest.
2. **Live lock requests**: ask Michele whether he called `/operator_tracker/lock` during the Crosslab test. If yes,
   it never reached the tracker (container / service call): raise it with jo-zotac.
3. **jo-zotac**: the ref bump to `02b1c84` is uncommitted in `~/jo-zotac`; tell the jo-zotac session (and
   after every change to topics/deps/launch args: push, update adapter + ref, `python3 docker/utils/experiments/jo_exp.py check operator_follow`).
4. **Next recordings** (tell Michele / jo-zotac): record compressed colour (raw images made the recorder drop 8 % of
   the lidar), use the record list in `docs/live_test_2026-12-09.md`; the IR cue needs alternating emitter mode
   (camera change, Michele's OK). A field test with the operator walking away would give the first moving-robot data.
5. Walkers close beside the robot get new ids: clusters merge with nearby structure (car-like > 1.6 m) and no camera
   sees the sides. Proper fix = splitting merged clusters in `reflective_cluster_detector` (general), not near-robot rules.
6. **curb_test `edge_guard`**: pushed (curb_test `main` 0b76a46; `src/road_edge_guard`, `src/road_edge_msgs/msg/GuardStatus.msg`). Wire it:
   - hold on GuardStatus STALE/LETHAL; cap our speed by `/edge_guard/speed_limit`;
   - their numbers on our strada mission (runs `~/curb_test/runs/elevation_20261209_155659_strada_op`, `..._160208_strada_noop`):
     guard changed ~11 % of moving commands, stopped 1.5-2.3 %; disc untestable on strada (operator 10-14 m ahead).
   - curb_test also plans a manifest proposal for us: `after: [curb_test]` + edges topic `/curb_test/edge_tracker/edges`
     (apply with the maintainer's OK).
7. **Standalone Nav2 open points** (`docs/M4_status.md`): the 6 plans on inscribed cells; who cancels the Nav2 task
   on a hold; two "goal outside bounds" ends.
8. Optional: single-frame IR "dotted band" cue on the Crosslab infra images; re-fit camera pitch/yaw on Crosslab
   (`live_new_stack.yaml` still has September's corrections); a mission on prato-curva-1219.

## Open questions for Michele
- Standing handshake fix (truncated height as lower bound): OK to implement? (asked 2026-12-11)
- Crosslab: were lock requests made live? Field test: when? Is the flag mounted on the robot now (`lidar_min_range`)?
- Video 3 is open loop (commands shown, the robot as recorded). Is it what he wanted? Ready at
  `eval/out/video/operator_follow_nav2_standalone.mp4`.
- **curva-1219 labels:** id 1 at 153.1/161.5 s and id 2 at 58.6 s look like other people (orange vest + jeans =
  id 3?). Vest classes for the 4 ids (the meta file has none). Never edit labels ourselves.
- Recordings: IR bags need alternating emitter mode (Crosslab had the emitter always on).

## What Michele said on 2026-12-11
- The bag was on OneDrive (44.6 GB); he downloaded it himself. OK to delete old curb_test runs (keeping curb_test's
  references), caches and `~/.cache/jo_sim_media`, and the zip after stripping.
- "Be careful not to OOM the pc while reading it" (reading was capped at 8 GB, one message at a time).
- Wanted the topics fixed and the replay rerun here; then the IR check and a video. He saw false detections and lost
  tracking in it: fix **only if it holds for the general case, not tailored to these bags**.
- Video for sharing: ~7 MB is fine (less compression than 2.9 MB).

## What Michele said on 2026-12-07
- IR bags: not ready yet.
- No parameter freeze needed. Colour-only restart: "if you think it can improve all, go on" (we kept it off).
- Labels are imperfect: photo and lidar do not always agree, and the orange workers' ids may be mixed. Strada
  203.1 / 209.5 s "I may have mislabeled them".
- The flag may have moved between one bag and another.
- New full bags: strip them next to the others with what both sessions need (ask the curb_test session), then
  delete the original zip.
- Use case: in the bags the robot drove itself and the safety technician walked behind it. In the final use case
  the robot follows an operator walking in front of it.
- "Do everything you can do without the new bags" (done: M4 and the drift study).

## What Michele said on 2026-12-04
- Blind wedge = flag/pole. Rear-camera depth work approved.
- New bags with infrared topics will come. Orange vs yellow is not a priority now (nice to have later).
- Use the front camera depth too, for redundancy.
- Commit without the Co-Authored-By line; push to the private GitHub repo.
- Wanted videos of full missions (done: curva 11:38 and the whole strada mission). "The longer mission with manual
  commands where we follow multiple operators" was read as the strada bag (remote-controlled, 265 s); not confirmed.

## Decisions and why
- Two modes, separate nodes (Michele, 2026-12-09). Standalone is the default; the balance with curb_test is made at
  a higher level. Our gate stays before curb_test's `edge_guard` in that chain. Operator behind the robot: the user
  chooses (`operator_behind`); default turn in standalone, hold in corridor (Michele).
- curb_test's `edge_guard` interface (2026-12-09): TwistStamped from our gate, Twist to the base; their status
  `road_edge_msgs/GuardStatus`, speed limit `/edge_guard/speed_limit`; canonical side topic
  `/road_edge/reference_side` (we read it). To do on our side: hold on STALE/LETHAL, add their speed limit to our cap.
  Raised with them: the guard brakes against the moving operator as a static lethal (small margin at 2.2-2.6 m).
- The gate is the last word: zero unless FOLLOWING with a fresh pose; never closer than the standoff. (Forward-only
  was the 2026-12-07 rule; now the `operator_behind` choice above.)
- Live tests: our side stays a dry run (`/follow/cmd_vel_gated`, nothing listens). Wiring it to the base is the
  humans' step. jo-zotac does the Docker integration. Speed cap 0.5 m/s for the first field runs.
- `lidar_min_range` (Nav2 lidar obstacle layer): 1.3 m when the flag is on the robot, else it blocks every turn in
  place. Cost: the lidar misses obstacles within ~0.9 m of the front edge (the front depth covers from ~0.55 m).
- Colour-only restart of the lock stays off (Michele left it to us): a wrong lock-on is worse than a stop.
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
- Live colour input is raw `sensor_msgs/Image` (2026-12-11): jo-zotac's rule asks for uncompressed inputs, and it
  costs 2 ms instead of 12 ms per frame. Bags still use `color_format:=compressed`.
- Fixtures are defined by shape (taped, NOT person-shaped, fixed spot >= 10 s): standing workers are person-shaped
  and must never become fixtures (prato-curva surveyors).
- Every new rule is judged on all bags with the same parameters (`eval/people_all.sh`); a rule that only helps the
  bag that showed the problem is dropped (Michele, 2026-12-11).

## Tried and rejected
- Early unconfirm of people after 25 observations within 10 m with no cue (drift fix): it split still workers
  whose tape was hidden for 4.4 s (2026-12-07).
- Unconfirm on displacement from the last tape position (drift fix): measured only. It trims strada 262 s, misses
  both curva-1219 drifts and may hit real walkers (2026-12-07).
- Range-scaled motion threshold for confirming people: it lost real distant workers (2026-12-07).
- "Pale yellow" HSV rule for sunlit vests: the vest is near white (S ~20); the rule made orange vests ambiguous.
- "Depth supplies the shape" for lidar clusters that fail the shape test: only ~15 cases per bag, not worth it.
- Fixed torso box for colour: camera aim was about 1 degree off, so it missed yellow vests. Now the largest patch.
- Camera clicks in the label tool with a guessed distance: they caused most bad labels. Now refused.
- Shape-blind fixture memory (2026-12-11): dropped prato-curva surveyors standing near a van (-119 person-seconds).
- Re-joining a dropped confirmed track to a new nearby track (2026-12-11): Crosslab gave the walker's id to a 1.8 m
  reflective object beside the robot.
- No car-like test within 2 m of the robot (2026-12-11): the long cluster was person + wall; no general reason.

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
- **Ran on the robot once (Crosslab 2026-12-11, robot still)**: detections at 10 Hz, colour worked; no lock was
  requested, so no live following yet. Camera aim on the new stack, raw depth quality and closed-loop Nav2 are still
  unverified.
- A standing operator cannot lock on the new robot (top-truncated height in the zone); fix proposed, not applied.
- The Crosslab recorder dropped 8 % of lidar clouds: replays of that bag show a false "no input" at 73.7 s.
- Nav2 standalone: 6 plans touch inscribed cells in the strada replay (probably costmap timing, not proven); the
  follow task can end on a stale goal during holds (`follow_nav_starter` restarts it); MPPI may turn the long way
  round for a target almost straight behind.
- Ambient light differs a lot: the 2026-09 bags were in strong sun; colour thresholds may not fit the lab or
  among buildings.

## Labels (`eval/labels/`): Michele's work, never edit
- `prato-strada.csv` (backup: `prato-strada.original.csv`) and `prato-strada-2.csv` are Michele's. Their meta files
  have no classes; `people_eval.py` reports class "?" for them.
- `*.clean.csv` are our filtered copies. They leave out labels with no lidar object, so scores on them are optimistic.
- `clean_strada_labels.py` builds the first one. The second was built by a one-off command (no object at the spot, plus
  203.1, 208.0 and 209.5 s removed; class set to yellow).

## Commands
```
cd /home/elechim/operator_follow && source /opt/ros/jazzy/setup.bash && source /home/elechim/curb_test/install/setup.bash && colcon build && source install/setup.bash
colcon test && colcon test-result                                                            # 138 tests in all (2026-12-11)
./build/reflective_cluster_detector/test_detector; ./build/hivis_color_detector/test_color   # 19, 8 tests (+ test_color_input 4)
./build/operator_tracker/test_tracker; ./build/operator_tracker/test_people                  # 34, 17 tests
./build/follow_goal_updater/test_follow_goal                                                 # 31 tests (build with curb_test/install sourced for corridor goals)
./build/depth_person_detector/test_depth_person                                              # 18 tests
cd eval && python3 -m pytest -q test                                                         # 12 tests
./run_demo.sh 1|2|3 [rviz=true] [rate]           # RViz replay (ROS domain 62)
./run_detector.sh <bag_dir> out/depth/<name> 1.0 64   # lidar + colour + front/back depth (one domain per parallel run; ~bag length)
python3 tracker_input.py <bag_dir> out/depth/<name>/candidates out/depth/<name>/in_front_back.txt [--depth=front,back|none] [--depth-any] [--drop-lidar=t0,t1]
python3 people_eval.py <in.txt> out/labels/<name>_cache.npz [labels.csv ...] [--sheet out.jpg]
python3 m2_eval.py <in.txt> <cache.npz> <labels.csv> <id> <t_lock> [zone_x_min=..]
python3 mission.py prato-strada out/depth/prato-strada/in_front_back.txt out/mission/strada "48:12,16,-1.9,1.1" "104:12,16,-0.7,2.3" "184:5,8,2,5" "245:-3,-1,1,3"
python3 mission.py prato-strada out/depth/prato-strada/in_front_back.txt out/m4/strada <the 4 strada locks above>   # -> out/m4/strada.states
R=/home/elechim/curb_test/runs/elevation_20261207_115647_strada_paint      # curb_test's current reference run (older: ..._104118_strada_curb10)
python3 m4_eval.py $R prato-strada out/depth/prato-strada/in_front_back.txt out/m4/strada.states out/m4/strada_goals   # switch_t=172 default
./m4_nav2.sh prato-strada out/depth/prato-strada/in_front_back.txt out/m4/strada.states out/m4_nav2/strada; python3 m4_nav2_eval.py out/m4_nav2/strada   # ~5 min, domain 63
python3 m4_sim.py  $R prato-strada out/depth/prato-strada/in_front_back.txt out/m4/strada.states out/m4/strada_sim
python3 make_video.py out/video/operator_follow_mission.mp4                   # ~105 s, piper voice en_US-lessac
python3 make_mission_video.py out/video/operator_follow_strada_mission.mp4    # ~117 s
python3 make_nav2_video.py out/video/operator_follow_nav2_standalone.mp4     # ~85 s; needs out/m4_nav2/strada_video (m4_nav2.sh run)
./live_smoke.sh                                   # live.launch.py on a strada replay (domain 64): lock at 184 s, follows; out/live_smoke/
RAW_COLOR=1 ./replay_live.sh /home/elechim/curb_test/bags/crosslab-1130_2026-12-11_essential crosslab-1130_raw "1 55 111 125"   # new-stack replay, domain 64, ~2.5 min
python3 tracker_input.py /home/elechim/curb_test/bags/crosslab-1130_2026-12-11_essential out/replay_live/crosslab-1130_raw/out_bag out/depth/crosslab-1130/in_front_back.txt --odom=/glim_ros/odometry/local --imu=0,0
./people_all.sh <tag> [tracker_offline opts]       # people tracking on all 5 bags, same parameters -> out/people_all/<tag>/ (baseline/final from 2026-12-11)
python3 make_crosslab_video.py /home/elechim/curb_test/bags/crosslab-1130_2026-12-11_essential out/replay_live/crosslab-1130_raw/out_bag out/video/crosslab-1130.mp4 1.5
# live on the robot (jo-zotac integrates): ros2 launch operator_tracker live.launch.py [profile:=new_stack] [lidar_min_range:=1.3 if the flag is on]
python3 depth_review.py <bag_dir> <cand_bag> <out.jpg> [n] --cam=front|back; python3 rear_depth_survey.py <bag_dir> <out> t...
python3 lidar_blind.py <bag_dir> t1 t2 ...; python3 people_missed.py <in.txt> <cache.npz> <out.jpg>
```
Bags: `/home/elechim/curb_test/bags/` (`<name>_2026-09-24_essential`: prato-strada, prato-curva, prato-curva-1138, prato-curva-1219;
new stack: `crosslab-1130_2026-12-11_essential`, colour as JPEG `/compressed`, raw depth and infra).
curb_test runs with traversability + edges: `/home/elechim/curb_test/runs/elevation_20261207_*_paint*` (one per bag).
Detections with front/back depth: `eval/out/depth/{prato-strada,prato-curva,prato-curva-1138,prato-curva-1219,crosslab-1130}/` (older: `eval/out/m3/`, `eval/out/rear/`, `eval/out/m1/`).
Everything in `eval/out/` can be regenerated.

## Running jobs
None of ours at handoff (checked 2026-12-11). ROS domains 73-76 belong to the curb_test session: never run there.
Our replays use domain 62 (`run_demo.sh`), 63 (`m4_nav2.sh`), 64 (`live_smoke.sh`, `replay_live.sh`), the detectors one domain per parallel run (`run_detector.sh`).

## Git
Branch `main`, private remote https://github.com/mlisi1/operator_follow. `build/`, `install/`, `log/`, `eval/out/` are
not in git. Commit messages without a Co-Authored-By line (Michele's request).
