# HANDOFF (2026-12-09)

Start here. Rules are in `CLAUDE.md`: no machine learning, bags only, never command the robot, stop when unsure.

## Where we are

| Milestone | State | Details |
|---|---|---|
| M0 bag survey | done, with corrections | `docs/M0_bag_survey.md` |
| M1 lidar detector | built; target (90% within 10 m) **not proven** | `docs/M1_status.md` |
| M2 operator tracker | built; works on parts of all 4 bags (curva-1219 unseen: no operator switch); **not finished** | `docs/M2_M3_status.md` |
| M3 vest colour | built; precision gain **not measured**; IR cue waits for new bags | `docs/M2_M3_status.md` |
| Track every hi-vis person (Michele's request) | works; **not everyone yet** | `docs/M2_M3_status.md` |
| People from D456 depth (back: blind wedge; front: redundancy) | built; back keeps the wedge worker in curva 11:38 confirmed 14 s longer; front helps only when the lidar fails | `docs/depth_people_status.md` |
| Videos | 2 narrated videos (curva 11:38 mission; whole strada mission) | `eval/make_video.py`, `eval/make_mission_video.py` |
| M4 Nav2 goals | two modes (standalone default, corridor). Standalone run inside Nav2 on the whole strada replay: gate 0 violations; 6 plans on inscribed cells not explained yet. Corridor: offline check + simulation pass; balanced mode is built higher up with curb_test | `docs/M4_status.md` |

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

## Done on 2026-12-09
- Michele answered the open questions:
  - Two modes. **Standalone**: follow the operator at a safe distance with our own obstacle avoidance.
    **Balanced** with curb_test.
  - The two packages stay **separate nodes**. The balance is made at a higher level; the sessions only coordinate
    the interfaces.
  - Reference side: same as curb_test (curb_test owns it).
  - Zone rule for several people: right as it is.
  - Footpath on 11:57: curb_test's problem.
  - No new recordings yet.
- `follow_goal_updater` `mode: standalone` (default: straight-line goal, edges ignored) or `corridor` (as before).
  Corridor mode follows curb_test's canonical side topic `/road_edge/reference_side`. 31 gtests. Goals stay 1 m inside the costmap.
- Depth nodes: optional obstacle cloud (`obstacles.enabled`) for Nav2's obstacle layer.
- Standalone Nav2 replay: `eval/m4_nav2.sh` + `m4_nav2_driver.py` + `m4_nav2_eval.py`, domain 63. Results are in
  `docs/M4_status.md`.
- `m4_eval.py` sends its inputs at full precision. A 0.1 mm rounding had hidden one artefact violation; both
  curb_test runs: 0 violations.
- curb_test proposed an `edge_guard` node (last check before the base, after our gate). We agreed on the order and
  asked for one Twist type for the whole chain and a machine-readable status. Their answer is still pending.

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
1. **Standalone Nav2 replay, open points** (`docs/M4_status.md`):
   - check the 6 plans on inscribed cells against the costmap of their own time (record its stamp per plan);
   - who cancels or ends the Nav2 follow task on a hold (now it aborts on the stale goal, gate at zero). Decide
     with curb_test / the higher level.
2. **curb_test `edge_guard`** (interface agreed, see "Decisions"; their package `road_edge_guard`, not pushed yet):
   when it is pushed, make the goal updater hold on GuardStatus STALE/LETHAL and cap our speed by
   `/edge_guard/speed_limit`. Read their numbers for the guard on our strada mission (asked). Do not build the
   balanced mode ourselves: it is the higher level's job.
3. **New-stack bags on KINGSTON** (`/media/elechim/KINGSTON`, read-only; from jo-zotac-94, 2026-12-09; no hi-vis operator
   known). Wait for jo-zotac-94's "done" (benchmarks running). Read them in place (stored zips: a seekable reader like
   jo's `zipslice.py`, copy in our scratchpad); never copy or strip them.
   - Does the D456 emitter alternate in infra1 (the IR cue blocker)?
   - VLP-16 intensity in calibrated mode on the new stack.
   - `new_stack_bags/20261130_135037_new_stack_val_local` 72-81 s: a real object (person?) stopped Nav2. Look at
     it with our detectors.
4. **When bags with infrared images arrive** (alternating emitter + infra1 image topic):
   - First, M0-style checks. Then the whole pipeline. Then the IR emitter on/off cue (M3).
   - To strip a new bag:
     - ask the curb_test session which topics they need;
     - run curb_test's `tools/filter_bag.py` with `essential_topics.txt` plus our metadata topics (list in
       `bags/prato-curva-1219_2026-09-24_essential.topics.txt`);
     - `ros2 bag reindex`, check the message counts, then delete the zip (Michele's rule).
   - If they show the real use case (operator in front), run the M4 checks and the Nav2 replay on them too.
5. Optional: a mission on prato-curva-1219 (locks on workers in front) for the M4 checks and the Nav2 replay.
6. Track-end drift onto plain people (strada 262 s, curva-1219 70-75 s photographer, 93-96 s). Two rules were
   rejected; revisit only with more labelled bags.
7. Michele: look at the people markers in RViz (`eval/run_demo.sh 3`).

## Open questions for Michele
- Video: the existing two stay valid. A new one of the Nav2 replay would be open loop (commands shown, robot as
  recorded): make it only if Michele wants it for the integration talk; otherwise wait for a real-scenario bag.
- **curva-1219 labels:** id 1 at 153.1/161.5 s and id 2 at 58.6 s look like other people (orange vest + jeans =
  id 3?). Vest classes for the 4 ids (the meta file has none). Never edit labels ourselves.
- Recordings: IR bags (alternating emitter + infra1 images). A real-scenario recording: operator in front,
  technician behind, crossings, handshake.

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
- M4 follows forward only: the operator behind the robot means hold, never turn around. The gate is the last word:
  zero unless FOLLOWING with a fresh pose; never closer than the standoff.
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
cd /home/elechim/operator_follow && source /opt/ros/jazzy/setup.bash && source /home/elechim/curb_test/install/setup.bash && colcon build && source install/setup.bash
colcon test && colcon test-result                                                            # 130 C++ tests in all
./build/reflective_cluster_detector/test_detector; ./build/hivis_color_detector/test_color   # 19, 8 tests
./build/operator_tracker/test_tracker; ./build/operator_tracker/test_people                  # 34, 14 tests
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
python3 depth_review.py <bag_dir> <cand_bag> <out.jpg> [n] --cam=front|back; python3 rear_depth_survey.py <bag_dir> <out> t...
python3 lidar_blind.py <bag_dir> t1 t2 ...; python3 people_missed.py <in.txt> <cache.npz> <out.jpg>
```
Bags: `/home/elechim/curb_test/bags/` (`<name>_2026-09-24_essential`: prato-strada, prato-curva, prato-curva-1138, prato-curva-1219).
curb_test runs with traversability + edges: `/home/elechim/curb_test/runs/elevation_20261207_*_paint*` (one per bag).
Detections with front/back depth: `eval/out/depth/{prato-strada,prato-curva,prato-curva-1138,prato-curva-1219}/` (older: `eval/out/m3/`, `eval/out/rear/`, `eval/out/m1/`).
Everything in `eval/out/` can be regenerated.

## Running jobs
None of ours at handoff (checked 2026-12-09). ROS domains 73-76 belong to the curb_test session: never run there.
Our replays use domain 62 (`run_demo.sh`), 63 (`m4_nav2.sh`), the detectors one domain per parallel run (`run_detector.sh`).

## Git
Branch `main`, private remote https://github.com/mlisi1/operator_follow. `build/`, `install/`, `log/`, `eval/out/` are
not in git. Commit messages without a Co-Authored-By line (Michele's request).
