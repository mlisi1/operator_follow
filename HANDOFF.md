# HANDOFF (2026-12-04)

Start here. Rules are in `CLAUDE.md`: no machine learning, bags only, never command the robot, stop when unsure.

## Where we are

| Milestone | State | Details |
|---|---|---|
| M0 bag survey | done, with corrections | `docs/M0_bag_survey.md` |
| M1 lidar detector | built; target (90% within 10 m) **not proven** | `docs/M1_status.md` |
| M2 operator tracker | built; works on parts of all 3 bags; **not finished** | `docs/M2_M3_status.md` |
| M3 vest colour | built; precision gain **not measured**; did not lengthen following | `docs/M2_M3_status.md` |
| Track every hi-vis person (Michele's request) | first version works; **not everyone yet** | `docs/M2_M3_status.md` |
| People from D456 depth (back: blind wedge; front: redundancy) | built; back keeps the wedge worker in curva 11:38 confirmed 14 s longer; front helps only when the lidar fails | `docs/depth_people_status.md` |
| M4 Nav2 goals | not started | |

## Next session

1. Depth people, front + back (done 2026-12-04, `docs/depth_people_status.md`), with two fixes: depth-only people
   need vest colour; no goal while the operator is unseen. Open: sunlit yellow vests look white to the front camera;
   not measured on an operator lock walking through the wedge; live `depth_format: raw` untested; strada 203.1 and
   209.5 s >1 m errors: on the photos the track is on the yellow vest and the label is on the photographer next to
   him (label issue, for Michele to confirm; labels not edited). 257.0 s: same person, 1.1 m apart along the line of sight. New bags with infrared topics are coming from Michele:
   then test the IR cue.
   Video: `python3 eval/make_video.py eval/out/video/operator_follow_mission.mp4` (~105 s, narrated with piper; full
   mission in curva 11:38, 50-103 s: handshake, 30 s following, hold, resume, stop).
   Second video: `python3 eval/make_mission_video.py eval/out/video/operator_follow_strada_mission.mp4` (~117 s): the
   whole strada bag at 2.75x as a mission with 4 manual handshakes (48, 104 s orange suit; 184, 245 s yellow vest), built
   with `eval/mission.py` (lock requests with their own zone). 109 s following; error vs labels median 0.04 m.
   Ask Michele whether the flag was moved or new bags exist. If so, re-run `lidar_blind.py` and adjust `az_min/az_max`.
2. Re-check the 54 confirmed tracks on photos (`people_eval.py --sheet`). The 5 s rule was added after the last check.
3. Look at the people markers in RViz (`run_demo.sh 3`; the rear node is now in the demo launch). They have never
   been seen there.
4. Move `PeopleParams` into `config/operator_tracker.yaml`. They are fixed in `people.hpp`; CLAUDE.md wants parameters.
5. Reduce changing numbers, drift onto lamp posts or the photographer, and misses of distant or hidden workers.
6. Find why the leaf blower's lidar position left the track at strada 92.5 s.
7. Labels needed from Michele: 20-30 s with everyone labelled, best from curva. Needed for false alarms and M1-M3.
8. Then M4.

## Open questions for Michele
- Was the flag moved, and are there new recordings? (Flag/pole confirmed as the blind-wedge cause on 2026-12-04.)
- May the robot restart on shape + vest colour without tape? Today: no. I suggested keeping no. Not answered.
- Is Nav2 the place to combine with curb_test? That is our reading. Michele only said to combine both.

## Decisions and why
- Robot motion comes from GLIM, not the EKF: the EKF heading is wrong in strada.
- Colour never starts or resumes the operator lock. It can replace tape for 15 s, and a wrong colour stops the robot.
- Two people with tape near the lost operator: no automatic restart.
- "Confirmed" people need tape. Colour alone took plants for yellow vests (215 tracks, then 52).
- People tracking is separate from the operator lock and never chooses who to follow.
- Depth (front and back) has no tape: it can only keep an existing track alive (via colour), never confirm, lock or
  resume. Depth candidates within 0.8 m of a lidar candidate are dropped, so one person never gives two observations.
- Orange vs yellow is not a priority now (Michele, 2026-12-04); colour safety rules stay as they are.
- Depth-only people need vest colour: plain depth shapes (fences, vans) caused false stops; a plain person seen only
  by depth is the accepted cost.
- No operator pose / goal after 0.3 s without an observation; the prediction slows down (no chasing a prediction).

## Tried and rejected
- "Pale yellow" HSV rule for sunlit vests: the vest is near white (S ~20); the rule made orange vests ambiguous.
- Fixed torso box for colour: camera aim was about 1 degree off, so it missed yellow vests. Now the largest patch.
- Camera clicks in the label tool with a guessed distance: they caused most bad labels. Now refused.

## Known problems
- Static-reflector memory uses the EKF and is off in the demos. Sign rejection is untested on bags.
- No real recording tested with two hi-vis people crossing.
- The default handshake square (1.5-3 m ahead) was tried once on a bag and failed; nobody stood there.
- The M0 scripts' image projection still has the fold bug (`camgeom.py` is fixed). M0 colour statistics are suspect.
- `m1_eval.py` precision is valid only where everyone is labelled.

## Labels (`eval/labels/`): Michele's work, never edit
- `prato-strada.csv` (backup: `prato-strada.original.csv`) and `prato-strada-2.csv` are Michele's.
- `*.clean.csv` are our filtered copies. They leave out labels with no lidar object, so scores on them are optimistic.
- `clean_strada_labels.py` builds the first one. The second was built by a one-off command (no object at the spot, plus
  203.1, 208.0 and 209.5 s removed; class set to yellow).

## Commands
```
cd /home/elechim/operator_follow && source /opt/ros/jazzy/setup.bash && colcon build && source install/setup.bash
./build/reflective_cluster_detector/test_detector; ./build/hivis_color_detector/test_color
./build/operator_tracker/test_tracker; ./build/operator_tracker/test_people      # 19, 8, 21, 10 tests
./build/depth_person_detector/test_depth_person                                  # 17 tests
cd eval && python3 -m pytest -q test                                             # 12 tests
./run_demo.sh 1|2|3 [rviz=true] [rate]        # RViz replay (ROS domain 62)
./run_detector.sh <bag> out/depth/<name> 1.0 64  # record detections + colours + front/back depth (one domain per parallel run)
python3 tracker_input.py <bag> out/depth/<name>/candidates out/depth/<name>/in.txt [--depth=front,back|none] [--drop-lidar=t0,t1]
python3 m2_eval.py <in.txt> <cache.npz> <labels.csv> <id> <t_lock> [zone_x_min=..]
python3 people_eval.py <in.txt> <cache.npz> [labels.csv ...] [--sheet out.jpg]
python3 people_missed.py <in.txt> <cache.npz> <out.jpg>
python3 lidar_blind.py <bag> t1 t2 ...
python3 rear_depth_survey.py <bag> <out> t1 t2 ...; python3 depth_review.py <bag> <cand_bag> <out.jpg> --cam=front|back
```
Bags: `/home/elechim/curb_test/bags/`. Recorded detections with front/back depth: `eval/out/depth/{prato-strada,prato-curva,prato-curva-1138}/` (older: `eval/out/m3/`, `eval/out/rear/`).
Candidates without colour from before are in `eval/out/m1/`. Everything in `eval/out/` can be regenerated.

## Running jobs
None of ours at handoff. Replays on ROS domain 73 belong to the curb_test session: leave them alone.

## Git
Git repository since 2026-12-04 (branch `main`), pushed to the private repo https://github.com/mlisi1/operator_follow. `build/`, `install/`, `log/` and `eval/out/` are not in git.
Commit messages without a Co-Authored-By line (Michele's request).
