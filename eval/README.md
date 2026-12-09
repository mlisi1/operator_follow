# eval/ — offline analysis (Python, rosbag2_py; `source /opt/ros/jazzy/setup.bash` first)

| Script | Purpose |
|---|---|
| `bagio.py` | Bag reader, PointCloud2 → numpy, `local_ground_height()` |
| `contact_sheet.py <bag> <out.png> [step]` | Front\|back RGB grid every `step` s, for finding operator segments by eye |
| `snapshot.py <bag> <out_dir> t...` | Top-down VLP16 (reflective points red) plus both RGB images at the given times |
| `m0_reflector_survey.py <bag> <out>` | Per-scan retroreflective blobs placed in odom |
| `m0_tracks.py <blobs.npz>` | Nearest-neighbour linking of the blobs into tracks; static vs moving |
| `m0_lidar_color.py <bag> <out> [--overlay t...]` | Lidar → RGB projection; intensity on hi-vis pixels; overlay images |
| `m0_person_reflect.py <bag> <out>` + `m0_person_stats.py <npz...>` | Reflective returns on person-sized clusters by range |
| `label_cache.py <bag> <cache.npz>` | Extract 2 Hz labelling frames: non-ground lidar in base_link, robot pose (GLIM by default, see below), RGB thumbnails |
| `label_tool.py <cache.npz> <labels.csv> [--candidates <bag>]` | Labelling GUI with tracking assist; keys in the script docstring and on screen (`h`) |
| `label_assist.py` | Snap targets, prediction, image picking for the tool (unit-tested) |
| `labels.py` | Label storage; interpolation in the pose frame (never across a "not visible" mark or a gap > 1.5 s) |
| `camgeom.py` | Camera extrinsics (with the curb_test pitch corrections) and the projection |

| `label_review.py`, `clean_strada_labels.py` | Check labels on photos; build the cleaned copy |
| `run_detector.sh`, `m1_eval.py` | Replay and record detections; score M1 |
| `tracker_input.py`, `m2_eval.py` | Export for the offline tracker; compare the operator track with labels |
| `m3_color_survey.py` | Vest colour on labelled people vs other objects |
| `people_eval.py`, `people_missed.py` | All hi-vis people vs labels; orange clothing without a track |
| `lidar_blind.py` | Directions with no lidar returns |
| `rear_depth_survey.py <bag> <out> t...` | Back depth in the blind wedge vs lidar; overlay images |
| `mission.py <bag> <in.txt> <out_prefix> t:x0,x1,y0,y1 ...` | Whole-bag replay with manual lock requests (own zone each) |
| `m4_eval.py <run_dir> <bag> <in.txt> <mission.states> <out_prefix>` | M4: follow goal per traversability grid of a curb_test run (standoff, lethal/unknown cells, corridor offset) |
| `m4_sim.py <run_dir> <bag> <in.txt> <mission.states> <out_prefix>` | M4: closed-loop simulated robot following the recorded operator (goal + gate, pure-pursuit stand-in for Nav2) |
| `m4_nav2.sh <bag> <in.txt> <mission.states> <out_dir> [offset] [duration] [domain=63]` | M4 standalone mode inside Nav2 on a replay (`m4_nav2_driver.py` plays the mission and records); then `m4_nav2_eval.py <out_dir>` |
| `make_mission_video.py <out.mp4> [speed]` | Narrated video of the strada mission: 2 operators, 4 manual handshakes |
| `make_video.py <out.mp4>` | Narrated video: how it works, blind wedge, a full tracking mission (curva 11:38), summary |
| `depth_review.py <bag> <cand_bag> <out.jpg> [n] [--cam=front]` | Depth person candidates on that camera's photos |
| `run_demo.sh 1\|2\|3` | RViz demos |

Tests: `python3 -m pytest -q test`.

### Labelling (human step)
```
source /opt/ros/jazzy/setup.bash; cd eval
python3 label_tool.py out/labels/prato-strada_cache.npz labels/prato-strada.csv
# optional, shows detector operator candidates as green squares (source ../install/setup.bash first):
#   --candidates out/m1/strada/candidates
```
Workflow for one person:
1. Press `0`–`9` to pick an id (0 = the operator you follow), then `c` for its class (yellow /
   orange / plain).
2. Click the person once, in the top-down view or directly on them in a camera image.
3. Press `A`. The tool follows them frame by frame and stops when unsure:
   - nothing near the predicted position;
   - two objects close together (crossing or side by side: it never guesses there);
   - only an object without tape near the prediction.
   It skips up to 2 unsure frames when a confident one follows; interpolation fills those.
4. At a stop, do one of these and press `A` again:
   - click the person;
   - press `a` if the grey bar is already on them;
   - press `x` if they are hidden.
5. Use `u` to undo (a whole `A` run counts as one step) and `d` to delete the label here.

Camera clicks are refused where the lidar shows no person-sized object (the distance would be a guess).

How to read the screen:
- **Timeline (bottom):** labelled frames, frames marked hidden, and frames covered by
  interpolation, per id. Click it to jump to a time.
- **`f` (follow):** keeps the view centred on the current id.
- **Label everyone in range** (all hi-vis people, and plain-clothed people near the operator),
  not only the operator: precision is measured against them.

**Pose source.** The caches use GLIM lidar odometry by default (`--pose_source glim`). In strada
the EKF `odom` heading is wrong for long stretches: at 190–200 s the robot appears to reverse
while it drives forward at 1.5 m/s. That breaks prediction and interpolation. The pose source
is stored in the cache and in the label file's meta, and the tool warns on a mismatch.

Results: `../docs/`; start at `../HANDOFF.md`. Outputs go to `out/` (regenerable, large).
