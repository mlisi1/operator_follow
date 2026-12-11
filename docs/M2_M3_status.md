# M2 tracker and M3 colour: status (2026-12-03; later findings appended below, up to 2026-12-07)

Neither milestone is finished. Bags only; nothing here sends motion commands.

## Built
- `operator_tracker`: `tracker.hpp` + `people.hpp` (no ROS), node, `tracker_offline`; 34 + 14 tests (2026-12-07).
  Robot motion from GLIM.
- `hivis_color_detector`: largest vest-coloured patch near each candidate, 8 tests, median ~8 ms per scan.
  Camera aim correction measured on labels: front +1.2 deg, back +0.8 deg. `CandidateColors` message.
- Colour may replace tape on an existing lock for 15 s, and stops the robot if it contradicts the signature.
  It never starts or resumes a lock. Resuming needs tape.
- `eval/run_demo.sh 1|2|3`, `eval/m2_eval.py`, `eval/tracker_input.py`, `eval/m3_color_survey.py`.

## Colour on labelled candidates (strada; thresholds were chosen on the same labels)
| Person | Range | n | right | unknown | wrong |
|---|---|---|---|---|---|
| orange | < 10 m | 36 | 29 | 7 | 0 |
| orange | >= 10 m | 207 | 154 | 53 | 0 |
| yellow | < 10 m | 85 | 26 | 59 | 0 |
| yellow | >= 10 m | 22 | 15 | 7 | 0 |

## Tracking
- Strada vest: 16.8 s and 9.5 s. Strada blower: 21.7 s (median error 0.04 m).
- Curva 11:38: 29 s; curva 11:57: 6 s. Not labelled; checked on photos only.
- Follow time with and without colour is the same. Colour changed no outcome except the stop reason for the blower.
- Zones and request times were chosen for each bag. Not evidence about the default zone.
- Causes seen: strada 203.7 s no lidar cluster near the track; curva 11:57 51.5 s track stayed while the person
  moved out of the photo centre.
- Strada 92.5 s (blower), found 2026-12-07: the operator walked past the tracker's `max_range` (15 m; last match
  14.9 m at 92.2 s) while the remote-controlled robot stood still. The track then coasted and the person drifted
  away from it (the "cluster left the gate" seen before was a consequence). Same at 151.7 s (15.0 m). A following
  robot would keep the distance; on these bags it is a replay artefact. The LOST_HOLD reason now gives the
  last range and says "near max_range".

## Open
- Fused precision vs lidar alone (M3 criterion): not measurable until everyone is labelled.
- Two hi-vis people crossing on a real bag: not tested.
- Static reflector memory: off in these runs' tracker.

## Standing handshake on the new robot (2026-12-11, open)
The VLP16 top ring reaches 1.48-1.88 m above ground across the handshake zone (1.5-3 m), so a standing person there
is always "top truncated" and has no usable height: a still operator cannot pass the standing check and locks only
after moving 0.5 m. Proposed (needs Michele's OK): a truncated height >= 1.4 m counts as a lower bound.
`docs/crosslab_2026-12-11.md`.

## All hi-vis people (`people.hpp`, topic `/operator_tracker/people`)
- Separate from the operator lock. CONFIRMED = person shape + at least 3 scans with tape + vest colour or motion;
  dropped after 5 s without tape or colour. PROBABLE = orange without tape, or tape on something that never moved.
- Without the tape rule there were 215 confirmed tracks, mostly sunlit plants read as yellow. With it: 52.
  Checked on photos: 4 of the 52 false (van, bushes, gap beside a van, striped bag). Some real ones drift to a lamp
  post or the photographer. The 5 s rule came after that check.
- Re-check on photos (2026-12-07, `people_eval.py --sheet`, 55 tracks, 7 photos each; tiles outside the front
  camera cannot be checked): 3 false, all tape without colour on static objects at 13-17 m (curva 38-44 s van,
  106-120 s bushes, 93 s van edge). Their cluster centre wanders ~0.6 m as the robot approaches and the filter
  coasted on it, so the 0.6 m motion test passed. Fix: motion = mean of the first 5 observations vs mean of the
  latest 5 (observations only, no predictions). Now 52 tracks (strada 19, curva 20, curva 11:38 13), none of the 3;
  strada recall unchanged (352/380); a distant orange worker (curva #332) is confirmed 5 s earlier; others up to 1 s
  later. Small margin: the bush object reaches 0.58 m against 0.6 m. Regression tests use the real observations
  (`test/data/curva_*_tape.txt`). Tried and rejected: motion threshold growing with range (0.03 m/m) lost 3 real
  distant workers and delayed 2 by 6-7 s, and removed nothing more.
- Still seen on the photos: track ends drift onto a plain person or object for up to ~4 s (strada #8420 on the
  photographer 262-265 s, while the 5 s cue rule keeps it confirmed; strada 157 s and curva 68 s onto a car/van).
- Recall on strada labels (confirmed): 352 of 380. Orange 250/264, yellow 102/116. Optimistic: labels with no lidar
  object were removed beforehand, and the tape rule was chosen on these recordings.
- IDs change after longer gaps: the vest in the second strada file gets 4 ids in 80 s.
- Fixtures (`02b1c84`, 2026-12-11, `people.fixture_*`): a 0.5 m odom cell where taped clusters WITHOUT a person's
  shape, never on a confirmed track, are seen over >= 10 s in >= 10 scans. Tape on a shapeless cluster there is no
  evidence; person-shaped tape and colour always count. Fixes a confirmed ghost living on a fixture's tape (Crosslab
  track 112: 14 s -> 2.5 s) and fixtures shown as unsure. Shape is what generalises: Crosslab fixtures 2-7 %
  person-shaped, prato-curva surveyors standing a minute 94-99 %; a shape-blind version dropped those surveyors
  (-119 person-seconds) and was rejected. All bags (`eval/people_all.sh`): labelled recall and ids per label
  identical; strada loses one unsure track (a roadside bin with a reflector). Details: `docs/crosslab_2026-12-11.md`.
- Tried and dropped (2026-12-11): re-joining a dropped confirmed track to a new one nearby (gave a walker's id to a
  reflective object); skipping the car-like test near the robot (no general reason).
- `eval/people_missed.py`: orange patches in the photos with no track. A mix of real misses and plants, ground, flag.

## Lidar blind wedge (`eval/lidar_blind.py`)
- No returns in a wedge behind-left, around 150-157 deg in base_link (0 ahead, 90 left). Median width 21 deg (strada),
  9 (curva), 26 (curva 11:38). None elsewhere. Width changes over time.
- 41 of the 58 strada labels with no lidar object lie in or within 2 deg of it.
- Curva 11:38, 107-133 s: orange vests standing in it, no lidar returns.
- Cause: the flag and its pole (confirmed by Michele, 2026-12-04).
- Covered at up to 8 m by back-camera depth since 2026-12-04: see `depth_people_status.md`.

## First unseen bag: prato-curva-1219 (2026-12-07)
- Recording 2026-09-24 12:19, "Autonomous GPS waypoint mission with operators", 311 s. Stripped to
  `/home/elechim/curb_test/bags/prato-curva-1219_2026-09-24_essential` (curb_test topics + D456 depth/infra metadata).
- **No infrared images recorded** (only infra camera_info/metadata). D456 metadata: `frame_emitter_mode` 1 and laser
  power 150 on every frame read (also in the 11:57 recording): the emitter never alternated. The IR on/off cue still
  cannot be tested; new recordings need the alternating-emitter mode and the infra1 image topic.
- Pipeline run unchanged (no labels yet; checked on photos, `people_eval.py --sheet`): 23 confirmed tracks,
  886 person-seconds. Nearly all on real hi-vis workers (orange suits with leaf blowers, yellow vests, a group at
  169-175 s). One false: a plain-clothed photographer with a tripod at 6 m, 70-75 s (tape-only, moving). Track ends
  drift onto plain people again (175 s). Several orange suits get no colour class ("?"): backlit or far.
- Lidar blind wedge moves within the bag: 150-170 deg at 170/240 s, 125-155 deg at 300 s (flag swinging). The old
  back-depth sector (130-175) would have missed part of it; the whole-view sector covers it.
- **Labels (Michele, 2026-12-07)**, `eval/labels/prato-curva-1219.csv` (no classes in the meta file; from the
  photos: id 0 yellow-vest operator, id 1 orange suit with leaf blower, id 2 orange vest + shorts, id 3 orange
  vest + jeans). Recall of confirmed tracks: 0-6 m 139/141, 6-10 m 257/264, 10-15 m 146/168, 15-25 m 4/5;
  within 10 m 396/405 (98%), all 546/578 (94%). First numbers on data not used for tuning. The labels are not
  cleaned (no "clean" copy), so they are not optimistic in that way; the photographer was not labelled, so the
  false track on him is not counted.
- **Id switch found and fixed**: at 93.8 s the confirmed orange-vest worker (id 2) went 5 s without tape or
  colour; his track had been pulled onto the yellow-vest operator walking past, lost confirmation, kept its id and
  re-confirmed on the operator (label 0: tracks 23 -> 1300, the worker's id). Keeping the colour memory did not help
  (the operator's sunlit vest has no colour, so colourless observations still dragged the track). Fix: a track that
  loses confirmation gets a new id. Label 0 now: 23 -> 3222 (new id after the 76-105 s gap, no switch). Recall and
  person-seconds unchanged on all four bags; the old three bags change only in id numbers.
- Open, for Michele: label 1 at 153.1 and 161.5 s and label 2 at 58.6 s look like other people on the photos
  (orange vest + jeans = id 3?). With them, track 3477 appears on labels 1 (153 s) and 2 (161 s) and track 1338 on
  labels 2 (58.6 s) and 3 (70-75 s); likely label ids, possibly a real switch at 153-161 s.
- **Not the use case (Michele, 2026-12-07):** in these bags the robot drove autonomously and the yellow-vest person
  behind it is the *safety technician*. In real use the robot follows an operator walking in front of it, with a
  technician likely behind. The lock below, on the technician, is a stress test of the tracker only.
- **Operator lock on curva-1219** (`m2_eval.py ... 0 20.0 zone_x_min=-5.5 zone_x_max=-4.0 zone_y_min=-1 zone_y_max=1`;
  the operator stays behind the robot all bag, so a rear zone). A request at 1.0 s timed out: he stood still and
  the handshake needs 0.5 m of motion. Request at 20 s: lock 28.1 s, FOLLOWING 37.7 s, short stop 58.7-59.8 s
  ("another person hidden"), stop at 69.4 s "two candidates in the gate" (the orange-vest worker is beside him:
  correct), lock dropped 79.5 s. Error vs labels: median 0.05 m, p95 0.19 m. Two labelled instants > 1 m
  (35.6 s 1.2 m, 37.1 s 1.3 m). First read as "track on a road-sign pole" from the photo crops, but **wrong**:
  the label positions at 35.56-37.07 s have no lidar points at all (0 within 0.4 m), while the track's positions
  have 27-54 points and agree with the labels before (35.06 s) and after (37.58 s). Photo/lidar mismatch in the
  labels (Michele: labels are approximate), not a tracker error. No id switch of the lock. Static-reflector memory is off in these runs.

## Resume rules for the real use case (2026-12-07)
- **Front only** (`resume.min_x` 0 m): after AMBIGUOUS / LOST_HOLD the lock resumes only on a candidate ahead of the
  robot. The operator walks in front; a hi-vis person behind (safety technician) needs a new handshake. Effect on the
  bags: strada mission (operators ahead) unchanged; the locks on people *behind* the robot (curva 11:38 mission,
  curva-1219 technician) no longer resume (11:38: FOLLOWING 35.0 -> 28.4 s; 1219: 37.7 -> 28.2 s). Intended.
- **Colour separates two taped people** (`resume.by_color`): two+ taped people near the last position used to mean
  "new handshake" for good. Now the lock resumes on the one clearly in the operator's colour (4:1 majority, 5+
  colour samples) when every other taped person there is clearly another colour, after the usual separation and
  1 s. Same colour, or still colourless after `resume.color_mature_hits` (20) scans: handshake, as before. Tests
  cover crossing with different / same / unknown colours. **Not shown on real data**: in curva-1219 69-80 s the two
  stay within 0.8 m and their tracks split and mix colours (16 yellow / 12 orange on one track): it correctly does
  not resume, and gains nothing there. Needs a real crossing recording.
- Offline: `tracker_offline resume_min_x=.. resume_by_color=0|1`; `mission.py`/`m2_eval.py` take
  `TRACKER_OFFLINE=<binary>` to compare builds.
- **Static reflectors in the tracker** (`static_reflector.age` 5 s, `.move` 0.5 m): a taped track that has not moved
  since it appeared (sign, delineator post, plate) never resumes the lock and is not a rival in the gate. Done in
  the tracker's GLIM frame; the detector's `static_seconds` (EKF TF, wrong heading in these bags) is still not used.
  Tests: post beside a lost operator never takes the lock; walking past a taped post does not stop. No change on
  the three missions (no such event in them). Limit: `max_move` uses filtered positions, so a far sign whose centre
  wanders > 0.5 m is not flagged (same behaviour as before the rule).
- **Standing handshake** (`lock.still_ok`, height 1.4-2.1 m): a candidate that never moved may lock if it has tape,
  a clear vest colour (4:1, 5+ samples) and a person's height (top and bottom seen). Posts (no colour) and orange
  barriers (~1 m) are still refused (tests). curva-1219, technician standing still, request at 1.0 s: before, timed
  out; now locked at 3.0 s (the 2 s minimum), error median 0.02 m. Strada mission unchanged.
- **Track-end drift, tried and rejected (2026-12-07).** `tracker_offline people` now prints `since_cue` (seconds
  since the last tape or colour).
  - Measured on labels: within 10 m, labelled workers went at most 1.7 s without a cue while seen. Beyond 10 m they
    went up to 4.9 s.
  - Rule tried: unconfirm (new id) after 25 consecutive observations within 10 m with neither tape nor colour.
  - Recall did not change on any bag. Two drift tracks got shorter: the curva-1219 photographer (74.7 -> 72.2 s)
    and the worker track pulled onto the operator (96.5 -> 94.0 s). Strada 262 s was not reached.
  - It also split two real orange workers who stood still without visible tape for 4.4 s at 8.3 m (curva-1219
    139 s; tape before and after at the same spot) and at about 9 m (curva 11:38, 113 s).
  - Counting observed scans cannot tell a still worker who turned away from a drift, so the rule was reverted.
    Splitting real people is worse than 2.5 s of drift on the people display, which never chooses whom to follow.
- **Drift as displacement from the last cue position: measured, not built (2026-12-07).**
  - Labelled workers seen without a cue within 10 m stay within 0.34 m of where their last cue was seen. This is a
    small sample: 30 observations.
  - A 1.5 m threshold would trim the strada 262 s photographer drift by about 2 s. It misses both curva-1219 drifts
    (photographer 70-75 s, worker->operator 93-96 s).
  - It would also hit two unlabelled curva tracks (track 1 at 8-11 s, track 2535 at 87 s) that could be real
    people walking.
  - Too little gain for the risk on this data. Worth revisiting with more labelled bags.
