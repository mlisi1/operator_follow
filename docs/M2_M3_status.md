# M2 tracker and M3 colour: status (2026-12-03)

Neither milestone is finished. Bags only; nothing here sends motion commands.

## Built
- `operator_tracker`: `tracker.hpp` (no ROS), node, `tracker_offline`, 20 tests. Robot motion from GLIM.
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
- Causes seen: strada 203.7 s no lidar cluster near the track; strada 92.5 s the cluster left the gate (0.2 to
  0.9 m), cause not established; curva 11:57 51.5 s track stayed while the person moved out of the photo centre.

## Open
- Fused precision vs lidar alone (M3 criterion): not measurable until everyone is labelled.
- Two hi-vis people crossing on a real bag: not tested.
- Static reflector memory: off in these runs' tracker.

## All hi-vis people (`people.hpp`, topic `/operator_tracker/people`)
- Separate from the operator lock. CONFIRMED = person shape + at least 3 scans with tape + vest colour or motion;
  dropped after 5 s without tape or colour. PROBABLE = orange without tape, or tape on something that never moved.
- Without the tape rule there were 215 confirmed tracks, mostly sunlit plants read as yellow. With it: 52.
  Checked on photos: 4 of the 52 false (van, bushes, gap beside a van, striped bag). Some real ones drift to a lamp
  post or the photographer. The 5 s rule came after that check; the 54 tracks it gives were not re-checked.
- Recall on strada labels (confirmed): 352 of 380. Orange 250/264, yellow 102/116. Optimistic: labels with no lidar
  object were removed beforehand, and the tape rule was chosen on these recordings.
- IDs change after longer gaps: the vest in the second strada file gets 4 ids in 80 s.
- `eval/people_missed.py`: orange patches in the photos with no track. A mix of real misses and plants, ground, flag.

## Lidar blind wedge (`eval/lidar_blind.py`)
- No returns in a wedge behind-left, around 150-157 deg in base_link (0 ahead, 90 left). Median width 21 deg (strada),
  9 (curva), 26 (curva 11:38). None elsewhere. Width changes over time.
- 41 of the 58 strada labels with no lidar object lie in or within 2 deg of it.
- Curva 11:38, 107-133 s: orange vests standing in it, no lidar returns.
- Cause: the flag and its pole (confirmed by Michele, 2026-12-04).
- Covered at up to 8 m by back-camera depth since 2026-12-04: see `depth_people_status.md`.
