# CLAUDE.md — operator_follow

Package-level context. The root CLAUDE.md (road-edge navigation) still applies:
the hardware, the no-ML rule, never commanding the real robot, Nav2 layers, and
bag-based testing.

## Goal

Detect operators by their **high-visibility clothing**, then track the chosen
operator and follow them. The clothing is:
- jackets or full-body suits,
- fluorescent yellow or orange,
- with retroreflective stripes.

Following must stay subordinate to the road-edge costmaps. The robot keeps its
edge offset and never enters lethal cells, even if the operator walks onto the
sidewalk or grass.

## Hard constraints

- **No machine learning.** No person detectors, no neural networks, no learned
  re-identification. Use only geometry, thresholds, clustering, Kalman
  filtering, and hand-crafted signatures.
- **No new hardware.** Use only the VLP16, the front and rear D456, and the
  IMU/GNSS. No UWB, beacons, or tags.
- **Never command the real robot.** Develop and test on bags only.
- **Fail safe.** If identity is ambiguous or the track is lost, stop and wait;
  never guess. A wrong lock-on, such as following a stranger in a hi-vis vest,
  is worse than stopping.

## Sensors and cues (in order of reliability)

### 1. VLP16 reflectivity (primary)

- In calibrated mode, VLP16 reflectivity is **0–100 for diffuse surfaces** and
  **101–255 for retroreflectors**. Hi-vis tape lands in the high range.
- **M0 must verify** that the driver publishes the intensity field and that the
  calibrated mode is active, by checking value distributions in the bags.
- Pipeline:
  1. Remove the ground.
  2. Cluster the non-ground points (Euclidean clustering).
  3. Within each cluster, find the high-reflectivity points.
  4. Score the cluster as an operator candidate. Plausible values:
     - cluster height 1.4–2.1 m, width 0.3–0.8 m, standing on the ground;
     - reflective points forming **horizontal bands** at plausible body
       heights (chest/waist bands, plus arm/leg bands for suits);
     - reflective points making up only a small fraction of the cluster
       (a person is mostly diffuse; a sign is mostly reflective).
- Keep all thresholds as parameters. Distance affects how many rings hit the
  person, so the band checks must degrade gracefully with range.

### 2. D456 infrared with emitter on/off (secondary, short range)

- Enable the D4xx alternating-emitter mode. In the "emitter on" frames,
  retroreflectors flare strongly. Subtracting the "off" frame isolates them.
- Use the aligned depth to place blobs in 3D. Each blob should then match a
  lidar candidate.
- The front camera covers the area ahead; the rear camera covers an operator
  walking behind or beside the rear.
- **Check first** whether depth quality on alternating frames remains
  acceptable for the road-edge pipeline. If it doesn't, restrict this mode to
  one camera or make it configurable. Do not degrade road perception.

### 3. RGB hi-vis color (supporting)

- Fluorescent yellow-green and orange have very high saturation and a specific
  hue range. Threshold in HSV, require high chroma, and reject small blobs.
- Color is lighting-dependent (dusk, night, low sun), so it raises or lowers
  confidence but **never creates a candidate on its own**.
- Record which color class each operator wears (yellow vs. orange); it is part
  of the identity signature.

### Fusion

- Each candidate gets a combined score. Lidar is required beyond camera range.
  Within camera range, at least two cues must agree.
- Reject **static** reflective clusters: road signs, delineator posts, and
  parked-car plates stay fixed in the odom frame over several seconds, while a
  person moves. Keep a short-term static-reflector memory.
- Reject car-shaped clusters (too wide or too long, or with the reflective
  part low and small, like license plates and tail reflectors).

## Identity: who to follow

There are no tags, so identity comes from a handshake plus continuity plus a
signature.

1. **Lock-on handshake.**
   - The operator stands in a defined zone, for example 1.5–3 m in front of the
     robot, for N seconds.
   - Lock-on happens only if exactly one candidate is in the zone.
   - The trigger comes from a service or topic; it is never automatic.
2. **Signature, recorded at lock-on.**
   - Color class.
   - Band pattern: count and heights of reflective bands, and jacket vs. suit.
   - Person height and cluster width.
   - Signatures are coarse. They are for **rejecting** wrong matches, not for
     proving identity.
3. **Tracking.**
   - Constant-velocity Kalman filter in the odom frame, with gated data
     association against the predicted position.
4. **Ambiguity.**
   - If two or more candidates fall inside the association gate, or the best
     match conflicts with the signature, enter `AMBIGUOUS`: stop and hold.
   - Resume only when one candidate clearly separates and matches the
     signature, or on a new handshake.
5. **Lost track.**
   - After a short timeout (a parameter, about 1–2 s), stop.
   - After a longer timeout, drop the lock; a new handshake is required.

## State machine

`IDLE → LOCKING → FOLLOWING ⇄ AMBIGUOUS / LOST_HOLD → (timeout) IDLE`

- Every transition is logged with the reason and a timestamp. The state is
  published on a topic.
- Only `FOLLOWING` produces goals.

## Integration with navigation

- Publish the operator's pose with covariance and the follower state.
- A **goal updater** turns the operator track into a Nav2 goal: the operator
  position minus the following distance, projected onto the drivable corridor
  next to the reference edge rather than onto the operator's exact path. Use
  Nav2's dynamic-object-following pattern (a behavior tree with a continuously
  updated goal).
- The tracked operator is an obstacle with a **minimum standoff** (a
  parameter). The robot must never close below it, even if the goal says so.
- Robot speed must never exceed the operator's speed plus a margin.
- If the operator is in a cell the costmap marks lethal or off-road, the robot
  waits at the nearest safe pose along the edge. It does not follow them there.

## Package layout

- `src/reflective_cluster_detector`: lidar candidate generation (C++).
- `src/ir_reflector_detector`: D456 emitter on/off blob detection (C++).
- `src/hivis_color_detector`: HSV color cue (C++).
- `src/operator_tracker`: fusion, signature, Kalman tracking, state machine
  (C++).
- `src/follow_goal_updater`: Nav2 goal generation (C++, or a behavior tree
  node).
- `config/`: all thresholds, with units and a meaning for each.
- `test/`: unit tests on synthetic point clouds and images.
  - Synthetic people with bands at different ranges.
  - Signs, plates, and two people crossing paths.
- `eval/`: Python offline evaluation.

## Evaluation on bags

### M0, before writing any detector code

- Confirm that operators are actually visible in the bags (walking near the
  robot), and list the segments with timestamps.
- Check the VLP16 reflectivity distribution on hi-vis clothing vs. signs vs.
  everything else.
- Check whether the D456 emitter mode was recorded. If not, the infrared cue
  can only be tested on new recordings.

### Ground truth

- Write a small labelling tool (Python) that steps through a bag at about
  2 Hz and lets a human click the operator's position in a top-down lidar view,
  then interpolates between clicks.
- Label a few minutes per bag. Prioritize hard segments: other workers, signs,
  occlusions, crossing paths, dusk, and night.

### Metrics

- Detection precision and recall per cue and fused, broken down by range bin.
- Position error of the tracked operator against the labels.
- Number of **identity switches**. The target is 0, and each one is reviewed
  by hand.
- Time spent in `AMBIGUOUS` and `LOST_HOLD`, and whether each episode was
  justified.
- False lock-on attempts during handshakes with several people nearby.
- Runtime per node.

### Reports

One report per bag, listing the worst events with timestamps so they can be
reviewed in RViz.

## Milestones

| Milestone | Deliverable | Done when |
|-----------|-------------|-----------|
| M0 | Bag survey (see above) | Operator segments and reflectivity statistics documented |
| M1 | Lidar reflective cluster detector | Recall above 90% within 10 m on labelled segments; static reflectors rejected |
| M2 | Tracker and state machine | Zero identity switches on labelled segments; ambiguity causes a stop |
| M3 | Color cue, plus infrared if it was recorded | Fused precision better than lidar alone |
| M4 | Goal updater and Nav2 integration on replay | Goals stay on the corridor; standoff is never violated |
| M5 | (Humans only) supervised field test | Out of scope for Claude |
