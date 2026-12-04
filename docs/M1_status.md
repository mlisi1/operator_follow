# M1 — Lidar reflective cluster detector: status (2026-12-03)

**Scored, target not proven.** Single scan, within 10 m: 90/131 (69%). Any scan
within +-0.5 s: 122/131 (93%), but it uses future data, and labels with no lidar object were removed.
If every one removed from the second file within 10 m was a miss, 93% becomes 68%. Precision is unknown
(not everyone was labelled). Static-reflector rejection is untested.

## What exists

- `src/operator_follow_msgs`: `OperatorCandidate(Array)`, `FollowerState`.
- `src/reflective_cluster_detector`:
  - `include/.../detector.hpp`: pure C++, no ROS. Contents:
    - scan-line ground;
    - 8-connected grid clustering, with splitting of wide clusters at gaps;
    - per-cluster features: height, bottom, width/depth, reflective points, rings and bands;
    - flags: `GEOMETRY_OK`, `HAS_REFLECTOR`, `SIGN_LIKE`, `CAR_LIKE`, `TOP_TRUNCATED`,
      `BOTTOM_HIDDEN`;
    - an odom static-reflector memory.
  - Node `reflective_cluster_detector_node` publishes:
    - `~/candidates`: base_link, scan stamp; every cluster that is person-shaped or carries
      reflectors;
    - `~/markers`.
  - Config `config/reflective_cluster_detector.yaml` (units and meaning on every line);
    launch `launch/detector.launch.py`.
  - 19 gtests on synthetic VLP16 scans (`test/synthetic.hpp`: ray-cast rings over cylinders,
    boxes and a sloped ground). Cases:
    - a person with tape at 1.8–22 m;
    - close-range top truncation;
    - a person without hi-vis;
    - suit vs vest scoring;
    - road signs at 4/8/14 m;
    - a delineator post;
    - a car with plate;
    - two people side by side 0.75 m apart;
    - a person on ground 0.4 m lower (the M0 case);
    - the ground estimator;
    - the static memory.
- `eval/run_detector.sh <bag> <out>`: replay on ROS domain 61 (localhost) and record the
  candidates and vest colours. Shutdown fixed on 2026-12-03 (background jobs ignored SIGINT).
- `eval/m1_eval.py`: `summary`, `score` (needs labels), `render`.

An operator candidate is `GEOMETRY_OK && HAS_REFLECTOR`. Whether a candidate is
static is decided later, in the tracker, using `static_seconds` together with its own motion
history.

## Design decisions (from M0 and the tests)

- **Ground is a per-azimuth scan line, not a min-z grid.** A grid takes the object's own lowest
  point as ground where the real ground is unseen. That happens close to the robot (below the
  lowest ring), far away (between rings: at 16 m the ground rings land at 11 and 18.5 m), and
  behind people. The scan line also follows slopes.
- **Groups of returns that rise more than `max_step` count as vertical objects.** Their lowest
  point counts as ground only within the step, with no slope allowance.
- **Thresholds follow the sensor model:**
  - the visible top/bottom at a given range (VLP16 ±15°);
  - one ring gap of tolerance on height and bottom.
- **One reflective band on one ring is enough for `HAS_REFLECTOR`.** M0 showed that is the
  usual case.
- **The reflective-fraction test is applied only when ≥ 3 rings hit the cluster.** At 16–22 m
  a person gets 2 rings, so a single taped ring is 50%.

## First replay: prato-strada (before labels existed)

- **Coverage:** 2625/2625 scans.
- **Runtime:** median 33 ms, p95 57 ms, max 70 ms per scan (one core at 10 Hz is about
  0.33 core). This can be optimized later.
- **Output volume:** 33 candidates per scan on average (mostly hedges, posts and trunks with
  person-like geometry). Operator candidates: 0.65 per scan; 52% of scans have at least one.
- **Visual checks** (`eval/out/m1/strada/render/`):
  - **Correct:**
    - yellow vest at 2–5 m (12 s, 192 s);
    - orange suit at 14 m (58 s);
    - two orange workers at ~10 m (160 s);
    - car plate → car-like (160 s);
    - the photographer without hi-vis → person-shaped with no reflector;
    - large reflective hedge clusters are not candidates.
  - **Missed:** the orange suit at ~25 m (100 s), as M0 predicted.
  - **Unclear:** a second candidate next to a green waste bin at 116 s: it is either a worker or
    reflectors on the bin.
- **Odom gaps:** 8% of candidates have `static_seconds = -1`, because odom TF was missing at the
  scan stamp within 50 ms. Check the TF lag before relying on the static memory.
- **The EKF `odom` is wrong in strada.** At 190–200 s it shows the robot reversing (−1.4 m/s)
  while GLIM and the cameras show it driving forward at +1.5 m/s; the heading is flipped by
  about 170°. The static memory and any odom-frame tracking inherit this. The labelling cache
  therefore uses GLIM (`/glim_ros/odom`). The tracker (M2) should take its motion from GLIM, or
  work in base_link with GLIM deltas, rather than from the EKF TF.

## Next

See `../HANDOFF.md`. Labels exist for strada only; the detector is scored on them.
Of 41 single-scan misses within 10 m, 36 had no tape visible to the lidar and 5 failed the shape check.
The lidar blind wedge (`M2_M3_status.md`) also hides people.
