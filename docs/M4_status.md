# M4: follow goal and Nav2 integration (status 2026-12-09)

Built and checked offline, in a simulation, and (standalone mode, 2026-12-09) **inside Nav2 on a bag replay**
(open loop: the robot moves as recorded). Nothing has driven a robot.

## Two modes (Michele, 2026-12-09)

operator_follow and curb_test stay **separate nodes**. Any balance between following and the road edge is made at a
higher level. The two sessions agree on the interfaces (see "Interface with curb_test" below).

- `mode: standalone` (the default): the goal lies on the straight line to the operator, `follow_dist` behind them.
  Road edges are ignored and there is no "off the road" check. Obstacle avoidance comes from Nav2's obstacle-only
  costmaps (VLP16 + both D456 depth clouds; `config/nav2_standalone.yaml`), so the robot may follow onto grass or a
  sidewalk. The standoff, the forward-only hold, the speed limit and the gate are the same as in the corridor mode.
- `mode: corridor`: everything described below. The reference side follows curb_test's canonical side topic
  (`reference_side_topic`, default `/road_edge/reference_side`, transient local).
  operator_follow never sets the side: curb_test owns it.
- **Operator behind the robot** (`operator_behind: turn|hold`, the user chooses; Michele, 2026-12-09): the default is
  `turn` in standalone mode and `hold` in corridor mode. With `turn`, the goal lies on the straight line toward
  them, behind the robot, so Nav2 turns the robot first. In corridor mode the corridor is ignored for that frame.
  The standoff and the gate are unchanged. An operator closer than follow_dist + 0.3 m behind the robot gives a hold
  and no rotation.
  - Nav2 replay, strada 176 s to the end, with turn: 0 violations. For the technician behind the robot (245-265 s)
    the gated commands are rotation in place (49 of 188), never forward.
  - 70 of 140 goals were more than 150 deg behind the robot, where turning left or right are equally good. So
    "turns toward the goal bearing" falls to 165/237 there.
  - One more Nav2 task end (224 s, planner: no path to the last goal during a hold), the same kind as below.
- Recognition with several people: unchanged and confirmed by Michele. Only people inside the handshake zone block a
  lock; while following, two candidates in the gate mean AMBIGUOUS (stop).
- The depth nodes can publish an obstacle cloud (`obstacles.enabled`, off by default). It holds every 8th pixel,
  1-6 m away, 0.15-1.8 m above that frame's ground, in base_link.
- The offline binary (`follow_goal_offline`) defaults to corridor mode (`use_corridor=1`) so the corridor checks below
  are unchanged. Pass `use_corridor=0` for standalone.

**Interface with curb_test (proposed by curb_test on 2026-12-09, agreed by us; not built yet).** The chain for the
balanced mode: goal -> Nav2 -> velocity_smoother -> our gate (`/follow/cmd_vel_in` -> `/follow/cmd_vel_gated`) ->
curb_test's `edge_guard` (guard mode: lethal / edge gap / speed for the road seen / stale input) -> base. Our gate
decides who and when; their guard is the last geometric check. Open points: Twist vs TwistStamped for the whole chain
(ours defaults to stamped), and a machine-readable allowed speed and reason code on the guard's `~/status`.

## What it does (corridor mode)

Package `src/follow_goal_updater`:
- `include/follow_goal_updater/follow_goal.hpp`: the pure C++ core (no ROS), with tests.
- `follow_goal_updater_node`: the ROS node.
- `follow_goal_offline`: the core on text input, used by the eval scripts.

**Inputs**
- `operator_tracker`:
  - `~/state`;
  - `~/operator_pose` (base_link; published only while the operator is seen);
  - `~/operator_velocity`: new, the ground velocity in base_link.
- curb_test's `/edge_tracker/edges` (`road_edge_msgs/RoadEdges`). The package is optional at build time; without it
  the goals are straight-line only.
- A Nav2 costmap (`/global_costmap/costmap`, OccupancyGrid).
- `cmd_vel_in`: the controller output.

**Goal**, all in the robot frame, computed at 5 Hz. The order matters:
1. **Corridor.** The reference edge (right or left: curb_test's `/road_edge/reference_side`, read at runtime),
   moved 0.79 m inward. This is curb_test's target line for the robot centre
   (0.39 half width + 0.40).
2. **Goal on the corridor.** The operator is projected onto the corridor, and the goal is set `follow_dist` (2.5 m)
   behind them along it. The robot keeps its edge offset; it does not follow the operator's own path.
3. **Holds.** The node holds (no goal, and the gate gives zero) when:
   - the operator is inside the standoff (1.5 m);
   - the operator is behind the robot (following is forward only: never turn around for someone behind);
   - the goal is less than 0.3 m ahead along the corridor.
4. **Standoff.** The goal moves back along the corridor until it is at least the standoff from the operator.
5. **Unsafe cells.** The goal steps back toward the robot while its cell is lethal (≥ 99) or unknown. If no safe
   pose is left, the node holds.
6. **Operator off the road.** If the operator is on grass or the sidewalk, the goal stays on the corridor: the robot
   waits at the nearest safe pose along the edge. "Off the road" means the operator is 0.2 m beyond the edge line,
   or most of a 0.6 m ring around them is lethal. The operator's own cells are an obstacle in every costmap, so the
   cell under them says nothing.
7. **No edge.** Without an edge of confidence ≥ 0.5, the goal lies on the straight line to the operator. The costmaps
   still keep the robot on the road.

**Speed limit.** `speed_limit` (nav2 `SpeedLimit`) is the operator's speed + 0.3 m/s, clamped to 0.2–1.0 m/s.

**Gate.** `cmd_vel_in` → `cmd_vel_gated`. This is the hard limit between Nav2 and the base. The output is zero unless:
- the tracker is FOLLOWING;
- the operator pose is fresh, meaning |age| < 0.5 s (a stamp from the future does not count);
- there is no hold.

On top of that, the speed is capped at the limit. The speed toward the operator is capped at
(distance − standoff) / 1 s. The robot may back away inside the standoff, but never approach. Both topics are
relative names, and nothing on the robot listens to `cmd_vel_gated`.

**Nav2 side (planned, not run).** Nav2's dynamic-object-following tree (`follow_point.xml`, `GoalUpdater` on
`goal_update`) with the controller output remapped to `cmd_vel_in`. Topics are under the launch namespace `/follow`.

## Tests

`test_follow_goal` has 31 gtests (3 for turning toward an operator behind; 4 for the standalone mode: edges ignored, follows onto grass, steps back from an
obstacle, never inside the standoff and holds when the operator is behind):
- corridor offset for straight and curved edges, left and right;
- the goal is never inside the standoff (grid sweep of operator positions);
- holds: operator close, inside the standoff, behind; no safe pose;
- operator on grass: the goal stays on the road; the operator's own cells are not "off the road";
- a lethal wall in front of the goal: it steps back;
- speed limit;
- gate: stops unless following, caps speed, never closes below the standoff, may back away, does not block an
  operator walking past beside;
- a simulated approach to a walking-then-stopping operator keeps the standoff.

Smoke test of the node (ROS, private domain, synthetic messages):
- The goal is published in odom, with the right transform (checked by hand).
- Speed limit 0.9 m/s, and the gate passes 0.9.
- Operator at 2 m: hold and gate 0. AMBIGUOUS: no goals, gate 0.
- Sim time without a clock: hold (pose not fresh).

## Replay check on strada (`eval/m4_eval.py`)

**Setup**
- curb_test run `elevation_20261207_104118_strada_curb10`: traversability classes, robot pose and edges per grid.
- The operator comes from the strada mission (4 manual locks, `eval/out/m4/strada.states`).
- Reference side: right until 172 s, then left (curb_test).
- The robot was driven by hand, so each goal is checked against the scene at that moment.

**Results** over 551 FOLLOWING frames (431 goals, 120 holds):

| Check | Result |
|---|---|
| Goal–operator distance | min 2.79 m (standoff 1.5) |
| Goals behind the robot | 0 |
| Goals on lethal or unknown cells | 0 (road 428, degraded 3) |
| Corridor goals | 377, at 0.789–0.791 m from the reference edge |
| Operator off the road | 30 goals, all on road cells |
| Holds with the operator behind the robot | 108: the 184 s and 245 s locks are the safety technician behind the robot (stress test) |

The first version had two bugs, both found by this check and fixed:
- "Operator off the road" was true almost always, because the operator's own cells are an obstacle in the grid.
- 24 straight-line goals were behind the robot, while the technician was behind it.

**Limit found: goals cannot be more than about 5 m ahead.** The traversability grid is a 10 × 10 m window centred
on the robot, so goals further ahead fall on unknown cells and step back to its edge. 417 of 431 goals were more than
3 m behind the operator for this reason. The hand-driven robot trailed the operator by about 12 m. In closed loop
the rolling goal still pulls the robot along (see below). A longer window ahead, or a larger Nav2 global costmap,
would let it close the gap faster.

## Closed-loop simulation (`eval/m4_sim.py`)

**Setup**
- A simulated robot follows the recorded operator track through the C++ goal and gate.
- A pure-pursuit controller stands in for Nav2, with acceleration ≤ 1 m/s² and instant braking.
- The world is all of the run's traversability grids pasted into one mosaic, plus the operator's body (0.3 m) as
  lethal. This is a prior map of the road, not live perception.
- The reference edge comes from the recorded curves of the whole run (within ±20 s), refitted in the simulated robot
  frame with trimmed fits.
- The tracker frame is rigidly fitted to the grid frame (residual median 0.03 m).

| Segment | FOLLOWING | Min distance to operator | Below standoff | Moved when not FOLLOWING | Over speed limit | Lethal or unknown cells | Robot to reference edge (median, p5–p95) |
|---|---|---|---|---|---|---|---|
| 0: 55–103 s (orange suit, in front) | 36 s | 3.12 m | 0 | 0 | 0 | 0 | 0.82 (0.79–2.25) m |
| 1: 107–162 s (orange suit, in front) | 44 s | 2.67 m | 0 | 0 | 0 | 0 | 0.91 (0.78–1.16) m |
| 2: 187–221 s (yellow technician) | 21 s | 3.14 m | 0 | 0 | 0 | 0 | 0.80 (0.78–1.38) m |
| 3: 249–265 s (technician, mostly behind) | 9 s | 2.14 m | 0 | 0 | 0 | 0 | 0.90 (0.84–1.55) m |

- Segment 0 has 71 straight-line steps: no trustworthy edge refit at the start, where a second edge line runs inside
  the road. Its p95 of 2.25 m has not been looked at in detail. The simulated robot starts at the recorded robot's
  pose, which was not on the corridor.
- Top views are in `eval/out/m4/strada_sim_seg*.png`.

## Re-run on curb_test's new edges (2026-12-07, runs `115647_strada_paint` and repeat `121229_strada_paintb`)

curb_test now puts curb edges at the curb foot (0.05-0.15 m further out), and a paint line or gutter before a curb
no longer becomes the edge.

- **Goal check, both runs:** 0 violations. 432/433 goals; all on road cells (1 degraded); corridor goals at 0.790 m
  from the edge; closest goal 2.50 m from the operator.
- One "goal on unknown" in the repeat run was an evaluation artefact: the offline binary printed goals to 1 mm, and
  that moved one goal across a 5 cm cell boundary. It now prints 1 µm, and the violation is gone.
- 2026-12-09: the stored `115647` output still came from the 1 mm version. Re-run at full precision, it showed the
  same kind of artefact on the input side: `m4_eval.py` sent the robot pose and grid origin rounded to 0.1 mm, and a
  goal 30 µm from a cell boundary (149.6 s) fell into the next cell, which is unknown. The inputs are now printed to
  1 nm. Both runs: 0 violations (the 2026-12-07 code gives the same result, so the modes change did not alter it).
  `m4_sim.py` still rounds its inputs to 0.1 mm; this affects the goals only, not its checks of the simulated robot.
- **Simulation:** the same as before. Never below the standoff (closest 2.14 m), never over the speed limit, never
  on lethal cells, never moving outside FOLLOWING. Median distance to the edge 0.80-0.99 m.
  - Exception: in the repeat run, segment 3 (the technician behind, in a junction) has mostly straight-line goals
    (42 of 61 goal steps), with a median of 1.41 m from the edge.
- Known limit, reported by curb_test (Michele, 2026-12-09: curb_test's problem): on 11:57, 107-131 s, the right edge is the far side of a
  flush footpath. The corridor there would put the robot on the footpath. Not checked against our locks (no curb_test run
  of 11:57 has been used for M4). The follow goal trusts the edge, so it inherits this.

## Standalone mode inside Nav2 on a replay (2026-12-09, `eval/m4_nav2.sh`)

**Setup** (`eval/m4_nav2.sh`, `launch/nav2_standalone_replay.launch.py`, `config/nav2_standalone.yaml`):
- Own domain 63, LOCALHOST discovery.
- The bag is played without its `/tf`, `/cmd_vel*` and costmaps.
- `eval/m4_nav2_driver.py` plays back the strada mission (the 4 manual locks, `eval/out/m4/strada.states`) as the
  tracker's topics. It gives odom -> base_link from the tracker's GLIM poses, and starts NavigateToPose with Nav2's
  `follow_point.xml` on the first goal (again if Nav2 ends the task). It also records everything.
- Nav2: controller_server (MPPI, curb_test's values, vx_max 1.0) and planner_server (NavFn). Costmaps hold only
  obstacles: VLP16 plus both depth obstacle clouds, inflation 0.80 m (at least the circumscribed radius; belt
  footprint). Lidar obstacle min range 1.3 m (`lidar_min_range`): the 2026-09 flag, pole and fabric 0.75-1.3 m
  behind the lidar, was marked lethal and made every turn in place fail in MPPI ("Controller patience exceeded",
  8 times in one run). Then bt_navigator, then our gate. The controller output goes only to `/follow/cmd_vel_in`.
- Open loop: the recorded robot trailed the operator by 5-12 m. So this checks what Nav2 and the gate would
  command at each moment, not where a robot would end up.

**Results, whole strada bag** (`eval/m4_nav2_eval.py`, run `eval/out/m4_nav2/strada_video`, after the flag fix; 114.7 s FOLLOWING, 547 goals):

| Check | Result |
|---|---|
| Gated command non-zero outside FOLLOWING | 0 |
| Gated speed over the limit (operator + 0.3) | 0 (max excess +0.000 m/s) |
| Approach faster than the standoff rule allows | 0 |
| Nav2 accepts a goal replaced 5 times a second | yes; 11 goals ignored as "not newer" (same stamp) |
| Controller turns toward the goal bearing (bearing > 0.3 rad) | 148/258 (the rest: MPPI turning the long way round, or the bearing changing during the turn; not checked one by one) |
| Local costmap lethal under the robot centre | 0/831 updates |
| Depth obstacle clouds | front 2087 (median 385 points), back 2609 (median 702) |
| Plans crossing inscribed/lethal cells | 6/183, see below |
| Nav2 follow tasks (restarts) | 3 (18 before the flag fix); 0 "patience exceeded" |

- **Plans on inscribed cells: open.** They were checked against the last published global costmap, which was
  0.5-0.8 s old. The cells lie 1.6-7 m along the plan; one was 1.9 m from the operator, the others 3-10 m. NavFn
  never plans through inscribed cells of its own map, so this is most likely the map changing between the planning
  and the check (people moving, depth marks), but that has not been proven. Next: check each plan against the costmap
  of its own time. MPPI checks the footprint against the local costmap anyway.
- **Nav2 ends the follow task twice**, both times with the gate already at zero:
  - 183 s and 229 s: "goal outside bounds". During a hold no new goal comes, so the follow-point tree keeps
    replanning to the last one while the rolling costmap moves away from it.
  - (Before the flag fix also "controller patience exceeded" at every turn; gone.)
  - The driver starts the task again on the next goal. A real integration has to do the same, or cancel the task
    on a hold. The goal updater now also keeps goals 1 m inside the costmap (`costmap.border_margin`).
- Not run yet: the corridor mode inside Nav2 with curb_test's layers. That is the higher-level "balanced" mode; see
  "Interface with curb_test".

## Not done / next

- Video 3 (`eval/make_nav2_video.py`) shows this run, open loop.
- Standalone in Nav2: check the 6 plans against the costmap of their own time; decide (with curb_test / the
  higher level) who cancels the Nav2 task on a hold.
- Balanced mode: built at a higher level from our corridor mode + curb_test's layers and `edge_guard`. Agree on
  Twist vs TwistStamped and the guard's status format with curb_test first.
- Only strada has been checked. curb_test now has runs of all four bags (`runs/elevation_20261207_*_paint`). Curva-1219 needs
  a mission with locks on the workers in front, and its reference side(s).
- The real use case (operator in front, technician behind) has not been recorded. Strada's in-front locks are the
  closest data we have.
- Reference side: curb_test owns it (Michele, 2026-12-09); corridor mode follows its canonical topic `/road_edge/reference_side`.
