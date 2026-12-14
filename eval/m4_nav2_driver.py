#!/usr/bin/env python3
"""M4 inside Nav2 on a replay (test only): plays back a recorded mission and records what Nav2 and the gate do.

usage: m4_nav2_driver.py <tracker_in.txt> <mission.states> <bag_t0> <out.npz> [bt_xml]

- TF odom -> base_link from the tracker's own robot poses (S lines: GLIM, the frame the operator track is in).
  The bag's /tf is remapped away by the caller (its EKF heading is wrong in strada).
- operator_tracker topics from the mission: ~/state, ~/operator_pose (base_link, only while seen, like the live node),
  ~/operator_velocity. The offline tracker is the same core as the live node.
- Starts NavigateToPose with the follow-point tree on the first goal_update, and again if Nav2 ends the task.
- Records cmd_vel_in (the controller), cmd_vel_gated, goal_update, speed_limit and the goal updater status.
Nothing here or in the replay drives a robot: the controller output goes to /follow/cmd_vel_in only.
"""
import sys
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TransformStamped, TwistStamped
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import OccupancyGrid, Path
from sensor_msgs.msg import PointCloud2
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from operator_follow_msgs.msg import FollowerState

STATES = {'IDLE': 0, 'LOCKING': 1, 'FOLLOWING': 2, 'FOLLOWING_UNSEEN': 2, 'AMBIGUOUS': 3, 'LOST_HOLD': 4}


def sec(t):
    return t.sec + t.nanosec * 1e-9


class Driver(Node):
    def __init__(self, tin, states, t0, out, bt):
        super().__init__('m4_nav2_driver', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        S = np.array([[float(v) for v in l.split()[1:5]] for l in open(tin) if l[0] == 'S'])
        self.S = S[np.argsort(S[:, 0])]; self.yaw = np.unwrap(self.S[:, 3])
        st = [l.split() for l in open(states)]
        self.ts = np.array([float(s[0]) + t0 for s in st]); self.state = [s[1] for s in st]
        self.sid = np.array([int(s[2]) for s in st]); self.oxy = np.array([[float(s[3]), float(s[4])] for s in st])
        self.out, self.bt, self.t0 = out, bt, t0
        self.i = 0; self.last_clock = -1.0; self.nav_active = False; self.goal_handle = None
        self.rec = {k: [] for k in ('cmd_in', 'cmd_gated', 'goal', 'limit', 'status', 'robot', 'op', 'state', 'nav',
                                    'plan', 'local_here', 'front_obst', 'back_obst')}
        self.gcost = None
        self.vis = {'v_plan': [], 'v_cost': []}   # for the video (make_nav2_video.py): plan polylines, obstacle cells
        self.pub_tf = self.create_publisher(TFMessage, '/tf', QoSProfile(depth=100))
        lat = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_st = self.create_publisher(FollowerState, '/operator_tracker/state', lat)
        self.pub_op = self.create_publisher(PoseWithCovarianceStamped, '/operator_tracker/operator_pose', 10)
        self.pub_vel = self.create_publisher(TwistStamped, '/operator_tracker/operator_velocity', 10)
        self.create_subscription(Clock, '/clock', self.on_clock, QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(TwistStamped, '/follow/cmd_vel_in', lambda m: self.rec['cmd_in'].append(
            (self.now_s(), m.twist.linear.x, m.twist.angular.z)), 10)
        self.create_subscription(TwistStamped, '/follow/cmd_vel_gated', lambda m: self.rec['cmd_gated'].append(
            (self.now_s(), m.twist.linear.x, m.twist.angular.z)), 10)
        self.create_subscription(PoseStamped, '/goal_update', self.on_goal, 10)
        self.create_subscription(SpeedLimit, '/follow/speed_limit', lambda m: self.rec['limit'].append((self.now_s(), m.speed_limit)), 10)
        self.create_subscription(String, '/follow/follow_goal_updater/status', lambda m: self.rec['status'].append((self.now_s(), m.data)), 10)
        # checks: plans against the global costmap; the local costmap under the robot; depth obstacle clouds arrive
        lat2 = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/global_costmap/costmap', self.on_gcost, lat2)
        self.create_subscription(OccupancyGrid, '/local_costmap/costmap', self.on_local, lat2)
        self.create_subscription(Path, '/plan', self.on_plan, 10)
        be = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(PointCloud2, '/front_depth/obstacles', lambda m: self.rec['front_obst'].append((self.now_s(), m.width * m.height)), be)
        self.create_subscription(PointCloud2, '/back_depth/obstacles', lambda m: self.rec['back_obst'].append((self.now_s(), m.width * m.height)), be)
        self.nav = ActionClient(self, NavigateToPose, '/navigate_to_pose')

    def now_s(self):
        return self.last_clock

    def robot(self, t):
        S = self.S
        return np.interp(t, S[:, 0], S[:, 1]), np.interp(t, S[:, 0], S[:, 2]), np.interp(t, S[:, 0], self.yaw)

    def on_clock(self, m):
        t = sec(m.clock)
        if t <= self.last_clock: return
        self.last_clock = t
        x, y, w = self.robot(t)
        tf = TransformStamped(); tf.header.stamp = m.clock; tf.header.frame_id = 'odom'; tf.child_frame_id = 'base_link'
        tf.transform.translation.x, tf.transform.translation.y = float(x), float(y)
        tf.transform.rotation.z, tf.transform.rotation.w = float(np.sin(w / 2)), float(np.cos(w / 2))
        self.pub_tf.publish(TFMessage(transforms=[tf]))
        if len(self.rec['robot']) == 0 or t - self.rec['robot'][-1][0] >= 0.05:
            self.rec['robot'].append((t, x, y, w))
        # mission rows up to now
        while self.i < len(self.ts) and self.ts[self.i] <= t:
            self.row(self.i, m.clock); self.i += 1

    def row(self, j, stamp):
        s = self.state[j]; t = self.ts[j]
        fs = FollowerState(); fs.header.stamp = stamp; fs.state = STATES[s]; fs.reason = 'replay'
        self.pub_st.publish(fs); self.rec['state'].append((t, STATES[s]))
        if s != 'FOLLOWING' or not np.isfinite(self.oxy[j]).all(): return
        rx, ry, rw = self.robot(t); dx, dy = self.oxy[j] - (rx, ry); c, sn = np.cos(rw), np.sin(rw)
        ox, oy = c * dx + sn * dy, -sn * dx + c * dy
        p = PoseWithCovarianceStamped(); p.header.stamp = stamp; p.header.frame_id = 'base_link'
        p.pose.pose.position.x, p.pose.pose.position.y = float(ox), float(oy); p.pose.pose.orientation.w = 1.0
        self.pub_op.publish(p); self.rec['op'].append((t, ox, oy, self.oxy[j][0], self.oxy[j][1]))
        # ground velocity over +-0.5 s, same id, FOLLOWING (as m4_eval.py); rotated into base_link
        m = (abs(self.ts - t) <= 0.5) & (self.sid == self.sid[j]) & (self.ts <= t) & np.array([q == 'FOLLOWING' for q in self.state])
        v = TwistStamped(); v.header = p.header
        if m.sum() >= 3:
            a, b = np.where(m)[0][[0, -1]]; d = (self.oxy[b] - self.oxy[a]) / max(self.ts[b] - self.ts[a], 1e-3)
            v.twist.linear.x, v.twist.linear.y = float(c * d[0] + sn * d[1]), float(-sn * d[0] + c * d[1])
        self.pub_vel.publish(v)

    @staticmethod
    def cell(g, x, y):
        i, j = int((x - g.info.origin.position.x) // g.info.resolution), int((y - g.info.origin.position.y) // g.info.resolution)
        return g.data[j * g.info.width + i] if 0 <= i < g.info.width and 0 <= j < g.info.height else -2

    def on_gcost(self, g):
        self.gcost = g
        a = np.asarray(g.data, dtype=np.int16).reshape(g.info.height, g.info.width)
        j, i = np.nonzero(a >= 99); r = g.info.resolution
        self.vis['v_cost'].append((self.now_s(), np.c_[g.info.origin.position.x + (i + .5) * r,
                                                       g.info.origin.position.y + (j + .5) * r].astype(np.float32)))

    def on_local(self, g):
        # max cost within 0.3 m of the robot centre (inside the footprint): lethal here blocks every trajectory
        x, y, _ = self.robot(self.now_s())
        c = max(self.cell(g, x + dx, y + dy) for dx in (-0.3, 0, 0.3) for dy in (-0.3, 0, 0.3))
        self.rec['local_here'].append((self.now_s(), c))

    def on_plan(self, p):
        if self.gcost is None or not p.poses: return
        cs = [self.cell(self.gcost, q.pose.position.x, q.pose.position.y) for q in p.poses]
        xy = np.array([[q.pose.position.x, q.pose.position.y] for q in p.poses])
        L = float(np.sum(np.hypot(*np.diff(xy, axis=0).T))) if len(xy) > 1 else 0.0
        bad = np.array([c >= 99 for c in cs])
        # where the inscribed / lethal cells are: arc length from the plan start, distance to the operator (last seen)
        s_arc = np.concatenate([[0], np.cumsum(np.hypot(*np.diff(xy, axis=0).T))]) if len(xy) > 1 else np.zeros(1)
        o = self.rec['op'][-1] if self.rec['op'] else None
        s_bad = float(s_arc[bad].min()) if bad.any() else -1.0
        d_op = float(np.min(np.hypot(xy[bad, 0] - o[3], xy[bad, 1] - o[4]))) if bad.any() and o is not None else -1.0
        # (t, length, max cost, cells >= 99, end x, end y, first bad cell arc length, bad cell to operator, costmap age)
        age = self.now_s() - sec(self.gcost.header.stamp)
        self.rec['plan'].append((self.now_s(), L, max(cs), int(bad.sum()), xy[-1, 0], xy[-1, 1], s_bad, d_op, age))
        self.vis['v_plan'].append((self.now_s(), xy[::3].astype(np.float32)))

    def on_goal(self, m):
        self.rec['goal'].append((self.now_s(), m.pose.position.x, m.pose.position.y))
        if self.nav_active or not self.nav.server_is_ready(): return
        g = NavigateToPose.Goal(); g.pose = m; g.behavior_tree = self.bt
        self.nav_active = True; self.rec['nav'].append((self.now_s(), 1))
        self.get_logger().info(f'NavigateToPose (follow tree) at {self.now_s():.1f}')
        self.nav.send_goal_async(g).add_done_callback(self.on_accept)

    def on_accept(self, f):
        h = f.result()
        if not h.accepted:
            self.get_logger().warn('NavigateToPose rejected'); self.nav_active = False; return
        self.goal_handle = h; h.get_result_async().add_done_callback(self.on_done)

    def on_done(self, f):
        self.get_logger().info(f'NavigateToPose ended (status {f.result().status}) at {self.now_s():.1f}')
        self.rec['nav'].append((self.now_s(), 0)); self.nav_active = False

    def save(self):
        vis = {k: np.array([t for t, _ in v] + [0.0])[:-1] for k, v in self.vis.items()}
        obj = {k + '_data': np.array([a for _, a in v] + [None], dtype=object)[:-1] for k, v in self.vis.items()}
        np.savez(self.out, t0=self.t0, **{k + '_t': a for k, a in vis.items()}, **obj, **{k: np.array(v, dtype=object if k == 'status' else float) for k, v in self.rec.items()})
        print(f'saved {self.out}: ' + ', '.join(f'{k} {len(v)}' for k, v in self.rec.items()), flush=True)


def main():
    tin, states, t0, out = sys.argv[1:5]
    bt = sys.argv[5] if len(sys.argv) > 5 else '/opt/ros/jazzy/share/nav2_bt_navigator/behavior_trees/follow_point.xml'
    rclpy.init(); d = Driver(tin, states, float(t0), out, bt)
    try:
        rclpy.spin(d)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        d.save()


if __name__ == '__main__':
    main()
