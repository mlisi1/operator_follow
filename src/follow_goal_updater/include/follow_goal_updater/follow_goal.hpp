// Follow goal and velocity gate for operator following (M4). Pure C++ (no ROS).
//
// Everything is in the robot frame at the current time (x forward, y left; the robot at the origin). The caller
// transforms the goal to Nav2's global frame.
//
// Goal: the operator projected onto the corridor (the reference road edge moved inward by edge_offset, i.e. where
// curb_test's edge-preference layer wants the robot centre), minus follow_dist along it. Never behind the robot,
// never closer than standoff to the operator, never on a lethal or unknown cell (it steps back toward the robot).
// If the operator walks onto grass or the sidewalk, the goal stays on the corridor: the robot waits at the nearest
// safe pose along the edge. Without a confident edge, the goal lies on the straight line to the operator (the
// costmaps still keep the robot on the road).
//
// Two modes (Michele, 2026-12-09; operator_follow stays a node of its own, any balance with curb_test is made at a
// higher level):
//   standalone (use_corridor = false, the default): edges are ignored; the goal lies on the straight line to the
//     operator; obstacle avoidance comes from Nav2's obstacle costmaps (lidar + depth). No road / off-road notion.
//   corridor (use_corridor = true): the goal on curb_test's corridor, as described above.
//
// Gate: the hard limit between Nav2 and the base. Zero unless FOLLOWING with a fresh operator pose and no hold;
// speed at most the operator's speed plus a margin; no approach that would bring the robot inside the standoff.
#pragma once
#include <algorithm>
#include <cmath>
#include <functional>
#include <string>
#include <vector>

namespace fgu {

struct Params {
  bool use_corridor = false;     // false: standalone (straight line, edges ignored); true: corridor mode
  bool turn_to_operator = false; // operator behind the robot: true = turn toward them (straight-line goal, also in
                                 // corridor mode); false = hold. The node's default: standalone turn, corridor hold
  double follow_dist = 2.5;      // goal this far behind the operator, along the corridor [m]
  double standoff = 1.5;         // never closer than this to the operator [m]
  double edge_offset = 0.79;     // reference edge -> robot centre (0.39 half width + 0.40, curb_test) [m]
  double min_edge_conf = 0.5;    // below: no corridor, straight-line goal (curb_test scores with 0.5)
  double corridor_back = -1.0;   // corridor polyline from this x... [m]
  double corridor_ahead = 15.0;  // ...to this x, robot frame [m]
  double corridor_step = 0.2;    // [m]
  double hold_band = 0.3;        // goal less than this ahead of the robot along the corridor: hold (already there) [m]
  double safe_step = 0.2;        // step back toward the robot when the goal cell is not safe [m]
  bool unknown_unsafe = true;    // unknown / outside-the-map cells are not safe for a goal
  double speed_margin = 0.3;     // robot speed <= operator speed + this [m/s]
  double max_speed = 1.0;        // absolute cap [m/s]
  double min_speed = 0.2;        // the cap never goes below this while following (start from a standing operator) [m/s]
  double gate_lookahead = 1.0;   // approach speed toward the operator <= (distance - standoff) / this [s]
  double offroad_margin = 0.2;   // operator this far beyond the reference edge line: off the road [m]
  double offroad_ring = 0.6;     // ...or most cells on a ring of this radius around them are lethal (their own cells
                                 // are an obstacle in every costmap, so the cell under them says nothing) [m]
};

struct Edge { bool valid = false; double conf = 0, a = 0, b = 0, c = 0; int side = 1; };  // side 0 left, 1 right
enum Cell { SAFE = 0, UNSAFE = 1, UNKNOWN = 2 };
using CostFn = std::function<Cell(double x, double y)>;  // robot frame

struct Goal {
  bool hold = true;              // no motion wanted (goal = robot pose)
  double x = 0, y = 0, yaw = 0;  // robot frame
  double speed_limit = 0;        // [m/s]
  bool on_corridor = false, operator_offroad = false;
  std::string reason;
};

struct P2 { double x, y; };

// Corridor line: the reference edge moved edge_offset toward the road, as a polyline ordered by robot x.
inline std::vector<P2> corridor(const Edge& e, const Params& P) {
  std::vector<P2> out;
  if (!e.valid || e.conf < P.min_edge_conf) return out;
  for (double x = P.corridor_back; x <= P.corridor_ahead + 1e-9; x += P.corridor_step) {
    const double ye = e.a + e.b * x + e.c * x * x, m = e.b + 2 * e.c * x, n = std::hypot(1.0, m);
    // inward normal: a left edge (y > 0) pushes toward -y, a right edge toward +y
    const double ix = e.side == 0 ? m / n : -m / n, iy = e.side == 0 ? -1 / n : 1 / n;
    out.push_back({x + P.edge_offset * ix, ye + P.edge_offset * iy});
  }
  return out;
}

struct Proj { double s, d; size_t seg; };  // arc length along the polyline, distance to it, segment index
inline Proj project(const std::vector<P2>& L, P2 p) {
  Proj best{0, 1e18, 0}; double acc = 0;
  for (size_t i = 0; i + 1 < L.size(); ++i) {
    const double dx = L[i + 1].x - L[i].x, dy = L[i + 1].y - L[i].y, len = std::hypot(dx, dy);
    if (len < 1e-9) continue;
    const double u = std::clamp(((p.x - L[i].x) * dx + (p.y - L[i].y) * dy) / (len * len), 0.0, 1.0);
    const double d = std::hypot(L[i].x + u * dx - p.x, L[i].y + u * dy - p.y);
    if (d < best.d) best = {acc + u * len, d, i};
    acc += len;
  }
  return best;
}
inline P2 at(const std::vector<P2>& L, double s, double* yaw = nullptr) {
  double acc = 0;
  for (size_t i = 0; i + 1 < L.size(); ++i) {
    const double dx = L[i + 1].x - L[i].x, dy = L[i + 1].y - L[i].y, len = std::hypot(dx, dy);
    if (acc + len >= s || i + 2 == L.size()) {
      const double u = len > 1e-9 ? std::clamp((s - acc) / len, 0.0, 1.0) : 0.0;
      if (yaw) *yaw = std::atan2(dy, dx);
      return {L[i].x + u * dx, L[i].y + u * dy};
    }
    acc += len;
  }
  return L.empty() ? P2{0, 0} : L.back();
}

// Operator beyond the reference edge line (on the far side from the road) by more than offroad_margin.
inline bool beyondEdge(P2 op, const Edge& e, const Params& P) {
  if (!e.valid || e.conf < P.min_edge_conf) return false;
  const double ye = e.a + e.b * op.x + e.c * op.x * op.x, n = std::hypot(1.0, e.b + 2 * e.c * op.x);
  const double out = (e.side == 0 ? op.y - ye : ye - op.y) / n;  // > 0: outside the road
  return out > P.offroad_margin;
}
// Most of a ring around the operator is lethal (not merely unknown).
inline bool ringLethal(P2 op, const std::function<Cell(double, double)>& cost, const Params& P) {
  if (!cost) return false;
  int n = 0;
  for (int i = 0; i < 16; ++i) { const double a = i * M_PI / 8; n += cost(op.x + P.offroad_ring * std::cos(a), op.y + P.offroad_ring * std::sin(a)) == UNSAFE; }
  return n > 8;
}

inline double speedLimit(double op_speed, const Params& P) {
  return std::clamp(op_speed + P.speed_margin, P.min_speed, P.max_speed);
}

// op: operator position, robot frame; op_speed: its ground speed [m/s].
inline Goal computeGoal(P2 op, double op_speed, const Edge& edge, const CostFn& cost, const Params& P) {
  Goal g; g.speed_limit = speedLimit(op_speed, P);
  auto unsafe = [&](double x, double y) { const Cell c = cost ? cost(x, y) : SAFE; return c == UNSAFE || (c == UNKNOWN && P.unknown_unsafe); };
  const double d_op = std::hypot(op.x, op.y);
  if (d_op < P.standoff) { g.reason = "operator inside the standoff"; return g; }
  const bool turning = op.x < 0 && P.turn_to_operator;  // behind: the straight line, never the corridor
  const auto L = P.use_corridor && !turning ? corridor(edge, P) : std::vector<P2>{};
  g.operator_offroad = P.use_corridor && (beyondEdge(op, edge, P) || ringLethal(op, cost, P));
  std::function<P2(double, double*)> point; double s_g, s_min;
  if (L.size() >= 2) {
    g.on_corridor = true;
    const double s_o = project(L, op).s, s_r = project(L, {0, 0}).s;
    s_g = s_o - P.follow_dist; s_min = s_r + P.hold_band;
    point = [&](double s, double* yaw) { return at(L, s, yaw); };
  } else {
    const double ux = op.x / d_op, uy = op.y / d_op;
    s_g = d_op - P.follow_dist; s_min = P.hold_band;
    point = [ux, uy](double s, double* yaw) { if (yaw) *yaw = std::atan2(uy, ux); return P2{ux * s, uy * s}; };
  }
  if (op.x < 0 && !P.turn_to_operator) { g.reason = "operator behind the robot"; return g; }  // hold: forward only
  if (s_g < s_min) { g.reason = "close enough behind the operator"; return g; }
  double yaw = 0; P2 p = point(s_g, &yaw);
  while (std::hypot(p.x - op.x, p.y - op.y) < P.standoff && s_g - P.safe_step >= s_min) { s_g -= P.safe_step; p = point(s_g, &yaw); }
  if (std::hypot(p.x - op.x, p.y - op.y) < P.standoff) { g.reason = "no goal outside the standoff"; return g; }
  while (unsafe(p.x, p.y) && s_g - P.safe_step >= s_min) { s_g -= P.safe_step; p = point(s_g, &yaw); }
  if (unsafe(p.x, p.y)) { g.reason = "no safe pose toward the operator"; return g; }
  if (p.x < 0 && !P.turn_to_operator) { g.reason = "goal behind the robot"; return g; }
  g.hold = false; g.x = p.x; g.y = p.y; g.yaw = yaw;
  g.reason = turning ? "operator behind: turning toward them" : g.operator_offroad ? "operator off the road: goal stays on the corridor"
             : g.on_corridor ? "on the corridor" : P.use_corridor ? "no confident edge: straight line" : "straight line";
  return g;
}

// Velocity gate. vx forward [m/s], wz [rad/s]. op: operator in the robot frame. Returns the allowed command.
struct Cmd { double vx = 0, wz = 0; std::string why; };
inline Cmd gate(double vx, double wz, bool following, bool op_fresh, bool hold, P2 op, double speed_limit, const Params& P) {
  if (!following) return {0, 0, "not FOLLOWING"};
  if (!op_fresh) return {0, 0, "operator pose not fresh"};
  if (hold) return {0, 0, "hold"};
  Cmd c{std::clamp(vx, -speed_limit, speed_limit), wz, ""};
  const double d = std::hypot(op.x, op.y);
  const double toward = d > 1e-6 ? c.vx * op.x / d : 0.0;  // speed component toward the operator
  const double allowed = std::max(0.0, (d - P.standoff) / P.gate_lookahead);
  if (toward > allowed) { c.vx = allowed * d / std::max(op.x, 1e-6); c.why = "standoff"; if (c.vx < 0) c.vx = 0; }
  if (d < P.standoff && c.vx * op.x > 0) { c.vx = 0; c.why = "inside the standoff"; }
  return c;
}

}  // namespace fgu
