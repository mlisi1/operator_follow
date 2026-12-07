// Operator tracking: Kalman tracks for every person-like cluster, a lock-on handshake, and the
// IDLE / LOCKING / FOLLOWING / AMBIGUOUS / LOST_HOLD state machine. Pure C++ (no ROS).
// Positions are in a fixed frame given by the caller (GLIM odometry). The robot pose is needed
// only for the handshake zone and ranges. When unsure, it stops; it never guesses.
#pragma once
#include <algorithm>
#include <cstdio>
#include <cmath>
#include <string>
#include <vector>

namespace opt {

enum State { IDLE = 0, LOCKING = 1, FOLLOWING = 2, AMBIGUOUS = 3, LOST_HOLD = 4 };
inline const char* name(State s) {
  static const char* n[] = {"IDLE", "LOCKING", "FOLLOWING", "AMBIGUOUS", "LOST_HOLD"};
  return n[s];
}

struct Params {
  // Kalman filter and association
  double accel_std = 2.0;        // walking acceleration [m/s^2]
  double meas_std = 0.12;        // cluster centre noise [m]
  double gate_sigma = 3.0;       // gate radius in standard deviations of the innovation
  double gate_min = 0.35;        // [m]
  double gate_max = 0.80;        // [m]
  double max_speed = 3.0;        // [m/s]
  double merge_dist = 0.35;      // clusters closer than this are one person [m]
  double track_forget = 1.5;     // other tracks are dropped after this long unseen [s]
  double max_range = 15.0;       // ignore clusters farther than this [m]
  // Static clutter (posts, hedge pieces): old, unmoved, tapeless tracks
  double static_age = 3.0;       // [s]
  double static_radius = 0.40;   // [m]
  // Static reflectors (signs, delineator posts, plates): taped tracks that never moved since first seen
  double static_reflector_age = 5.0;   // [s]
  double static_reflector_move = 0.5;  // "never moved": max displacement below this [m]
  // Handshake zone (base_link) and rules
  double zone_x_min = 1.5, zone_x_max = 3.0, zone_y_min = -1.0, zone_y_max = 1.0;  // [m]
  double lock_seconds = 2.0;     // one steady candidate for this long [s]
  double lock_timeout = 15.0;    // give up [s]
  int lock_min_tape = 5;         // scans with tape on the track during the handshake
  double lock_min_motion = 0.5;  // the track must have moved this far since first seen (rejects posts) [m]...
  bool lock_still_ok = true;     // ...unless it has a clear vest colour and a person's height (an operator waiting)
  double lock_still_h_min = 1.4, lock_still_h_max = 2.1;  // person height for a standing handshake [m]
  // Following
  double tape_timeout = 2.0;     // no tape for this long: not sure it is still the operator [s]
  double color_only_max = 15.0;  // colour may stand in for tape at most this long [s]
  int color_bad_scans = 3;       // scans in a row with the other vest colour before AMBIGUOUS
  double lost_stop = 1.0;        // unseen for this long: stop [s]
  double goal_max_unseen = 0.3;  // FOLLOWING but unseen for longer: no operator pose / goal (no chasing a prediction) [s]
  double coast_after = 0.3;      // unseen for longer: the predicted velocity decays... [s]
  double coast_tau = 0.5;        // ...with this time constant [s]
  double drop_lock = 10.0;       // stopped for this long: new handshake needed [s]
  double resume_seconds = 1.0;   // one clear match for this long before resuming [s]
  double reacquire_radius = 1.5; // search radius after losing the track [m]
  double resume_min_x = 0.0;     // resume only on a candidate this far ahead in base_link: the operator walks in front;
                                 // a person behind (safety technician) never takes the lock without a handshake [m]
  bool resume_by_color = true;   // two+ taped people near: resume on the one in the operator's colour if colours separate them
  int color_mature_hits = 20;    // a taped track still without a clear colour after this many scans: cannot tell, handshake
  double height_tol = 0.30;      // signature height tolerance, plus ring spacing at range [m]
  double ring_spacing = 0.035;   // [rad]
  int height_bad_scans = 5;      // consecutive wrong heights before AMBIGUOUS
  double input_timeout = 0.5;    // no input for this long: stop [s]
  double pose_jump_speed = 4.0;  // robot pose moving faster than this: odometry not trusted [m/s]
};

struct Pose2 { double x = 0, y = 0, yaw = 0; };
struct Obs {
  double x = 0, y = 0;           // fixed frame
  double range = 0, height = 0;
  int color = 0;                 // 0 unknown, 1 yellow, 2 orange
  bool geometry = false, tape = false, height_ok = false;  // height_ok: top and bottom both visible
};

struct Track {
  int id = 0;
  double x = 0, y = 0, vx = 0, vy = 0;
  double P[2][2] = {{0.02, 0}, {0, 1.0}};  // same for both axes: position/velocity
  double t_first = 0, t_seen = 0, t_pred = 0, t_tape = -1e9;
  double x0 = 0, y0 = 0, max_move = 0;
  double ax = 0, ay = 0, t_anchor = 0;     // place it has been standing at
  int tape_hits = 0, hits = 0, bad_height = 0;
  double height = 0; int n_height = 0;
  int n_color[3] = {0, 0, 0}, bad_color = 0; double t_color = -1e9;  // t_color: last match with the signature
  double range = 0;
};

class Tracker {
 public:
  explicit Tracker(const Params& p = Params()) : P_(p) {}

  struct Transition { double t; State from, to; std::string reason; };

  State state() const { return s_; }
  const std::string& reason() const { return reason_; }
  double since() const { return since_; }
  int lockedId() const { return lock_; }
  int signatureColor() const { return sig_color_; }
  const std::vector<Track>& tracks() const { return T_; }
  const Track* locked() const { return find(lock_); }
  // A goal may be produced: FOLLOWING and the operator was seen just now (not a coasting prediction).
  bool goalValid(double t) const { const Track* L = locked(); return s_ == FOLLOWING && L && t - L->t_seen <= P_.goal_max_unseen; }
  std::vector<Transition> log;
  const Params& params() const { return P_; }
  double resumeProgress() const { return resume_t_ < 0 ? 0 : std::min(1.0, (t_ - resume_t_) / P_.resume_seconds); }
  bool isStatic(const Track& k) const { return k.tape_hits == 0 && t_ - k.t_anchor >= P_.static_age; }
  // A taped object that has stood still since it first appeared: sign, delineator post, plate. Never the operator
  // to resume on (the lock itself is exempt: an operator who stops keeps his lock).
  bool isStaticReflector(const Track& k) const {
    return k.id != lock_ && k.tape_hits > 0 && t_ - k.t_first >= P_.static_reflector_age && k.max_move < P_.static_reflector_move; }

  // Operator trigger (service). Never called automatically.
  bool requestLock(double t) {
    if (s_ != IDLE) return false;
    cand_ = -1;
    go(t, LOCKING, "handshake requested");
    return true;
  }
  // Handshake zone in base_link [m] (offline replays: the recorded operators never stood in the default zone).
  void setZone(double x0, double x1, double y0, double y1) { P_.zone_x_min = x0; P_.zone_x_max = x1; P_.zone_y_min = y0; P_.zone_y_max = y1; }
  void release(double t, const std::string& why) { lock_ = -1; if (s_ != IDLE) go(t, IDLE, why); }

  // Call from a timer too: stops when the input stops.
  void tick(double t) {
    if (s_ == FOLLOWING && t - t_ > P_.input_timeout) { resume_t_ = -1; go(t, LOST_HOLD, "no input"); }
    if ((s_ == AMBIGUOUS || s_ == LOST_HOLD) && t - stop_t_ > P_.drop_lock) release(t, "stopped too long: new handshake needed");
    if (s_ == LOCKING && t - since_ > P_.lock_timeout) release(t, "handshake timed out");
  }

  void update(double t, const Pose2& robot, std::vector<Obs> obs) {
    if (t <= t_) { if (t < t_ - 1.0) { T_.clear(); have_pose_ = false; release(t, "time went back"); t_ = t; } return; }
    const double gap = t - t_;
    if (have_pose_ && gap < 1.0 && std::hypot(robot.x - robot_.x, robot.y - robot_.y) > P_.pose_jump_speed * gap + 0.1) {
      T_.clear(); release(t, "odometry jump");
    }
    if (s_ == FOLLOWING && gap > P_.input_timeout && t_ > 0) { resume_t_ = -1; go(t, LOST_HOLD, "no input"); }
    robot_ = robot; have_pose_ = true; t_ = t;
    obs.erase(std::remove_if(obs.begin(), obs.end(), [&](const Obs& o) {
      return !(o.geometry || o.tape) || o.range > P_.max_range; }), obs.end());
    merge(obs);
    for (auto& k : T_) predict(k, t);

    // Is the lock ambiguous in this scan? Checked before association, so a swap is not hidden.
    std::string amb;
    if (const Track* L = locked(); L && s_ == FOLLOWING) amb = ambiguity(*L, obs);

    associate(t, obs, amb.empty() && s_ == FOLLOWING);
    T_.erase(std::remove_if(T_.begin(), T_.end(), [&](const Track& k) {
      return k.id != lock_ && t - k.t_seen > (k.hits < 3 ? 0.4 : P_.track_forget); }), T_.end());
    step(t, amb);
    tick(t);
  }

 private:
  const Track* find(int id) const { for (auto& k : T_) if (k.id == id) return &k; return nullptr; }
  void go(double t, State to, const std::string& why) {
    log.push_back({t, s_, to, why});
    const bool was = s_ == AMBIGUOUS || s_ == LOST_HOLD, is = to == AMBIGUOUS || to == LOST_HOLD;
    if (is && !was) stop_t_ = t;
    s_ = to; reason_ = why; since_ = t;
    if (!is) { two_tape_ = false; resume_t_ = -1; resume_id_ = -1; }
  }
  static double dist(double ax, double ay, double bx, double by) { return std::hypot(ax - bx, ay - by); }

  void merge(std::vector<Obs>& o) const {
    for (size_t i = 0; i < o.size(); ++i)
      for (size_t j = i + 1; j < o.size();) {
        if (dist(o[i].x, o[i].y, o[j].x, o[j].y) >= P_.merge_dist) { ++j; continue; }
        if (o[j].tape && !o[i].tape) std::swap(o[i], o[j]);
        o[i].geometry |= o[j].geometry;
        if (o[i].color && o[j].color && o[i].color != o[j].color) o[i].color = 0;
        o.erase(o.begin() + j);
      }
  }
  void predict(Track& k, double t) const {
    const double dt = t - k.t_pred;
    if (dt <= 0) return;
    if (t - k.t_seen > P_.coast_after) { const double f = std::exp(-dt / P_.coast_tau); k.vx *= f; k.vy *= f; }  // unseen: do not run off
    k.x += k.vx * dt; k.y += k.vy * dt;
    const double q = P_.accel_std * P_.accel_std;
    const double a = k.P[0][0], b = k.P[0][1], d = k.P[1][1];
    k.P[0][0] = a + 2 * dt * b + dt * dt * d + q * dt * dt * dt * dt / 4;
    k.P[0][1] = k.P[1][0] = b + dt * d + q * dt * dt * dt / 2;
    k.P[1][1] = d + q * dt * dt;
    k.t_pred = t;
  }
  double gate(const Track& k) const {
    return std::clamp(P_.gate_sigma * std::sqrt(k.P[0][0] + P_.meas_std * P_.meas_std), P_.gate_min, P_.gate_max);
  }
  void correct(Track& k, const Obs& o, double t) const {
    const double S = k.P[0][0] + P_.meas_std * P_.meas_std, K0 = k.P[0][0] / S, K1 = k.P[0][1] / S;
    const double ex = o.x - k.x, ey = o.y - k.y;
    k.x += K0 * ex; k.y += K0 * ey; k.vx += K1 * ex; k.vy += K1 * ey;
    const double v = std::hypot(k.vx, k.vy);
    if (v > P_.max_speed) { k.vx *= P_.max_speed / v; k.vy *= P_.max_speed / v; }
    const double p00 = k.P[0][0], p01 = k.P[0][1];
    k.P[0][0] = (1 - K0) * p00; k.P[0][1] = k.P[1][0] = (1 - K0) * p01; k.P[1][1] -= K1 * p01;
    k.t_seen = t; ++k.hits; k.range = o.range;
    if (o.tape) { ++k.tape_hits; k.t_tape = t; }
    if (k.hits == 5) { k.x0 = k.x; k.y0 = k.y; }
    if (k.hits > 5) k.max_move = std::max(k.max_move, dist(k.x, k.y, k.x0, k.y0));
    if (dist(k.x, k.y, k.ax, k.ay) > P_.static_radius) { k.ax = k.x; k.ay = k.y; k.t_anchor = t; }
    ++k.n_color[o.color];
    if (k.id == lock_ && sig_color_ && o.color) {
      if (o.color == sig_color_) { k.t_color = t; k.bad_color = 0; } else ++k.bad_color;
    }
    if (o.height_ok) {
      if (sig_height_ > 0 && k.id == lock_)
        k.bad_height = std::abs(o.height - sig_height_) > heightTol(o.range) ? k.bad_height + 1 : 0;
      k.height += (o.height - k.height) / std::min(++k.n_height, 20);
    }
  }
  // Vest colour of a track, if it was seen often and nearly always the same.
  static int domColor(const Track& k) {
    const int y = k.n_color[1], o = k.n_color[2];
    if (y + o < 5) return 0;
    return y >= 4 * o ? 1 : o >= 4 * y ? 2 : 0;
  }
  double heightTol(double r) const { return P_.height_tol + P_.ring_spacing * r; }

  std::string ambiguity(const Track& L, const std::vector<Obs>& obs) const {
    const double g = gate(L);
    int n = 0;
    for (const auto& o : obs) {
      if (dist(o.x, o.y, L.x, L.y) > g) continue;
      // A known standing tapeless object keeps its own cluster, if it is clearly its own.
      bool clutter = false;
      for (const auto& k : T_)
        if (k.id != lock_ && ((isStatic(k) && !o.tape) || isStaticReflector(k)) && dist(o.x, o.y, k.x, k.y) < 0.25 &&
            dist(o.x, o.y, k.x, k.y) + 0.15 < dist(o.x, o.y, L.x, L.y)) clutter = true;
      n += !clutter;
    }
    if (n >= 2) return "two candidates in the gate";
    for (const auto& k : T_) {  // a crossing person hidden behind the operator leaves no second cluster
      if (k.id == lock_ || isStatic(k) || isStaticReflector(k) || k.hits < 5 || k.t_seen >= t_ - 0.02) continue;
      if (k.tape_hits >= 2 || k.max_move > 0.5)
        if (n == 1 && dist(k.x, k.y, L.x, L.y) < g) return "another person is hidden next to the operator";
    }
    return "";
  }

  void associate(double t, const std::vector<Obs>& obs, bool update_locked) {
    struct Pair { double d; size_t k, o; };
    std::vector<Pair> pairs;
    for (size_t k = 0; k < T_.size(); ++k) {
      if (T_[k].id == lock_ && !update_locked) continue;  // a stopped lock never moves on its own
      const double g = gate(T_[k]);
      for (size_t o = 0; o < obs.size(); ++o) {
        const double d = dist(obs[o].x, obs[o].y, T_[k].x, T_[k].y);
        if (d <= g) pairs.push_back({d, k, o});
      }
    }
    std::sort(pairs.begin(), pairs.end(), [](const Pair& a, const Pair& b) { return a.d < b.d; });
    std::vector<char> ku(T_.size(), 0), ou(obs.size(), 0);
    for (const auto& p : pairs)
      if (!ku[p.k] && !ou[p.o]) { ku[p.k] = ou[p.o] = 1; correct(T_[p.k], obs[p.o], t); }
    for (size_t o = 0; o < obs.size(); ++o) {
      if (ou[o]) continue;
      Track k; k.id = next_id_++;
      k.x = k.ax = k.x0 = obs[o].x; k.y = k.ay = k.y0 = obs[o].y;
      k.t_first = k.t_seen = k.t_pred = k.t_anchor = t; k.hits = 1; k.range = obs[o].range;
      if (obs[o].tape) { k.tape_hits = 1; k.t_tape = t; }
      if (obs[o].height_ok) { k.height = obs[o].height; k.n_height = 1; }
      T_.push_back(k);
    }
  }

  void step(double t, const std::string& amb) {
    if (s_ == LOCKING) return locking(t);
    if (s_ == FOLLOWING) {
      const Track* L = locked();
      if (!L) return release(t, "track disappeared");
      if (!amb.empty()) return stop(t, AMBIGUOUS, amb, *L);
      if (t - L->t_seen > P_.lost_stop) {  // say when the operator was last seen near max_range: likely walked out of it
        char m[96]; std::snprintf(m, sizeof m, "operator not seen (last at %.1f m%s)", L->range,
                                  L->range > P_.max_range - 0.5 ? ", near max_range" : "");
        return stop(t, LOST_HOLD, m, *L);
      }
      if (L->bad_height >= P_.height_bad_scans) return stop(t, AMBIGUOUS, "height does not match the operator", *L);
      if (L->bad_color >= P_.color_bad_scans) return stop(t, AMBIGUOUS, "vest colour does not match the operator", *L);
      if (t - std::max(L->t_tape, L->t_color) > P_.tape_timeout) return stop(t, AMBIGUOUS, "no tape and no vest colour seen", *L);
      if (t - L->t_tape > P_.color_only_max) return stop(t, AMBIGUOUS, "no tape for too long", *L);
    } else if (s_ == AMBIGUOUS || s_ == LOST_HOLD) resume(t);
  }
  void stop(double t, State to, const std::string& why, const Track& L) {
    hx_ = L.x; hy_ = L.y; resume_t_ = -1; resume_id_ = -1;
    go(t, to, why);
  }

  void locking(double t) {
    const double c = std::cos(robot_.yaw), s = std::sin(robot_.yaw);
    int n = 0; const Track* z = nullptr;
    for (const auto& k : T_) {
      if (t - k.t_seen > 0.3) continue;
      const double dx = k.x - robot_.x, dy = k.y - robot_.y, xb = c * dx + s * dy, yb = -s * dx + c * dy;
      if (xb < P_.zone_x_min || xb > P_.zone_x_max || yb < P_.zone_y_min || yb > P_.zone_y_max) continue;
      ++n; z = &k;
    }
    if (n != 1 || z->id != cand_) {
      cand_ = n == 1 ? z->id : -1; cand_t_ = t; cand_tape_ = n == 1 ? z->tape_hits : 0;
      return;
    }
    if (t - cand_t_ < P_.lock_seconds) return;
    if (z->tape_hits - cand_tape_ < P_.lock_min_tape) return;
    if (z->max_move < P_.lock_min_motion) {  // standing still: a post unless vest colour and person height say otherwise
      const bool person = P_.lock_still_ok && domColor(*z) && z->n_height >= 5 &&
                          z->height >= P_.lock_still_h_min && z->height <= P_.lock_still_h_max;
      if (!person) return;
    }
    lock_ = z->id; sig_height_ = z->n_height >= 5 ? z->height : -1;
    sig_color_ = domColor(*z);
    for (auto& k : T_) k.bad_height = k.bad_color = 0;
    go(t, FOLLOWING, "handshake complete");
  }

  // Resume only on one tape-wearing, height-matching person in front of the robot near the last sure position.
  // Two or more tape-wearing people there: the lidar cannot tell them apart. Resume only if the vest colour does
  // (resume_by_color): the candidate clearly in the operator's colour, every other taped person clearly in another.
  // Same colour, or a colour still unknown on a mature track: no automatic resume (new handshake).
  void resume(double t) {
    std::vector<const Track*> taped;
    const double c = std::cos(robot_.yaw), s = std::sin(robot_.yaw);
    for (const auto& k : T_) {
      if (k.id == lock_ || t - k.t_seen > 0.3) continue;
      if (dist(k.x, k.y, hx_, hy_) > P_.reacquire_radius) continue;
      if (isStaticReflector(k)) continue;  // sign or post: never the operator
      if (k.tape_hits >= 2 && t - k.t_tape < P_.tape_timeout) taped.push_back(&k);
    }
    const Track* m = nullptr; bool wait = false;
    if (taped.size() == 1) m = taped[0];
    else if (taped.size() >= 2) {
      bool same = !(P_.resume_by_color && sig_color_);
      for (const Track* k : taped) {
        const int dc = domColor(*k);
        if (dc == sig_color_) { if (m) same = true; m = k; }
        else if (dc == 0) { if (k->hits >= P_.color_mature_hits) same = true; else wait = true; }
      }
      if (same) two_tape_ = true;
      if (!m) wait = true;
    }
    if (two_tape_) { resume_t_ = -1; reason_ = "two people with tape: new handshake needed"; return; }
    bool ok = m && !wait && m->hits >= 5;
    if (ok) {  // in front of the robot
      const double dx = m->x - robot_.x, dy = m->y - robot_.y;
      if (c * dx + s * dy < P_.resume_min_x) { ok = false; reason_ = "candidate behind the robot: no resume"; }
    }
    if (ok && sig_height_ > 0 && m->n_height >= 3) ok = std::abs(m->height - sig_height_) <= heightTol(m->range);
    if (ok && sig_color_ && domColor(*m) && domColor(*m) != sig_color_) ok = false;
    if (ok) for (const auto& k : T_)  // anybody else who could be the operator?
      if (k.id != m->id && k.id != lock_ && k.hits >= 3 && t - k.t_seen < 0.5 && !isStatic(k) && !isStaticReflector(k) &&
          dist(k.x, k.y, m->x, m->y) < gate(*m)) ok = false;
    if (!ok || m->id != resume_id_) { resume_id_ = ok ? m->id : -1; resume_t_ = ok ? t : -1; return; }
    if (t - resume_t_ < P_.resume_seconds) return;
    const int old = lock_; lock_ = m->id;
    T_.erase(std::remove_if(T_.begin(), T_.end(), [&](const Track& k) { return k.id == old; }), T_.end());
    for (auto& k : T_) k.bad_height = k.bad_color = 0;
    go(t, FOLLOWING, taped.size() >= 2 ? "one clear match with tape and the operator's colour" : "one clear match with tape");
  }

  Params P_;
  State s_ = IDLE;
  std::string reason_ = "start";
  double since_ = 0, stop_t_ = 0, t_ = -1;
  Pose2 robot_; bool have_pose_ = false;
  std::vector<Track> T_;
  int next_id_ = 1, lock_ = -1, cand_ = -1, cand_tape_ = 0, resume_id_ = -1;
  double cand_t_ = 0, sig_height_ = -1, resume_t_ = -1, hx_ = 0, hy_ = 0;
  bool two_tape_ = false; int sig_color_ = 0;
};

}  // namespace opt
