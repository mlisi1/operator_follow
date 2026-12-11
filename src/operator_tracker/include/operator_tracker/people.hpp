// Tracks EVERY person in hi-vis clothing. Independent of the operator lock in tracker.hpp, and never
// used to choose who to follow. Pure C++ (no ROS). Positions are in a fixed frame.
//
// A track starts on a person-like lidar cluster. It becomes CONFIRMED when hi-vis evidence (tape or
// vest colour) builds up over several scans AND tape was seen in a few of them. UNSURE: orange but no
// tape yet (often a distant worker), or tape on something that never moved and shows no vest colour
// (post, sign). Yellow without tape counts for nothing: sunlit plants look the same.
//
// Fixtures: spots (fixed frame) where taped clusters WITHOUT a person's shape keep appearing for a long time, never on
// a confirmed person (signs, delineators, plates, reflective furniture). Tape on a shapeless cluster at a fixture is no
// evidence: a confirmed track that ends up on one (its person walked past and on, Crosslab 2026-12-11) expires after
// cue_timeout instead of living on the fixture's tape, and the fixture no longer shows as an unsure person. Person-shaped
// clusters are never fixtures (people standing still for minutes, prato-curva surveyors: 94-99 % person-shaped, the
// Crosslab fixtures 2-7 %), and their tape always counts. Vest colour always counts.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <vector>
#include "operator_tracker/tracker.hpp"  // Obs, Pose2

namespace opt {

enum PersonStatus { CANDIDATE = 0, UNSURE = 1, CONFIRMED = 2 };

struct PeopleParams {
  double accel_std = 2.0, meas_std = 0.15;   // [m/s^2], [m]
  double meas_per_m = 0.01;                  // extra noise per metre of range [m/m]
  double gate_sigma = 3.0, gate_min = 0.40, gate_max = 1.2;  // [std], [m], [m]
  double max_speed = 3.0, max_range = 25.0;  // [m/s], [m]
  double merge_dist = 0.40;                  // closer clusters/tracks are one person [m]
  double gain = 1.0, loss = 0.08, cap = 10;  // evidence per scan with / without a cue, and its limit
  double confirm = 4.0, unconfirm = 0.5;     // evidence levels
  double cue_timeout = 5.0;                  // no tape or colour for this long: no longer confirmed [s]
  int min_tape = 3;                          // scans with tape before confirming
  int min_shape = 3;                         // scans with a person shape before confirming
  double min_motion = 0.6;                   // tape-only tracks must move this far [m]
  double keep = 3.0, keep_unconfirmed = 0.6; // unseen tracks are kept this long [s]
  double coast_after = 0.5, coast_tau = 1.0; // unseen longer than coast_after: velocity decays with coast_tau [s]
  double max_vel_var = 4.0;                  // cap on the velocity variance [m^2/s^2]
  double fixture_cell = 0.5;                 // fixture memory grid [m]; a fixture covers its cell and the 8 around it
  double fixture_age = 10.0;                 // taped clusters seen in a cell over at least this span... [s]
  int fixture_hits = 10;                     // ...in at least this many scans (shapeless, none on a confirmed track)
  double fixture_forget = 60.0;              // no taped cluster in a cell for this long: forgotten [s]
  bool fixtures = true;                      // false: the old behaviour (every tape is evidence)
};

struct Person {
  int id = 0; PersonStatus status = CANDIDATE;
  double x = 0, y = 0, vx = 0, vy = 0, p = 0.05, pv = 0, v = 1.0;  // state and covariance (both axes)
  double t = 0, t_seen = 0, t_first = 0, range = 0, evidence = 0;
  double x0 = 0, y0 = 0, move = 0;
  double t_cue = -1e9;                       // last tape or vest colour
  int hits = 0, shape = 0, tape = 0, n_color[3] = {0, 0, 0};
  double ox[5] = {0, 0, 0, 0, 0}, oy[5] = {0, 0, 0, 0, 0};  // last 5 observed positions (not predictions)
  int color() const { return n_color[1] + n_color[2] < 3 ? 0 : n_color[1] >= 3 * n_color[2] ? 1 : n_color[2] >= 3 * n_color[1] ? 2 : 0; }
};

class PeopleTracker {
 public:
  explicit PeopleTracker(const PeopleParams& p = PeopleParams()) : P_(p) {}
  const std::vector<Person>& people() const { return T_; }
  void reset() { T_.clear(); F_.clear(); t_ = -1; }
  bool atFixture(double x, double y) const {
    if (!P_.fixtures) return false;
    const int64_t cx = cell(x), cy = cell(y);
    for (int64_t dx = -1; dx <= 1; ++dx) for (int64_t dy = -1; dy <= 1; ++dy) {
      auto it = F_.find(key(cx + dx, cy + dy));
      if (it != F_.end() && it->second.n >= P_.fixture_hits && it->second.t_last - it->second.t_first >= P_.fixture_age) return true;
    }
    return false;
  }

  void update(double t, std::vector<Obs> obs) {
    if (t <= t_) { if (t < t_ - 1.0) reset(); else return; }
    t_ = t;
    obs.erase(std::remove_if(obs.begin(), obs.end(), [&](const Obs& o) { return !(o.geometry || o.tape) || o.range > P_.max_range; }), obs.end());
    mergeObs(obs);
    // Tape at a known fixture is no evidence (decided before this scan's own tape is added to the memory).
    std::vector<char> fixed(obs.size(), 0);
    for (size_t o = 0; o < obs.size(); ++o) if (obs[o].tape && !obs[o].geometry && atFixture(obs[o].x, obs[o].y)) fixed[o] = 1;
    for (auto& k : T_) predict(k, t);
    struct Pair { double c; size_t k, o; };
    std::vector<Pair> pairs;
    for (size_t k = 0; k < T_.size(); ++k) for (size_t o = 0; o < obs.size(); ++o) {
      const int ck = T_[k].color();
      if (ck && obs[o].color && ck != obs[o].color) continue;  // a yellow person does not turn orange
      const double d = std::hypot(obs[o].x - T_[k].x, obs[o].y - T_[k].y);
      if (d > gate(T_[k], obs[o].range)) continue;
      // confirmed people choose first; a cue on the cluster is preferred
      pairs.push_back({d + (T_[k].status == CONFIRMED ? 0 : 0.3) + (T_[k].status == CONFIRMED && !obs[o].tape && !obs[o].color ? 0.15 : 0), k, o});
    }
    std::sort(pairs.begin(), pairs.end(), [](const Pair& a, const Pair& b) { return a.c < b.c; });
    std::vector<char> ku(T_.size(), 0), ou(obs.size(), 0);
    std::vector<int> owner(obs.size(), -1);
    for (auto& p : pairs) if (!ku[p.k] && !ou[p.o]) { ku[p.k] = ou[p.o] = 1; owner[p.o] = int(p.k); }
    for (size_t o = 0; o < obs.size(); ++o)
      if (obs[o].tape && !obs[o].geometry && (owner[o] < 0 || T_[owner[o]].status != CONFIRMED)) remember(obs[o], t);
    for (size_t o = 0; o < obs.size(); ++o) if (fixed[o]) obs[o].tape = false;
    for (size_t o = 0; o < obs.size(); ++o) if (owner[o] >= 0) correct(T_[owner[o]], obs[o], t);
    for (size_t o = 0; o < obs.size(); ++o) if (owner[o] < 0) {
      Person k; k.id = next_++; k.x = k.x0 = obs[o].x; k.y = k.y0 = obs[o].y; k.t = k.t_first = t;
      T_.push_back(k); touch(T_.back(), obs[o], t);
    }
    forget(t);
    dropDuplicates();
    T_.erase(std::remove_if(T_.begin(), T_.end(), [&](const Person& k) {
      return t - k.t_seen > (k.status == CONFIRMED ? P_.keep : P_.keep_unconfirmed); }), T_.end());

  }

 private:
  void mergeObs(std::vector<Obs>& o) const {
    for (size_t i = 0; i < o.size(); ++i) for (size_t j = i + 1; j < o.size();) {
      if (std::hypot(o[i].x - o[j].x, o[i].y - o[j].y) >= P_.merge_dist || (o[i].color && o[j].color && o[i].color != o[j].color)) { ++j; continue; }
      if ((o[j].tape || o[j].color) && !(o[i].tape || o[i].color)) std::swap(o[i], o[j]);
      o[i].geometry |= o[j].geometry; o[i].tape |= o[j].tape; if (!o[i].color) o[i].color = o[j].color;
      o.erase(o.begin() + j);
    }
  }
  double r2(double range) const { const double s = P_.meas_std + P_.meas_per_m * range; return s * s; }
  double gate(const Person& k, double range) const { return std::clamp(P_.gate_sigma * std::sqrt(k.p + r2(range)), P_.gate_min, P_.gate_max); }
  void predict(Person& k, double t) const {
    const double dt = t - k.t; if (dt <= 0) return;
    if (t - k.t_seen > P_.coast_after) { const double f = std::exp(-dt / P_.coast_tau); k.vx *= f; k.vy *= f; }  // unseen: slow down, do not fly off
    k.x += k.vx * dt; k.y += k.vy * dt;
    const double q = P_.accel_std * P_.accel_std;
    k.p += 2 * dt * k.pv + dt * dt * k.v + q * std::pow(dt, 4) / 4; k.pv += dt * k.v + q * dt * dt * dt / 2; k.v += q * dt * dt;
    k.v = std::min(k.v, P_.max_vel_var); k.t = t;
  }
  void correct(Person& k, const Obs& o, double t) {
    const double S = k.p + r2(o.range), a = k.p / S, b = k.pv / S, ex = o.x - k.x, ey = o.y - k.y;
    k.x += a * ex; k.y += a * ey; k.vx += b * ex; k.vy += b * ey;
    const double sp = std::hypot(k.vx, k.vy); if (sp > P_.max_speed) { k.vx *= P_.max_speed / sp; k.vy *= P_.max_speed / sp; }
    const double pv = k.pv; k.v -= b * pv; k.pv = (1 - a) * pv; k.p = (1 - a) * k.p;
    touch(k, o, t);
  }
  void touch(Person& k, const Obs& o, double t) {
    if (o.tape || o.color) k.t_cue = t;
    k.t_seen = t; k.range = o.range; ++k.hits; k.shape += o.geometry; k.tape += o.tape; ++k.n_color[o.color];
    // motion: mean of the first 5 observations vs mean of the latest 5. Observed positions only, averaged, so
    // cluster-centre noise at range and coasting predictions do not count as motion (static taped objects).
    k.ox[(k.hits - 1) % 5] = o.x; k.oy[(k.hits - 1) % 5] = o.y;
    if (k.hits >= 5) {
      double mx = 0, my = 0; for (int i = 0; i < 5; ++i) { mx += k.ox[i] / 5; my += k.oy[i] / 5; }
      if (k.hits == 5) { k.x0 = mx; k.y0 = my; } else k.move = std::max(k.move, std::hypot(mx - k.x0, my - k.y0));
    }
    k.evidence = std::clamp(k.evidence + P_.gain * (o.tape + (o.color > 0)) - (o.tape || o.color ? 0 : P_.loss), 0.0, P_.cap);
    const bool seen_color = k.n_color[1] + k.n_color[2] >= 3;
    // No cue for cue_timeout: we no longer know who this is. New id, so a later confirmation (possibly on a person
    // who walked past, curva-1219 93.8 s: orange worker -> yellow operator) is a new person, not an id switch.
    if (k.status == CONFIRMED) { if (t - k.t_cue > P_.cue_timeout) { k.status = CANDIDATE; k.evidence = 0; k.tape = 0; k.n_color[1] = k.n_color[2] = 0; k.id = next_++; } }
    else if (k.evidence >= P_.confirm && k.shape >= P_.min_shape) {
      if (k.tape >= P_.min_tape) k.status = seen_color || k.move >= P_.min_motion ? CONFIRMED : UNSURE;
      else k.status = k.color() == 2 ? UNSURE : CANDIDATE;
    } else if (k.evidence < P_.unconfirm) k.status = CANDIDATE;
  }
  void dropDuplicates() {
    for (size_t i = 0; i < T_.size(); ++i) for (size_t j = i + 1; j < T_.size();) {
      const bool same = std::hypot(T_[i].x - T_[j].x, T_[i].y - T_[j].y) < P_.merge_dist * 0.6 && !(T_[i].color() && T_[j].color() && T_[i].color() != T_[j].color());
      if (!same || (T_[i].t_seen == t_ && T_[j].t_seen == t_)) { ++j; continue; }
      if (T_[j].status > T_[i].status) std::swap(T_[i], T_[j]);
      if (T_[j].t_seen > T_[i].t_seen) { T_[i].x = T_[j].x; T_[i].y = T_[j].y; T_[i].t_seen = T_[j].t_seen; }
      T_.erase(T_.begin() + j);
    }
  }
  struct Cell { double t_first = 0, t_last = 0; int n = 0; };
  int64_t cell(double v) const { return int64_t(std::floor(v / P_.fixture_cell)); }
  static int64_t key(int64_t x, int64_t y) { return (x << 32) ^ (y & 0xffffffff); }
  void remember(const Obs& o, double t) {
    if (!P_.fixtures) return;
    auto& c = F_[key(cell(o.x), cell(o.y))];
    if (c.n == 0) c.t_first = t;
    if (t > c.t_last) { c.t_last = t; ++c.n; }   // one hit per scan
  }
  void forget(double t) {
    if (F_.empty() || t - forgot_ < 5.0) return;
    forgot_ = t;
    for (auto it = F_.begin(); it != F_.end();) it = t - it->second.t_last > P_.fixture_forget ? F_.erase(it) : std::next(it);
  }
  PeopleParams P_; std::vector<Person> T_; double t_ = -1, forgot_ = -1e9; int next_ = 1;
  std::unordered_map<int64_t, Cell> F_;
};
}  // namespace opt
