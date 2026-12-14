// RC switch -> lock / release requests. A deliberate human flip, never automatic.
// No ROS here: the node feeds it the switch value and the validity of the RC reading.
#pragma once

namespace operator_tracker {

struct RcTriggerParams {
  int lock_value = 2;          // switch value that requests a lock (Bunker RC: 0 up, 1 middle, 2 down)
  int release_value = 0;       // switch value that requests a release (-1: never release)
  double debounce = 0.3;       // a new value must hold this long before it counts [s]
};

enum class RcEvent { None, Lock, Release };

// Edge detector on one RC switch.
// - The first valid reading after start or after an invalid period is only remembered: a switch that is
//   already down at start (or when the RC comes back) never locks.
// - Invalid readings (stale CAN feed, RC signal loss, no status) reset it.
// - Lock fires when the stable value becomes lock_value; release when it becomes release_value.
class RcSwitchTrigger {
public:
  explicit RcSwitchTrigger(const RcTriggerParams& p = {}) : p_(p) {}

  RcEvent update(double t, int value, bool valid) {
    if (!valid) { have_ = false; return RcEvent::None; }
    if (!have_) { have_ = true; stable_ = value; cand_ = value; cand_t_ = t; return RcEvent::None; }
    if (value != cand_) { cand_ = value; cand_t_ = t; }
    if (cand_ == stable_ || t - cand_t_ < p_.debounce) return RcEvent::None;
    stable_ = cand_;
    if (stable_ == p_.lock_value) return RcEvent::Lock;
    if (p_.release_value >= 0 && stable_ == p_.release_value) return RcEvent::Release;
    return RcEvent::None;
  }

  bool armed() const { return have_; }

private:
  RcTriggerParams p_;
  bool have_ = false;
  int stable_ = 0, cand_ = 0;
  double cand_t_ = 0.0;
};

}  // namespace operator_tracker
