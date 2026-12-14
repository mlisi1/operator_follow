// RC switch -> lock request. A deliberate human flip, never automatic.
// No ROS here: the node feeds it the switch value and the validity of the RC reading.
#pragma once

namespace operator_tracker {

struct RcTriggerParams {
  int rest_value = 0;          // the switch's resting position (Bunker RC: 0 up, 1 middle, 2 down)
  double debounce = 0.3;       // a new value must hold this long before it counts [s]
};

enum class RcEvent { None, Lock };

// Positional switch, one request per flip away from rest:
// - Lock fires once when the stable value leaves rest_value (to any other position).
// - Going back to rest_value only re-arms it: no request. To lock again, flip back to rest, then away again.
// - It must first see the switch at rest: a switch already away from rest at start (or when the RC comes back
//   after an invalid period) never locks until it has been back to rest.
// - Invalid readings (stale CAN feed, RC signal loss, no status) disarm it.
class RcSwitchTrigger {
public:
  explicit RcSwitchTrigger(const RcTriggerParams& p = {}) : p_(p) {}

  RcEvent update(double t, int value, bool valid) {
    changed_ = false;
    if (!valid) { have_ = false; armed_ = false; return RcEvent::None; }
    if (!have_) {
      have_ = true; changed_ = true; stable_ = cand_ = value; cand_t_ = t;
      armed_ = value == p_.rest_value;
      return RcEvent::None;
    }
    if (value != cand_) { cand_ = value; cand_t_ = t; }
    if (cand_ == stable_ || t - cand_t_ < p_.debounce) return RcEvent::None;
    stable_ = cand_;
    changed_ = true;
    if (stable_ == p_.rest_value) { armed_ = true; return RcEvent::None; }
    if (!armed_) return RcEvent::None;
    armed_ = false;
    return RcEvent::Lock;
  }

  bool valid() const { return have_; }
  bool armed() const { return armed_; }          // at rest: the next flip away locks
  bool changed() const { return changed_; }      // the last update changed the stable value (or first reading)
  int stable() const { return stable_; }

private:
  RcTriggerParams p_;
  bool have_ = false, armed_ = false, changed_ = false;
  int stable_ = 0, cand_ = 0;
  double cand_t_ = 0.0;
};

}  // namespace operator_tracker
