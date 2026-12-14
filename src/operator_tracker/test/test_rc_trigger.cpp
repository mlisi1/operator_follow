#include <gtest/gtest.h>

#include "operator_tracker/rc_trigger.hpp"

using namespace operator_tracker;

namespace {
constexpr int UP = 0, MID = 1, DOWN = 2;
// Feed `value` at 50 Hz for `dur` seconds; count the lock requests.
struct Feed {
  RcSwitchTrigger trig;
  int locks = 0;
  double t = 0.0;
  void run(int value, double dur, bool valid = true) {
    for (double end = t + dur; t < end - 1e-9; t += 0.02) locks += trig.update(t, value, valid) == RcEvent::Lock;
  }
};
}  // namespace

TEST(RcTrigger, FlipAwayLocksOnceBackToRestOnlyRearms) {
  Feed f;
  f.run(UP, 1.0);
  EXPECT_TRUE(f.trig.armed());
  f.run(DOWN, 2.0);
  EXPECT_EQ(f.locks, 1);
  EXPECT_FALSE(f.trig.armed());
  f.run(UP, 1.0);  // back to rest: no request, re-armed
  EXPECT_EQ(f.locks, 1);
  EXPECT_TRUE(f.trig.armed());
  f.run(DOWN, 1.0);
  EXPECT_EQ(f.locks, 2);
}

TEST(RcTrigger, StayingAwayNeverRepeats) {
  Feed f;
  f.run(UP, 1.0);
  f.run(DOWN, 10.0);
  EXPECT_EQ(f.locks, 1);
}

TEST(RcTrigger, AwayAtStartNeedsRestFirst) {
  Feed f;
  f.run(DOWN, 3.0);
  EXPECT_EQ(f.locks, 0);
  EXPECT_FALSE(f.trig.armed());
  f.run(UP, 1.0);
  EXPECT_EQ(f.locks, 0);
  f.run(DOWN, 1.0);
  EXPECT_EQ(f.locks, 1);
}

TEST(RcTrigger, ShortBlipIsDebounced) {
  Feed f;
  f.run(UP, 1.0);
  f.run(DOWN, 0.2);  // < 0.3 s
  f.run(UP, 1.0);
  EXPECT_EQ(f.locks, 0);
  EXPECT_TRUE(f.trig.armed());
}

TEST(RcTrigger, InvalidReadingsDisarm) {
  Feed f;
  f.run(UP, 1.0);
  f.run(DOWN, 2.0, false);  // flipped while the RC reading is invalid (RC loss, stale CAN)
  EXPECT_EQ(f.locks, 0);
  f.run(DOWN, 2.0);  // valid again, already away from rest: not armed
  EXPECT_EQ(f.locks, 0);
  f.run(UP, 1.0);
  f.run(DOWN, 1.0);
  EXPECT_EQ(f.locks, 1);
}

TEST(RcTrigger, AnyPositionAwayFromRestLocks) {
  Feed f;
  f.run(UP, 1.0);
  f.run(MID, 1.0);
  EXPECT_EQ(f.locks, 1);
  f.run(DOWN, 1.0);  // still away from rest: no second request
  EXPECT_EQ(f.locks, 1);
}

TEST(RcTrigger, RestDown) {
  RcTriggerParams p;
  p.rest_value = DOWN;
  Feed f{RcSwitchTrigger(p)};
  f.run(DOWN, 1.0);
  f.run(UP, 1.0);
  EXPECT_EQ(f.locks, 1);
  f.run(DOWN, 1.0);
  EXPECT_EQ(f.locks, 1);
}
