#include <gtest/gtest.h>

#include "operator_tracker/rc_trigger.hpp"

using namespace operator_tracker;

namespace {
constexpr int UP = 0, MID = 1, DOWN = 2;
// Feed `value` at 50 Hz from t0 for `dur` seconds; return the events seen.
struct Feed {
  RcSwitchTrigger trig;
  int locks = 0, releases = 0;
  double t = 0.0;
  void run(int value, double dur, bool valid = true) {
    for (double end = t + dur; t < end - 1e-9; t += 0.02) {
      const RcEvent e = trig.update(t, value, valid);
      locks += e == RcEvent::Lock;
      releases += e == RcEvent::Release;
    }
  }
};
}  // namespace

TEST(RcTrigger, FlipDownLocksOnceUpReleases) {
  Feed f;
  f.run(UP, 1.0);
  f.run(DOWN, 2.0);
  EXPECT_EQ(f.locks, 1);
  EXPECT_EQ(f.releases, 0);
  f.run(UP, 1.0);
  EXPECT_EQ(f.releases, 1);
  f.run(DOWN, 1.0);
  EXPECT_EQ(f.locks, 2);
}

TEST(RcTrigger, AlreadyDownAtStartNeverLocks) {
  Feed f;
  f.run(DOWN, 3.0);
  EXPECT_EQ(f.locks, 0);
}

TEST(RcTrigger, ShortBlipIsDebounced) {
  Feed f;
  f.run(UP, 1.0);
  f.run(DOWN, 0.2);  // < 0.3 s
  f.run(UP, 1.0);
  EXPECT_EQ(f.locks, 0);
  EXPECT_EQ(f.releases, 0);
}

TEST(RcTrigger, InvalidReadingsResetAndNeverFire) {
  Feed f;
  f.run(UP, 1.0);
  f.run(DOWN, 2.0, false);  // flipped while the RC reading is invalid (RC loss, stale CAN)
  EXPECT_EQ(f.locks, 0);
  f.run(DOWN, 2.0);  // valid again, already down: only remembered
  EXPECT_EQ(f.locks, 0);
  f.run(UP, 1.0);
  f.run(DOWN, 1.0);
  EXPECT_EQ(f.locks, 1);
}

TEST(RcTrigger, InvalidThenUpGivesNoRelease) {
  Feed f;
  f.run(UP, 1.0);
  f.run(DOWN, 1.0);
  f.run(UP, 1.0, false);  // transmitter reset to all-up while invalid
  f.run(UP, 1.0);
  EXPECT_EQ(f.locks, 1);
  EXPECT_EQ(f.releases, 0);
}

TEST(RcTrigger, MiddleIsNeitherLockNorRelease) {
  Feed f;
  f.run(UP, 1.0);
  f.run(MID, 1.0);
  EXPECT_EQ(f.locks + f.releases, 0);
  f.run(DOWN, 1.0);
  EXPECT_EQ(f.locks, 1);
}

TEST(RcTrigger, ReleaseDisabled) {
  RcTriggerParams p;
  p.release_value = -1;
  Feed f{RcSwitchTrigger(p)};
  f.run(UP, 1.0);
  f.run(DOWN, 1.0);
  f.run(UP, 1.0);
  EXPECT_EQ(f.locks, 1);
  EXPECT_EQ(f.releases, 0);
}
