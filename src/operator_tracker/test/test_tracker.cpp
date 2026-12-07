#include <gtest/gtest.h>
#include "operator_tracker/tracker.hpp"
using namespace opt;
struct Sim {
  Tracker k; double t = 0;
  static Obs person(double x, double y, bool tape, double h = 1.75, int col = 0) {
    Obs o; o.x = x; o.y = y; o.range = std::hypot(x, y); o.height = h; o.geometry = true; o.tape = tape; o.color = col; o.height_ok = true; return o;
  }
  void step(std::vector<Obs> o) { t += 0.1; k.update(t, Pose2{}, o); }
  int color = 0;
  void lock() {  // walk in from 4 m, stand at 2 m
    k.requestLock(0.05);
    for (int i = 0; i < 20; ++i) step({person(4 - 0.1 * i, 0, true, 1.75, color)});
    for (int i = 0; i < 30; ++i) step({person(2, 0, true, 1.75, color)});
  }
};
TEST(Lock, WalkInAndStand) { Sim s; s.lock(); EXPECT_EQ(s.k.state(), FOLLOWING); }
TEST(Lock, NeverWithoutRequest) {
  Sim s; for (int i = 0; i < 60; ++i) s.step({Sim::person(4 - std::min(2.0, 0.1 * i), 0, true)});
  EXPECT_EQ(s.k.state(), IDLE); }
TEST(Lock, PostIsRejected) {
  Sim s; s.k.requestLock(0.05); for (int i = 0; i < 100; ++i) s.step({Sim::person(2, 0, true)});
  EXPECT_EQ(s.k.state(), LOCKING); }
TEST(Lock, TwoInZone) {
  Sim s; s.k.requestLock(0.05);
  for (int i = 0; i < 100; ++i) { double x = 4 - std::min(2.0, 0.1 * i); s.step({Sim::person(x, 0.5, true), Sim::person(x, -0.5, false)}); }
  EXPECT_EQ(s.k.state(), LOCKING); }
TEST(Lock, NoTape) {
  Sim s; s.k.requestLock(0.05); for (int i = 0; i < 100; ++i) s.step({Sim::person(4 - std::min(2.0, 0.1 * i), 0, false)});
  EXPECT_EQ(s.k.state(), LOCKING); }
TEST(Follow, WalkingWithTapeGaps) {
  Sim s; s.lock();
  for (int i = 0; i < 60; ++i) s.step({Sim::person(2 + 0.12 * i, 0, i % 8 == 0)});
  ASSERT_EQ(s.k.state(), FOLLOWING); EXPECT_NEAR(s.k.locked()->x, 2 + .12 * 59, .2); }
TEST(Follow, NoTapeStops) {
  Sim s; s.lock(); for (int i = 0; i < 30; ++i) s.step({Sim::person(2, 0, false)});
  EXPECT_EQ(s.k.state(), AMBIGUOUS); }
TEST(Follow, CrossingStrangerWithTapeStopsAndNeverResumes) {
  Sim s; s.lock(); bool stopped = false;
  for (int i = 0; i < 60; ++i) {
    s.step({Sim::person(2, 0, true), Sim::person(2, -3 + 0.1 * i, true)}); stopped |= s.k.state() == AMBIGUOUS;
    if (stopped) { EXPECT_NE(s.k.state(), FOLLOWING); } }
  EXPECT_TRUE(stopped);
  for (int i = 0; i < 30; ++i) s.step({Sim::person(2, 0, true)});
  EXPECT_NE(s.k.state(), FOLLOWING); }
TEST(Follow, CrossingWithoutTapeResumesOnOperator) {
  Sim s; s.lock(); bool stopped = false;
  for (int i = 0; i < 60; ++i) { s.step({Sim::person(2, 0, true), Sim::person(2, -3 + 0.1 * i, false)}); stopped |= s.k.state() == AMBIGUOUS; }
  EXPECT_TRUE(stopped);
  for (int i = 0; i < 20; ++i) s.step({Sim::person(2, 0, true), Sim::person(2, 3, false)});
  ASSERT_EQ(s.k.state(), FOLLOWING); EXPECT_NEAR(s.k.locked()->y, 0, .3); }
TEST(Follow, LostStopsThenDrops) {
  Sim s; s.lock(); for (int i = 0; i < 13; ++i) s.step({});
  EXPECT_EQ(s.k.state(), LOST_HOLD);
  for (int i = 0; i < 110; ++i) s.step({});
  EXPECT_EQ(s.k.state(), IDLE); EXPECT_EQ(s.k.lockedId(), -1); }
TEST(Follow, LostAndBack) {
  Sim s; s.lock(); for (int i = 0; i < 20; ++i) s.step({});
  for (int i = 0; i < 20; ++i) s.step({Sim::person(2.5, 0, true)});
  EXPECT_EQ(s.k.state(), FOLLOWING); }
TEST(Follow, LostThenShorterPersonIsRejected) {
  Sim s; s.lock(); for (int i = 0; i < 20; ++i) s.step({});
  for (int i = 0; i < 40; ++i) s.step({Sim::person(2.5, 0, true, 1.3)});
  EXPECT_EQ(s.k.state(), LOST_HOLD); }
TEST(Follow, FarPersonWithTapeIsNotPickedUp) {
  Sim s; s.lock(); for (int i = 0; i < 50; ++i) s.step({Sim::person(6, 3, true)});
  EXPECT_EQ(s.k.state(), LOST_HOLD); }
TEST(Follow, InputStops) { Sim s; s.lock(); s.k.tick(s.t + 0.6); EXPECT_EQ(s.k.state(), LOST_HOLD); }
TEST(Follow, OdometryJumpDropsLock) {
  Sim s; s.lock(); s.t += .1; s.k.update(s.t, Pose2{5, 0, 0}, {Sim::person(2, 0, true)});
  EXPECT_EQ(s.k.state(), IDLE); }
TEST(Follow, StandingClutterIsNotARival) {
  Sim s; s.k.requestLock(.05);
  for (int i = 0; i < 20; ++i) s.step({Sim::person(4 - 0.1 * i, 0, true), Sim::person(5, 1.5, false)});
  for (int i = 0; i < 30; ++i) s.step({Sim::person(2, 0, true), Sim::person(5, 1.5, false)});
  ASSERT_EQ(s.k.state(), FOLLOWING);
  for (int i = 0; i < 60; ++i) {
    s.step({Sim::person(2 + .1 * i, std::min(1.0, .1 * i), true), Sim::person(5, 1.5, false)});
    EXPECT_EQ(s.k.state(), FOLLOWING); } }
TEST(Color, ReplacesTapeForAWhileOnly) {
  Sim s; s.color = 1; s.lock(); for (int i = 0; i < 100; ++i) s.step({Sim::person(2, 0, false, 1.75, 1)});
  EXPECT_EQ(s.k.state(), FOLLOWING);
  for (int i = 0; i < 60; ++i) s.step({Sim::person(2, 0, false, 1.75, 1)});
  EXPECT_NE(s.k.state(), FOLLOWING); }
TEST(Color, WrongColorStops) {
  Sim s; s.color = 1; s.lock(); for (int i = 0; i < 4; ++i) s.step({Sim::person(2, 0, true, 1.75, 2)});
  EXPECT_EQ(s.k.state(), AMBIGUOUS);
  for (int i = 0; i < 60; ++i) s.step({Sim::person(2, 0, true, 1.75, 2)});
  EXPECT_NE(s.k.state(), FOLLOWING); }
TEST(Color, AloneNeverLocks) {
  Sim s; s.k.requestLock(.05); for (int i = 0; i < 100; ++i) s.step({Sim::person(4 - std::min(2.0, .1 * i), 0, false, 1.75, 1)});
  EXPECT_EQ(s.k.state(), LOCKING); }
TEST(Color, AloneNeverResumes) {
  Sim s; s.color = 1; s.lock(); for (int i = 0; i < 20; ++i) s.step({});
  for (int i = 0; i < 50; ++i) s.step({Sim::person(2, 0, false, 1.75, 1)});
  EXPECT_EQ(s.k.state(), LOST_HOLD); }
// While the operator is unseen there is no goal, and the prediction does not run off.
TEST(Follow, NoGoalWhileUnseenAndNoRunaway) {
  Sim s; s.lock(); ASSERT_EQ(s.k.state(), FOLLOWING);
  for (int i = 0; i < 20; ++i) s.step({Sim::person(2 + 0.15 * i, 0, true)});  // walking away at 1.5 m/s
  EXPECT_TRUE(s.k.goalValid(s.t));
  const double x0 = s.k.locked()->x;
  s.step({}); EXPECT_TRUE(s.k.goalValid(s.t));   // one missing scan: still fine
  for (int i = 0; i < 4; ++i) s.step({});
  EXPECT_EQ(s.k.state(), FOLLOWING); EXPECT_FALSE(s.k.goalValid(s.t));
  for (int i = 0; i < 5; ++i) s.step({});
  ASSERT_TRUE(s.k.locked());
  EXPECT_LT(s.k.locked()->x - x0, 1.0);  // ~1 s unseen at 1.5 m/s: undamped would be 1.5 m
  s.step({}); s.step({}); EXPECT_EQ(s.k.state(), LOST_HOLD);
}
// strada 93.2 s and 151.7 s: the operator walked past max_range (15 m) of a robot that was not following.
TEST(Lost, WalkingPastMaxRangeSaysSo) {
  Sim s; s.lock(); double x = 2;
  for (int i = 0; i < 150; ++i) { x += 0.12; s.step({Sim::person(x, 0, i % 3 == 0)}); }
  EXPECT_EQ(s.k.state(), LOST_HOLD); EXPECT_NE(s.k.reason().find("near max_range"), std::string::npos) << s.k.reason(); }
TEST(Lost, VanishingCloseDoesNotBlameRange) {
  Sim s; s.lock(); for (int i = 0; i < 20; ++i) s.step({});
  EXPECT_EQ(s.k.state(), LOST_HOLD); EXPECT_EQ(s.k.reason().find("near max_range"), std::string::npos) << s.k.reason(); }
// The operator walks in front; a hi-vis person behind the robot (safety technician) never takes the lock.
TEST(Resume, CandidateBehindTheRobotIsRefused) {
  Sim s; s.lock();
  for (int i = 0; i < 20; ++i) s.step({Sim::person(2 - 0.07 * i, 0.05 * i, true)});  // operator walks to beside the robot
  for (int i = 0; i < 15; ++i) s.step({});                                       // lost
  ASSERT_EQ(s.k.state(), LOST_HOLD);
  for (int i = 0; i < 40; ++i) s.step({Sim::person(-0.4, 1.0, true)});          // taped person just behind
  EXPECT_EQ(s.k.state(), LOST_HOLD); }
TEST(Resume, SameCandidateInFrontResumes) {
  Sim s; s.lock();
  for (int i = 0; i < 20; ++i) s.step({Sim::person(2 - 0.07 * i, 0.05 * i, true)});
  for (int i = 0; i < 15; ++i) s.step({});
  for (int i = 0; i < 40; ++i) s.step({Sim::person(0.9, 1.0, true)});
  EXPECT_EQ(s.k.state(), FOLLOWING); }
// curva-1219 69-80 s: the yellow operator and an orange worker with tape met, then parted. Before: never resumed.
// A taped worker crosses through the operator, then stands 1.6 m away.
static void crossThenPart(Sim& s, int opc, int other) {
  bool stopped = false;
  for (int i = 0; i < 46; ++i) { s.step({Sim::person(2, 0, true, 1.75, opc), Sim::person(2, -3 + 0.1 * i, true, 1.75, other)}); stopped |= s.k.state() == AMBIGUOUS; }
  EXPECT_TRUE(stopped);
  for (int i = 0; i < 40; ++i) s.step({Sim::person(2, 0, true, 1.75, opc), Sim::person(2, 1.6, true, 1.75, other)});
}
TEST(Resume, ColourTellsTwoTapedPeopleApart) {
  Sim s; s.color = 1; s.lock(); ASSERT_EQ(s.k.signatureColor(), 1);
  crossThenPart(s, 1, 2);
  ASSERT_EQ(s.k.state(), FOLLOWING); EXPECT_NEAR(s.k.locked()->y, 0, .3); }
TEST(Resume, SameColourNeverResumes) { Sim s; s.color = 1; s.lock(); crossThenPart(s, 1, 1); EXPECT_NE(s.k.state(), FOLLOWING); }
TEST(Resume, ColourlessOtherNeverResumes) {  // sunlit vest: no colour for many scans, could be the operator's colour
  Sim s; s.color = 1; s.lock(); crossThenPart(s, 1, 0); EXPECT_NE(s.k.state(), FOLLOWING); }
TEST(Resume, OperatorColourUnknownNeverResumes) { Sim s; s.lock(); crossThenPart(s, 0, 2); EXPECT_NE(s.k.state(), FOLLOWING); }
// Static reflectors (sign, delineator post with tape): never resume the lock, not a rival in the gate.
TEST(StaticReflector, PostNearLostOperatorNeverResumes) {
  Sim s; s.lock();
  for (int i = 0; i < 70; ++i) s.step({Sim::person(2, 0, true), Sim::person(2.2, 1.2, true)});  // post beside him
  for (int i = 0; i < 15; ++i) s.step({Sim::person(2.2, 1.2, true)});                           // operator gone
  ASSERT_EQ(s.k.state(), LOST_HOLD);
  for (int i = 0; i < 60; ++i) s.step({Sim::person(2.2, 1.2, true)});
  EXPECT_NE(s.k.state(), FOLLOWING); }
TEST(StaticReflector, WalkingPastAPostDoesNotStop) {
  Sim s; s.lock();
  for (int i = 0; i < 60; ++i) s.step({Sim::person(2, 0, true), Sim::person(3.0, 0.45, true)});  // post ahead-left
  for (int i = 0; i < 30; ++i) { s.step({Sim::person(2 + 0.05 * i, 0, true), Sim::person(3.0, 0.45, true)}); EXPECT_EQ(s.k.state(), FOLLOWING) << i; }
}
// Handshake on an operator who waits standing still: tape + clear vest colour + person height. Posts still rejected.
TEST(Lock, StandingOperatorWithVestLocks) {
  Sim s; s.k.requestLock(0.05); for (int i = 0; i < 60; ++i) s.step({Sim::person(2, 0, true, 1.75, 2)});
  EXPECT_EQ(s.k.state(), FOLLOWING); }
TEST(Lock, StandingWithoutColourIsAPost) {
  Sim s; s.k.requestLock(0.05); for (int i = 0; i < 60; ++i) s.step({Sim::person(2, 0, true, 1.75, 0)});
  EXPECT_EQ(s.k.state(), LOCKING); }
TEST(Lock, StandingOrangeBarrierIsNotAPerson) {  // road-works barrier: orange, tape, ~1 m high
  Sim s; s.k.requestLock(0.05); for (int i = 0; i < 60; ++i) s.step({Sim::person(2, 0, true, 1.0, 2)});
  EXPECT_EQ(s.k.state(), LOCKING); }
