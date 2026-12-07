#include <gtest/gtest.h>
#include "follow_goal_updater/follow_goal.hpp"
using namespace fgu;

static Edge rightEdge(double a, double b = 0, double c = 0) { Edge e; e.valid = true; e.conf = 0.9; e.a = a; e.b = b; e.c = c; e.side = 1; return e; }
static Edge leftEdge(double a) { Edge e = rightEdge(a); e.side = 0; return e; }
// road between y = -2 (curb on the right) and y = 4; grass beyond
static Cell road(double, double y) { return y < -2.0 || y > 4.0 ? UNSAFE : SAFE; }

TEST(Corridor, RightEdgeIsOffsetInward) {
  Params P; auto L = corridor(rightEdge(-2.0), P);
  ASSERT_GE(L.size(), 2u); for (auto& p : L) EXPECT_NEAR(p.y, -2.0 + 0.79, 1e-9); }
TEST(Corridor, LeftEdgeIsOffsetInward) {
  Params P; auto L = corridor(leftEdge(3.0), P);
  for (auto& p : L) EXPECT_NEAR(p.y, 3.0 - 0.79, 1e-9); }
TEST(Corridor, CurvedEdgeKeepsTheOffset) {
  Params P; Edge e = rightEdge(-2.0, 0.1, 0.02); auto L = corridor(e, P);
  for (auto& p : L) {  // distance from the corridor point to the edge curve ~ edge_offset
    double best = 1e9; for (double x = -3; x < 20; x += 0.01) best = std::min(best, std::hypot(p.x - x, p.y - (e.a + e.b * x + e.c * x * x)));
    EXPECT_NEAR(best, 0.79, 0.01); } }
TEST(Corridor, LowConfidenceIsNoCorridor) { Params P; Edge e = rightEdge(-2.0); e.conf = 0.3; EXPECT_TRUE(corridor(e, P).empty()); }

TEST(Goal, OnTheCorridorBehindTheOperator) {
  Params P; auto g = computeGoal({8, 0.5}, 1.0, rightEdge(-2.0), road, P);
  ASSERT_FALSE(g.hold) << g.reason; EXPECT_TRUE(g.on_corridor);
  EXPECT_NEAR(g.y, -1.21, 0.01); EXPECT_NEAR(g.x, 8 - 2.5, 0.05); EXPECT_NEAR(g.yaw, 0, 1e-6); }
TEST(Goal, OperatorOnGrassGoalStaysOnRoad) {
  Params P; auto g = computeGoal({8, -3.5}, 1.0, rightEdge(-2.0), road, P);
  ASSERT_FALSE(g.hold); EXPECT_TRUE(g.operator_offroad); EXPECT_GT(g.y, -2.0); }
TEST(Goal, NeverInsideTheStandoff) {
  Params P; for (double x = 0.5; x < 12; x += 0.25) for (double y = -1.5; y < 3.5; y += 0.5) {
    auto g = computeGoal({x, y}, 1.0, rightEdge(-2.0), road, P);
    if (!g.hold) { EXPECT_GE(std::hypot(g.x - x, g.y - y), P.standoff - 1e-9) << x << " " << y; EXPECT_GE(g.x, 0.0); } } }
TEST(Goal, CloseOperatorHolds) { Params P; EXPECT_TRUE(computeGoal({2.0, 0}, 1.0, rightEdge(-2.0), road, P).hold); }
TEST(Goal, InsideStandoffHolds) {
  Params P; auto g = computeGoal({1.0, 0.3}, 1.0, rightEdge(-2.0), road, P); EXPECT_TRUE(g.hold); EXPECT_EQ(g.reason, "operator inside the standoff"); }
TEST(Goal, OperatorBehindHolds) { Params P; EXPECT_TRUE(computeGoal({-4.0, 0}, 1.0, rightEdge(-2.0), road, P).hold); }
TEST(Goal, NoEdgeStraightLine) {
  Params P; Edge e; auto g = computeGoal({6, 2}, 1.0, e, road, P);
  ASSERT_FALSE(g.hold); EXPECT_FALSE(g.on_corridor);
  EXPECT_NEAR(std::hypot(6 - g.x, 2 - g.y), 2.5, 1e-6); EXPECT_NEAR(std::atan2(g.y, g.x), std::atan2(2, 6), 1e-6); }
TEST(Goal, LethalGoalStepsBackTowardTheRobot) {  // a wall across the road at x in [5, 6]
  Params P; auto wall = [](double x, double y) { return (x > 5 && x < 6) || y < -2 ? UNSAFE : SAFE; };
  auto g = computeGoal({8.5, 0}, 1.0, rightEdge(-2.0), wall, P); ASSERT_FALSE(g.hold); EXPECT_LE(g.x, 5.0); }
TEST(Goal, NoSafePoseHolds) {
  Params P; auto none = [](double, double) { return UNKNOWN; };
  auto g = computeGoal({8, 0}, 1.0, rightEdge(-2.0), none, P); EXPECT_TRUE(g.hold); }
TEST(Goal, SpeedLimitFollowsTheOperator) {
  Params P; EXPECT_NEAR(computeGoal({8, 0}, 0.6, rightEdge(-2), road, P).speed_limit, 0.9, 1e-9);
  EXPECT_NEAR(computeGoal({8, 0}, 3.0, rightEdge(-2), road, P).speed_limit, 1.0, 1e-9);
  EXPECT_NEAR(computeGoal({8, 0}, 0.0, rightEdge(-2), road, P).speed_limit, 0.3, 1e-9); }

TEST(Gate, StopsUnlessFollowing) {
  Params P; EXPECT_EQ(gate(0.8, 0.3, false, true, false, {5, 0}, 1.0, P).vx, 0);
  EXPECT_EQ(gate(0.8, 0.3, true, false, false, {5, 0}, 1.0, P).wz, 0);
  EXPECT_EQ(gate(0.8, 0.3, true, true, true, {5, 0}, 1.0, P).vx, 0); }
TEST(Gate, CapsSpeed) { Params P; EXPECT_NEAR(gate(1.5, 0, true, true, false, {8, 0}, 0.9, P).vx, 0.9, 1e-9); }
TEST(Gate, NeverClosesBelowStandoff) {
  Params P; for (double d = 0.5; d < 4; d += 0.1) {
    auto c = gate(1.0, 0, true, true, false, {d, 0}, 1.0, P);
    EXPECT_LE(c.vx, std::max(0.0, (d - P.standoff) / P.gate_lookahead) + 1e-9) << d; } }
TEST(Gate, MayBackAwayInsideStandoff) { Params P; EXPECT_LT(gate(-0.3, 0, true, true, false, {1.0, 0}, 1.0, P).vx, 0); }
TEST(Gate, OperatorBesideDoesNotBlockForward) {  // walking past beside: no approach component
  Params P; EXPECT_NEAR(gate(0.5, 0, true, true, false, {0.0, 1.2}, 1.0, P).vx, 0.5, 1e-9); }
// A simulated follow: robot drives at the gated command toward goals; the distance never drops below standoff.
TEST(Gate, SimulatedApproachKeepsStandoff) {
  Params P; double rx = 0, ox = 6.0;
  for (int i = 0; i < 400; ++i) {
    ox += (i < 200 ? 0.8 : 0.0) * 0.05;  // walks, then stops
    auto c = gate(1.0, 0, true, true, false, {ox - rx, 0}, speedLimit(i < 200 ? 0.8 : 0.0, P), P);
    rx += c.vx * 0.05; EXPECT_GE(ox - rx, P.standoff - 0.02) << i; } }

// The operator's own cells are an obstacle in every costmap: that alone is not "off the road".
TEST(Goal, OperatorOwnCellsAreNotOffroad) {
  Params P; auto withBody = [](double x, double y) { return std::hypot(x - 8, y - 0.5) < 0.3 || y < -2.0 ? UNSAFE : SAFE; };
  auto g = computeGoal({8, 0.5}, 1.0, rightEdge(-2.0), withBody, P); ASSERT_FALSE(g.hold); EXPECT_FALSE(g.operator_offroad); }
TEST(Goal, OperatorOnSidewalkWithoutEdgeIsOffroadByRing) {
  Params P; Edge none; auto g = computeGoal({6, -3.0}, 1.0, none, road, P); EXPECT_TRUE(g.operator_offroad); }
TEST(Goal, StraightLineOperatorBehindHolds) {
  Params P; Edge none; auto g = computeGoal({-4.0, 1.0}, 1.0, none, road, P); EXPECT_TRUE(g.hold); EXPECT_EQ(g.reason, "operator behind the robot"); }
TEST(Goal, StraightLineOperatorBesideNeverGoesBehind) {
  Params P; Edge none; for (double y = -1.9; y <= 3.9; y += 0.5) for (double x = 0; x < 3; x += 0.25) {
    auto g = computeGoal({x, y}, 1.0, none, road, P); if (!g.hold) { EXPECT_GE(g.x, 0.0) << x << " " << y; } } }
