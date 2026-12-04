#include <gtest/gtest.h>
#include <cmath>
#include "reflective_cluster_detector/detector.hpp"
#include "synthetic.hpp"

using namespace rcd;

namespace {
Params P;

// Height (above flat ground) where ring `k` (0..15) hits an object at horizontal range r.
double ringHeight(int k, double r) { return P.lidar_height + r * std::tan((-15.0 + 2.0 * k) * M_PI / 180.0); }

bool isOperatorCandidate(const Candidate* c) {
  return c && (c->flags & GEOMETRY_OK) && (c->flags & HAS_REFLECTOR);
}
}  // namespace

// A person whose tape is hit by the ring just above the sensor, at several ranges.
// (Thin tape between two rings is invisible in one scan; M0 measured ~50% at 6-15 m.)
class PersonAtRange : public ::testing::TestWithParam<double> {};

TEST_P(PersonAtRange, DetectedWithReflectorAndPlausibleGeometry) {
  const double r = GetParam();
  synth::Scene s;
  s.cyl.push_back(synth::person(r * 0.8, r * 0.6, 1.75, {ringHeight(8, r)}));
  auto out = detect(synth::scan(s), P);
  const Candidate* c = synth::near(out, r * 0.8, r * 0.6);
  ASSERT_NE(c, nullptr) << "range " << r;
  EXPECT_TRUE(c->flags & GEOMETRY_OK) << "range " << r << " reason: " << c->reason << " h=" << c->height
                                      << " w=" << c->width << " bottom=" << c->bottom;
  EXPECT_TRUE(c->flags & HAS_REFLECTOR) << "range " << r << " reason: " << c->reason;
  EXPECT_FALSE(c->flags & SIGN_LIKE);
  EXPECT_FALSE(c->flags & CAR_LIKE);
  if (c->n_rings >= P.fraction_min_rings) {
    EXPECT_LT(c->reflective_fraction, P.max_person_reflective_fraction);
  }
  ASSERT_FALSE(c->bands.empty());
  EXPECT_NEAR(c->bands[0].height, ringHeight(8, r), 0.05);
}
INSTANTIATE_TEST_SUITE_P(Ranges, PersonAtRange, ::testing::Values(1.8, 3.0, 5.0, 8.0, 12.0, 16.0, 22.0));

TEST(Detector, CloseRangeTopTruncatedStillPerson) {
  synth::Scene s;
  s.cyl.push_back(synth::person(1.6, 0.0, 1.80, {1.0}));
  auto out = detect(synth::scan(s), P);
  const Candidate* c = synth::near(out, 1.6, 0.0);
  ASSERT_NE(c, nullptr);
  EXPECT_TRUE(c->flags & TOP_TRUNCATED);
  EXPECT_TRUE(c->flags & GEOMETRY_OK) << c->reason;
}

TEST(Detector, PersonWithoutHiVisIsGeometryOnly) {
  synth::Scene s;
  s.cyl.push_back(synth::person(4.0, -1.0, 1.70, {}));
  auto out = detect(synth::scan(s), P);
  const Candidate* c = synth::near(out, 4.0, -1.0);
  ASSERT_NE(c, nullptr);
  EXPECT_TRUE(c->flags & GEOMETRY_OK);
  EXPECT_FALSE(c->flags & HAS_REFLECTOR);
  EXPECT_EQ(c->reflective_score, 0.0);
}

TEST(Detector, SuitWithSeveralBandsScoresHigherThanVest) {
  const double r = 4.0;
  synth::Scene vest, suit;
  vest.cyl.push_back(synth::person(r, 0.0, 1.75, {ringHeight(8, r)}));
  suit.cyl.push_back(synth::person(r, 0.0, 1.75, {ringHeight(3, r), ringHeight(6, r), ringHeight(8, r), ringHeight(10, r)}));
  auto out_vest = detect(synth::scan(vest), P);
  auto cv = synth::near(out_vest, r, 0.0);
  auto out_suit = detect(synth::scan(suit), P);
  auto cs = synth::near(out_suit, r, 0.0);
  ASSERT_TRUE(isOperatorCandidate(cv));
  ASSERT_TRUE(isOperatorCandidate(cs));
  EXPECT_EQ(cs->bands.size(), 4u);
  EXPECT_GT(cs->reflective_score, cv->reflective_score);
}

TEST(Detector, RoadSignIsNotAnOperator) {
  for (double r : {4.0, 8.0, 14.0}) {
    synth::Scene s;
    s.cyl.push_back({r, 2.0, 0.04, 0.0, 2.6, {}});                                 // pole
    s.box.push_back({r - 0.03, r + 0.03, 1.7, 2.3, 2.0, 2.6, {{2.0, 2.6}}});       // reflective plate
    auto out = detect(synth::scan(s), P);
    const Candidate* c = synth::near(out, r, 2.0, 0.8);
    EXPECT_FALSE(isOperatorCandidate(c)) << "range " << r;
  }
}

TEST(Detector, DelineatorPostIsNotAnOperator) {
  synth::Scene s;
  s.box.push_back({6.0, 6.1, -2.05, -1.95, 0.0, 1.0, {{0.75, 0.95}}});
  auto out = detect(synth::scan(s), P);
  EXPECT_FALSE(isOperatorCandidate(synth::near(out, 6.05, -2.0)));
}

TEST(Detector, CarWithPlateIsCarLike) {
  synth::Scene s;
  // car seen from behind/side, plate at the rear (x = 6)
  s.box.push_back({6.0, 10.2, -0.9, 0.9, 0.2, 1.5, {{0.35, 0.47}}});
  auto out = detect(synth::scan(s), P);
  const Candidate* c = synth::near(out, 8.0, 0.0, 2.5);
  ASSERT_NE(c, nullptr);
  EXPECT_TRUE(c->flags & CAR_LIKE);
  EXPECT_FALSE(isOperatorCandidate(c));
}

TEST(Detector, TwoPeopleSideBySideAreSeparate) {
  // operator and a bystander 0.75 m apart (centre to centre), 5 m ahead
  synth::Scene s;
  s.cyl.push_back(synth::person(5.0, 0.375, 1.75, {ringHeight(8, 5.0)}));
  s.cyl.push_back(synth::person(5.0, -0.375, 1.80, {}));
  auto out = detect(synth::scan(s), P);
  const Candidate* a = synth::near(out, 5.0, 0.375, 0.3);
  const Candidate* b = synth::near(out, 5.0, -0.375, 0.3);
  ASSERT_NE(a, nullptr);
  ASSERT_NE(b, nullptr);
  EXPECT_NE(a, b);
  EXPECT_TRUE(isOperatorCandidate(a));
  EXPECT_FALSE(b->flags & HAS_REFLECTOR);
}

TEST(Detector, PersonOnLowerGroundKeepsLegStripe) {
  // the M0 case (strada 160 s): ground ahead 0.4 m lower than under the robot; a low leg stripe
  // must still count as a body band, and the height must be measured from the lower ground
  synth::Scene s;
  s.drop = 0.4; s.drop_r1 = 2.5; s.drop_r2 = 4.5;
  const double r = 6.0, gz = -0.4;
  const double leg = s.lidar_height + r * std::tan(-9.0 * M_PI / 180.0);  // ring 3, absolute z
  synth::Cylinder c = synth::person(r, 0.0, 1.75, {});
  c.z0 = gz; c.z1 = gz + 1.75; c.refl.push_back({leg - 0.025, leg + 0.025});
  s.cyl.push_back(c);
  auto out = detect(synth::scan(s), P);
  const Candidate* d = synth::near(out, r, 0.0);
  ASSERT_NE(d, nullptr);
  EXPECT_TRUE(d->flags & GEOMETRY_OK) << d->reason << " h=" << d->height;
  EXPECT_TRUE(d->flags & HAS_REFLECTOR) << d->reason;
  ASSERT_FALSE(d->bands.empty());
  EXPECT_NEAR(d->bands[0].height, leg - gz, 0.06);
  EXPECT_NEAR(d->ground_z, gz, 0.06);
}

TEST(Ground, ScanLineGroundFollowsSlopeAndIgnoresObjects) {
  std::vector<Point> pts;
  for (double x = 1; x < 20; x += 0.25)
    for (double y = -3; y < 3; y += 0.25) pts.push_back({float(x), float(y), float(-0.05 * x), 10, 0});
  pts.push_back({10.0f, 0.0f, float(-0.5 + 1.0), 10, 0});  // object 1 m above the sloped ground
  pts.push_back({10.0f, 0.0f, float(-0.5 + 0.4), 10, 0});
  auto hag = groundHeightScanLine(pts, P);
  for (size_t k = 0; k + 2 < pts.size(); ++k) EXPECT_LT(std::fabs(hag[k]), 0.06);
  EXPECT_NEAR(hag[pts.size() - 2], 1.0, 0.06);
  EXPECT_NEAR(hag.back(), 0.4, 0.06);
}

TEST(Ground, UnseenGroundBehindCloseObjectUsesRobotGround) {
  // only an object at 1.8 m in this direction: its lowest point must not become the ground
  std::vector<Point> pts;
  for (double z = 0.5; z < 1.5; z += 0.15) pts.push_back({1.8f, 0.0f, float(z), 10, 0});
  auto hag = groundHeightScanLine(pts, P);
  EXPECT_NEAR(hag.front(), 0.5, 1e-3);  // ground at the robot is z = 0 (Params::robot_ground_z)
}

TEST(StaticMemory, SignAccumulatesWalkerDoesNot) {
  StaticReflectorMemory m(0.5, 1.5, 5.0);
  double t = 0;
  for (int k = 0; k < 50; ++k, t += 0.1) {
    m.add(t, {{10.1, 3.1}});                 // sign
    m.add(t, {{2.0 + 0.12 * k, -1.0}});       // person walking 1.2 m/s
  }
  t -= 0.1;
  EXPECT_GT(m.staticSeconds(t, {{10.1, 3.1}}), 4.5);
  EXPECT_LT(m.staticSeconds(t, {{2.0 + 0.12 * 49, -1.0}}), 0.6);
}

TEST(StaticMemory, PauseResetsAndForgetPrunes) {
  StaticReflectorMemory m(0.5, 1.0, 3.0);
  m.add(0.0, {{1, 1}});
  m.add(0.5, {{1, 1}});
  m.add(3.0, {{1, 1}});  // 2.5 s pause > max_gap: presence restarts
  EXPECT_NEAR(m.staticSeconds(3.0, {{1, 1}}), 0.0, 1e-9);
  EXPECT_EQ(m.staticSeconds(4.5, {{1, 1}}), 0.0);  // no recent hit
  m.prune(10.0);
  EXPECT_EQ(m.size(), 0u);
}
