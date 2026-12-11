#include <gtest/gtest.h>
#include <fstream>
#include <sstream>
#include <string>
#include "operator_tracker/people.hpp"
using namespace opt;
static Obs ob(double x, double y, bool tape, int col = 0) { Obs o; o.x = x; o.y = y; o.range = std::hypot(x, y); o.geometry = true; o.tape = tape; o.color = col; return o; }
static std::vector<Person> conf(const PeopleTracker& k) { std::vector<Person> v; for (auto& p : k.people()) if (p.status == CONFIRMED) v.push_back(p); return v; }
TEST(People, ThreeWorkersAllConfirmed) { PeopleTracker k;
  for (int i = 1; i < 50; ++i) k.update(.1 * i, {ob(5, i * .05, i % 3 == 0, 1), ob(9, 2, i % 4 == 0, 2), ob(12 - i * .05, -3, i % 4 == 0, 2)});
  EXPECT_EQ(conf(k).size(), 3u); }
TEST(People, SunlitPlantIsNot) { PeopleTracker k; for (int i = 1; i < 80; ++i) k.update(.1 * i, {ob(8, 1, false, 1)}); EXPECT_EQ(k.people()[0].status, CANDIDATE); }
TEST(People, OrangeWithoutTapeIsProbable) { PeopleTracker k; for (int i = 1; i < 80; ++i) k.update(.1 * i, {ob(8, 1, false, 2)}); EXPECT_EQ(k.people()[0].status, UNSURE); }
TEST(People, TapedPostIsNotConfirmed) { PeopleTracker k; for (int i = 1; i < 80; ++i) k.update(.1 * i, {ob(8, 1, true)}); EXPECT_EQ(k.people()[0].status, UNSURE); }
TEST(People, PlainPersonIsNot) { PeopleTracker k; for (int i = 1; i < 80; ++i) k.update(.1 * i, {ob(8, i * .1, false)}); EXPECT_TRUE(conf(k).empty()); }
TEST(People, CrossingDifferentColoursKeepIds) { PeopleTracker k; int y = 0, o = 0;
  for (int i = 1; i < 80; ++i) { k.update(.1 * i, {ob(6, -4 + .1 * i, i % 2, 1), ob(6.5, 4 - .1 * i, i % 2, 2)});
    if (i == 30) for (auto& p : conf(k)) (p.color() == 1 ? y : o) = p.id; }
  auto c = conf(k); ASSERT_EQ(c.size(), 2u); for (auto& p : c) EXPECT_EQ(p.id, p.color() == 1 ? y : o); }
TEST(People, ShortOcclusionKeepsId) { PeopleTracker k; int id = 0;
  for (int i = 1; i < 60; ++i) { if (i > 30 && i < 45) k.update(.1 * i, {}); else k.update(.1 * i, {ob(6, 1, i % 2, 1)}); if (i == 29) id = conf(k).at(0).id; }
  ASSERT_EQ(conf(k).size(), 1u); EXPECT_EQ(conf(k)[0].id, id); }
TEST(People, NoCueForLongIsNoLongerConfirmed) { PeopleTracker k; for (int i = 1; i < 40; ++i) k.update(.1 * i, {ob(6, i * .05, true, 1)});
  EXPECT_EQ(conf(k).size(), 1u); for (int i = 40; i < 100; ++i) k.update(.1 * i, {ob(6, 2, false)}); EXPECT_TRUE(conf(k).empty()); }
// Rear depth in the lidar blind wedge gives shape + vest colour, never tape.
TEST(People, ConfirmedWorkerWalksThroughBlindWedgeKeepsId) { PeopleTracker k; int id = 0;
  for (int i = 1; i < 40; ++i) k.update(.1 * i, {ob(-4, 1 + i * .02, i % 2, 2)});
  ASSERT_EQ(conf(k).size(), 1u); id = conf(k)[0].id;
  for (int i = 40; i < 100; ++i) k.update(.1 * i, {ob(-4, 1.8 + (i - 40) * .02, false, 2)});  // 6 s depth only, orange
  ASSERT_EQ(conf(k).size(), 1u); EXPECT_EQ(conf(k)[0].id, id); }
TEST(People, DepthOnlyNeverConfirms) { PeopleTracker k;
  for (int i = 1; i < 200; ++i) k.update(.1 * i, {ob(-4, 2 + i * .01, false, 2), ob(-5, 3, false, 1)});
  EXPECT_TRUE(conf(k).empty()); }
// Real observations (prato-curva): taped static objects at 13-17 m, no person on the photos. Their cluster centre
// wanders ~0.6 m as the robot approaches, and the filter coasted on that; the old motion test confirmed both.
// Motion is now measured on averaged observations (people.hpp, touch()).
static int confirmedScans(const std::string& file) {
  std::ifstream in(std::string(TEST_DATA_DIR) + "/" + file); std::string l; PeopleTracker k; int c = 0;
  EXPECT_TRUE(in.good()) << file;
  while (std::getline(in, l)) { if (l.empty() || l[0] == '#') continue;
    std::istringstream s(l); double t; int n; s >> t >> n; std::vector<Obs> v(n);
    for (auto& o : v) { std::getline(in, l); std::istringstream q(l); int g, tp; q >> o.x >> o.y >> o.range >> g >> tp >> o.color; o.geometry = g; o.tape = tp; }
    k.update(t, v); for (auto& p : k.people()) c += p.status == CONFIRMED; }
  return c; }
TEST(People, RealTapedObjectInBushesIsNotConfirmed) { EXPECT_EQ(confirmedScans("curva_bush_tape.txt"), 0); }
TEST(People, RealTapedSpotOnVanIsNotConfirmed) { EXPECT_EQ(confirmedScans("curva_van_tape.txt"), 0); }
TEST(People, SlowTapedWalkerWithoutColourIsConfirmed) { PeopleTracker k;  // e.g. a worker outside the camera view
  for (int i = 1; i < 60; ++i) k.update(.1 * i, {ob(-8 + .03 * i + .1 * std::sin(i * 1.7), 2, true)});
  EXPECT_EQ(conf(k).size(), 1u); }
// curva-1219 93.8 s: a confirmed orange worker lost tape and colour; his track was pulled onto the yellow-vest
// operator walking past and re-confirmed on him with the same id. Now a track that loses confirmation gets a new id.
TEST(People, ReconfirmationAfterCueTimeoutIsANewPerson) { PeopleTracker k; double t = 0; int id = 0;
  for (int i = 0; i < 30; ++i) k.update(t += .1, {ob(10, 1 + .02 * i, true, 2)});
  ASSERT_EQ(conf(k).size(), 1u); id = conf(k)[0].id;
  for (int i = 0; i < 60; ++i) k.update(t += .1, {ob(10, 1.6 + .03 * i, false)});   // no cue for 6 s, walking
  for (int i = 0; i < 30; ++i) k.update(t += .1, {ob(10, 3.4 + .03 * i, true)});    // someone with tape there
  ASSERT_EQ(conf(k).size(), 1u); EXPECT_NE(conf(k)[0].id, id); }
// Fixtures: taped clusters without a person's shape at one spot for a long time (sign, post, reflective furniture).
static Obs fix(double x, double y) { Obs o = ob(x, y, true); o.geometry = false; return o; }
TEST(People, ShapelessTapedFixtureStopsShowing) { PeopleTracker k;
  for (int i = 1; i < 200; ++i) k.update(.1 * i, {fix(-3, 0)});   // 20 s
  for (auto& p : k.people()) EXPECT_EQ(p.status, CANDIDATE); }
// A confirmed person walks onto a fixture and on, out of sight: the track must not live on the fixture's tape.
static int ghostSeconds(bool fixtures) { PeopleParams P; P.fixtures = fixtures; PeopleTracker k(P); double t = 0;
  for (int i = 1; i < 150; ++i) k.update(t += .1, {fix(-3, 0)});                                   // fixture known
  for (int i = 0; i < 40; ++i) k.update(t += .1, {fix(-3, 0), ob(-3, 4 - .1 * i, i % 2, 1)});      // person walks to it
  int n = 0; for (int i = 0; i < 200; ++i) { k.update(t += .1, {fix(-3, 0)}); n += !conf(k).empty(); }  // and is gone
  return n / 10; }
TEST(People, GhostOnFixtureExpires) { EXPECT_LE(ghostSeconds(true), 6); EXPECT_GE(ghostSeconds(false), 15); }
// A worker standing still for minutes (taped, person-shaped), far away: no vest colour for 15 s (unsure, so not on a
// confirmed track), then colour only every 8 s, longer than cue_timeout. His tape must keep counting (prato-curva).
TEST(People, StandingWorkerIsNeverAFixture) { PeopleTracker k; double t = 0; int id = 0;
  for (int i = 0; i < 150; ++i) k.update(t += .1, {ob(15, -3, true)});
  for (int i = 0; i < 3; ++i) k.update(t += .1, {ob(15, -3, true, 2)});
  ASSERT_EQ(conf(k).size(), 1u); id = conf(k)[0].id;
  for (int i = 0; i < 600; ++i) { k.update(t += .1, {ob(15, -3, true, i % 80 == 0 ? 2 : 0)}); ASSERT_EQ(conf(k).size(), 1u); }
  EXPECT_EQ(conf(k)[0].id, id); }
