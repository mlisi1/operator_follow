// Synthetic back-camera depth (ray cast: ground plane + vertical cylinders/boxes), no bags.
#include <gtest/gtest.h>
#include "depth_person_detector/depth_person.hpp"
using namespace dpd;
static const double G = -0.43;
static const hcd::Camera BACK{-0.306, 0.073, 0.278, -1.0, 180, 0.8, 645.26, 644.35, 648.24, 373.17, 0, 0, 0, 0, 0, 1280, 720};
static const hcd::Camera FRONT{0.336, -0.045, 0.278, -3.3, 0, 1.2, 647.51, 646.58, 647.42, 361.89, 0, 0, 0, 0, 0, 1280, 720};
static hcd::Camera CAM = BACK;
static hcd::Camera cam() { return CAM; }
struct Obj { double x, y, r, z0, z1; bool box = false; double hx = 0, hy = 0; };  // cylinder radius r, or axis box half sizes
static Obj person(double az_deg, double range, double h = 1.8) {
  const double a = az_deg * M_PI / 180; return {range * std::cos(a), range * std::sin(a), 0.25, G, G + h}; }
struct Scene { cv::Mat z, bgr; };
static Scene render(const std::vector<Obj>& os, const std::vector<int>& torso_color = {}) {
  const auto c = cam(); Scene s{cv::Mat(720, 1280, CV_16UC1, cv::Scalar(0)), cv::Mat(720, 1280, CV_8UC3, cv::Scalar(60, 70, 60))};
  for (int v = 0; v < 720; ++v) for (int u = 0; u < 1280; ++u) {
    double x, y, z; unproject(c, u, v, 1.0, x, y, z);
    const double dx = x - c.tx, dy = y - c.ty, dz = z - c.tz;  // position at depth d: c.t + d * (dx, dy, dz)
    double best = dz < -1e-6 ? (G - c.tz) / dz : 1e9; int hit = -1;
    for (size_t i = 0; i < os.size(); ++i) {
      const auto& o = os[i]; double d = 1e9;
      if (!o.box) {
        const double ex = c.tx - o.x, ey = c.ty - o.y, A = dx * dx + dy * dy, B = 2 * (ex * dx + ey * dy), Cc = ex * ex + ey * ey - o.r * o.r;
        const double D = B * B - 4 * A * Cc; if (D >= 0) d = (-B - std::sqrt(D)) / (2 * A);
      } else {
        double t0 = 0, t1 = 1e9; const double org[2] = {c.tx - o.x, c.ty - o.y}, dir[2] = {dx, dy}, hs[2] = {o.hx, o.hy};
        for (int k = 0; k < 2; ++k) {
          if (std::abs(dir[k]) < 1e-9) { if (std::abs(org[k]) > hs[k]) t0 = 1e9; continue; }
          double a = (-hs[k] - org[k]) / dir[k], b = (hs[k] - org[k]) / dir[k]; if (a > b) std::swap(a, b);
          t0 = std::max(t0, a); t1 = std::min(t1, b); }
        if (t0 <= t1) d = t0;
      }
      if (d > 0 && d < best) { const double zz = c.tz + d * dz; if (zz >= o.z0 && zz <= o.z1) { best = d; hit = int(i); } }
    }
    if (best < 30) s.z.at<uint16_t>(v, u) = uint16_t(best * 1000);
    if (hit >= 0 && size_t(hit) < torso_color.size() && torso_color[hit]) {
      const double zz = c.tz + best * dz - G;
      if (zz > 0.9 && zz < 1.5) s.bgr.at<cv::Vec3b>(v, u) = torso_color[hit] == 1 ? cv::Vec3b(30, 240, 220) : cv::Vec3b(20, 90, 240);
    }
  }
  return s;
}
static std::vector<Candidate> people(const Scene& s, const Params& P = Params()) {  // P: back sector by default
  auto all = detect(s.z, s.bgr, cam(), P); std::vector<Candidate> o;
  for (auto& k : all) if (k.geometry) o.push_back(k);
  return o;
}
TEST(RearDepth, PersonInWedgeAt4m) {
  auto k = people(render({person(150, 4)}));
  ASSERT_EQ(k.size(), 1u); EXPECT_NEAR(k[0].range, 4.0, 0.3); EXPECT_NEAR(k[0].height, 1.8, 0.15); EXPECT_NEAR(std::atan2(k[0].y, k[0].x) * 180 / M_PI, 150, 3);
}
TEST(RearDepth, PersonInWedgeAt7m) { EXPECT_EQ(people(render({person(155, 7)})).size(), 1u); }
TEST(RearDepth, GroundOnlyGivesNothing) { EXPECT_TRUE(detect(render({}).z, cv::Mat(), cam(), Params()).empty()); }
TEST(RearDepth, OutsideSectorIgnored) { EXPECT_TRUE(people(render({person(200, 4)})).empty()); }
TEST(RearDepth, HangingFlagIsNotAPerson) {
  Params P; P.min_range = 0.3;  // even without the range cut, the flag does not stand on the ground
  Obj flag{0.75 * std::cos(2.7), 0.75 * std::sin(2.7), 0.2, G + 0.9, G + 1.7};
  EXPECT_TRUE(people(render({flag}), P).empty());
}
TEST(RearDepth, CarIsNotAPerson) {
  Obj car{-4.5, 2.6, 0, G, G + 1.5, true, 2.2, 0.9}; EXPECT_TRUE(people(render({car})).empty());
}
TEST(RearDepth, BollardIsNotAPerson) { EXPECT_TRUE(people(render({person(150, 4, 0.9)})).empty()); }
TEST(RearDepth, TwoPeopleApart) { EXPECT_EQ(people(render({person(140, 5), person(160, 5)})).size(), 2u); }
TEST(RearDepth, ClosePersonTopCutStillAPerson) {
  auto k = people(render({person(150, 1.6)})); ASSERT_EQ(k.size(), 1u); EXPECT_TRUE(k[0].top_truncated);
}
TEST(RearDepth, OrangeVestOnThePerson) {
  auto k = people(render({person(150, 4)}, {2})); ASSERT_EQ(k.size(), 1u); EXPECT_EQ(k[0].color, 2);
}
TEST(RearDepth, YellowVestOnThePerson) {
  auto k = people(render({person(150, 6)}, {1})); ASSERT_EQ(k.size(), 1u); EXPECT_EQ(k[0].color, 1);
}
TEST(RearDepth, OrangeBehindThePersonDoesNotCount) {
  auto s = render({person(150, 4)}); s.bgr.setTo(cv::Scalar(20, 90, 240));  // whole image orange...
  cv::Mat z = s.z; auto c = cam();
  for (int v = 0; v < 720; ++v) for (int u = 0; u < 1280; ++u) {  // ...except the person's own pixels
    double x, y, zz; unproject(c, u, v, z.at<uint16_t>(v, u) * 1e-3, x, y, zz);
    if (std::hypot(x - 4 * std::cos(2.618), y - 4 * std::sin(2.618)) < 0.4) s.bgr.at<cv::Vec3b>(v, u) = cv::Vec3b(60, 70, 60);
  }
  auto k = people(s); ASSERT_EQ(k.size(), 1u); EXPECT_EQ(k[0].color, 0);
}
TEST(RearDepth, UnprojectInvertsProject) {
  auto c = cam(); double u, v; ASSERT_TRUE(hcd::project(c, -4, 2, 0.5, u, v));
  // depth along the optical axis for that point
  double x1, y1, z1; hcd::project(c, -4, 2, 0.5, u, v);
  for (double d = 3; d < 6; d += 0.0005) { unproject(c, u, v, d, x1, y1, z1); if (std::hypot(x1 + 4, y1 - 2) < 0.01) { EXPECT_NEAR(z1, 0.5, 0.02); return; } }
  FAIL() << "no depth maps back to the point";
}
TEST(RearDepth, FlagInFrontDoesNotColourThePerson) {
  Obj flag{0.75 * std::cos(2.618), 0.75 * std::sin(2.618), 0.15, G + 0.9, G + 1.7};
  auto s = render({person(150, 6), flag}, {1, 2});  // yellow person, orange flag in front of their torso
  auto k = people(s); ASSERT_EQ(k.size(), 1u); EXPECT_NE(k[0].color, 2);
}
// Front camera: whole field of view, sector wrapping through 0 deg.
static Params frontParams() { Params P; P.az_min = 310; P.az_max = 50; P.near_mask = 0; return P; }
TEST(FrontDepth, PersonAheadSlightlyRight) {
  CAM = FRONT; auto k = people(render({person(350, 5)}, {2}), frontParams()); CAM = BACK;
  ASSERT_EQ(k.size(), 1u); EXPECT_NEAR(k[0].range, 5.0, 0.3); EXPECT_EQ(k[0].color, 2);
  EXPECT_NEAR(std::atan2(k[0].y, k[0].x) * 180 / M_PI, -10, 3);
}
TEST(FrontDepth, PersonAheadLeftAndHandshakeDistance) {
  CAM = FRONT; auto a = people(render({person(20, 6)}), frontParams()); auto b = people(render({person(0, 2.2)}), frontParams()); CAM = BACK;
  EXPECT_EQ(a.size(), 1u); EXPECT_EQ(b.size(), 1u);
}
TEST(FrontDepth, BehindIsNotSeen) {
  CAM = FRONT; auto k = detect(render({}).z, cv::Mat(), cam(), frontParams()); CAM = BACK; EXPECT_TRUE(k.empty());
}

// Obstacle cloud (standalone following): a box ahead of nothing but ground gives points only on the box, at its range,
// and nothing from the ground; objects nearer than min_range (the flag) give nothing.
TEST(Obstacles, BoxGivesPointsGroundDoesNot) {
  CAM = BACK; ObstacleParams O;
  EXPECT_TRUE(obstaclePoints(render({}).z, cam(), O, G).empty());
  Obj box{-3.0, 0.0, 0, G, G + 1.0, true, 0.3, 0.8};
  const auto pts = obstaclePoints(render({box}).z, cam(), O, G);
  ASSERT_GT(pts.size(), 20u);
  for (const auto& p : pts) { EXPECT_NEAR(p.x, -3.0 + 0.3, 0.1); EXPECT_GT(p.z - G, O.min_h); EXPECT_LT(p.z - G, 1.0 + 0.05); }
  Obj flag{-0.75, 0.2, 0.05, G + 0.5, G + 1.5};
  EXPECT_TRUE(obstaclePoints(render({flag}).z, cam(), O, G).empty());
}
