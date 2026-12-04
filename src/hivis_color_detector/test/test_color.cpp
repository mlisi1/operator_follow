#include <gtest/gtest.h>
#include "hivis_color_detector/color.hpp"
using namespace hcd;
static Camera cam() { return {0.336, -0.045, 0.278, 0, 0, 0, 647, 647, 640, 360, 0, 0, 0, 0, 0, 1280, 720}; }
static cv::Mat scene(double x, double y, cv::Scalar bgr, double w = .4, double h = .5) {
  cv::Mat im(720, 1280, CV_8UC3, cv::Scalar(60, 70, 60)); double u, v; project(cam(), x, y, -.4 + 1.2, u, v);
  const double m = 647 / std::hypot(x, y);
  cv::rectangle(im, cv::Rect(int(u - w * m / 2), int(v - h * m / 2), int(w * m), int(h * m)), bgr, -1); return im; }
static const cv::Scalar Y(30, 240, 220), O(20, 90, 240), G(40, 120, 40);
static Color one(const cv::Mat& im, std::vector<Cand> c, int i = 0) { std::vector<char> s; return classify(im, cam(), c, Params(), s)[i].color; }
TEST(Color, Yellow) { EXPECT_EQ(one(scene(6, 1, Y), {{6, 1, true}}), YELLOW); }
TEST(Color, Orange) { EXPECT_EQ(one(scene(9, -2, O), {{9, -2, true}}), ORANGE); }
TEST(Color, FoliageIsUnknown) { EXPECT_EQ(one(scene(6, 1, G, 3, 3), {{6, 1, true}}), UNKNOWN); }
TEST(Color, YellowWallIsUnknown) { EXPECT_EQ(one(scene(6, 0, Y, 3, 2), {{6, 0, true}}), UNKNOWN); }
TEST(Color, TinyPatchIsUnknown) { EXPECT_EQ(one(scene(6, 0, Y, .08, .08), {{6, 0, true}}), UNKNOWN); }
TEST(Color, NeighbourSharingThePatchIsUnknown) {
  std::vector<Cand> c{{6, 0, true}, {6, .5, true}}; EXPECT_EQ(one(scene(6, 0, Y), c, 0), UNKNOWN); EXPECT_EQ(one(scene(6, 0, Y), c, 1), UNKNOWN); }
TEST(Color, BehindCameraIsUnseen) { std::vector<char> s; classify(scene(6, 0, Y), cam(), {{-6, 0, true}}, Params(), s); EXPECT_FALSE(s[0]); }
TEST(Color, NoCandidateNoResult) { std::vector<char> s; EXPECT_TRUE(classify(scene(6, 0, Y), cam(), {}, Params(), s).empty()); }
