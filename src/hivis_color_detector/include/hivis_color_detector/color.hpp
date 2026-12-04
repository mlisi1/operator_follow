// Vest colour of lidar candidates in a camera image (HSV thresholds, no ML, no ROS).
// Colour only supports or contradicts a lidar candidate; it never creates one.
#pragma once
#include <cmath>
#include <opencv2/imgproc.hpp>
#include <vector>
namespace hcd {
enum Color { UNKNOWN = 0, YELLOW = 1, ORANGE = 2 };
struct Camera {
  double tx, ty, tz, pitch_deg, yaw_deg;  // base_link -> camera body (x forward), before yaw_fix
  double yaw_fix_deg;                     // measured aim error: things appear this far to the right [deg]
  double fx, fy, cx, cy, k1, k2, p1, p2, k3; int width, height;  // full-size intrinsics
};
struct Params {
  int y_h0 = 24, y_h1 = 38, y_s = 85, y_v = 100;
  int o_h0 = 174, o_h1 = 13, o_s = 120, o_v = 70;
  double min_area_yellow = 0.02, min_area_orange = 0.05;  // [m^2]
  double half_width = 0.40, z_min = 0.5, z_max = 2.0;     // search window around the person [m]
  double patch_min = 0.10, patch_max_w = 0.9, patch_max_h = 1.5;  // patch size limits [m]
  double min_fill = 0.3; int min_pixels = 6;
  double share_dist = 0.6;   // another candidate this close sideways in the image: unknown [m]
  double share_depth = 6.0;  // ...unless it is this much farther away [m]
  double max_range = 25.0;   // [m]
  double ground_z = -0.40;   // ground in base_link [m]
};
struct Cand { double x, y; bool person; };
struct Result { Color color = UNKNOWN; float area = 0; };

// base_link point -> pixel at full size. False if behind or far outside the field of view.
inline bool project(const Camera& c, double x, double y, double z, double& u, double& v) {
  const double d = M_PI / 180, a = c.yaw_deg * d, p = c.pitch_deg * d;
  // R = Ry(pitch) * Rz(yaw): p_cam = R^T * (p - t)
  const double X = x - c.tx, Y = y - c.ty, Z = z - c.tz;
  const double x1 = std::cos(p) * X - std::sin(p) * Z, z1 = std::sin(p) * X + std::cos(p) * Z;
  const double bx = std::cos(a) * x1 + std::sin(a) * Y, by = -std::sin(a) * x1 + std::cos(a) * Y;
  if (bx < 0.3) return false;
  const double xn = -by / bx, yn = -z1 / bx;
  if (std::abs(xn) > 1.1 * c.width / 2 / c.fx || std::abs(yn) > 1.5 * c.height / 2 / c.fy) return false;
  const double r2 = xn * xn + yn * yn, k = 1 + r2 * (c.k1 + r2 * (c.k2 + r2 * c.k3));
  u = c.fx * (xn * k + 2 * c.p1 * xn * yn + c.p2 * (r2 + 2 * xn * xn)) + c.cx + c.fx * std::tan(c.yaw_fix_deg * d);
  v = c.fy * (yn * k + c.p1 * (r2 + 2 * yn * yn) + 2 * c.p2 * xn * yn) + c.cy;
  return true;
}
inline cv::Mat mask(const cv::Mat& hsv, int h0, int h1, int s, int v) {
  cv::Mat m, n;
  if (h0 <= h1) { cv::inRange(hsv, cv::Scalar(h0, s, v), cv::Scalar(h1, 255, 255), m); return m; }
  cv::inRange(hsv, cv::Scalar(h0, s, v), cv::Scalar(180, 255, 255), m);
  cv::inRange(hsv, cv::Scalar(0, s, v), cv::Scalar(h1, 255, 255), n);
  return m | n;
}
// bgr may be a reduced image (scale from its width). Results for candidates seen in this camera;
// seen[i] tells which.
inline std::vector<Result> classify(const cv::Mat& bgr, const Camera& cam, const std::vector<Cand>& cs, const Params& P,
                                    std::vector<char>& seen) {
  std::vector<Result> out(cs.size()); seen.assign(cs.size(), 0);
  cv::Mat hsv; cv::cvtColor(bgr, hsv, cv::COLOR_BGR2HSV);
  const cv::Mat M[2] = {mask(hsv, P.y_h0, P.y_h1, P.y_s, P.y_v), mask(hsv, P.o_h0, P.o_h1, P.o_s, P.o_v)};
  const double sc = static_cast<double>(bgr.cols) / cam.width;
  struct Box { double u, v, m, r; bool ok; };
  std::vector<Box> b(cs.size());
  for (size_t i = 0; i < cs.size(); ++i) {
    double u, v; const double r = std::hypot(cs[i].x, cs[i].y);
    b[i] = {0, 0, 1, r, false};
    if (r > P.max_range || !project(cam, cs[i].x, cs[i].y, P.ground_z + 1.1, u, v)) continue;
    const double m = cam.fx * sc / r;
    b[i] = {u * sc, v * sc, m, r, u * sc - P.half_width * m >= 0 && u * sc + P.half_width * m <= bgr.cols};
  }
  for (size_t i = 0; i < cs.size(); ++i) {
    if (!b[i].ok) continue;
    const auto& q = b[i];
    const int x0 = std::max(0, int(q.u - 2 * P.half_width * q.m)), x1 = std::min(bgr.cols, int(q.u + 2 * P.half_width * q.m));
    const int y0 = std::max(0, int(q.v - (P.z_max - 1.1) * q.m)), y1 = std::min(bgr.rows, int(q.v + (1.1 - P.z_min) * q.m));
    if (y1 - y0 < 4 || x1 - x0 < 4) continue;
    seen[i] = 1;
    bool shared = false;
    for (size_t j = 0; j < cs.size(); ++j)
      if (j != i && cs[j].person && b[j].ok && std::abs(b[j].u - q.u) < P.share_dist * q.m && b[j].r < q.r + P.share_depth &&
          std::hypot(cs[i].x - cs[j].x, cs[i].y - cs[j].y) > 0.35) shared = true;
    if (shared) continue;
    double best[2] = {0, 0};
    for (int k = 0; k < 2; ++k) {
      cv::Mat lab, st, ce;
      const int n = cv::connectedComponentsWithStats(M[k](cv::Rect(x0, y0, x1 - x0, y1 - y0)), lab, st, ce);
      for (int c = 1; c < n; ++c) {
        const double w = st.at<int>(c, cv::CC_STAT_WIDTH) / q.m, h = st.at<int>(c, cv::CC_STAT_HEIGHT) / q.m;
        const int px = st.at<int>(c, cv::CC_STAT_AREA); const double a = px / q.m / q.m;
        if (std::abs(ce.at<double>(c, 0) + x0 - q.u) < P.half_width * q.m && px >= P.min_pixels && w >= P.patch_min &&
            w <= P.patch_max_w && h >= P.patch_min && h <= P.patch_max_h && a / (w * h) > P.min_fill) best[k] = std::max(best[k], a);
      }
    }
    const bool y = best[0] >= P.min_area_yellow, o = best[1] >= P.min_area_orange;
    if (y != o) out[i] = {y ? YELLOW : ORANGE, static_cast<float>(y ? best[0] : best[1])};
    else if (y && best[0] > 3 * best[1]) out[i] = {YELLOW, static_cast<float>(best[0])};
    else if (y && best[1] > 3 * best[0]) out[i] = {ORANGE, static_cast<float>(best[1])};
  }
  return out;
}
}  // namespace hcd
