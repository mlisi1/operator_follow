// Standing people from one D456 aligned depth image (front or back camera). Built first for the lidar's blind
// wedge (behind-left, the flag and its pole); also run on the front camera for redundancy. No ML, no ROS: depth -> base_link points -> above-ground points in the sector -> 2D grid clusters ->
// standing-person shape -> vest colour from the colour pixels of the cluster itself.
// Depth gives shape only; there is never any tape. Downstream, these candidates may only keep an existing
// track alive (with vest colour); they must never confirm a new person or start a lock.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <opencv2/imgproc.hpp>
#include <vector>
#include "hivis_color_detector/color.hpp"  // hcd::Camera, hcd::mask, colour thresholds

namespace dpd {

struct Params {
  int step = 4;                              // use every step-th pixel in both directions
  double az_min = 130, az_max = 175;         // sector, base_link azimuth 0-360 (0 ahead, 90 left) [deg]; az_min > az_max wraps through 0
  double min_range = 1.0, max_range = 8.0;   // horizontal range from base_link [m]; the flag is at ~0.7-0.8 m
  double ground_z = -0.40;                   // expected ground in base_link [m]
  double ground_search = 0.20;               // ground points are within this of ground_z [m]
  double min_h = 0.15, max_h = 2.4;          // points above the ground used for clustering [m]
  double cell = 0.15;                        // clustering grid [m]
  int min_points = 40;                       // smaller clusters are ignored
  double person_h_min = 1.3, person_h_max = 2.1;   // [m]
  double max_bottom = 0.40;                  // must stand on the ground: lowest point below this [m]
  double width_min = 0.20, width_max = 0.90; // across the line of sight [m]
  double depth_max = 1.20;                   // along the line of sight (depth noise grows with range) [m]
  double truncated_h_min = 0.9;              // top cut by the image (close person): this much height suffices [m]
  double torso_lo = 0.5, torso_hi = 1.8;     // colour is read on pixels at these heights [m]
  double near_mask = 1.0;  int near_grow = 24; // ignore colour within near_grow px of depth closer than near_mask m (the flag)
  hcd::Params color;                         // HSV thresholds and min areas, as in hivis_color_detector
};

struct Candidate {
  double x = 0, y = 0, ground = 0, range = 0, height = 0, bottom = 0, width = 0, depth = 0;
  int n = 0; bool geometry = false, top_truncated = false;
  int color = 0; float color_area = 0;      // 0 unknown, 1 yellow, 2 orange; patch area [m^2]
};

// Pixel (u, v) at full size with depth z [m] along the optical axis -> base_link. Inverse of hcd::project
// without lens distortion (|k| ~ 0.06: under 1 % at the image edge).
inline void unproject(const hcd::Camera& c, double u, double v, double z, double& x, double& y, double& zz) {
  const double d = M_PI / 180, a = c.yaw_deg * d, p = c.pitch_deg * d;
  const double xn = (u - c.cx - c.fx * std::tan(c.yaw_fix_deg * d)) / c.fx, yn = (v - c.cy) / c.fy;
  const double bx = z, by = -xn * z, z1 = -yn * z;
  const double x1 = std::cos(a) * bx - std::sin(a) * by, Y = std::sin(a) * bx + std::cos(a) * by;
  x = std::cos(p) * x1 + std::sin(p) * z1 + c.tx; zz = -std::sin(p) * x1 + std::cos(p) * z1 + c.tz; y = Y + c.ty;
}

// depth: CV_16UC1 [mm], full size of the camera (aligned to colour). bgr: colour image of any scale, may be empty.
inline std::vector<Candidate> detect(const cv::Mat& depth, const cv::Mat& bgr, const hcd::Camera& cam, const Params& P,
                                     double* ground_used = nullptr) {
  struct Pt { float x, y, h, r; int u, v; };
  std::vector<Pt> pts; std::vector<float> gz;
  for (int v = 0; v < depth.rows; v += P.step) {
    const auto* row = depth.ptr<uint16_t>(v);
    for (int u = 0; u < depth.cols; u += P.step) {
      const uint16_t mm = row[u];
      if (mm == 0 || mm == 65535) continue;
      double x, y, z; unproject(cam, u, v, mm * 1e-3, x, y, z);
      const double r = std::hypot(x, y);
      if (r > P.max_range) continue;
      if (r < 4 && std::abs(z - P.ground_z) < P.ground_search) gz.push_back(static_cast<float>(z));
      double az = std::atan2(y, x) * 180 / M_PI; if (az < 0) az += 360;
      const bool in = P.az_min <= P.az_max ? (az >= P.az_min && az <= P.az_max) : (az >= P.az_min || az <= P.az_max);
      if (!in || r < P.min_range) continue;
      pts.push_back({float(x), float(y), float(z), float(r), u, v});
    }
  }
  double g = P.ground_z;
  if (gz.size() > 50) { std::nth_element(gz.begin(), gz.begin() + gz.size() / 2, gz.end()); g = gz[gz.size() / 2]; }
  if (ground_used) *ground_used = g;
  std::vector<Pt> keep;
  for (auto& p : pts) { p.h -= static_cast<float>(g); if (p.h > P.min_h && p.h < P.max_h) keep.push_back(p); }
  // also keep near-ground points for the "stands on the ground" test: a person's feet are below min_h
  std::vector<Pt> low;
  for (auto& p : pts) if (p.h <= P.min_h && p.h > -0.1) low.push_back(p);
  std::vector<Candidate> out;
  if (keep.empty()) return out;
  // 2D grid, 8-connected components
  float x0 = 1e9, y0 = 1e9, x1 = -1e9, y1 = -1e9;
  for (auto& p : keep) { x0 = std::min(x0, p.x); y0 = std::min(y0, p.y); x1 = std::max(x1, p.x); y1 = std::max(y1, p.y); }
  const int W = int((x1 - x0) / P.cell) + 3, H = int((y1 - y0) / P.cell) + 3;
  std::vector<int> cnt(size_t(W) * H, 0), lab(size_t(W) * H, -1);
  auto ci = [&](float x, float y) { return (int((y - y0) / P.cell) + 1) * W + int((x - x0) / P.cell) + 1; };
  for (auto& p : keep) ++cnt[ci(p.x, p.y)];
  int nl = 0; std::vector<int> st;
  for (int c = 0; c < W * H; ++c) {
    if (!cnt[c] || lab[c] >= 0) continue;
    lab[c] = nl; st.push_back(c);
    while (!st.empty()) {
      const int k = st.back(); st.pop_back();
      for (int dy = -1; dy <= 1; ++dy) for (int dx = -1; dx <= 1; ++dx) {
        const int j = k + dy * W + dx;
        if (j >= 0 && j < W * H && cnt[j] && lab[j] < 0) { lab[j] = nl; st.push_back(j); }
      }
    }
    ++nl;
  }
  std::vector<std::vector<const Pt*>> cl(nl);
  for (auto& p : keep) cl[lab[ci(p.x, p.y)]].push_back(&p);
  cv::Mat M[2];
  double sc = 1;
  if (!bgr.empty()) {
    cv::Mat hsv; cv::cvtColor(bgr, hsv, cv::COLOR_BGR2HSV); sc = double(bgr.cols) / depth.cols;
    M[0] = hcd::mask(hsv, P.color.y_h0, P.color.y_h1, P.color.y_s, P.color.y_v);
    M[1] = hcd::mask(hsv, P.color.o_h0, P.color.o_h1, P.color.o_s, P.color.o_v);
    // the orange flag hangs in front of people: drop colour near anything closer than near_mask
    cv::Mat near = (depth > 0) & (depth < uint16_t(P.near_mask * 1000)), nr;
    if (cv::countNonZero(near)) {
      cv::resize(near, nr, M[0].size(), 0, 0, cv::INTER_NEAREST);
      const int g = std::max(1, int(P.near_grow * sc));
      cv::dilate(nr, nr, cv::getStructuringElement(cv::MORPH_RECT, cv::Size(2 * g + 1, 2 * g + 1)));
      M[0].setTo(0, nr); M[1].setTo(0, nr);
    }
  }
  for (auto& C : cl) {
    if (int(C.size()) < P.min_points) continue;
    Candidate k; k.n = int(C.size());
    for (auto* p : C) { k.x += p->x; k.y += p->y; }
    k.x /= C.size(); k.y /= C.size(); k.range = std::hypot(k.x, k.y); k.ground = g;
    std::vector<float> h; for (auto* p : C) h.push_back(p->h);
    std::sort(h.begin(), h.end());
    k.height = h[size_t(0.97 * (h.size() - 1))];
    k.bottom = h[size_t(0.03 * (h.size() - 1))];
    // feet: near-ground points right under the cluster lower the bottom
    for (auto& p : low) if (std::hypot(p.x - k.x, p.y - k.y) < 0.35) k.bottom = std::min(k.bottom, double(std::max(p.h, 0.f)));
    // extent across (width) and along (depth) the line of sight
    const double ux = k.x / k.range, uy = k.y / k.range;
    std::vector<float> a, b;
    for (auto* p : C) { a.push_back(float(-uy * p->x + ux * p->y)); b.push_back(float(ux * p->x + uy * p->y)); }
    std::sort(a.begin(), a.end()); std::sort(b.begin(), b.end());
    const size_t lo = size_t(0.03 * (a.size() - 1)), hi = size_t(0.97 * (a.size() - 1));
    k.width = a[hi] - a[lo]; k.depth = b[hi] - b[lo];
    int vmin = 1 << 30; for (auto* p : C) vmin = std::min(vmin, p->v);
    k.top_truncated = vmin < 2 * P.step;  // the cluster reaches the top rows of the image
    const double hmin = k.top_truncated ? std::min(P.person_h_min, P.truncated_h_min) : P.person_h_min;
    k.geometry = k.height >= hmin && (k.top_truncated || k.height <= P.person_h_max) && k.bottom <= P.max_bottom &&
                 k.width >= P.width_min && k.width <= P.width_max && k.depth <= P.depth_max;
    if (k.geometry && !M[0].empty()) {
      // colour on the cluster's own pixels at torso height: background never counts
      int n[2] = {0, 0};
      for (auto* p : C) {
        if (p->h < P.torso_lo || p->h > P.torso_hi) continue;
        const int u = std::min(M[0].cols - 1, int(p->u * sc)), v = std::min(M[0].rows - 1, int(p->v * sc));
        for (int j = 0; j < 2; ++j) n[j] += M[j].at<uint8_t>(v, u) != 0;
      }
      const double px = P.step * k.range / cam.fx, area1 = px * px;  // frontal area of one sample [m^2]
      const double ay = n[0] * area1, ao = n[1] * area1;
      const bool y = ay >= P.color.min_area_yellow, o = ao >= P.color.min_area_orange;
      if (y != o) { k.color = y ? 1 : 2; k.color_area = float(y ? ay : ao); }
      else if (y && ay > 3 * ao) { k.color = 1; k.color_area = float(ay); }
      else if (y && ao > 3 * ay) { k.color = 2; k.color_area = float(ao); }
    }
    out.push_back(k);
  }
  return out;
}

// Obstacle points for Nav2 (standalone following): every step-th pixel, all azimuths, range in
// [min_range, max_range] (the back camera sees the flag at ~0.7-0.8 m), height above the ground in (min_h, max_h).
// Returns base_link points (x, y, z). ground: the ground height in base_link, e.g. from detect().
struct ObstacleParams { int step = 8; double min_range = 1.0, max_range = 6.0, min_h = 0.15, max_h = 1.8; };
struct P3 { float x, y, z; };
inline std::vector<P3> obstaclePoints(const cv::Mat& depth, const hcd::Camera& cam, const ObstacleParams& O, double ground) {
  std::vector<P3> out;
  for (int v = 0; v < depth.rows; v += O.step) {
    const auto* row = depth.ptr<uint16_t>(v);
    for (int u = 0; u < depth.cols; u += O.step) {
      const uint16_t mm = row[u];
      if (mm == 0 || mm == 65535) continue;
      double x, y, z; unproject(cam, u, v, mm * 1e-3, x, y, z);
      const double r = std::hypot(x, y), h = z - ground;
      if (r < O.min_range || r > O.max_range || h <= O.min_h || h >= O.max_h) continue;
      out.push_back({float(x), float(y), float(z)});
    }
  }
  return out;
}

}  // namespace dpd
