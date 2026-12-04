// Synthetic VLP16 scans for unit tests: 16 rings (-15..+15 deg, 2 deg apart), 0.2 deg azimuth,
// sensor at lidar_height above a flat ground at z = 0. Objects are vertical cylinders (people,
// poles) and axis-aligned boxes (cars, sign plates), each with retroreflective height intervals.
#pragma once
#include <cmath>
#include <limits>
#include <vector>
#include "reflective_cluster_detector/detector.hpp"

namespace synth {

struct Interval { double lo, hi; };

struct Cylinder {
  double cx, cy, r, z0, z1;
  std::vector<Interval> refl;
};

struct Box {
  double x0, x1, y0, y1, z0, z1;
  std::vector<Interval> refl;
};

struct Scene {
  std::vector<Cylinder> cyl;
  std::vector<Box> box;
  double lidar_height = 0.97;
  // Ground: z = 0 up to range drop_r1, falls linearly to -drop at drop_r2, flat beyond.
  double drop = 0.0, drop_r1 = 3.0, drop_r2 = 5.0;
  double groundZ(double r) const {
    if (r <= drop_r1) return 0.0;
    if (r >= drop_r2) return -drop;
    return -drop * (r - drop_r1) / (drop_r2 - drop_r1);
  }
};

inline bool inRefl(const std::vector<Interval>& v, double z) {
  for (auto& i : v) if (z >= i.lo && z <= i.hi) return true;
  return false;
}

// A standing person: body cylinder, optionally with reflective bands at the given heights
// (each band 5 cm tall, like hi-vis tape).
inline Cylinder person(double x, double y, double height = 1.75, std::vector<double> bands = {1.05, 1.30},
                       double radius = 0.22) {
  Cylinder c{x, y, radius, 0.0, height, {}};
  for (double b : bands) c.refl.push_back({b - 0.025, b + 0.025});
  return c;
}

inline std::vector<rcd::Point> scan(const Scene& s, double az_step_deg = 0.2) {
  std::vector<rcd::Point> out;
  const double h = s.lidar_height;
  for (int ring = 0; ring < 16; ++ring) {
    double el = (-15.0 + 2.0 * ring) * M_PI / 180.0;
    for (double az = -180.0; az < 180.0; az += az_step_deg) {
      double a = az * M_PI / 180.0;
      double dx = std::cos(el) * std::cos(a), dy = std::cos(el) * std::sin(a), dz = std::sin(el);
      double best = 100.0;
      float inten = -1;
      {  // piecewise ground in range: flat, ramp, flat
        const double ce = std::cos(el);
        double cand[3];
        cand[0] = dz < 0 ? -h / dz : -1;                                     // z = 0
        const double k = s.drop / (s.drop_r2 - s.drop_r1);                   // ramp: z = -k (r - r1)
        cand[1] = (dz + k * ce) != 0 ? (k * s.drop_r1 - h) / (dz + k * ce) : -1;
        cand[2] = dz < 0 ? -(h + s.drop) / dz : -1;                          // z = -drop
        const double lo[3] = {0, s.drop_r1, s.drop_r2}, hi[3] = {s.drop_r1, s.drop_r2, 1e9};
        for (int q = 0; q < 3; ++q) {
          double t = cand[q], r = t * ce;
          if (t > 0 && r >= lo[q] && r <= hi[q] && t < best) { best = t; inten = 10; }
        }
      }
      for (const auto& c : s.cyl) {  // ray from (0,0,h): solve |(t*d - c)_xy| = r
        double A = dx * dx + dy * dy, B = -2 * (dx * c.cx + dy * c.cy), C = c.cx * c.cx + c.cy * c.cy - c.r * c.r;
        double D = B * B - 4 * A * C;
        if (D < 0) continue;
        double t = (-B - std::sqrt(D)) / (2 * A);
        if (t <= 0 || t >= best) continue;
        double z = h + t * dz;
        if (z < c.z0 || z > c.z1) continue;
        best = t; inten = inRefl(c.refl, z) ? 200.f : 25.f;
      }
      for (const auto& b : s.box) {  // slab test
        double t0 = 0, t1 = best;
        double o[3] = {0, 0, h}, d[3] = {dx, dy, dz}, lo[3] = {b.x0, b.y0, b.z0}, hi[3] = {b.x1, b.y1, b.z1};
        bool hit = true;
        for (int k = 0; k < 3 && hit; ++k) {
          if (std::fabs(d[k]) < 1e-12) { if (o[k] < lo[k] || o[k] > hi[k]) hit = false; continue; }
          double ta = (lo[k] - o[k]) / d[k], tb = (hi[k] - o[k]) / d[k];
          if (ta > tb) std::swap(ta, tb);
          t0 = std::max(t0, ta); t1 = std::min(t1, tb);
          if (t0 > t1) hit = false;
        }
        if (hit && t0 > 0 && t0 < best) { best = t0; inten = inRefl(b.refl, h + t0 * dz) ? 220.f : 30.f; }
      }
      if (inten < 0) continue;
      out.push_back({static_cast<float>(best * dx), static_cast<float>(best * dy), static_cast<float>(h + best * dz),
                     inten, static_cast<uint16_t>(ring)});
    }
  }
  return out;
}

// Candidate closest to (x, y) within tol, or nullptr.
inline const rcd::Candidate* near(const rcd::DetectorOutput& o, double x, double y, double tol = 0.5) {
  const rcd::Candidate* best = nullptr;
  double bd = tol;
  for (const auto& c : o.candidates) {
    double d = std::hypot(c.x - x, c.y - y);
    if (d < bd) { bd = d; best = &c; }
  }
  return best;
}

}  // namespace synth
