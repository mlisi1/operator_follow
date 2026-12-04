// Lidar operator-candidate detection: local ground, clustering, per-cluster features,
// person / sign / car scoring, and a short-term static-reflector memory.
// Pure C++ (no ROS) so it can be unit-tested on synthetic VLP16 scans.
//
// Frames: points are in base_link (x forward, y left, z up). The static memory works on 2D
// points in odom, supplied by the caller.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace rcd {

struct Point {
  float x, y, z, intensity;
  uint16_t ring;
};

struct Params {
  // Ground: per-azimuth scan line, walking outward from the ground under the robot.
  double robot_ground_z = 0.0;      // ground height under the robot in the point frame [m]
                                    // (base_link of the bags: about -0.40)
  double ground_azimuth_bin_deg = 1.0;
  double ground_max_slope_deg = 12.0;  // steepest ground between consecutive ground points
  double ground_max_step = 0.12;    // a rise up to this is ground even over a short distance [m]
  double ground_group_dr = 0.25;    // returns within this range of each other form one group [m]
  double min_hag = 0.15;            // points lower than this above local ground are ground [m]
  double max_hag = 2.6;             // ignore overhangs (branches, signs above) higher than this [m]
  double min_range = 0.8;           // ignore the robot itself [m]
  double max_range = 25.0;          // [m]
  // Clustering: 8-connected occupancy cells.
  double cluster_cell = 0.15;       // [m]; points up to ~2 cells apart join
  int min_cluster_points = 5;
  double split_width = 0.9;         // clusters wider than this are split at gaps... [m]
  double split_gap = 0.12;          // ...along the major axis larger than this [m]
  // Sensor model (VLP16).
  double lidar_height = 0.97;       // above the ground under the robot [m]
  double max_elevation_deg = 15.0;
  double min_elevation_deg = -15.0;
  double ring_spacing_deg = 2.0;
  // Reflectivity (calibrated mode: 0..100 diffuse, 101..255 retroreflector).
  double reflective_threshold = 101.0;
  int min_reflective_points = 1;
  double band_merge = 0.12;         // reflective points closer in height join one band [m]
  double band_min_height = 0.10;    // plausible body band heights above ground [m]
  double band_max_height = 1.70;
  // Person geometry.
  double min_height = 1.30;         // [m]
  double max_height = 2.15;         // [m]
  double min_width = 0.20;          // [m]
  double max_width = 1.00;          // [m]
  double max_depth = 0.90;          // [m]
  double max_bottom = 0.50;         // a standing person reaches down to the ground [m]
  // Sign / car rejection.
  double sign_min_height = 1.80;    // reflective points above this belong to signs [m]
  double max_person_reflective_fraction = 0.40;  // checked only when the cluster spans enough rings
  int fraction_min_rings = 3;       // with 1-2 rings (far range) one taped ring is 50-100% of the points
  double car_min_length = 1.60;     // any horizontal extent above this is not a person [m]
};

// ---------------------------------------------------------------------------------------------
// Local ground

inline int64_t cellKey(int i, int j) { return (static_cast<int64_t>(i) << 32) ^ static_cast<uint32_t>(j); }

// Height of each point above the ground of its own azimuth column.
// Each column (ground_azimuth_bin_deg wide) is walked outward from the robot, starting at
// robot_ground_z. A point is ground when it rises from the last ground point by at most
// max(ground_max_step, tan(ground_max_slope) * distance); a point lower than the current
// ground is always ground (the ground cannot be above a return). Between ground points the
// ground is interpolated linearly; past the last one it stays at the last ground height.
// Unlike a min-z grid this does not take an object's lowest point as ground where the real
// ground is not sampled (close range below the lowest ring, far range between rings, behind
// occluders), and it follows slopes.
inline std::vector<float> groundHeightScanLine(const std::vector<Point>& pts, const Params& P) {
  const int nbins = std::max(1, static_cast<int>(std::lround(360.0 / P.ground_azimuth_bin_deg)));
  std::vector<std::vector<std::pair<float, int>>> cols(nbins);
  std::vector<float> rr(pts.size());
  for (size_t k = 0; k < pts.size(); ++k) {
    rr[k] = std::hypot(pts[k].x, pts[k].y);
    double az = std::atan2(pts[k].y, pts[k].x) * 180.0 / M_PI + 180.0;
    int b = std::min(nbins - 1, static_cast<int>(az / P.ground_azimuth_bin_deg));
    cols[b].push_back({rr[k], static_cast<int>(k)});
  }
  const double slope = std::tan(P.ground_max_slope_deg * M_PI / 180.0);
  std::vector<float> hag(pts.size());
  std::vector<std::pair<float, float>> ground;  // (range, z)
  for (auto& col : cols) {
    if (col.empty()) continue;
    std::sort(col.begin(), col.end());
    ground.assign(1, {0.0f, static_cast<float>(P.robot_ground_z)});
    // Group returns at about the same range. A group that rises more than ground_max_step is a
    // vertical object (person, pole, wall): its lowest point is ground only within the step, with
    // no slope allowance. This matters where the ground between rings is unseen, so an object's
    // lowest hit can be far from the previous ground point.
    for (size_t i = 0; i < col.size();) {
      size_t j = i;
      float zlow = pts[col[i].second].z, zhigh = zlow;
      int klow = col[i].second;
      while (j < col.size() && col[j].first - col[i].first < P.ground_group_dr) {
        const float z = pts[col[j].second].z;
        if (z < zlow) { zlow = z; klow = col[j].second; }
        zhigh = std::max(zhigh, z);
        ++j;
      }
      const auto& g = ground.back();
      const double rise = zlow - g.second;
      const bool vertical = zhigh - zlow > P.ground_max_step;
      const double allow = vertical ? P.ground_max_step : std::max(P.ground_max_step, slope * (rr[klow] - g.first));
      if (rise <= allow) ground.push_back({rr[klow], zlow});
      i = j;
    }
    for (const auto& e : col) {
      float r = e.first;
      auto it = std::upper_bound(ground.begin(), ground.end(), std::make_pair(r, std::numeric_limits<float>::max()));
      float gz;
      if (it == ground.end()) gz = ground.back().second;
      else if (it == ground.begin()) gz = it->second;
      else {
        auto lo = std::prev(it);
        float w = (it->first - lo->first) > 1e-4f ? (r - lo->first) / (it->first - lo->first) : 0.f;
        gz = lo->second + w * (it->second - lo->second);
      }
      hag[e.second] = pts[e.second].z - gz;
    }
  }
  return hag;
}

// ---------------------------------------------------------------------------------------------
// Clustering

// Connected components of 8-connected occupancy cells. Returns point-index lists.
inline std::vector<std::vector<int>> clusterGrid(const std::vector<Point>& pts, const std::vector<int>& use,
                                                 double cell, int min_points) {
  std::unordered_map<int64_t, std::vector<int>> cells;
  cells.reserve(use.size() / 2 + 1);
  for (int k : use)
    cells[cellKey(static_cast<int>(std::floor(pts[k].x / cell)), static_cast<int>(std::floor(pts[k].y / cell)))]
        .push_back(k);
  std::unordered_map<int64_t, bool> seen;
  seen.reserve(cells.size());
  std::vector<std::vector<int>> out;
  std::vector<std::pair<int, int>> stack;
  for (const auto& kv : cells) {
    if (seen.count(kv.first)) continue;
    std::vector<int> cl;
    const auto& p0 = pts[kv.second.front()];
    stack.assign(1, {static_cast<int>(std::floor(p0.x / cell)), static_cast<int>(std::floor(p0.y / cell))});
    seen[kv.first] = true;
    while (!stack.empty()) {
      auto [i, j] = stack.back();
      stack.pop_back();
      const auto& members = cells.at(cellKey(i, j));
      cl.insert(cl.end(), members.begin(), members.end());
      for (int di = -1; di <= 1; ++di)
        for (int dj = -1; dj <= 1; ++dj) {
          auto key = cellKey(i + di, j + dj);
          if ((di || dj) && cells.count(key) && !seen.count(key)) {
            seen[key] = true;
            stack.push_back({i + di, j + dj});
          }
        }
    }
    if (static_cast<int>(cl.size()) >= min_points) out.push_back(std::move(cl));
  }
  return out;
}

struct Axes {
  double cx, cy;        // centroid
  double ux, uy;        // major axis (unit)
  double width, depth;  // extents along major / minor axis
};

inline Axes principalAxes(const std::vector<Point>& pts, const std::vector<int>& cl) {
  Axes a{};
  for (int k : cl) { a.cx += pts[k].x; a.cy += pts[k].y; }
  a.cx /= cl.size(); a.cy /= cl.size();
  double sxx = 0, syy = 0, sxy = 0;
  for (int k : cl) {
    double dx = pts[k].x - a.cx, dy = pts[k].y - a.cy;
    sxx += dx * dx; syy += dy * dy; sxy += dx * dy;
  }
  double th = 0.5 * std::atan2(2 * sxy, sxx - syy);
  a.ux = std::cos(th); a.uy = std::sin(th);
  double lo = 1e9, hi = -1e9, lo2 = 1e9, hi2 = -1e9;
  for (int k : cl) {
    double dx = pts[k].x - a.cx, dy = pts[k].y - a.cy;
    double u = dx * a.ux + dy * a.uy, v = -dx * a.uy + dy * a.ux;
    lo = std::min(lo, u); hi = std::max(hi, u); lo2 = std::min(lo2, v); hi2 = std::max(hi2, v);
  }
  a.width = cl.size() > 1 ? hi - lo : 0.0;
  a.depth = cl.size() > 1 ? hi2 - lo2 : 0.0;
  return a;
}

// Split a cluster wider than `split_width` wherever its points leave a gap > split_gap along the
// major axis (e.g. two people standing side by side with a little space between them).
inline std::vector<std::vector<int>> splitWide(const std::vector<Point>& pts, const std::vector<int>& cl,
                                               const Params& P) {
  Axes a = principalAxes(pts, cl);
  if (a.width <= P.split_width) return {cl};
  std::vector<std::pair<double, int>> proj;
  proj.reserve(cl.size());
  for (int k : cl) proj.push_back({(pts[k].x - a.cx) * a.ux + (pts[k].y - a.cy) * a.uy, k});
  std::sort(proj.begin(), proj.end());
  std::vector<std::vector<int>> out(1);
  for (size_t i = 0; i < proj.size(); ++i) {
    if (i > 0 && proj[i].first - proj[i - 1].first > P.split_gap) out.emplace_back();
    out.back().push_back(proj[i].second);
  }
  std::vector<std::vector<int>> keep;
  for (auto& o : out)
    if (static_cast<int>(o.size()) >= P.min_cluster_points) keep.push_back(std::move(o));
  return keep;
}

// ---------------------------------------------------------------------------------------------
// Features and scoring

enum Flags : uint8_t {
  GEOMETRY_OK = 1, HAS_REFLECTOR = 2, SIGN_LIKE = 4, CAR_LIKE = 8, TOP_TRUNCATED = 16, BOTTOM_HIDDEN = 32
};

struct Band {
  float height;   // centre above local ground [m]
  int points;
  int rings;
};

struct Candidate {
  double x = 0, y = 0, ground_z = 0;
  double range = 0, height = 0, bottom = 0, width = 0, depth = 0;
  int n_points = 0, n_rings = 0, n_reflective = 0, n_reflective_rings = 0, n_reflective_body = 0, n_reflective_high = 0;
  double reflective_fraction = 0, max_intensity = 0;
  std::vector<Band> bands;
  double geometry_score = 0, reflective_score = 0;
  uint8_t flags = 0;
  std::vector<int> reflective_idx;  // indices into the input points
  std::string reason;               // why it is not a person candidate (debug)
};

// Visible height interval at a given range: rings span [min_elev, max_elev] around the sensor.
inline double visibleTop(double range, const Params& P) {
  return P.lidar_height + range * std::tan(P.max_elevation_deg * M_PI / 180.0);
}
inline double visibleBottom(double range, const Params& P) {
  return std::max(0.0, P.lidar_height + range * std::tan(P.min_elevation_deg * M_PI / 180.0));
}
// Vertical distance between neighbouring rings at a range: how far the true top can be above the
// highest return.
inline double ringGap(double range, const Params& P) { return range * std::tan(P.ring_spacing_deg * M_PI / 180.0); }

inline std::vector<Band> reflectiveBands(const std::vector<std::pair<float, uint16_t>>& h_ring, double merge) {
  std::vector<std::pair<float, uint16_t>> s = h_ring;
  std::sort(s.begin(), s.end());
  std::vector<Band> out;
  size_t i = 0;
  while (i < s.size()) {
    size_t j = i + 1;
    while (j < s.size() && s[j].first - s[j - 1].first <= merge) ++j;
    double sum = 0;
    std::vector<uint16_t> rings;
    for (size_t k = i; k < j; ++k) {
      sum += s[k].first;
      if (std::find(rings.begin(), rings.end(), s[k].second) == rings.end()) rings.push_back(s[k].second);
    }
    out.push_back({static_cast<float>(sum / (j - i)), static_cast<int>(j - i), static_cast<int>(rings.size())});
    i = j;
  }
  return out;
}

inline Candidate describe(const std::vector<Point>& pts, const std::vector<float>& hag, const std::vector<int>& cl,
                          const Params& P) {
  Candidate c;
  Axes a = principalAxes(pts, cl);
  c.x = a.cx; c.y = a.cy;
  c.range = std::hypot(a.cx, a.cy);
  c.width = a.width; c.depth = a.depth;
  c.n_points = static_cast<int>(cl.size());
  double top = -1e9, bot = 1e9, gz = 0;
  std::vector<std::pair<float, uint16_t>> body, all_rings;
  for (int k : cl) {
    top = std::max(top, static_cast<double>(hag[k]));
    bot = std::min(bot, static_cast<double>(hag[k]));
    gz += pts[k].z - hag[k];
    c.max_intensity = std::max(c.max_intensity, static_cast<double>(pts[k].intensity));
    if (pts[k].intensity >= P.reflective_threshold) {
      c.reflective_idx.push_back(k);
      all_rings.push_back({hag[k], pts[k].ring});
      if (hag[k] >= P.band_min_height && hag[k] <= P.band_max_height) body.push_back({hag[k], pts[k].ring});
      if (hag[k] > P.sign_min_height) ++c.n_reflective_high;
    }
  }
  c.height = top; c.bottom = bot; c.ground_z = gz / cl.size();
  c.n_reflective = static_cast<int>(c.reflective_idx.size());
  c.n_reflective_body = static_cast<int>(body.size());
  c.reflective_fraction = static_cast<double>(c.n_reflective) / c.n_points;
  std::vector<uint16_t> cl_rings;
  for (int k : cl)
    if (std::find(cl_rings.begin(), cl_rings.end(), pts[k].ring) == cl_rings.end()) cl_rings.push_back(pts[k].ring);
  c.n_rings = static_cast<int>(cl_rings.size());
  std::vector<uint16_t> rings;
  for (auto& hr : all_rings)
    if (std::find(rings.begin(), rings.end(), hr.second) == rings.end()) rings.push_back(hr.second);
  c.n_reflective_rings = static_cast<int>(rings.size());
  c.bands = reflectiveBands(body, P.band_merge);
  return c;
}

// Decide flags and scores. Thresholds degrade with range through the sensor model:
// - close: the top may be above the highest ring (TOP_TRUNCATED) and the feet below the lowest;
// - far: the highest return may be up to one ring gap below the true top.
inline void score(Candidate& c, const Params& P) {
  const double vtop = visibleTop(c.range, P), vbot = visibleBottom(c.range, P), gap = ringGap(c.range, P);
  if (c.height >= vtop - 0.1) c.flags |= TOP_TRUNCATED;
  if (vbot > P.max_bottom) c.flags |= BOTTOM_HIDDEN;
  const double min_h = std::min(P.min_height - gap, vtop - 0.25);
  // the lowest return kept is at least min_hag above ground and may be one ring gap above that
  const double max_bot = std::max(P.max_bottom, std::max(vbot, P.min_hag) + gap);

  int ok = 0, total = 5;
  std::string why;
  if (c.height >= min_h) ++ok; else why += "short ";
  if (c.height <= P.max_height) ++ok; else why += "tall ";
  if (c.width >= P.min_width && c.width <= P.max_width) ++ok; else why += "width ";
  if (c.depth <= P.max_depth) ++ok; else why += "depth ";
  if (c.bottom <= max_bot) ++ok; else why += "floating ";
  c.geometry_score = static_cast<double>(ok) / total;
  if (ok == total) c.flags |= GEOMETRY_OK;

  if (std::max(c.width, c.depth) > P.car_min_length) { c.flags |= CAR_LIKE; why += "car-sized "; }
  const bool high_reflector = c.n_reflective_high > 0 && c.n_reflective_high >= c.n_reflective_body;
  const bool dominant = c.n_rings >= P.fraction_min_rings && c.reflective_fraction > P.max_person_reflective_fraction;
  if (high_reflector || dominant) {
    c.flags |= SIGN_LIKE; why += "sign-like ";
  }
  if (c.n_reflective_body >= P.min_reflective_points && !(c.flags & SIGN_LIKE)) c.flags |= HAS_REFLECTOR;

  // Single-scan reflective evidence: one band on one ring is common (M0); more is stronger.
  if (c.flags & HAS_REFLECTOR) {
    int extra_rings = 0;
    for (const auto& b : c.bands) extra_rings += b.rings;
    extra_rings -= 1;
    c.reflective_score = std::min(1.0, 0.6 + 0.2 * (static_cast<int>(c.bands.size()) - 1) + 0.1 * extra_rings);
  } else {
    c.reflective_score = 0.0;
    if (c.n_reflective == 0) why += "no-reflector ";
  }
  c.reason = why;
}

struct DetectorOutput {
  std::vector<Candidate> candidates;   // every cluster that is person-shaped or carries reflectors
  std::vector<float> hag;              // per input point
  std::vector<int> nonground;          // indices used for clustering
  int n_clusters = 0;
};

inline DetectorOutput detect(const std::vector<Point>& pts, const Params& P) {
  DetectorOutput out;
  out.hag = groundHeightScanLine(pts, P);
  for (size_t k = 0; k < pts.size(); ++k) {
    double r = std::hypot(pts[k].x, pts[k].y);
    if (out.hag[k] > P.min_hag && out.hag[k] < P.max_hag && r > P.min_range && r < P.max_range)
      out.nonground.push_back(static_cast<int>(k));
  }
  auto clusters = clusterGrid(pts, out.nonground, P.cluster_cell, P.min_cluster_points);
  out.n_clusters = static_cast<int>(clusters.size());
  for (const auto& cl0 : clusters) {
    // quick reject of big structures before splitting (hedges, walls, buildings)
    for (const auto& cl : splitWide(pts, cl0, P)) {
      Candidate c = describe(pts, out.hag, cl, P);
      score(c, P);
      if ((c.flags & GEOMETRY_OK) || c.n_reflective > 0) out.candidates.push_back(std::move(c));
    }
  }
  return out;
}

// ---------------------------------------------------------------------------------------------
// Static-reflector memory (odom frame)
//
// Remembers, per odom cell, since when reflective returns have been seen there without a pause
// longer than max_gap. Signs, delineators and plates of parked cars accumulate seconds; a
// walking person does not. A person standing still also accumulates: the tracker must combine
// this with its own motion history (a handshake requires standing still).
class StaticReflectorMemory {
 public:
  StaticReflectorMemory(double cell = 0.5, double max_gap = 1.5, double forget = 5.0)
      : cell_(cell), max_gap_(max_gap), forget_(forget) {}

  void add(double t, const std::vector<std::pair<double, double>>& odom_xy) {
    for (const auto& p : odom_xy) {
      auto key = key_(p.first, p.second);
      auto it = cells_.find(key);
      if (it == cells_.end() || t - it->second.last > max_gap_) cells_[key] = {t, t};
      else it->second.last = std::max(it->second.last, t);
    }
  }

  // Longest continuous presence among the cells of these points that are still active at t.
  double staticSeconds(double t, const std::vector<std::pair<double, double>>& odom_xy) const {
    double best = 0.0;
    for (const auto& p : odom_xy) {
      auto it = cells_.find(key_(p.first, p.second));
      if (it != cells_.end() && t - it->second.last <= max_gap_) best = std::max(best, it->second.last - it->second.first);
    }
    return best;
  }

  void prune(double t) {
    for (auto it = cells_.begin(); it != cells_.end();)
      it = (t - it->second.last > forget_) ? cells_.erase(it) : std::next(it);
  }

  size_t size() const { return cells_.size(); }

 private:
  struct Cell { double first, last; };
  int64_t key_(double x, double y) const {
    return cellKey(static_cast<int>(std::floor(x / cell_)), static_cast<int>(std::floor(y / cell_)));
  }
  double cell_, max_gap_, forget_;
  std::unordered_map<int64_t, Cell> cells_;
};

}  // namespace rcd
