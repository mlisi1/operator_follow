// Deterministic offline run. stdin lines: "S t x y yaw n" then n lines "x y range h flags color" (base_link;
// flags as OperatorCandidate, 64 = rear depth),
// or "L t [x_min x_max y_min y_max]" (lock request, optional zone), or "R t" (release). stdout: "t state id x y" per scan (FOLLOWING_UNSEEN: following, no goal); transitions on stderr.
// args: key=value for the zone (zone_x_min etc.)
#include <cstdio>
#include <iostream>
#include <map>
#include "operator_tracker/people.hpp"
#include "operator_tracker/tracker.hpp"
int main(int argc, char** argv) {
  double rbc = 1, fx = 1, fxh = 10; opt::Params P; const bool people = argc > 1 && std::string(argv[1]) == "people"; opt::PeopleParams PP;
  std::map<std::string, double*> m{{"zone_x_min", &P.zone_x_min}, {"zone_x_max", &P.zone_x_max},
    {"zone_y_min", &P.zone_y_min}, {"zone_y_max", &P.zone_y_max}, {"tape_timeout", &P.tape_timeout},
    {"lock_min_motion", &P.lock_min_motion}, {"gate_max", &P.gate_max}, {"color_only_max", &P.color_only_max}, {"drop_lock", &P.drop_lock}, {"cue_timeout", &PP.cue_timeout}, {"fixture_age", &PP.fixture_age}, {"fixture_forget", &PP.fixture_forget}, {"fixtures", &fx}, {"fixture_hits", &fxh},
    {"resume_min_x", &P.resume_min_x}, {"resume_by_color", &rbc}};
  for (int i = people ? 2 : 1; i < argc; ++i) { std::string a = argv[i]; auto e = a.find('=');
    if (e == std::string::npos || !m.count(a.substr(0, e))) { std::cerr << "unknown " << a << "\n"; return 1; }
    *m[a.substr(0, e)] = std::stod(a.substr(e + 1)); }
  P.resume_by_color = rbc != 0; PP.fixtures = fx != 0; PP.fixture_hits = int(fxh); opt::PeopleTracker pt(PP); opt::Tracker k(P); std::string c; double t;
  while (std::cin >> c >> t) {
    if (c == "L") {  // "L t" or "L t x_min x_max y_min y_max" (zone for this request)
      std::string rest; std::getline(std::cin, rest); double z[4];
      if (std::sscanf(rest.c_str(), "%lf %lf %lf %lf", z, z + 1, z + 2, z + 3) == 4) k.setZone(z[0], z[1], z[2], z[3]);
      if (!k.requestLock(t)) std::cerr << t << " request refused (not IDLE)\n";
      continue;
    }
    if (c == "R") { k.release(t, "released by request"); continue; }
    opt::Pose2 p; int n; std::cin >> p.x >> p.y >> p.yaw >> n;
    std::vector<opt::Obs> v(n);
    for (auto& o : v) { double x, y; int f; std::cin >> x >> y >> o.range >> o.height >> f >> o.color;
      o.x = p.x + std::cos(p.yaw) * x - std::sin(p.yaw) * y; o.y = p.y + std::sin(p.yaw) * x + std::cos(p.yaw) * y;
      o.geometry = f & 1; o.tape = (f & 2) && !(f & 12); o.height_ok = !(f & 112); }  // 64: rear depth, height not comparable with lidar
    if (people) {  // "t id status color x y range tape age_unseen since_cue"
      pt.update(t, v);
      for (auto& q : pt.people()) if (q.status) printf("%.3f %d %d %d %.3f %.3f %.2f %d %.2f %.2f\n", t, q.id, q.status, q.color(), q.x, q.y, q.range, q.tape, t - q.t_seen, t - q.t_cue);
      continue;
    }
    k.update(t, p, v);
    const auto* L = k.locked();
    printf("%.3f %s %d %.3f %.3f\n", t, k.state() == opt::FOLLOWING && !k.goalValid(t) ? "FOLLOWING_UNSEEN" : opt::name(k.state()), k.lockedId(), L ? L->x : NAN, L ? L->y : NAN);
  }
  for (auto& e : k.log) fprintf(stderr, "%.1f %s -> %s: %s\n", e.t, opt::name(e.from), opt::name(e.to), e.reason.c_str());
}
