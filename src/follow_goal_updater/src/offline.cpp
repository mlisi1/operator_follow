// follow_goal_offline: the goal core (follow_goal.hpp) on text input, for the replay evaluation (eval/m4_eval.py).
// stdin, per frame, two lines:
//   F t opx opy op_speed valid conf a b c side  rx ry ryaw  gx0 gy0 res W H
//   <W*H digits: traversability class per cell, row-major (iy*W + ix): 0 road, 1 degraded, 2 lethal, 3 unknown>
// op*: operator in the robot frame; edge in the robot frame; r*: robot pose in the grid frame; g*: grid origin.
// optional args: key=value for Params (use_corridor, turn_to_operator (default 0), follow_dist, standoff, edge_offset, min_edge_conf, unknown_unsafe).
// use_corridor defaults to 1 here (the M4 corridor checks); 0 gives the standalone mode.
// stdout per frame: "t hold x y yaw on_corridor operator_offroad speed_limit | reason" (goal in the robot frame).
// A line "G vx wz following fresh hold opx opy speed_limit" asks the velocity gate: stdout "vx wz | why".
// Output is flushed per answer, so a driver may run it step by step (eval/m4_sim.py).
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <string>
#include "follow_goal_updater/follow_goal.hpp"

int main(int argc, char** argv) {
  fgu::Params P; P.use_corridor = true;
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i]; const auto e = a.find('='); if (e == std::string::npos) continue;
    const std::string k = a.substr(0, e); const double v = std::atof(a.c_str() + e + 1);
    if (k == "follow_dist") P.follow_dist = v; else if (k == "standoff") P.standoff = v;
    else if (k == "edge_offset") P.edge_offset = v; else if (k == "min_edge_conf") P.min_edge_conf = v;
    else if (k == "use_corridor") P.use_corridor = v != 0;
    else if (k == "turn_to_operator") P.turn_to_operator = v != 0;
    else if (k == "unknown_unsafe") P.unknown_unsafe = v != 0;
    else { std::cerr << "unknown param " << k << "\n"; return 1; }
  }
  std::string hdr, cells;
  while (std::getline(std::cin, hdr)) {
    if (hdr.rfind("G ", 0) == 0) {
      double vx, wz, f, fr, h, ox, oy, lim;
      if (std::sscanf(hdr.c_str(), "G %lf %lf %lf %lf %lf %lf %lf %lf", &vx, &wz, &f, &fr, &h, &ox, &oy, &lim) != 8) { std::cerr << "bad G\n"; return 1; }
      const auto c = fgu::gate(vx, wz, f != 0, fr != 0, h != 0, {ox, oy}, lim, P);
      std::printf("%.5f %.5f | %s\n", c.vx, c.wz, c.why.c_str()); std::fflush(stdout); continue;
    }
    if (!std::getline(std::cin, cells)) break;
    double t, ox, oy, sp, valid, conf, a, b, c, side, rx, ry, ryaw, gx, gy, res; int W, H;
    if (std::sscanf(hdr.c_str(), "F %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %d %d",
                    &t, &ox, &oy, &sp, &valid, &conf, &a, &b, &c, &side, &rx, &ry, &ryaw, &gx, &gy, &res, &W, &H) != 18) {
      std::cerr << "bad header: " << hdr << "\n"; return 1; }
    if (static_cast<int>(cells.size()) != W * H) { std::cerr << "bad grid at " << t << "\n"; return 1; }
    fgu::Edge E; E.valid = valid != 0; E.conf = conf; E.a = a; E.b = b; E.c = c; E.side = static_cast<int>(side);
    const double cr = std::cos(ryaw), sr = std::sin(ryaw);
    auto cost = [&](double x, double y) {
      const double wx = rx + cr * x - sr * y, wy = ry + sr * x + cr * y;
      const int ix = static_cast<int>(std::floor((wx - gx) / res)), iy = static_cast<int>(std::floor((wy - gy) / res));
      if (ix < 0 || iy < 0 || ix >= W || iy >= H) return fgu::UNKNOWN;
      const char k = cells[iy * W + ix];
      return k == '2' ? fgu::UNSAFE : k == '3' ? fgu::UNKNOWN : fgu::SAFE; };
    const auto g = fgu::computeGoal({ox, oy}, sp, E, cost, P);
    std::printf("%.3f %d %.6f %.6f %.6f %d %d %.3f | %s\n", t, g.hold, g.x, g.y, g.yaw, g.on_corridor, g.operator_offroad, g.speed_limit, g.reason.c_str());
    std::fflush(stdout);
  }
  return 0;
}
