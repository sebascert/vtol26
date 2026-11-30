// Synthetic-only transition feasibility test. A trim schedule supplies a pitch
// reference to a velocity/altitude outer loop; every applied command comes from
// the nine-channel PSO.
#include "dynamics.hpp"
#include "model_profile.hpp"
#include "vehicle_model.hpp"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <random>
#include <sstream>
#include <string>
#include <vector>
using namespace dynamics;
using namespace pso_runtime;
struct Trim {
  double speed, pitch;
  Command command;
};
double ramp(double t, double lo, double hi, double a, double b) {
  return a + (b - a) * std::clamp((t - lo) / (hi - lo), 0., 1.);
}
auto readTrim(const char *path) {
  std::ifstream f(path);
  std::string line;
  std::getline(f, line);
  std::vector<Trim> rows;
  while (std::getline(f, line)) {
    std::replace(line.begin(), line.end(), ',', ' ');
    std::istringstream in(line);
    double speed, ok, n, frac, p, t, front, rear, r, a;
    if (in >> speed >> ok >> n >> frac >> p >> t >> front >> rear >> r >> a)
      rows.push_back({speed, p, {front, front, rear, t, t, r, r, a, -a}});
  }
  return rows;
}
Trim trimAt(const std::vector<Trim> &table, double v) {
  auto it =
      std::lower_bound(table.begin(), table.end(), v,
                       [](const Trim &r, double s) { return r.speed < s; });
  if (it == table.begin())
    return *it;
  if (it == table.end())
    return table.back();
  auto b = *it, a = *(it - 1);
  double f = (v - a.speed) / (b.speed - a.speed);
  a.pitch += f * (b.pitch - a.pitch);
  for (int i = 0; i < 9; ++i)
    a.command[i] += f * (b.command[i] - a.command[i]);
  return a;
}
Vec bodyVelocity(Vec v, Vec r) {
  double cr = cos(r[0]), sr = sin(r[0]), cp = cos(r[1]), sp = sin(r[1]),
         cy = cos(r[2]), sy = sin(r[2]);
  double f = cy * v[0] + sy * v[1], side = -sy * v[0] + cy * v[1];
  return {cp * f - sp * v[2], sr * sp * f + cr * side + sr * cp * v[2],
          cr * sp * f - sr * side + cr * cp * v[2]};
}
int main(int argc, char **argv) {
  if (argc != 5)
    return 1;
  auto table = readTrim(argv[1]);
  if (table.empty())
    return 1;
  std::string kind = argv[2];
  double sign = std::stod(argv[3]), wind = std::stod(argv[4]);
  auto v = modelParameters();
  Optimizer o(v);
  std::mt19937 rnd(26);
  auto u = o.initialActuatorState();
  State s;
  double course = 0, dt = .02;
  Vec dest{}, speedRef{};
  std::cout << std::setprecision(12)
            << "t,phase,ref_speed,airspeed,height,ref_height,roll,pitch,yaw,"
               "aero_fraction,rotor_tilt,peak_normalized_motor,error_m\n";
  for (int n = 0; n <= 4500; ++n) {
    double t = n * dt;
    double speed = 0, height = 1.2, turn = 0;
    std::string phase;
    bool abort = kind == "interrupt";
    if (t < 5) {
      phase = "takeoff";
      height = ramp(t, 0, 4, 0, 1.2);
    } else if (t < 10) {
      phase = "hover";
    } else if (t < (abort ? 22 : 40)) {
      phase = "forward-transition";
      speed = ramp(t, 10, 40, 0, 12);
    } else if (t < (abort ? 34 : 52)) {
      phase = abort ? "abort-to-hover" : "cruise";
      speed = abort ? ramp(t, 22, 34, 4.8, 0) : 12;
      if (kind == "turn" && t >= 41 && t < 50)
        turn = sign * .045;
    } else if (!abort && t < 76) {
      phase = "back-transition";
      speed = ramp(t, 52, 76, 12, 0);
    } else if (t < 83) {
      phase = "hover-return";
    } else {
      phase = "landing";
      height = ramp(t, 83, 89, 1.2, 0);
    }
    course += turn * dt;
    double hdg = course + (sign < 0 ? 3.141592653589793 : 0);
    if (n == 0 && sign < 0)
      s.attitude = {0, 0, 0, 1};
    Vec vr{speed * cos(hdg), speed * sin(hdg), 0};
    for (int k = 0; k < 2; ++k)
      dest[k] += vr[k] * dt;
    dest[2] = -height;
    auto r = euler(s.attitude);
    Vec air = s.velocity;
    air[1] -= wind;
    auto vb = bodyVelocity(air, r);
    double as = std::hypot(vb[0], vb[1], vb[2]);
    auto trim = trimAt(table, speed);
    Reference ref{dest, vr, hdg};
    auto goal = guidance(s, ref, v);
    if (speed > 1.) {
      double blend = std::clamp((speed - 1.) / 3., 0., 1.);
      double attref[3] = {std::atan(speed * turn / v.g), trim.pitch, hdg};
      for (int k = 0; k < 3; ++k) {
        double err = std::remainder(attref[k] - r[k], 2 * acos(-1.));
        double next = r[k] + v.dt * s.rate[k] +
                      .5 * v.dt * v.dt * (16 * err - 8 * s.rate[k]);
        goal.orientation[k] +=
            blend * std::remainder(next - goal.orientation[k], 2 * acos(-1.));
      }
    }
    auto center = u;
    if (speed > 1)
      for (int k = 0; k < 9; ++k)
        center[k] += .04 * (trim.command[k] - center[k]);
    auto res = o.solve({s.position, r, s.velocity, s.rate}, goal, center,
                       {96, 15, 2}, rnd());
    u = res.actuators;
    auto zero = u;
    zero[0] = zero[1] = zero[2] = 0;
    auto w = bodyWrench(v, vb, zero);
    double support =
        (sin(r[1]) * w.force[0] -
         cos(r[1]) * (sin(r[0]) * w.force[1] + cos(r[0]) * w.force[2])) /
        (v.masa * v.g);
    double err = std::hypot(s.position[0] - dest[0], s.position[1] - dest[1],
                            s.position[2] - dest[2]);
    std::cout << t << ',' << phase << ',' << speed << ',' << as << ','
              << -s.position[2] << ',' << height << ',' << r[0] << ',' << r[1]
              << ',' << r[2] << ',' << support << ',' << (u[3] + u[4]) / 2
              << ',' << std::max({u[0], u[1], u[2]}) / 2000 << ',' << err
              << '\n';
    if (std::abs(r[0]) > 1.35 || std::abs(r[1]) > 1.35 || err > 25) {
      std::cerr << "research envelope exceeded at " << t << " s\n";
      return 2;
    }
    s.velocity[1] -= wind;
    advance(s, v, u, dt, true);
    s.velocity[1] += wind;
    s.position[1] += wind * dt;
  }
}
