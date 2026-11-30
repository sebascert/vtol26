// Stream independent matched-state allocator solves and rigid-body rollouts
// using the standalone model.
#include "dynamics.hpp"
#include "model_profile.hpp"
#include "vehicle_model.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
using namespace dynamics;
using namespace pso_runtime;

template <class T> void read(std::istream &in, T &a) {
  for (auto &x : a)
    if (!(in >> x) || !std::isfinite(x))
      throw std::runtime_error("invalid numeric column");
}
template <class T> void emit(const T &a) {
  for (auto x : a)
    std::cout << ' ' << x;
}
Quaternion quat(Vec r) {
  double cr = cos(r[0] / 2), sr = sin(r[0] / 2), cp = cos(r[1] / 2),
         sp = sin(r[1] / 2), cy = cos(r[2] / 2), sy = sin(r[2] / 2);
  return {cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
          cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy};
}
Vec body(Vec v, Vec r) {
  double cr = cos(r[0]), sr = sin(r[0]), cp = cos(r[1]), sp = sin(r[1]),
         cy = cos(r[2]), sy = sin(r[2]);
  double f = cy * v[0] + sy * v[1], side = -sy * v[0] + cy * v[1];
  return {cp * f - sp * v[2], sr * sp * f + cr * side + sr * cp * v[2],
          cr * sp * f - sr * side + cr * cp * v[2]};
}
void modify(ModelParameters &v, const std::string &type) {
  if (type == "budget-small") {
    v.num_particulas = 48;
    v.max_iteraciones = 7;
    v.ciclos_externos = 2;
  }
  if (type == "equal-more-particles") {
    v.num_particulas = 192;
    v.max_iteraciones = 7;
    v.ciclos_externos = 2;
  }
  if (type == "equal-more-cycles") {
    v.num_particulas = 96;
    v.max_iteraciones = 7;
    v.ciclos_externos = 4;
  }
  if (type == "budget-large") {
    v.num_particulas = 192;
    v.max_iteraciones = 31;
    v.ciclos_externos = 4;
  }
  if (type == "radius-small")
    v.k_am *= .5;
  if (type == "radius-large")
    v.k_am *= 2;
  if (type == "contract-fast")
    v.contraccion_k_am = .4;
  if (type == "contract-slow")
    v.contraccion_k_am = .95;
  if (type == "position2")
    v.k_pos *= 2;
  if (type == "attitude2")
    v.k_orientacion *= 2;
  if (type == "regularization2")
    v.k_dinamica *= 2;
  if (type == "horizon15")
    v.dt = .15;
  if (type == "horizon20")
    v.dt = .2;
  if (type == "horizon30")
    v.dt = .3;
  if (type == "horizon50")
    v.dt = .5;
  if (type.find("mass-") == 0)
    v.masa *= type.find("minus") != std::string::npos ? .92 : 1.08;
  if (type.find("inertia-") == 0)
    for (auto &i : v.inercia)
      i *= type.find("minus") != std::string::npos ? .8 : 1.2;
  if (type.find("cg-") == 0)
    for (auto &r : v.force_positions)
      r[0] -= type.find("aft") != std::string::npos ? -.015 : .015;
  if (type.find("thrust-") == 0)
    v.coeficiente_empuje[0] *=
        type.find("plus") != std::string::npos ? 1.04 : .96;
  if (type.find("aero-") == 0)
    v.cl_alpha_ala *= type.find("plus") != std::string::npos ? 1.2 : .8;
}
RuntimeLimits limits(const Vehicle &v) {
  return {static_cast<size_t>(v.num_particulas), v.max_iteraciones,
          v.ciclos_externos};
}
void eval(std::istream &in) {
  std::string type;
  unsigned seed;
  in >> type >> seed;
  Vehicle v = modelParameters();
  modify(v, type);
  Optimizer opt(v);
  VehicleState s;
  PoseTarget goal;
  Command center, actual;
  Reference ref;
  read(in, s.position);
  read(in, s.orientation);
  read(in, s.velocity);
  read(in, s.angular_rate);
  read(in, goal.position);
  read(in, goal.orientation);
  read(in, center);
  read(in, actual);
  read(in, ref.position);
  read(in, ref.velocity);
  in >> ref.yaw;
  State x{s.position, s.velocity, quat(s.orientation), s.angular_rate};
  auto own = guidance(x, ref, v);
  if (type == "trim-center")
    center = opt.initialActuatorState();
  if (type == "own-guidance")
    goal = own;
  auto t = std::chrono::steady_clock::now();
  auto res = opt.solve(s, goal, center, limits(v), seed);
  double ms = std::chrono::duration<double, std::milli>(
                  std::chrono::steady_clock::now() - t)
                  .count();
  auto vb = body(s.velocity, s.orientation);
  auto w = bodyWrench(v, vb, res.actuators),
       recorded = bodyWrench(v, vb, actual);
  std::cout << res.fitness << ' ' << res.position_error_m << ' '
            << res.objective_evaluations << ' ' << ms;
  emit(res.actuators);
  emit(w.force);
  emit(w.moment);
  emit(recorded.force);
  emit(recorded.moment);
  emit(own.position);
  emit(own.orientation);
  std::cout << '\n';
}
void step(std::istream &in) {
  int n;
  double h;
  in >> h >> n;
  State s;
  read(in, s.position);
  read(in, s.velocity);
  read(in, s.attitude);
  read(in, s.rate);
  auto v = modelParameters();
  for (int j = 0; j < n; ++j) {
    double dt;
    Command u;
    in >> dt;
    read(in, u);
    int sub = std::max(1, int(ceil(dt / h)));
    for (int k = 0; k < sub; ++k)
      advance(s, v, u, dt / sub, true);
  }
  std::cout << n;
  emit(s.position);
  emit(s.velocity);
  emit(s.attitude);
  emit(s.rate);
  std::cout << '\n';
}
void wrench(std::istream &in) {
  Vec vb;
  Command u;
  read(in, vb);
  read(in, u);
  auto w = bodyWrench(modelParameters(), vb, u);
  std::cout << 0;
  emit(w.force);
  emit(w.moment);
  std::cout << '\n';
}
// Closed-loop simulations perturb the plant and the allocator independently.
// The path is sampled at 50 Hz.
void fly(std::string type, unsigned seed, std::istream &in) {
  auto plant = modelParameters(), pred = plant;
  modify(plant, type);
  if (type.find("-plant") == std::string::npos)
    modify(pred, type);
  Optimizer opt(pred);
  auto center = opt.initialActuatorState(), u = center, prev = u;
  State s;
  std::mt19937 rng(seed);
  double old = -1, t;
  Reference ref;
  const char *wind_origin = std::getenv("VTOL_STUDY_WIND_T0");
  double wind_start = wind_origin ? std::stod(wind_origin) : 0.;
  const char *onset = std::getenv("VTOL_STUDY_WIND_ONSET");
  double wind_onset = onset ? std::stod(onset) : -1e9;
  std::array<double, 3> wind{};
  std::string line, last_phase;
  int tick = 0;
  while (std::getline(in, line)) {
    std::istringstream row(line);
    if (!(row >> t))
      continue;
    read(row, ref.position);
    read(row, ref.velocity);
    row >> ref.yaw;
    std::string phase;
    row >> phase;
    if (type == "phase-reset" && phase != last_phase)
      center = opt.initialActuatorState();
    last_phase = phase;
    if (tick++ == 0 && type == "initial-heading")
      s.attitude = quat({0, 0, ref.yaw});
    if (old >= 0) {
      double dt = t - old;
      int sub = type == "step-half" ? 8 : type == "step-quarter" ? 16 : 4;
      wind = {0, 0, 0};
      if (type == "wind-head")
        wind[0] = -2;
      if (type == "wind-tail")
        wind[0] = 2;
      if (type == "wind-cross")
        wind[1] = 2;
      if (type == "wind-gust")
        wind[1] = 2 * std::sin((t + wind_start) * 1.3);
      if (t + wind_start < wind_onset)
        wind = {0, 0, 0};
      for (int j = 0; j < sub; ++j) {
        for (int k = 0; k < 3; ++k)
          s.velocity[k] -= wind[k];
        advance(s, plant, u, dt / sub, type != "free");
        for (int k = 0; k < 3; ++k) {
          s.velocity[k] += wind[k];
          s.position[k] += wind[k] * dt / sub;
        }
        if (type == "pad-friction" && s.position[2] >= 0) {
          double mag = std::hypot(s.velocity[0], s.velocity[1]);
          if (mag > 0) {
            double a = std::max(0., 1 - .3 * plant.g * dt / (sub * mag));
            s.velocity[0] *= a;
            s.velocity[1] *= a;
          }
        }
      }
    }
    auto g = guidance(s, ref, pred);
    auto res =
        opt.solve({s.position, euler(s.attitude), s.velocity, s.rate}, g,
                  (type == "trim-center" ? opt.initialActuatorState() : center),
                  limits(pred), rng());
    center = res.actuators;
    prev = u;
    u = center;
    for (int j = 0; j < 9; ++j) {
      if (type == "motor-lag" && j < 3)
        u[j] = prev[j] + (1 - std::exp(-.02 / .08)) * (u[j] - prev[j]);
      if (type == "tilt-slew" && (j == 3 || j == 4))
        u[j] = std::clamp(u[j], prev[j] - .012, prev[j] + .012);
      if (type == "servo-deadband" && j >= 3 && std::abs(u[j] - prev[j]) < .015)
        u[j] = prev[j];
    }
    if (type == "tilt-offset")
      u[3] = std::min(plant.actuator_max[3], u[3] + .015);
    if (type == "stuck-surface")
      u[7] = 0;
    if (type == "live-motor-bias")
      u[0] =
          std::clamp(u[0] + 30., plant.actuator_min[0], plant.actuator_max[0]);
    if (type == "live-tilt-slew")
      for (int j = 3; j < 5; ++j) {
        double limit =
            .6 * .02 * (plant.actuator_max[j] - plant.actuator_min[j]) / 2;
        u[j] = std::clamp(u[j], prev[j] - limit, prev[j] + limit);
      }
    std::cout << t;
    emit(s.position);
    emit(s.velocity);
    emit(s.attitude);
    emit(s.rate);
    emit(u);
    std::cout << ' ' << res.fitness << '\n';
    old = t;
  }
}
int main(int argc, char **argv) {
  try {
    std::cout << std::setprecision(17);
    std::string mode = argv[1];
    if (mode == "fly" && argc == 4) {
      fly(argv[2], std::stoul(argv[3]), std::cin);
      return 0;
    }
    std::string line;
    while (std::getline(std::cin, line)) {
      std::istringstream row(line);
      if (mode == "eval")
        eval(row);
      else if (mode == "step")
        step(row);
      else if (mode == "wrench")
        wrench(row);
      else
        throw std::runtime_error("unknown mode");
    }
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
