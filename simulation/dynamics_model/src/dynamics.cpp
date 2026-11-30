#include "dynamics.hpp"

#include "vehicle_model.hpp"
#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>

namespace dynamics {
namespace {
Vec cross(const Vec &a, const Vec &b) {
  return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2],
          a[0] * b[1] - a[1] * b[0]};
}
Quaternion product(const Quaternion &a, const Quaternion &b) {
  return {a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
          a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
          a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
          a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]};
}
Quaternion conjugate(const Quaternion &q) {
  return {q[0], -q[1], -q[2], -q[3]};
}
Quaternion unit(Quaternion q) {
  const auto n =
      std::sqrt(std::inner_product(q.begin(), q.end(), q.begin(), 0.0));
  if (!std::isfinite(n) || n < 1e-12)
    throw std::runtime_error("invalid quaternion norm");
  for (auto &v : q)
    v /= n;
  return q;
}
Vec rotate(const Quaternion &q, const Vec &v) {
  const auto r = product(product(q, {0, v[0], v[1], v[2]}), conjugate(q));
  return {r[1], r[2], r[3]};
}
Quaternion rotation(const Vec &angle) {
  const double n = std::hypot(angle[0], angle[1], angle[2]);
  const double k = n > 1e-12 ? std::sin(n / 2) / n : 0.5;
  return {std::cos(n / 2), k * angle[0], k * angle[1], k * angle[2]};
}
State derivative(const State &s, const Vehicle &v, const Command &u) {
  auto q = unit(s.attitude);
  const auto wrench =
      pso_runtime::bodyWrench(v, rotate(conjugate(q), s.velocity), u);
  const auto force = rotate(q, wrench.force);
  Vec momentum;
  for (size_t i = 0; i < 3; ++i)
    momentum[i] = v.inercia[i] * s.rate[i];
  auto gyro = cross(s.rate, momentum);
  State d;
  d.position = s.velocity;
  d.attitude = product(q, {0, s.rate[0], s.rate[1], s.rate[2]});
  for (double &x : d.attitude)
    x *= 0.5;
  for (size_t i = 0; i < 3; ++i) {
    d.velocity[i] = force[i] / v.masa;
    d.rate[i] = (wrench.moment[i] - gyro[i]) / v.inercia[i];
  }
  d.velocity[2] += v.g;
  return d;
}
State offset(State s, const State &d, double h) {
  for (size_t i = 0; i < 3; ++i) {
    s.position[i] += h * d.position[i];
    s.velocity[i] += h * d.velocity[i];
    s.rate[i] += h * d.rate[i];
  }
  for (size_t i = 0; i < 4; ++i)
    s.attitude[i] += h * d.attitude[i];
  return s;
}
} // namespace
Vec euler(const Quaternion &q) {
  return {std::atan2(2 * (q[0] * q[1] + q[2] * q[3]),
                     1 - 2 * (q[1] * q[1] + q[2] * q[2])),
          std::asin(std::clamp(2 * (q[0] * q[2] - q[3] * q[1]), -1.0, 1.0)),
          std::atan2(2 * (q[0] * q[3] + q[1] * q[2]),
                     1 - 2 * (q[2] * q[2] + q[3] * q[3]))};
}
void advance(State &s, const Vehicle &v, const Command &u, double dt,
             bool flat_pad) {
  // Explicit midpoint with ideal commands held throughout the control
  // interval.
  const int steps = static_cast<int>(std::ceil(dt / 0.005));
  for (int i = 0; i < steps; ++i) {
    const double h = dt / steps;
    const auto mid = offset(s, derivative(s, v, u), h / 2);
    s = offset(s, derivative(mid, v, u), h);
    // Frictionless, inelastic normal contact at the launch CG height (NED).
    // Tangential velocity, attitude and the command remain unconstrained.
    if (flat_pad && s.position[2] >= 0) {
      s.position[2] = 0;
      s.velocity[2] = std::min(0.0, s.velocity[2]);
    }
    s.attitude = unit(s.attitude);
  }
}
pso_runtime::PoseTarget guidance(const State &s, const Reference &ref,
                                 const Vehicle &v) {
  Vec accel;
  pso_runtime::PoseTarget target;
  for (size_t i = 0; i < 3; ++i) {
    accel[i] = std::clamp(2.0 * (ref.position[i] - s.position[i]) +
                              2.8 * (ref.velocity[i] - s.velocity[i]),
                          -3.0, 3.0);
    target.position[i] =
        s.position[i] + s.velocity[i] * v.dt + 0.5 * accel[i] * v.dt * v.dt;
  }
  // Point the negative body Z axis along the required non-gravitational
  // force.
  const double forward =
      std::cos(ref.yaw) * accel[0] + std::sin(ref.yaw) * accel[1];
  const double right =
      -std::sin(ref.yaw) * accel[0] + std::cos(ref.yaw) * accel[1];
  const double up = v.g - accel[2];
  const double pitch = std::atan2(-forward, up),
               roll = std::atan2(right, std::hypot(forward, up));
  auto desired =
      product(product(rotation({0, 0, ref.yaw}), rotation({0, pitch, 0})),
              rotation({roll, 0, 0}));
  auto err = product(conjugate(s.attitude), desired);
  if (err[0] < 0)
    for (auto &x : err)
      x = -x;
  const double n = std::hypot(err[1], err[2], err[3]);
  const double scale = n > 1e-12 ? 2 * std::atan2(n, err[0]) / n : 2.0;
  Vec delta;
  for (size_t i = 0; i < 3; ++i) {
    const double alpha = 16 * scale * err[i + 1] - 8 * s.rate[i];
    delta[i] = v.dt * s.rate[i] + 0.5 * v.dt * v.dt * alpha;
  }
  target.orientation = euler(product(s.attitude, rotation(delta)));
  return target;
}
} // namespace dynamics
