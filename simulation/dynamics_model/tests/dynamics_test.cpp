#include "dynamics.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
void near(double actual, double expected, double tol) {
  if (!std::isfinite(actual) || std::abs(actual - expected) > tol) {
    std::cerr << "expected " << expected << " +/- " << tol << ", got " << actual
              << '\n';
    throw std::runtime_error("rigid-body regression");
  }
}
} // namespace
int main() {
  // Vacuum fixture isolates gravity, thrust rotation and Euler's gyroscopic
  // term.
  dynamics::Vehicle v;
  v.masa = 2;
  v.g = 9.81;
  v.inercia = {1, 2, 3};
  v.coeficiente_empuje = {1, 1, 1};
  v.actuator_min.assign(9, 0);
  v.actuator_max.assign(9, 20);
  dynamics::Command u{};
  dynamics::State falling;
  dynamics::advance(falling, v, u, 0.5);
  near(falling.position[2], 0.5 * v.g * 0.25, 1e-9);
  near(falling.velocity[2], 0.5 * v.g, 1e-9);
  dynamics::State pad;
  pad.position[2] = -0.03;
  pad.velocity = {0.2, 0.1, 0.1};
  dynamics::advance(pad, v, u, 0.5, true);
  near(pad.position[2], 0, 1e-12);
  near(pad.velocity[2], 0, 1e-12);
  near(pad.position[0], 0.1, 1e-10);
  near(pad.velocity[1], 0.1, 1e-10);
  u[2] = 20;
  dynamics::advance(pad, v, u, 0.1, true);
  near(pad.velocity[2], (v.g - u[2] / v.masa) * 0.1, 1e-10);
  dynamics::State hover;
  u[2] = v.masa * v.g;
  dynamics::advance(hover, v, u, 1);
  for (double p : hover.position)
    near(p, 0, 1e-12);
  const double half = std::sqrt(0.5);
  dynamics::State rotated;
  rotated.attitude = {half, 0, half, 0};
  dynamics::advance(rotated, v, u, 0.1);
  near(rotated.velocity[0], -0.1 * v.g, 1e-10);
  near(rotated.velocity[2], 0.1 * v.g, 1e-10);
  dynamics::State spinning;
  spinning.rate = {0, 0, 1};
  u = {};
  dynamics::advance(spinning, v, u, 1);
  near(spinning.attitude[0], std::cos(0.5), 2e-6);
  near(spinning.attitude[3], std::sin(0.5), 2e-6);
  dynamics::State gyro;
  gyro.rate = {1, 1, 0};
  dynamics::advance(gyro, v, u, 0.001);
  near(gyro.rate[2], -0.001 / 3, 1e-9);
  dynamics::State upright;
  dynamics::Reference north;
  north.position = {1, 0, 0};
  auto a = dynamics::guidance(upright, north, v);
  if (a.position[0] <= 0 || a.orientation[1] >= 0)
    throw std::runtime_error("north reference requires nose-down pitch");
  upright.attitude = {-1, 0, 0, 0};
  auto b = dynamics::guidance(upright, north, v);
  for (size_t i = 0; i < 3; ++i)
    near(a.orientation[i], b.orientation[i], 1e-12);
}
