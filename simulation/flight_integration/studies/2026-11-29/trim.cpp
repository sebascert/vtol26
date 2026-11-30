// Symmetric, longitudinal force/moment balance with independently verified
// residuals.
#include "dynamics.hpp"
#include "model_profile.hpp"
#include "vehicle_model.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
using namespace dynamics;
using namespace pso_runtime;
int main() {
  auto v = modelParameters();
  auto weight = v.masa * v.g;
  std::cout << std::setprecision(14)
            << "speed_m_s,feasible,solutions,aero_fraction,pitch_rad,tilt_"
               "rad,motor_front,motor_rear,ruddervator_rad,aileron_rad,force_"
               "residual_N,moment_residual_Nm,bounded_roll_authority_Nm,"
               "bounded_pitch_authority_Nm,bounded_yaw_authority_Nm\n";
  for (double speed :
       {0., .4, 1., 2., 4., 6., 8., 10., 12., 14., 16., 18., 20., 22., 24.}) {
    double best = -1e9, pitch = 0, force = 0, moment = 0;
    int count = 0;
    Command result{};
    Vec air{};
    for (int q = -24; q <= 28; ++q) {
      double th = q * .5 * acos(-1.) / 180.;
      Vec vb{speed * cos(th), 0, speed * sin(th)};
      for (int t = -10; t <= 10; ++t)
        for (int a = -5; a <= 5; ++a) {
          Command u{};
          u[5] = u[6] = t * .05;
          u[7] = a * .1;
          u[8] = -u[7];
          auto aero = bodyWrench(v, vb, u);
          double x = weight * sin(th) - aero.force[0],
                 z = weight * cos(th) + aero.force[2];
          double xf = v.force_positions[3][0], xr = v.force_positions[5][0];
          double rear =
              (aero.moment[1] + xf * z + v.force_positions[3][2] * x) /
              (xf - xr);
          double front_up = z - rear;
          if (x < 0 || front_up < 0 || rear < 0)
            continue;
          u[3] = u[4] = std::atan2(x, front_up);
          u[0] = u[1] = std::hypot(x, front_up) / (2 * v.coeficiente_empuje[0]);
          u[2] = rear / v.coeficiente_empuje[2];
          bool ok = true;
          for (int i = 0; i < 9; ++i)
            ok = ok && u[i] >= v.actuator_min[i] - 1e-10 &&
                 u[i] <= v.actuator_max[i] + 1e-10;
          if (!ok)
            continue;
          for (int i = 0; i < 9; ++i)
            u[i] = std::clamp(u[i], v.actuator_min[i], v.actuator_max[i]);
          auto w = bodyWrench(v, vb, u);
          double fres = std::hypot(w.force[0] - weight * sin(th), w.force[1],
                                   w.force[2] + weight * cos(th));
          double mres = std::hypot(w.moment[0], w.moment[1], w.moment[2]);
          if (fres > 1e-7 || mres > 1e-7)
            continue;
          ++count;
          double frac =
              (sin(th) * aero.force[0] - cos(th) * aero.force[2]) / weight;
          if (frac > best + 1.e-10 || (std::abs(frac - best) < 1.e-10 &&
                                       std::abs(th) < std::abs(pitch))) {
            best = frac;
            result = u;
            pitch = th;
            force = fres;
            moment = mres;
            air = vb;
          }
        }
    }
    std::cout << speed << ',' << (count > 0) << ',' << count;
    if (!count) {
      std::cout << ",,,,,,,,,,,,\n";
      continue;
    }
    Vec pos{}, neg{};
    auto initial = bodyWrench(v, air, result);
    for (int i = 0; i < 9; ++i)
      for (double sign : {-1., 1.}) {
        auto u = result;
        u[i] = std::clamp(u[i] + sign * .02 *
                                     (v.actuator_max[i] - v.actuator_min[i]),
                          v.actuator_min[i], v.actuator_max[i]);
        auto w = bodyWrench(v, air, u);
        for (int j = 0; j < 3; ++j) {
          pos[j] = std::max(pos[j], w.moment[j] - initial.moment[j]);
          neg[j] = std::max(neg[j], initial.moment[j] - w.moment[j]);
        }
      }
    std::cout << ',' << best << ',' << pitch << ',' << result[3] << ','
              << result[0] << ',' << result[2] << ',' << result[5] << ','
              << result[7] << ',' << force << ',' << moment;
    for (int j = 0; j < 3; ++j)
      std::cout << ',' << std::min(pos[j], neg[j]);
    std::cout << '\n';
  }
}
