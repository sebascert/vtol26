#pragma once

#include "pso_runtime.hpp"

namespace dynamics {
using Vec = std::array<double, 3>;
using Quaternion = std::array<double, 4>; // Scalar first, FRD body to NED.
using Command = std::array<double, DIMENSION_ESTADO>;
using Vehicle = ModelParameters;
struct State {
  Vec position{}, velocity{};
  Quaternion attitude{1, 0, 0, 0};
  Vec rate{};
};
struct Reference {
  Vec position{}, velocity{};
  double yaw{};
};
Vec euler(const Quaternion &q);
pso_runtime::PoseTarget guidance(const State &state, const Reference &ref,
                                 const Vehicle &vehicle);
void advance(State &state, const Vehicle &vehicle, const Command &u, double dt,
             bool flat_pad = false);
} // namespace dynamics
