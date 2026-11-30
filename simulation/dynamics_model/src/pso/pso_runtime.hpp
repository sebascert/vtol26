#pragma once

#include "model_parameters.hpp"
#include "pso_state.hpp"
#include <array>
#include <cstddef>
#include <cstdint>

namespace pso_runtime {

struct VehicleState {
  // Still air: derive airflow speed and incidence from velocity and attitude.
  std::array<double, 3> position{}; // Local NED [m], positive Z down.
  std::array<double, 3>
      orientation{};                // FRD-body-to-NED roll, pitch, yaw [rad].
  std::array<double, 3> velocity{}; // Local NED [m/s].
  std::array<double, 3> angular_rate{}; // FRD body angular velocity [rad/s].
};

struct PoseTarget {
  std::array<double, 3> position{}; // Local NED [m].
  std::array<double, 3>
      orientation{}; // FRD-body-to-NED roll, pitch, yaw [rad].
};

struct RuntimeLimits {
  std::size_t particles = 16;
  int iterations = 5;
  int external_cycles = 1;
};

struct Result {
  std::array<double, DIMENSION_ESTADO> actuators{};
  double fitness = 0.0;
  double position_error_m = 0.0;
  bool position_converged = false;
  std::size_t objective_evaluations = 0;
};

class Optimizer {
public:
  explicit Optimizer(ModelParameters config);

  const std::array<double, DIMENSION_ESTADO> &initialActuatorState() const;
  const ModelParameters &configuration() const { return config_; }
  Result solve(const VehicleState &state, const PoseTarget &target,
               const std::array<double, DIMENSION_ESTADO> &search_center,
               const RuntimeLimits &limits, std::uint32_t seed) const;

private:
  ModelParameters config_;
  std::array<double, DIMENSION_ESTADO> initial_actuator_state_{};
};

} // namespace pso_runtime
