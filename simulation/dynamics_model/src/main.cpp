#include "dynamics.hpp"
#include "model_profile.hpp"
#include <cmath>
#include <iomanip>
#include <iostream>
#include <random>
#include <sstream>

namespace {
void simulate(std::uint32_t seed, bool flat_pad, double initial_yaw) {
  const pso_runtime::Optimizer optimizer(modelParameters());
  const auto &config = optimizer.configuration();
  const pso_runtime::RuntimeLimits limits{
      static_cast<size_t>(config.num_particulas), config.max_iteraciones,
      config.ciclos_externos};
  dynamics::State state;
  state.attitude = {std::cos(initial_yaw / 2), 0, 0, std::sin(initial_yaw / 2)};
  auto command = optimizer.initialActuatorState();
  std::mt19937 random(seed);
  std::cout
      << "elapsed_s,target_n_m,target_e_m,target_d_m,yaw_rad,model_n_m,model_"
         "e_m,model_d_m,"
         "vn_m_s,ve_m_s,vd_m_s,qw,qx,qy,qz,p_rad_s,q_rad_s,r_rad_s,"
         "motor_left,motor_right,motor_rear,tilt_left_rad,tilt_right_rad,"
         "ruddervator_left_rad,ruddervator_right_rad,aileron_left_rad,"
         "aileron_right_rad,"
         "fitness,evaluations\n"
      << std::setprecision(17);
  std::string line;
  double previous = -1;
  while (std::getline(std::cin, line)) {
    std::istringstream input(line);
    dynamics::Reference ref;
    double time;
    if (!(input >> time >> ref.position[0] >> ref.position[1] >>
          ref.position[2] >> ref.velocity[0] >> ref.velocity[1] >>
          ref.velocity[2] >> ref.yaw) ||
        !(input >> std::ws).eof() || !std::isfinite(time) ||
        (previous < 0 ? time != 0
                      : time <= previous || time - previous > 0.020001))
      throw std::invalid_argument(
          "invalid control sample (time, NED position, NED velocity, "
          "yaw)");
    for (const auto &v : {ref.position, ref.velocity})
      for (double x : v)
        if (!std::isfinite(x))
          throw std::invalid_argument("nonfinite path");
    if (!std::isfinite(ref.yaw))
      throw std::invalid_argument("nonfinite yaw");
    if (previous >= 0)
      dynamics::advance(state, config, command, time - previous, flat_pad);
    const pso_runtime::VehicleState feedback{state.position,
                                             dynamics::euler(state.attitude),
                                             state.velocity, state.rate};
    auto result =
        optimizer.solve(feedback, dynamics::guidance(state, ref, config),
                        command, limits, random());
    command = result.actuators;
    auto columns = [](const auto &values) {
      for (auto x : values)
        std::cout << ',' << x;
    };
    std::cout << time;
    columns(ref.position);
    std::cout << ',' << ref.yaw;
    columns(state.position);
    columns(state.velocity);
    columns(state.attitude);
    columns(state.rate);
    columns(command);
    std::cout << ',' << result.fitness << ',' << result.objective_evaluations
              << '\n';
    previous = time;
  }
  if (previous <= 0 || std::cin.bad() || !std::cout)
    throw std::runtime_error("incomplete simulation stream");
}
} // namespace
int main(int argc, char **argv) {
  try {
    if (argc < 2)
      throw std::invalid_argument("expected a seed or --profile");
    bool flat_pad = false;
    double initial_yaw = 0;
    for (int i = 2; i < argc; ++i) {
      std::string option = argv[i];
      if (option == "--flat-pad") {
        flat_pad = true;
      } else if (option == "--initial-yaw-rad" && i + 1 < argc) {
        const std::string value = argv[++i];
        std::size_t consumed;
        initial_yaw = std::stod(value, &consumed);
        if (consumed != value.size() || !std::isfinite(initial_yaw))
          throw std::invalid_argument("initial yaw must be finite radians");
      } else {
        throw std::invalid_argument("unknown or incomplete option: " + option);
      }
    }
    std::string arg = argv[1];
    if (argc == 2 && arg == "--profile") {
      std::cout << modelProfileJson << '\n';
      return 0;
    }
    size_t used;
    auto seed = std::stoull(arg, &used);
    if (used != arg.size() || seed > UINT32_MAX)
      throw std::invalid_argument("seed must be uint32");
    simulate(static_cast<std::uint32_t>(seed), flat_pad, initial_yaw);
  } catch (const std::exception &e) {
    std::cerr << "vtol_dynamics: " << e.what() << '\n';
    return 1;
  }
}
