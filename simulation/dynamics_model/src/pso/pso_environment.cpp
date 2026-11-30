#include "model_parameters.hpp"
#include "pso_runtime.hpp"
#include "pso_state.hpp"
#include "vehicle_model.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <random>
#include <stdexcept>
#include <utility>
#include <vector>

namespace {

std::array<double, 3> sumar3(const std::array<double, 3> &a,
                             const std::array<double, 3> &b) {
  return {a[0] + b[0], a[1] + b[1], a[2] + b[2]};
}

std::array<double, 3> restar3(const std::array<double, 3> &a,
                              const std::array<double, 3> &b) {
  return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}

std::array<double, 3> escalar3(const std::array<double, 3> &v, double s) {
  return {v[0] * s, v[1] * s, v[2] * s};
}

std::array<double, 3> productoCruz3(const std::array<double, 3> &a,
                                    const std::array<double, 3> &b) {
  return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2],
          a[0] * b[1] - a[1] * b[0]};
}

std::array<double, 4> cuaternionDesdeEuler(double alabeo, double cabeceo,
                                           double guinada) {
  double cr = std::cos(alabeo * 0.5);
  double sr = std::sin(alabeo * 0.5);
  double cp = std::cos(cabeceo * 0.5);
  double sp = std::sin(cabeceo * 0.5);
  double cy = std::cos(guinada * 0.5);
  double sy = std::sin(guinada * 0.5);

  return {cy * cp * cr + sy * sp * sr, cy * cp * sr - sy * sp * cr,
          cy * sp * cr + sy * cp * sr, sy * cp * cr - cy * sp * sr};
}

std::array<double, 4> conjugadoCuaternion(const std::array<double, 4> &q) {
  return {q[0], -q[1], -q[2], -q[3]};
}

std::array<double, 4> multiplicarCuaterniones(const std::array<double, 4> &a,
                                              const std::array<double, 4> &b) {
  return {a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
          a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
          a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
          a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]};
}

std::array<double, 3> rotarVectorPorCuaternion(const std::array<double, 3> &v,
                                               const std::array<double, 4> &q) {
  std::array<double, 4> vectorCuaternion = {0.0, v[0], v[1], v[2]};
  std::array<double, 4> qConjugado = conjugadoCuaternion(q);
  std::array<double, 4> rotado = multiplicarCuaterniones(
      multiplicarCuaterniones(q, vectorCuaternion), qConjugado);
  return {rotado[1], rotado[2], rotado[3]};
}

double productoPuntoCuaternion(const std::array<double, 4> &a,
                               const std::array<double, 4> &b) {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
}

double distanciaAngularCuaternion(const std::array<double, 4> &qa,
                                  const std::array<double, 4> &qb) {
  double d = std::abs(productoPuntoCuaternion(qa, qb));
  d = std::clamp(d, -1.0, 1.0);
  return 2.0 * std::acos(d);
}

double sanearEscalar(double v, double limite = 1e6) {
  if (!std::isfinite(v)) {
    return 0.0;
  }
  return std::clamp(v, -limite, limite);
}

std::array<double, 3> sanearVector3(const std::array<double, 3> &v,
                                    double limite = 1e6) {
  return {sanearEscalar(v[0], limite), sanearEscalar(v[1], limite),
          sanearEscalar(v[2], limite)};
}

using ParametrosFisicos = ModelParameters;

using FuerzaMomento = pso_runtime::BodyWrench;

} // namespace

class EntornoPSO {
private:
  Estado estadoActual;

  std::array<double, 3> posicionMeta;
  std::array<double, 3> orientacionMeta;
  bool poseObjetivoActiva;
  std::array<double, 3> posicionActual;
  std::array<double, 3> orientacionActual;
  std::array<double, 3> velocidadActual;
  std::array<double, 3> velocidadAngularActual;
  ParametrosFisicos parametrosFisicos;
  std::mt19937 generadorAleatorio;

  struct Postura {
    std::array<double, 3> posicion;
    std::array<double, 3> orientacion;
  };

public:
  explicit EntornoPSO(std::uint32_t seed)
      : posicionMeta{0.0, 0.0, 0.0}, orientacionMeta{0.0, 0.0, 0.0},
        poseObjetivoActiva(false), posicionActual{0.0, 0.0, 0.0},
        orientacionActual{0.0, 0.0, 0.0}, velocidadActual{0.0, 0.0, 0.0},
        velocidadAngularActual{0.0, 0.0, 0.0}, generadorAleatorio(seed) {
    estadoActual.inicializar();
  }

  void establecerVehiculo(const pso_runtime::VehicleState &state) {
    posicionActual = state.position;
    orientacionActual = state.orientation;
    velocidadActual = state.velocity;
    velocidadAngularActual = state.angular_rate;
  }

  void establecerLimites(const std::vector<double> &minimum,
                         const std::vector<double> &maximum) {
    std::copy(minimum.begin(), minimum.end(), estadoActual.minimum.begin());
    std::copy(maximum.begin(), maximum.end(), estadoActual.maximum.begin());
  }

  void establecerParametrosFisicos(const ParametrosFisicos &parametros) {
    parametrosFisicos = parametros;
  }

  void
  establecerPoseObjetivo(const std::array<double, 3> &posicionObjetivo,
                         const std::array<double, 3> &orientacionObjetivo) {
    posicionMeta = posicionObjetivo;
    orientacionMeta = orientacionObjetivo;
    poseObjetivoActiva = true;
  }

  void establecerRadioMuestreo(double radio) {
    estadoActual.establecerRadioMuestreo(radio);
  }

  void
  establecerEstadoActual(const std::array<double, DIMENSION_ESTADO> &estado) {
    estadoActual.D = estado;
  }

  std::vector<std::array<double, DIMENSION_ESTADO>>
  generarParticulasIniciales(size_t numParticulas) {
    std::vector<std::array<double, DIMENSION_ESTADO>> particulas;
    particulas.reserve(numParticulas);

    for (size_t p = 0; p < numParticulas; ++p) {
      std::array<double, DIMENSION_ESTADO> particula;

      for (size_t i = 0; i < DIMENSION_ESTADO; ++i) {
        auto [valor_min, valor_max] = estadoActual.obtenerRangoMuestreo(i);
        std::uniform_real_distribution<double> distribucion(valor_min,
                                                            valor_max);
        particula[i] = distribucion(generadorAleatorio);
      }

      particulas.push_back(particula);
    }

    return particulas;
  }

  FuerzaMomento calcularFuerzaMomento(
      const std::array<double, DIMENSION_ESTADO> &particula) const {
    const auto cuerpoAInercial = cuaternionDesdeEuler(
        orientacionActual[0], orientacionActual[1], orientacionActual[2]);
    const auto velocidadCuerpo = rotarVectorPorCuaternion(
        velocidadActual, conjugadoCuaternion(cuerpoAInercial));
    return pso_runtime::bodyWrench(parametrosFisicos, velocidadCuerpo,
                                   particula);
  }

  Postura predecirPoseResultante(
      const std::array<double, DIMENSION_ESTADO> &particula) const {
    FuerzaMomento fm = calcularFuerzaMomento(particula);
    auto cuerpoAInercial = cuaternionDesdeEuler(
        orientacionActual[0], orientacionActual[1], orientacionActual[2]);
    auto F_inercial = rotarVectorPorCuaternion(fm.force, cuerpoAInercial);
    const std::array<double, 3> gravedad = {0.0, 0.0, parametrosFisicos.g};
    auto aceleracion =
        sumar3(escalar3(F_inercial, 1.0 / parametrosFisicos.masa), gravedad);

    const double dt = parametrosFisicos.dt;
    Postura resultado;
    resultado.posicion =
        sumar3(posicionActual, sumar3(escalar3(velocidadActual, dt),
                                      escalar3(aceleracion, 0.5 * dt * dt)));

    const std::array<double, 3> omega = velocidadAngularActual;
    std::array<double, 3> fuerzaInercia = {
        parametrosFisicos.inercia[0] * omega[0],
        parametrosFisicos.inercia[1] * omega[1],
        parametrosFisicos.inercia[2] * omega[2]};
    auto productoCruzOmega = productoCruz3(omega, fuerzaInercia);
    std::array<double, 3> momentoCuerpo = restar3(fm.moment, productoCruzOmega);
    std::array<double, 3> derivadaOmega = {
        momentoCuerpo[0] / parametrosFisicos.inercia[0],
        momentoCuerpo[1] / parametrosFisicos.inercia[1],
        momentoCuerpo[2] / parametrosFisicos.inercia[2]};

    // Integrate body rates through a rotation quaternion, including
    // existing angular velocity.
    const auto delta =
        sumar3(escalar3(omega, dt), escalar3(derivadaOmega, 0.5 * dt * dt));
    const double angle = std::hypot(delta[0], delta[1], delta[2]);
    const double scale = angle > 1e-12 ? std::sin(angle * 0.5) / angle : 0.5;
    const auto q = multiplicarCuaterniones(
        cuerpoAInercial, {std::cos(angle * 0.5), delta[0] * scale,
                          delta[1] * scale, delta[2] * scale});
    resultado.orientacion = {
        std::atan2(2 * (q[0] * q[1] + q[2] * q[3]),
                   1 - 2 * (q[1] * q[1] + q[2] * q[2])),
        std::asin(std::clamp(2 * (q[0] * q[2] - q[3] * q[1]), -1.0, 1.0)),
        std::atan2(2 * (q[0] * q[3] + q[1] * q[2]),
                   1 - 2 * (q[2] * q[2] + q[3] * q[3]))};
    return resultado;
  }

  std::pair<std::array<double, 3>, std::array<double, 3>> obtenerPosePredicha(
      const std::array<double, DIMENSION_ESTADO> &particula) const {
    const Postura pose = predecirPoseResultante(particula);
    return {sanearVector3(pose.posicion), sanearVector3(pose.orientacion)};
  }

  double calcularCostoPosicionOrientacion(
      const std::array<double, DIMENSION_ESTADO> &particula) const {
    FuerzaMomento fm = calcularFuerzaMomento(particula);
    Postura posePredicha = predecirPoseResultante(particula);
    std::array<double, 3> posicionPredicha =
        sanearVector3(posePredicha.posicion);
    std::array<double, 3> orientacionPredicha =
        sanearVector3(posePredicha.orientacion);

    double dx = posicionPredicha[0] - posicionActual[0];
    double dy = posicionPredicha[1] - posicionActual[1];
    double dz = posicionPredicha[2] - posicionActual[2];

    double dm0 = sanearEscalar(fm.moment[0]);
    double dm1 = sanearEscalar(fm.moment[1]);
    double dm2 = sanearEscalar(fm.moment[2]);

    double magnitudDeltaCuadrado =
        dx * dx + dy * dy + dz * dz + dm0 * dm0 + dm1 * dm1 + dm2 * dm2;

    double costoPose = 0.0;
    if (poseObjetivoActiva) {
      double ex = posicionPredicha[0] - posicionMeta[0];
      double ey = posicionPredicha[1] - posicionMeta[1];
      double ez = posicionPredicha[2] - posicionMeta[2];
      double errorPosicionCuadrado = ex * ex + ey * ey + ez * ez;

      auto qPredicho =
          cuaternionDesdeEuler(orientacionPredicha[0], orientacionPredicha[1],
                               orientacionPredicha[2]);
      auto qObjetivo = cuaternionDesdeEuler(
          orientacionMeta[0], orientacionMeta[1], orientacionMeta[2]);
      double anguloErrorOrientacion =
          distanciaAngularCuaternion(qPredicho, qObjetivo);
      double errorOrientacionCuadrado =
          anguloErrorOrientacion * anguloErrorOrientacion;

      costoPose = parametrosFisicos.k_pos * errorPosicionCuadrado +
                  parametrosFisicos.k_orientacion * errorOrientacionCuadrado;
    }

    double costo =
        parametrosFisicos.k_dinamica * magnitudDeltaCuadrado + costoPose;
    return costo;
  }

  void actualizar_enjambre(
      std::vector<std::array<double, DIMENSION_ESTADO>> &particulas,
      std::vector<std::array<double, DIMENSION_ESTADO>> &velocidades,
      std::vector<std::array<double, DIMENSION_ESTADO>> &mejoresPosiciones,
      std::vector<double> &mejoresCostos,
      std::array<double, DIMENSION_ESTADO> &mejorPosicionGlobal,
      double &mejorCostoGlobal, int iter, int iteracionesMaximas) {
    if (particulas.size() != velocidades.size() ||
        particulas.size() != mejoresPosiciones.size() ||
        particulas.size() != mejoresCostos.size()) {
      throw std::runtime_error(
          "Tamaños de vectores de partículas no coinciden");
    }

    double w = parametrosFisicos.w_max;
    if (iteracionesMaximas > 0) {
      int t = std::min(std::max(iter, 0), iteracionesMaximas);
      w = parametrosFisicos.w_max -
          (parametrosFisicos.w_max - parametrosFisicos.w_min) *
              (static_cast<double>(t) /
               static_cast<double>(iteracionesMaximas));
    }

    std::uniform_real_distribution<double> dist01(0.0, 1.0);

    for (size_t i = 0; i < particulas.size(); ++i) {
      for (size_t d = 0; d < DIMENSION_ESTADO; ++d) {
        double r1 = dist01(generadorAleatorio);
        double r2 = dist01(generadorAleatorio);

        velocidades[i][d] = w * velocidades[i][d] +
                            parametrosFisicos.c1 * r1 *
                                (mejoresPosiciones[i][d] - particulas[i][d]) +
                            parametrosFisicos.c2 * r2 *
                                (mejorPosicionGlobal[d] - particulas[i][d]);

        particulas[i][d] += velocidades[i][d];

        auto rango = estadoActual.obtenerRangoMuestreo(d);
        double minv = rango.first;
        double maxv = rango.second;
        if (particulas[i][d] < minv)
          particulas[i][d] = minv;
        if (particulas[i][d] > maxv)
          particulas[i][d] = maxv;
      }

      double costo = calcularCostoPosicionOrientacion(particulas[i]);
      if (costo < mejoresCostos[i]) {
        mejoresCostos[i] = costo;
        mejoresPosiciones[i] = particulas[i];
      }
      if (costo < mejorCostoGlobal) {
        mejorCostoGlobal = costo;
        mejorPosicionGlobal = particulas[i];
      }
    }
  }
};

namespace pso_runtime {
namespace {
void require(bool condition, const char *message) {
  if (!condition)
    throw std::invalid_argument(message);
}
template <class Values> void finiteValues(const Values &values) {
  for (double v : values)
    require(std::isfinite(v) && std::abs(v) <= 1e6,
            "Non-finite or excessive PSO input");
}
} // namespace

Optimizer::Optimizer(ModelParameters config) : config_(std::move(config)) {
  const auto &c = config_;
  require(c.actuator_initial.size() == DIMENSION_ESTADO,
          "PSO requires nine initial actuator values");
  finiteValues(c.actuator_initial);
  finiteValues(std::initializer_list<double>{
      c.dt, c.escala_omega, c.escala_angulo, c.k_w, c.k_epsilon, c.k_gamma,
      c.k_beta, c.k_dinamica, c.k_pos, c.k_orientacion, c.w_max, c.w_min, c.c1,
      c.c2, c.k_am, c.contraccion_k_am, c.k_am_minimo, c.umbral_convergencia});
  require(c.dt > 0 && c.dt <= 1 && c.escala_omega > 0 && c.escala_angulo > 0,
          "Invalid PSO scales/time step");
  require(c.k_w >= 0 && c.k_epsilon >= 0 && c.k_gamma >= 0 && c.k_beta >= 0,
          "Invalid cost weights");
  require(c.k_dinamica >= 0 && c.k_pos > 0 && c.k_orientacion >= 0 &&
              c.c1 >= 0 && c.c2 >= 0 && c.w_min >= 0 && c.w_max >= c.w_min &&
              c.k_am > 0 && c.k_am_minimo > 0 && c.contraccion_k_am > 0 &&
              c.contraccion_k_am <= 1 && c.umbral_convergencia > 0 &&
              c.num_particulas >= 2 && c.max_iteraciones >= 1 &&
              c.ciclos_externos >= 1,
          "Invalid PSO parameters");
  for (size_t d = 0; d < DIMENSION_ESTADO; ++d) {
    require(c.actuator_initial[d] >= c.actuator_min[d] &&
                c.actuator_initial[d] <= c.actuator_max[d],
            "Invalid actuator limits or initial state");
    initial_actuator_state_[d] = c.actuator_initial[d];
  }
}

const std::array<double, DIMENSION_ESTADO> &
Optimizer::initialActuatorState() const {
  return initial_actuator_state_;
}

Result
Optimizer::solve(const VehicleState &state, const PoseTarget &target,
                 const std::array<double, DIMENSION_ESTADO> &search_center,
                 const RuntimeLimits &limits, std::uint32_t seed) const {
  finiteValues(state.position);
  finiteValues(state.orientation);
  finiteValues(state.velocity);
  finiteValues(state.angular_rate);
  finiteValues(search_center);
  finiteValues(target.position);
  finiteValues(target.orientation);
  require(std::hypot(state.velocity[0], state.velocity[1], state.velocity[2]) <=
              1000,
          "Excessive still-air speed");
  require(limits.particles >= 2 && limits.particles <= 256 &&
              limits.iterations >= 1 && limits.iterations <= 100 &&
              limits.external_cycles >= 1 && limits.external_cycles <= 30,
          "Invalid runtime budget");
  const auto &c = config_;
  for (size_t d = 0; d < DIMENSION_ESTADO; ++d)
    require(search_center[d] >= c.actuator_min[d] &&
                search_center[d] <= c.actuator_max[d],
            "Search center out of bounds");
  EntornoPSO environment(seed);
  environment.establecerParametrosFisicos(c);
  environment.establecerVehiculo(state);
  environment.establecerLimites(c.actuator_min, c.actuator_max);
  environment.establecerPoseObjetivo(target.position, target.orientation);
  Result result;
  result.actuators = search_center;
  result.fitness = environment.calcularCostoPosicionOrientacion(search_center);
  result.objective_evaluations = 1;
  const size_t count =
      std::min(limits.particles, static_cast<size_t>(c.num_particulas));
  const int iterations = std::min(limits.iterations, c.max_iteraciones);
  double radius = c.k_am;
  for (int cycle = 0;
       cycle < std::min(limits.external_cycles, c.ciclos_externos); ++cycle) {
    environment.establecerEstadoActual(result.actuators);
    environment.establecerRadioMuestreo(radius);
    auto particles = environment.generarParticulasIniciales(count);
    particles[0] = result.actuators; // Retain the incumbent so random
                                     // sampling cannot worsen it.
    auto best = particles;
    std::vector<std::array<double, DIMENSION_ESTADO>> velocity(count);
    std::vector<double> costs(count);
    for (size_t i = 0; i < count; ++i) {
      costs[i] = environment.calcularCostoPosicionOrientacion(particles[i]);
      if (costs[i] < result.fitness) {
        result.fitness = costs[i];
        result.actuators = particles[i];
      }
    }
    result.objective_evaluations += count;
    for (int iteration = 0; iteration < iterations; ++iteration) {
      environment.actualizar_enjambre(particles, velocity, best, costs,
                                      result.actuators, result.fitness,
                                      iteration, iterations - 1);
      result.objective_evaluations += count;
    }
    radius = std::max(c.k_am_minimo, radius * c.contraccion_k_am);
  }
  const auto pose = environment.obtenerPosePredicha(result.actuators);
  result.position_error_m = std::hypot(pose.first[0] - target.position[0],
                                       pose.first[1] - target.position[1],
                                       pose.first[2] - target.position[2]);
  result.position_converged = result.position_error_m <= c.umbral_convergencia;
  require(std::isfinite(result.fitness) &&
              std::isfinite(result.position_error_m),
          "Invalid PSO result");
  finiteValues(result.actuators);
  return result;
}
} // namespace pso_runtime
