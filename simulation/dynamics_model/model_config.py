"""Compile the shared vehicle and model solver settings into one reproducible native profile."""

import argparse
import hashlib
import json
import math
from pathlib import Path

MOTORS = ("motor_left", "motor_right", "motor_rear")
CHANNELS = (
    *MOTORS,
    "tilt_left",
    "tilt_right",
    "ruddervator_left",
    "ruddervator_right",
    "aileron_left",
    "aileron_right",
)
POSITIONS = (
    "wing",
    "aileron_left",
    "aileron_right",
    *MOTORS,
    "cola_left",
    "cola_right",
    "ruddervator_left",
    "ruddervator_right",
)
INTERFACE = dict(
    world_frame="NED",
    body_frame="FRD",
    quaternion="wxyz_body_to_ned",
    plant_thrust_unit="N",
    surface_angle_unit="rad",
    motor_command_unit="model_command",
)
# JSON names to ModelParameters members. This is the boundary between the vehicle's
# units/frame contract and the names inherited from the archived C++ model.
AERO = {
    "wing": dict(
        area_m2="area_ala",
        cl0="cl0_ala",
        cl_alpha_per_rad="cl_alpha_ala",
        cd0="cd0_ala",
        induced_drag_factor="k_ala",
    ),
    "aileron": dict(
        area_per_side_m2="area_aleron",
        cl_per_rad="cl_beta_aleron",
        cd_per_rad="cd_beta_aleron",
    ),
    "cola": dict(
        area_per_side_m2="area_cola",
        cl_per_rad="cl_gamma_cola",
        cd_per_rad="cd_gamma_cola",
        cant_angle_rad="angulo_diedro_cola",
    ),
    "ruddervator": dict(
        area_per_side_m2="area_ruddervator",
        cl_per_rad="cl_ruddervator",
        cd_per_rad="cd_ruddervator",
        cant_angle_rad="angulo_diedro_ruddervator",
    ),
}
COST = dict(
    omega_scale="escala_omega",
    angle_scale="escala_angulo",
    k_w="k_w",
    k_epsilon="k_epsilon",
    k_gamma="k_gamma",
    k_beta="k_beta",
    k_dynamics="k_dinamica",
    k_pos="k_pos",
    k_att="k_orientacion",
    dt="dt",
)
PSO = dict(
    w_max="w_max",
    w_min="w_min",
    c1="c1",
    c2="c2",
    num_particles="num_particulas",
    max_iterations="max_iteraciones",
    k_am="k_am",
    external_cycles="ciclos_externos",
    k_am_contraction="contraccion_k_am",
    k_am_min="k_am_minimo",
    convergence_threshold="umbral_convergencia",
)


def number(x, name):
    if type(x) not in (int, float) or not math.isfinite(x):
        raise ValueError(f"{name} requires a finite number")
    return x


def vector3(values, name):
    if not isinstance(values, list) or len(values) != 3:
        raise ValueError(f"{name} requires three body-axis or motor values")
    return [number(value, name) for value in values]


def mapped(values, names, section):
    if values.keys() != names.keys():
        raise ValueError(
            f"{section}: missing or unexpected fields {set(values) ^ set(names)}"
        )
    return {
        member: number(values[key], f"{section}.{key}") for key, member in names.items()
    }


def prepare(vehicle, tuning):
    if (
        vehicle["schema_version"] != 1
        or vehicle["interface"] != INTERFACE
        or vehicle["propulsion"]["law"] != "linear"
    ):
        raise ValueError("expected a version 1 FRD/NED vehicle with linear propulsion")
    body, env, propulsion = (
        vehicle["rigid_body"],
        vehicle["environment"],
        vehicle["propulsion"],
    )
    mass = number(body["mass_kg"], "mass_kg")
    gravity = number(env["gravity_m_s2"], "gravity_m_s2")
    density = number(env["air_density_kg_m3"], "air_density_kg_m3")
    inertia = vector3(body["inertia_kg_m2"], "inertia_kg_m2")
    thrust = vector3(propulsion["k_t_n_per_command"], "k_t_n_per_command")
    if min(mass, gravity, density, *inertia, *thrust) <= 0:
        raise ValueError(
            "mass, gravity, density, principal inertias and thrust coefficients must be positive"
        )
    if any(
        moment > sum(inertia[j] for j in range(3) if j != i)
        for i, moment in enumerate(inertia)
    ):
        raise ValueError("principal inertias violate the triangle inequality")
    points = {
        key: vector3(vehicle["force_positions_body_m"][key], key) for key in POSITIONS
    }
    reaction = vector3(
        propulsion["reaction_torque_per_thrust_m"], "reaction_torque_per_thrust_m"
    )
    left, right, rear = (points[key] for key in MOTORS)
    if (
        left[0] != right[0]
        or left[1] != -right[1]
        or rear[1] != 0
        or left[0] == rear[0]
        or any(reaction)
    ):
        raise ValueError(
            "hover trim requires symmetric front arms, a centred rear arm and zero rotor reaction torque"
        )
    weight = mass * gravity
    aft = weight * left[0] / (left[0] - rear[0])
    forces = [(weight - aft) / 2, (weight - aft) / 2, aft]
    trim = [f / k for f, k in zip(forces, thrust)] + [0] * 6
    actuators = vehicle["actuators"]
    if tuple(a["name"] for a in actuators) != CHANNELS:
        raise ValueError("unexpected actuator count or order")
    lower = [number(a["min"], a["name"]) for a in actuators]
    upper = [number(a["max"], a["name"]) for a in actuators]
    for i, a in enumerate(actuators):
        if a["input_unit"] != ("model_command" if i < 3 else "rad"):
            raise ValueError(f"{a['name']}: incorrect actuator unit")
        if (
            lower[i] >= upper[i]
            or not lower[i] <= trim[i] <= upper[i]
            or (i < 3 and lower[i] != 0)
        ):
            raise ValueError(
                f"{a['name']}: invalid bounds or hover trim outside actuator limits"
            )
    if sum(k * high for k, high in zip(thrust, upper)) <= weight:
        raise ValueError("motor thrust capacity must exceed hover weight")
    fields = dict(
        masa=mass,
        g=gravity,
        rho=density,
        inercia=inertia,
        coeficiente_empuje=thrust,
        reaccion_motor=reaction,
        actuator_min=lower,
        actuator_max=upper,
        actuator_initial=trim,
    )
    for surface, names in AERO.items():
        values = vehicle["aerodynamics"][surface]
        fields.update(mapped(values, names, surface))
        for key, value in values.items():
            if (
                (key.startswith("area_") and value <= 0)
                or (key in ("cd0", "cd_per_rad", "induced_drag_factor") and value < 0)
                or (key == "cant_angle_rad" and not 0 <= value <= math.pi / 2)
            ):
                raise ValueError(f"{surface}.{key}: invalid aerodynamic parameter")
    if set(tuning) != {"cost_function", "pso"}:
        raise ValueError("tuning.json must contain cost_function and pso")
    fields.update(mapped(tuning["cost_function"], COST, "cost_function"))
    fields.update(mapped(tuning["pso"], PSO, "pso"))
    for name, low, high in [
        ("num_particles", 2, 256),
        ("max_iterations", 1, 100),
        ("external_cycles", 1, 30),
    ]:
        value = tuning["pso"][name]
        if type(value) is not int or not low <= value <= high:
            raise ValueError(f"{name} requires an integer between {low} and {high}")
    return fields, points, {**tuning, "actuators": {"initial": trim}}


def read_object(pairs):
    result = dict(pairs)
    if len(result) != len(pairs):
        raise ValueError("duplicate JSON field")
    return result


def literal(value):
    if isinstance(value, list):
        return "{" + ", ".join(map(literal, value)) + "}"
    return repr(number(value, "native model parameter"))


def generate(vehicle_file, tuning_file):
    raw = vehicle_file.read_bytes()
    vehicle = json.loads(raw, object_pairs_hook=read_object)
    tuning = json.loads(tuning_file.read_bytes(), object_pairs_hook=read_object)
    fields, points, effective = prepare(vehicle, tuning)
    profile = dict(
        metadata=vehicle["metadata"],
        vehicle_sha256=hashlib.sha256(raw).hexdigest(),
        tuning=effective,
    )
    # Escape the ASCII JSON a second time to form a C++ string literal safely.
    profile_string = json.dumps(json.dumps(profile, ensure_ascii=True, allow_nan=False))
    lines = [
        "// Generated from the installed VTOL26 vehicle and data/tuning.json.",
        "#pragma once",
        '#include "model_parameters.hpp"',
        f"inline constexpr char modelProfileJson[] = {profile_string};",
        "inline ModelParameters modelParameters() {",
        "  ModelParameters model;",
    ]
    lines.extend(f"  model.{name} = {literal(v)};" for name, v in fields.items())
    lines.extend(
        f"  model.force_positions[{i}] = {literal(points[key])};"
        for i, key in enumerate(POSITIONS)
    )
    return "\n".join([*lines, "  return model;", "}", ""])


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    for name in ("vehicle", "tuning", "header"):
        cli.add_argument(name, type=Path)
    args = cli.parse_args()
    try:
        text = generate(args.vehicle, args.tuning)
        args.header.write_text(text, encoding="ascii")
    except (
        OSError,
        KeyError,
        TypeError,
        ValueError,
        OverflowError,
        AttributeError,
    ) as error:
        cli.exit(1, f"Invalid model profile: {error}\n")
