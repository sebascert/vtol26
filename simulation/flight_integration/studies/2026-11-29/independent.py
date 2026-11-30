import json, math, sys
from pathlib import Path
from history import write
from replay import genline, probe

out = Path(sys.argv[1])
dest = out / "physics"
dest.mkdir(exist_ok=True)
legacy = dest / "legacy"
exe = out / "probe"
v = json.loads((out / "flights/north-h0-s103/world/vehicle.json").read_text())
g = v["environment"]["gravity_m_s2"]
m = v["rigid_body"]["mass_kg"]
arm = v["force_positions_body_m"]
ft = m * g * (-arm["motor_rear"][0]) / (arm["motor_left"][0] - arm["motor_rear"][0])
rear = m * g - ft
u = [ft / 0.02, ft / 0.02, rear / 0.01] + [0] * 6
checks = []
for name, rpy, ucmd in [
    ("hover", [0, 0, 0], u),
    ("bank20", [math.radians(20), 0, 0], u),
    ("front-plus100", [0, 0, 0], [u[0] + 100, *u[1:]]),
]:
    w = probe(exe, "wrench", [genline([0] * 3, ucmd)])[0]
    f = w[1:4]
    moment = w[4:7]
    r = rpy[0]
    world = [
        f[0],
        math.cos(r) * f[1] - math.sin(r) * f[2],
        math.sin(r) * f[1] + math.cos(r) * f[2] + m * g,
    ]
    expect = (
        [0, m * g * math.sin(r), m * g * (1 - math.cos(r))]
        if name != "front-plus100"
        else [0, 0, -1]
    )
    em = (
        [0, 0, 0]
        if name != "front-plus100"
        else [-arm["motor_left"][1], arm["motor_left"][0], 0]
    )
    checks.append(
        dict(
            case=name,
            force_error_N=math.dist(world, expect),
            moment_error_Nm=math.dist(moment, em),
            expected_force=expect,
            expected_moment=em,
        )
    )
write(dest / "analytical.csv", checks)
# Archived MATLAB uses positive body/world Z for thrust and negative world-Z gravity.
# Direct special cases have zero airspeed, therefore every q_dyn surface term vanishes.
import re

params = (legacy / "crear_parametros_vtol.m").read_text()
get = lambda k: float(re.search(r"p\." + k + r"\s*=\s*([0-9.]+)", params)[1])
g0, m0, k = get("g"), get("m"), get("k_reaccion")
arm0 = list(map(float, re.search(r"p\.r_motor = \[([^\]]+)", params)[1].split(";")))
legacyrows = []
for angle, thr in ((0, 0), (0, m0 * g0), (30, m0 * g0), (90, m0 * g0)):
    fx = thr * math.sin(math.radians(angle))
    fz = thr * math.cos(math.radians(angle))
    legacyrows.append(
        dict(
            tilt_deg=angle,
            thrust_N=thr,
            world_x_accel=fx / m0,
            world_z_up_accel=fz / m0 - g0,
            body_pitch_moment=arm0[2] * fx - arm0[0] * fz,
            body_yaw_moment=k * thr,
        )
    )
write(dest / "legacy-special-cases.csv", legacyrows)
back = []
for speed in (0.2, 0.4, 1.0, 2.0):
    for sign in (-1, 1):
        for vz in (-0.000001, 0.000001):
            w = probe(exe, "wrench", [genline([sign * speed, 0, vz], [0] * 9)])[0]
            back.append(
                dict(
                    vx_m_s=sign * speed,
                    vz_m_s=vz,
                    alpha_deg=math.degrees(math.atan2(vz, sign * speed)),
                    fz_N=w[3],
                    moment_y_Nm=w[5],
                )
            )
write(dest / "reverse-airflow.csv", back)
