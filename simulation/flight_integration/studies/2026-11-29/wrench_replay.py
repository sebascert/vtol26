"""Isolate native time stepping and the effect of force feedback on open-loop drift."""

import bisect
import csv
import json
import math
from pathlib import Path
import sys
from history import nearest, rows, write
from replay import conj, genline, mul, probe


def evaluate(out):
    results = []
    for file in sorted((out / "flights").glob("plant-still-*/world/plant.csv")):
        d = file.parent.parent
        if not (d / "outcome.json").exists():
            continue
        with file.open() as f:
            plant = list(csv.DictReader(f))
        trace = rows(d / "world/waypoint-trace.csv")
        if not plant or not trace:
            continue
        cfg = json.loads((d / "world/vehicle.json").read_text())
        mass = cfg["rigid_body"]["mass_kg"]
        gravity = cfg["environment"]["gravity_m_s2"]
        start = json.loads((d / "world/waypoints.json").read_text()).get(
            "start_monotonic_s"
        )
        if start is None:
            continue
        host = [float(z["host_s"]) for z in plant]
        clock = [float(z["sim_s"]) for z in plant]
        pad = float(plant[nearest(host, start)]["d"])

        def vec(r, keys):
            return [float(r[k]) for k in keys]

        def pos(r):
            return [float(r["n"]), float(r["e"]), float(r["d"]) - pad]

        def qned(r):
            return mul(
                mul([0.0, 2**-0.5, 2**-0.5, 0.0], vec(r, ("qw", "qx", "qy", "qz"))),
                [0.0, 1.0, 0.0, 0.0],
            )

        for phase in dict.fromkeys(r["phase"] for r in trace):
            timestamps = [
                start + float(r["elapsed_s"]) for r in trace if r["phase"] == phase
            ]
            l = bisect.bisect_left(host, timestamps[0])
            h = min(len(plant) - 1, bisect.bisect_left(host, timestamps[-1]))
            if h <= l:
                continue
            p = pos(plant[l])
            v = vec(plant[l], ("vn", "ve", "vd"))
            state = [*p, *v, *qned(plant[l]), *vec(plant[l], ("wx", "wy", "wz"))]
            steps = []
            for i in range(l, h):
                r = plant[i]
                dt = clock[i + 1] - clock[i]
                steps.extend([dt, *vec(r, [f"u{k}" for k in range(9)])])
                q = qned(r)
                force = mul(mul(q, [0.0, *vec(r, ("fx", "fy", "fz"))]), conj(q))[1:]
                acceleration = [
                    force[0] / mass,
                    force[1] / mass,
                    force[2] / mass + gravity,
                ]
                for k in range(3):
                    v[k] += dt * acceleration[k]
                    p[k] += dt * v[k]
            # Each native interval is one separate segment; the 1 s ceiling leaves each intact.
            z = probe(out / "probe", "step", [genline(1.0, h - l, state, steps)])[0]
            endpoint = pos(plant[h])
            vel = vec(plant[h], ("vn", "ve", "vd"))
            results.append(
                dict(
                    case=d.name,
                    phase=phase,
                    ticks=h - l,
                    tick_s=(clock[h] - clock[l]) / (h - l),
                    phase_s=clock[h] - clock[l],
                    matched_tick_model_endpoint_m=math.dist(z[1:4], endpoint),
                    recorded_wrench_attitude_endpoint_m=math.dist(p, endpoint),
                    recorded_wrench_velocity_error_m_s=math.dist(v, vel),
                )
            )
    write(out / "physics/native-wrench-replay.csv", results)


if __name__ == "__main__":
    evaluate(Path(sys.argv[1]).resolve())
