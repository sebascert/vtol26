"""Paired whole-flight simulations on recorded references; keep the scenario comparisons distinct from aircraft measurements."""

import math, sys, subprocess, concurrent.futures, collections
from pathlib import Path
from history import write, rows, rms

repo, out = map(Path, sys.argv[1:3])
repo = repo.resolve()
out = out.resolve()
model = repo / "simulation/dynamics_model"
sys.path.insert(0, str(model))
from run import table, samples, TARGET

old = repo / "simulation/flight_integration/build/flight-study-zqjpAf31/matrix"
dest = out / "offline"
dest.mkdir(exist_ok=True)
variants = [
    "baseline",
    "free",
    "step-half",
    "step-quarter",
    "mass-plant",
    "mass-matched",
    "inertia-plant",
    "inertia-matched",
    "cg-plant",
    "cg-matched",
    "thrust-plant",
    "thrust-matched",
    "aero-plant",
    "aero-matched",
    "tilt-offset",
    "motor-lag",
    "tilt-slew",
    "servo-deadband",
    "pad-friction",
    "wind-head",
    "wind-tail",
    "wind-cross",
    "wind-gust",
    "stuck-surface",
    "trim-center",
    "budget-small",
    "position2",
    "attitude2",
    "regularization2",
    "horizon15",
    "horizon20",
    "horizon30",
    "horizon50",
]
import bisect


def job(args):
    name, type, seed = args
    trace = old / name / "world/waypoint-trace.csv"
    hdr, times, ref = table(trace, TARGET, ("yaw_rad",))
    data = rows(trace)
    ts = [float(r["elapsed_s"]) for r in data]
    commands = list(samples(times, ref, "hold"))
    inp = "".join(" ".join(map(str, s)) + "\n" for s in commands)
    p = subprocess.run(
        [str(out / "probe"), "fly", type, str(seed)],
        input=inp,
        capture_output=True,
        text=True,
    )
    ident = dict(case=name, variant=type, seed=seed)
    if p.returncode:
        return [
            dict(
                **ident,
                phase="simulation_error",
                n=0,
                tracking_rms_m=None,
                gap_rms_m=None,
                peak_m=None,
                actuator_travel=None,
                collective_integral_cmd_s=None,
                error=p.stderr.strip(),
            )
        ]
    values = [list(map(float, x.split())) for x in p.stdout.splitlines()]
    clock = [r[0] for r in values]
    by = collections.defaultdict(list)
    prev = None
    for t, r in zip(ts, data):
        k = max(0, min(len(values) - 2, bisect.bisect_right(clock, t) - 1))
        a, b = values[k : k + 2]
        f = (t - a[0]) / (b[0] - a[0])
        v = [x + (y - x) * f for x, y in zip(a, b)]
        pos = v[1:4]
        u = v[14:23]
        target = [float(r["target_" + i + "_m"]) for i in "ned"]
        gz = [float(r["gazebo_" + i + "_m"]) for i in "ned"]
        travel = (
            sum(
                abs(x - y) / s
                for x, y, s in zip(u, prev[1], [2000] * 3 + [math.pi / 2] * 2 + [1] * 4)
            )
            if prev
            else 0
        )
        dt = t - prev[0] if prev else 0
        val = (math.dist(pos, target), math.dist(pos, gz), travel, sum(u[:3]) * dt)
        prev = (t, u)
        for phase in ("all", r["phase"]):
            by[phase].append(val)
    return [
        dict(
            **ident,
            phase=k,
            n=len(v),
            tracking_rms_m=rms([x[0] for x in v]),
            gap_rms_m=rms([x[1] for x in v]),
            peak_m=max(x[0] for x in v),
            actuator_travel=sum(x[2] for x in v),
            collective_integral_cmd_s=sum(x[3] for x in v),
            error=None,
        )
        for k, v in by.items()
    ]


if __name__ == "__main__":
    names = ["forward-brake-s42-r500", "mirror-s87-r500", "vertical-s42-r500"]
    tasks = [(name, k, 26) for name in names for k in variants] + [
        (name, "baseline", s)
        for name in names
        for s in (3, 7, 11, 19, 41, 67, 87, 103, 191, 223, 307, 509)
    ]
    tab = []
    with concurrent.futures.ThreadPoolExecutor(max_workers=4) as pool:
        for records in pool.map(job, tasks):
            tab += records
            write(dest / "conditions.csv", tab)
