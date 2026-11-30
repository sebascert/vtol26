import bisect, concurrent.futures, math, subprocess, sys
from pathlib import Path
from history import write, rows, vector, rms

repo, out = [Path(x).resolve() for x in sys.argv[1:3]]
sys.path.insert(0, str(repo / "simulation/dynamics_model"))
from run import table, samples, TARGET

src = repo / "simulation/flight_integration/build/flight-study-zqjpAf31/matrix"
dest = out / "offline"
variants = [
    "baseline",
    "phase-reset",
    "trim-center",
    "cg-aft-plant",
    "cg-aft-matched",
    "mass-minus-plant",
    "mass-minus-matched",
    "inertia-minus-plant",
    "inertia-minus-matched",
    "thrust-plus-plant",
    "thrust-plus-matched",
    "aero-plus-plant",
    "aero-plus-matched",
    "equal-more-cycles",
    "equal-more-particles",
    "radius-small",
    "radius-large",
    "contract-fast",
    "contract-slow",
]


def job(pair):
    case, variant = pair
    trace = src / case / "world/waypoint-trace.csv"
    _, times, ref = table(trace, TARGET, ("yaw_rad",))
    rr = rows(trace)
    cmd = list(samples(times, ref, "hold"))
    payload = "".join(
        " ".join(map(str, row))
        + " "
        + rr[max(0, bisect.bisect_right(times, row[0]) - 1)]["phase"]
        + "\n"
        for row in cmd
    )
    p = subprocess.run(
        [out / "sweep-probe", "fly", variant, "26"],
        input=payload,
        capture_output=True,
        text=True,
    )
    ident = dict(case=case, variant=variant)
    ans = []
    if p.returncode:
        return [
            dict(
                **ident,
                phase="error",
                n=0,
                tracking_rms_m=None,
                gap_rms_m=None,
                error=p.stderr,
            )
        ]
    model = [list(map(float, line.split())) for line in p.stdout.splitlines()]
    clock = [r[0] for r in model]
    data = {}
    for r, t in zip(rr, times):
        k = max(0, min(len(model) - 2, bisect.bisect_right(clock, t) - 1))
        a, b = model[k : k + 2]
        f = (t - a[0]) / (b[0] - a[0])
        pos = [x + f * (y - x) for x, y in zip(a[1:4], b[1:4])]
        data.setdefault(r["phase"], []).append(
            (math.dist(pos, vector(r, "target")), math.dist(pos, vector(r, "gazebo")))
        )
    for k, v in data.items():
        ans.append(
            dict(
                **ident,
                phase=k,
                n=len(v),
                tracking_rms_m=rms([p[0] for p in v]),
                gap_rms_m=rms([p[1] for p in v]),
                error=None,
            )
        )
    return ans


with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:
    write(
        dest / "additional-conditions.csv",
        [
            r
            for l in pool.map(
                job,
                [
                    (c, v)
                    for c in (
                        "forward-brake-s42-r500",
                        "mirror-s87-r500",
                        "vertical-s42-r500",
                    )
                    for v in variants
                ],
            )
            for r in l
        ],
    )
