"""Decompose the baseline scalar objective on captured states and commands."""

import math, sys
from pathlib import Path
from history import jl, write, rows
from replay import mul, conj


def q(r):
    x, y, z = [v * 0.5 for v in r]
    return mul(
        mul([math.cos(z), 0, 0, math.sin(z)], [math.cos(y), 0, math.sin(y), 0]),
        [math.cos(x), math.sin(x), 0, 0],
    )


def body(v, r):
    return mul(mul(conj(q(r)), [0, *v]), q(r))[1:]


from replay import genline, probe

if __name__ == "__main__":
    dest = Path(sys.argv[1])
    overall = []
    for f in (dest / "matched").glob("*-solves.csv"):
        case = f.name[: -len("-solves.csv")]
        live = jl(dest / "flights" / case / "allocator.jsonl")
        rr = [r for r in rows(f) if r["variant"] == "baseline"]
        lines = []
        for r in rr:
            a = live[int(r["solve"])]
            lines.append(genline(body(a["velocity"], a["rpy"]), a["actuators"]))
        for r, k in zip(rr, probe(dest / "probe", "wrench", lines)):
            a = live[int(r["solve"])]
            rot = q(a["rpy"])
            force = mul(mul(rot, [0, *k[1:4]]), conj(rot))[1:]
            acc = [x / 4 for x in force]
            acc[2] += 9.81
            h = 0.25
            d = [v * h + 0.5 * b * h * h for v, b in zip(a["velocity"], acc)]
            pc = 10 * a["position_error_m"] ** 2
            reg = 0.05 * (sum(x * x for x in d) + sum(x * x for x in k[4:7]))
            ac = a["fitness"] - pc - reg
            u = a["actuators"]
            overall.append(
                dict(
                    case=case,
                    phase=r["phase"],
                    solve=r["solve"],
                    weighted_position=pc,
                    weighted_attitude=ac,
                    weighted_dynamics=reg,
                    total=a["fitness"],
                    near_upper_motor=any(x > 1980 for x in u[:3]),
                    tilt_at_lower=any(x < 0.0001 for x in u[3:5]),
                )
            )
    write(dest / "matched/cost-terms.csv", overall)
