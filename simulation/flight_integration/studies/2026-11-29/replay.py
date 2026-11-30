"""Replay captured solver inputs and flight controls; timestamps use host receipt except the report's matched-state direct solves."""

import bisect, collections, json, math, statistics as st, subprocess, sys
from pathlib import Path
from history import rows, jl, percentile, write, nearest


def mul(a, b):
    w, x, y, z = a
    v, i, j, k = b
    return [
        w * v - x * i - y * j - z * k,
        w * i + x * v + y * k - z * j,
        w * j - x * k + y * v + z * i,
        w * k + x * j - y * i + z * v,
    ]


def conj(q):
    return [q[0], -q[1], -q[2], -q[3]]


def angles(q):
    w, x, y, z = q
    return [
        math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
        math.asin(max(-1, min(1, 2 * (w * y - z * x)))),
        math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)),
    ]


def dq(q1, q2):
    q = mul(conj(q1), q2)
    s = math.hypot(*q[1:])
    f = 2 * math.atan2(s, abs(q[0])) / s if s else 2
    return [v * f * (1 if q[0] >= 0 else -1) for v in q[1:]]


def delta(a, b):
    return [x - y for x, y in zip(a, b)]


def genline(*args):
    return " ".join(
        str(v) for a in args for v in (a if isinstance(a, (list, tuple)) else [a])
    )


def probe(exe, kind, lines):
    p = subprocess.run(
        [exe, kind],
        input="\n".join(lines) + "\n",
        capture_output=True,
        text=True,
        check=True,
    )
    ans = [list(map(float, t.split())) for t in p.stdout.splitlines()]
    assert len(ans) == len(lines)
    return ans


def decode(a, conf):
    return [
        v["min"] + ((x + 1) / 2 if j >= 3 else x) * (v["max"] - v["min"])
        for j, (x, v) in enumerate(zip(a, conf))
    ]


def analyze(d, exe, out, full=True):
    case = json.loads((d / "case.json").read_text())
    status = json.loads((d / "world/waypoints.json").read_text())
    t0 = status["start_monotonic_s"]
    flight = rows(d / "world/waypoint-trace.csv")
    ft = [float(x["elapsed_s"]) + t0 for x in flight]
    p = rows(d / "world/pose.csv")
    pt = [float(x["monotonic_s"]) for x in p]
    pos = [[float(x[k + "_m"]) for k in ("north", "east", "down")] for x in p]
    sq = math.sqrt(0.5)
    ori = [
        mul(mul([0, sq, sq, 0], [float(x["q" + k]) for k in "wxyz"]), [0, 1, 0, 0])
        for x in p
    ]
    alloc = jl(d / "allocator.jsonl")
    state = jl(d / "state.jsonl")
    clock = st.median(a["wall_time"] - a["boot_ms"] / 1000 for a in state)
    unc = percentile(
        [abs(a["wall_time"] - a["boot_ms"] / 1000 - clock) for a in state], 0.95
    )
    before = [i for i, t in enumerate(pt) if t0 - 0.55 < t < t0]
    origin = [st.median(pos[i][k] for i in before) for k in range(3)]
    est = [a for a in state if t0 - 0.55 < a["wall_time"] < t0]
    origin_px = [st.median(a["position"][k] for a in est) for k in range(3)]

    def truth(i):
        lo = max(0, i - 1)
        hi = min(len(p) - 1, i + 1)
        dt = pt[hi] - pt[lo]
        return (
            delta(pos[i], origin),
            [x / dt for x in delta(pos[hi], pos[lo])],
            ori[i],
            [x / dt for x in dq(ori[lo], ori[hi])],
        )

    arows = rows(d / "world/applied.csv")
    at = [float(x["host_s"]) for x in arows]
    conf = json.loads((d / "world/vehicle.json").read_text())["actuators"]
    controls = [decode([float(r["u" + str(i)]) for i in range(9)], conf) for r in arows]
    spans = [c["max"] - c["min"] for c in conf]
    horiz = case.get("tuning", {}).get("cost_function", {}).get("dt", 0.25)
    native = {0.25: "baseline", 0.3: "horizon30", 0.2: "horizon20"}[horiz]
    lines = []
    meta = []
    mapping = []
    subsets = collections.Counter()
    for ix, a in enumerate(alloc):
        target = a["target_position_ned"]
        t = a["host_s"]
        src = a["source_state_boot_ms"] / 1000 + clock
        if not ft[0] <= t <= ft[-1]:
            continue
        fi = max(0, bisect.bisect_right(ft, t) - 1)
        phase = flight[fi]["phase"]
        pi = nearest(pt, src)
        truep, v, q, omega = truth(pi)
        truthpos = [x + y for x, y in zip(truep, origin_px)]
        absolute_ref = [
            float(flight[fi]["target_" + j + "_m"]) + x
            for j, x in zip("ned", origin_px)
        ]
        refyaw = float(flight[fi].get("yaw_rad", 0))
        inp = [a["state_position_ned"], a["rpy"], a["velocity"], a["rates"]]
        subset = subsets[phase]
        subsets[phase] += 1
        variants = (
            [(native, inp, a["seed"], a["center"])] if full or subset % 15 == 0 else []
        )
        if subset % 45 == 0:
            more = (
                [("own-guidance", inp, a["seed"], a["center"])]
                + [
                    (n, inp, a["seed"], a["center"])
                    for n in [
                        "trim-center",
                        "radius-small",
                        "radius-large",
                        "contract-fast",
                        "contract-slow",
                        "position2",
                        "attitude2",
                        "regularization2",
                        "horizon15",
                        "horizon20",
                        "horizon30",
                        "horizon50",
                        "budget-small",
                        "equal-more-particles",
                        "equal-more-cycles",
                    ]
                ]
                + [
                    ("budget-large", inp, seed, a["center"])
                    for seed in (a["seed"], 17, 41)
                ]
            )
            for k, u in enumerate((truthpos, angles(q), v, omega)):
                mod = inp.copy()
                mod[k] = u
                more.append(
                    (
                        "truth-" + ["position", "rpy", "velocity", "rates"][k],
                        mod,
                        a["seed"],
                        a["center"],
                    )
                )
            more.append(
                ("truth-all", [truthpos, angles(q), v, omega], a["seed"], a["center"])
            )
            variants += more
        if subset == 0:
            variants.append(("phase-reset", inp, a["seed"], a["center"]))
        for kind, s, seed, center in variants:
            tag = (
                native
                if kind.startswith("truth-")
                else "trim-center"
                if kind == "phase-reset"
                else kind
            )
            lines.append(
                genline(
                    tag,
                    seed,
                    *s,
                    target,
                    a["target_orientation_rpy"],
                    center,
                    a["actuators"],
                    absolute_ref,
                    [0] * 3,
                    refyaw,
                )
            )
            meta.append((phase, kind, ix, t, a, seed))
        lo = bisect.bisect_left(at, t)
        hi = bisect.bisect_right(at, t + 0.12)
        candidates = [
            j
            for j in range(lo, hi)
            if arows[j]["armed"] == "1" and arows[j]["accepted"] == "1"
        ]
        if candidates:
            dist = lambda j: max(
                abs(x - y) / span
                for x, y, span in zip(controls[j], a["actuators"], spans)
            )
            j = min(candidates, key=dist)
            mapping.append(
                dict(
                    case=d.name,
                    phase=phase,
                    solve=ix,
                    max_fractional_channel_error=dist(j),
                    best_match_after_s=at[j] - t,
                    within_1e_5=dist(j) < 1e-5,
                )
            )
    obs = []
    for (phase, kind, ix, t, a, seed), r in zip(meta, probe(exe, "eval", lines)):
        u = r[4:13]
        err = [abs(x - y) for x, y in zip(u, a["actuators"])]
        rel = max(e / s for e, s in zip(err, spans))
        j = nearest(pt, a["source_state_boot_ms"] / 1000 + clock)
        obs.append(
            dict(
                case=d.name,
                phase=phase,
                variant=kind,
                solve=ix,
                seed=seed,
                fitness=r[0],
                live_fitness=a["fitness"],
                position_error_m=r[1],
                evaluations=int(r[2]),
                ms=r[3],
                max_cmd_fraction=rel,
                force_residual_N=math.dist(r[13:16], r[19:22]),
                moment_residual_Nm=math.dist(r[16:19], r[22:25]),
                guidance_position_gap_m=math.dist(r[25:28], a["target_position_ned"]),
                guidance_pitch_delta_deg=math.degrees(
                    r[29] - a["target_orientation_rpy"][1]
                ),
                boot_alignment_p95_s=unc,
                truth_match_s=abs(pt[j] - (a["source_state_boot_ms"] / 1000 + clock)),
                **{"delta_" + c["name"]: v for c, v in zip(conf, err)},
            )
        )
    write(out / (d.name + "-solves.csv"), obs)
    write(out / (d.name + "-chain.csv"), mapping)
    lines = []
    meta = []
    for phase in ("hover", "forward", "reverse", "touchdown"):
        inds = [i for i, r in enumerate(flight) if r["phase"] == phase]
        if not inds:
            continue
        left, right = ft[inds[0]], ft[inds[-1]]
        start = nearest(pt, left)
        end = nearest(pt, right)
        for label, h, w in [
            ("tick", 0.02, 0.005),
            ("short", 0.25, 0.005),
            ("leg", right - left, 0.005),
            ("leg-half-step", right - left, 0.0025),
            ("leg-quarter-step", right - left, 0.00125),
        ]:
            starts = [start] if "leg" in label else list(range(start, end, 9))
            for i in starts:
                # Pose streams are ~20 Hz. The one-tick result is compared with interpolated truth.
                begin = pt[i]
                finish = begin + h
                if finish > pt[-1] or finish > right + 0.06:
                    continue
                k = bisect.bisect_left(pt, finish)
                pr = max(0, k - 1)
                f = (finish - pt[pr]) / (pt[k] - pt[pr]) if k != pr else 0
                expect = [
                    a + (b - a) * f - o for a, b, o in zip(pos[pr], pos[k], origin)
                ]
                j = max(0, bisect.bisect_right(at, begin) - 1)
                interfaces = [(begin, controls[j])] + [
                    (at[z], controls[z])
                    for z in range(j + 1, bisect.bisect_left(at, finish))
                ]
                params = []
                for (a, u), b in zip(
                    interfaces, [t for t, _ in interfaces[1:]] + [finish]
                ):
                    params.extend([b - a, *u])
                lines.append(genline(w, len(interfaces), *truth(i), params))
                meta.append((phase, label, begin - t0, h, expect))
    result = []
    for m, r in zip(meta, probe(exe, "step", lines)):
        phase, label, t, h, expect = m
        result.append(
            dict(
                case=d.name,
                phase=phase,
                window=label,
                t_s=t,
                duration_s=h,
                error_m=math.dist(expect, r[1:4]),
                **{"pred_" + k: v for k, v in zip("ned", r[1:4])},
            )
        )
    write(out / (d.name + "-rollout.csv"), result)


if __name__ == "__main__":
    out = Path(sys.argv[1]).resolve()
    dst = out / "matched"
    dst.mkdir(exist_ok=True)
    for n in sys.argv[2:]:
        analyze(out / "flights" / n, out / "probe", dst)
