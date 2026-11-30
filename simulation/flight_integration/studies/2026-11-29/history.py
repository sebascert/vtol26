"""Compute signed leg/hold errors, timing, channel use and RMS sensitivity on archived flights."""

import bisect, csv, json, math, statistics as st, sys
from collections import defaultdict
from pathlib import Path
import xml.etree.ElementTree as ET


def rows(p):
    with p.open() as f:
        return list(csv.DictReader(f))


def jl(p):
    return [json.loads(x) for x in p.read_text().splitlines() if x.startswith("{")]


def vector(row, pre):
    return [float(row[f"{pre}_{i}_m"]) for i in "ned"]


def rms(xs):
    return math.sqrt(st.mean([x * x for x in xs]))


def percentile(x, p):
    a = sorted(x)
    t = (len(a) - 1) * p
    i = int(t)
    return a[i] + (t - i) * (a[min(i + 1, len(a) - 1)] - a[i])


def write(p, records):
    if not records:
        return
    with p.open("w") as f:
        w = csv.DictWriter(f, fieldnames=list(records[0]))
        w.writeheader()
        w.writerows(records)


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def sub(a, b):
    return [x - y for x, y in zip(a, b)]


def nearest(times, t):
    i = bisect.bisect_left(times, t)
    return min(
        [j for j in (i - 1, i) if 0 <= j < len(times)], key=lambda j: abs(times[j] - t)
    )


def archive(root, out):
    out.mkdir(parents=True, exist_ok=True)
    metrics = []
    holds = []
    scores = []
    channels = []
    lags = []
    series = []
    for p in sorted(
        p
        for subset in ("matrix", "speed")
        for p in (root / subset).glob("*/theory/aligned.csv")
    ):
        d = p.parents[1]
        case = d.name
        data = rows(p)
        route = json.loads((d / "world/waypoints.json").read_text())
        t0 = route["start_monotonic_s"]
        t = [float(r["elapsed_s"]) for r in data]
        alloc = jl(d / "allocator.jsonl")
        state = jl(d / "state.jsonl")
        clock = st.median(r["wall_time"] - r["boot_ms"] * 0.001 for r in state)
        clockdev = percentile(
            [abs(r["wall_time"] - r["boot_ms"] * 0.001 - clock) for r in state], 0.95
        )
        at = [a["source_state_boot_ms"] * 0.001 + clock - t0 for a in alloc]
        v = json.loads((d / "world/vehicle.json").read_text())["actuators"]
        v = list(v.values()) if isinstance(v, dict) else v
        for what, a, b in [
            ("SIL-target", "gazebo", "target"),
            ("model-target", "model", "target"),
            ("model-SIL", "model", "gazebo"),
        ]:
            err = [math.dist(vector(r, a), vector(r, b)) for r in data]
            dt = [k - j for j, k in zip(t, t[1:])]
            weighted = math.sqrt(
                sum(h * (x * x + y * y) / 2 for h, x, y in zip(dt, err, err[1:]))
                / sum(dt)
            )
            scores.append(
                dict(
                    case=case,
                    pair=what,
                    n=len(data),
                    sample_rms_m=rms(err),
                    time_rms_m=weighted,
                    maximum_gap_s=max(dt),
                    gaps_over_150ms=sum(h > 0.15 for h in dt),
                )
            )
        previous = [0] * 3
        for arrival in route["arrivals"]:
            phase = arrival["phase"]
            end = arrival["target_ned_m"]
            idx = [i for i, r in enumerate(data) if r["phase"] == phase]
            delta = sub(end, previous)
            length = math.hypot(*delta)
            if not idx:
                previous = end
                continue
            direction = [x / length for x in delta] if length else [0] * 3
            horiz = math.hypot(*delta[:2])
            cross = [-delta[1] / horiz, delta[0] / horiz, 0] if horiz else [0, 0, 0]
            by = defaultdict(list)
            end_idx = [
                i for i in idx if math.dist(vector(data[i], "target"), end) < 1e-6
            ]
            reached = end_idx[0] if end_idx else idx[-1]
            cmd_start = next(
                (
                    t[i]
                    for i in idx
                    if math.dist(vector(data[i], "target"), previous) > 0.015
                ),
                None,
            )
            movement = next(
                (
                    t[i]
                    for i in idx
                    if dot(sub(vector(data[i], "gazebo"), previous), direction) > 0.04
                ),
                None,
            )
            if length:
                lags.append(
                    dict(
                        case=case,
                        phase=phase,
                        target_first_15mm_s=cmd_start,
                        truth_first_40mm_s=movement,
                        threshold_difference_s=(movement - cmd_start)
                        if movement is not None and cmd_start is not None
                        else None,
                        boot_alignment_p95_residual_s=clockdev,
                    )
                )
            for i in idx:
                tg = vector(data[i], "target")
                gz = vector(data[i], "gazebo")
                e = sub(gz, tg)
                progress = dot(sub(tg, previous), direction) / length if length else 1
                stage = (
                    "hold"
                    if i >= reached
                    else "first-quarter"
                    if progress < 0.25
                    else "last-quarter"
                    if progress >= 0.75
                    else "middle-half"
                )
                by[stage].append(
                    (dot(e, direction), dot(e, cross), e[2], math.hypot(*e))
                )
                if case == "forward-brake-s42-r500" and phase in (
                    "forward",
                    "hold",
                    "reverse",
                ):
                    j = nearest(at, t[i])
                    a = alloc[j]
                    series.append(
                        dict(
                            elapsed_s=t[i],
                            phase=phase,
                            target_n=tg[0],
                            truth_n=gz[0],
                            model_n=vector(data[i], "model")[0],
                            px4_target_n=a["target_position_ned"][0],
                            px4_pitch_deg=math.degrees(a["target_orientation_rpy"][1]),
                            tilt_deg=math.degrees(st.mean(a["actuators"][3:5])),
                            motor_rear=a["actuators"][2],
                            solve_match_offset_s=at[j] - t[i],
                        )
                    )
            for stage, es in by.items():
                metrics.append(
                    dict(
                        case=case,
                        phase=phase,
                        window=stage,
                        n=len(es),
                        along_mean_m=st.mean(x[0] for x in es) if length else "",
                        along_rms_m=rms([x[0] for x in es]) if length else "",
                        cross_rms_m=rms([x[1] for x in es]) if horiz else "",
                        vertical_rms_m=rms([x[2] for x in es]),
                        rms_3d_m=rms([x[3] for x in es]),
                    )
                )
            if end_idx:
                ie = [
                    i
                    for i in end_idx
                    if math.dist(vector(data[i], "gazebo"), end) <= 0.055
                ]
                last = end_idx[-1]
                first = max(end_idx[0], last - 4)
                spe = (
                    math.dist(
                        vector(data[first], "gazebo"), vector(data[last], "gazebo")
                    )
                    / (t[last] - t[first])
                    if last > first
                    else None
                )
                holds.append(
                    dict(
                        case=case,
                        phase=phase,
                        first_entry_s=t[ie[0]] - t[reached] if ie else None,
                        total_from_endpoint_s=t[last] - t[reached],
                        verified_hold_s=arrival["hold_s"],
                        early_error_m=math.dist(vector(data[reached], "gazebo"), end),
                        late_error_m=math.dist(vector(data[last], "gazebo"), end),
                        tail_displacement_speed_m_s=spe,
                    )
                )
            use = [a for z, a in zip(at, alloc) if t[idx[0]] <= z <= t[idx[-1]]]
            for k, limit in enumerate(v):
                u = [a["actuators"][k] for a in use]
                span = limit["max"] - limit["min"]
                if not u:
                    continue
                channels.append(
                    dict(
                        case=case,
                        phase=phase,
                        channel=limit["name"],
                        p05=percentile(u, 0.05),
                        p95=percentile(u, 0.95),
                        range_normalized_travel=sum(
                            abs(a - b) for a, b in zip(u, u[1:])
                        )
                        / span,
                        at_limit_fraction=st.mean(
                            min(abs(a - limit["min"]), abs(a - limit["max"]))
                            <= span * 0.001
                            for a in u
                        ),
                        common_tilt_rad=st.mean(
                            st.mean(a["actuators"][3:5]) for a in use
                        ),
                        differential_tilt_rad=st.mean(
                            (a["actuators"][3] - a["actuators"][4]) / 2 for a in use
                        ),
                    )
                )
            previous = end
    for fn, tab in [
        ("leg-windows", metrics),
        ("holds", holds),
        ("rms-weighting", scores),
        ("actuators", channels),
        ("events", lags),
        ("reversal", series),
    ]:
        write(out / (fn + ".csv"), tab)
    if series:
        svg = ET.Element(
            "svg",
            xmlns="http://www.w3.org/2000/svg",
            width="950",
            height="570",
            viewBox="0 0 950 570",
        )
        tmin = series[0]["elapsed_s"]
        tmax = series[-1]["elapsed_s"]

        def label(x, y, s):
            ET.SubElement(svg, "text", x=str(x), y=str(y), fill="#182333").text = s

        label(45, 22, "Fast out-and-back • sensor seed 42 • 500 ms reference updates")
        for n, (keys, title) in enumerate(
            [
                (
                    ["target_n", "truth_n", "model_n"],
                    "North position (m): target / Gazebo / theory",
                ),
                (
                    ["px4_pitch_deg", "tilt_deg"],
                    "PX4 pitch request / common front tilt (degrees)",
                ),
                (["motor_rear"], "Rear motor command (model units)"),
            ]
        ):
            top = 60 + n * 165
            vals = [s[k] for k in keys for s in series]
            lo = min(vals)
            hi = max(vals)
            label(45, top - 7, title + f"    [{lo:.2f}, {hi:.2f}]")
            for k, color in zip(keys, ["#444", "#0073a6", "#c44629"]):
                pts = " ".join(
                    f"{45 + 850 * (s['elapsed_s'] - tmin) / (tmax - tmin):.2f},{top + 125 - 120 * (s[k] - lo) / (hi - lo or 1):.2f}"
                    for s in series
                )
                ET.SubElement(
                    svg,
                    "polyline",
                    points=pts,
                    fill="none",
                    stroke=color,
                    **{"stroke-width": "1.4"},
                )
        label(
            45,
            553,
            f"Elapsed flight time {tmin:.2f} to {tmax:.2f} s • source boot clock mapped by median PX4 telemetry receipt offset",
        )
        ET.ElementTree(svg).write(
            out / "reversal.svg", encoding="utf-8", xml_declaration=True
        )


if __name__ == "__main__":
    archive(*map(Path, sys.argv[1:3]))
