"""Compare synchronized physics-tick integration and producer/consumer channels, including PX4 ULogs."""

import bisect, csv, json, math, statistics as st, sys
from pathlib import Path
from pyulog import ULog
from history import rows, write, jl, nearest
from replay import genline, probe, mul, dq, decode


def analyze(d, out):
    with (d / "world/plant.csv").open() as f:
        plant = list(csv.DictReader(f))
    if not plant:
        return [], []
    clock = [float(r["sim_s"]) for r in plant]
    host = [float(r["host_s"]) for r in plant]
    status = json.loads((d / "world/waypoints.json").read_text())
    start = status.get("start_monotonic_s")
    trace = rows(d / "world/waypoint-trace.csv")
    if start is None or len(trace) < 2:
        return [], []
    ft = [start + float(v["elapsed_s"]) for v in trace]
    base = nearest(host, start)
    pad = float(plant[base]["d"])
    wind = json.loads((d / "case.json").read_text())
    air = any(wind.get(k) for k in ("wind_n", "wind_e", "gust_e"))
    norm = lambda x: math.sqrt(sum(k * k for k in x))

    def pos(r):
        return [float(r["n"]), float(r["e"]), float(r["d"]) - pad]

    def quat(r):
        return mul(
            mul([0, 2**-0.5, 2**-0.5, 0], [float(r["q" + k]) for k in "wxyz"]),
            [0, 1, 0, 0],
        )

    def u(r):
        return [float(r["u" + str(k)]) for k in range(9)]

    lines = []
    meta = []
    tick = []
    if not air:
        for phase in dict.fromkeys(x["phase"] for x in trace):
            ix = [i for i, x in enumerate(trace) if x["phase"] == phase]
            l = bisect.bisect_left(host, ft[ix[0]])
            h = min(len(plant) - 1, bisect.bisect_left(host, ft[ix[-1]]))
            if h <= l:
                continue
            for kind, duration in [
                ("physics-tick", 0.0),
                ("one-tick", 0.02),
                ("quarter-second", 0.25),
                ("whole-phase", clock[h] - clock[l]),
            ]:
                starts = [l] if kind == "whole-phase" else list(range(l, h, 300))
                for a in starts:
                    b = (
                        a + 1
                        if kind == "physics-tick"
                        else min(
                            len(plant) - 1,
                            bisect.bisect_left(clock, clock[a] + duration),
                        )
                    )
                    if b <= a or b > h + 1:
                        continue
                    r = plant[a]
                    s = [
                        *pos(r),
                        *[float(r[k]) for k in ("vn", "ve", "vd")],
                        *quat(r),
                        *[float(r[k]) for k in ("wx", "wy", "wz")],
                    ]
                    segments = []
                    prev = None
                    for j in range(a, b):
                        cmd = u(plant[j])
                        dt = clock[j + 1] - clock[j]
                        if cmd == prev:
                            segments[-1][0] += dt
                        else:
                            segments.append([dt, *cmd])
                            prev = cmd
                    for step in (
                        [0.005, 0.0025, 0.00125] if kind == "whole-phase" else [0.005]
                    ):
                        lines.append(
                            genline(
                                step, len(segments), s, [v for z in segments for v in z]
                            )
                        )
                        meta.append((phase, kind, a, b, step))
        for (ph, k, a, b, step), r in zip(meta, probe(out / "probe", "step", lines)):
            tick.append(
                dict(
                    case=d.name,
                    phase=ph,
                    window=k,
                    step_limit=step,
                    actual_s=clock[b] - clock[a],
                    end_position_error_m=math.dist(r[1:4], pos(plant[b])),
                    end_attitude_error_rad=norm(dq(r[7:11], quat(plant[b]))),
                    end_velocity_error_m_s=math.dist(
                        r[4:7], [float(plant[b][key]) for key in ("vn", "ve", "vd")]
                    ),
                )
            )
    a = jl(d / "allocator.jsonl")
    uconf = json.loads((d / "world/vehicle.json").read_text())["actuators"]
    spans = [x["max"] - x["min"] for x in uconf]
    ap = rows(d / "world/applied.csv")
    apclock = [float(x["host_s"]) for x in ap]
    state = jl(d / "state.jsonl")
    offset = st.median(x["wall_time"] - x["boot_ms"] / 1000 for x in state)
    ulg = ULog(
        str(next(d.glob("rootfs-*/log/*/*.ulg"))),
        ["actuator_motors", "actuator_servos"],
    )
    mot = ulg.get_dataset("actuator_motors").data
    servo = ulg.get_dataset("actuator_servos").data
    mc = list(mot["timestamp"] * 1e-6 + offset)
    sc = list(servo["timestamp"] * 1e-6 + offset)
    accepted = []
    for i, t in enumerate(mc):
        j = nearest(sc, t)
        if abs(sc[j] - t) > 0.025:
            continue
        raw = [mot[f"control[{k}]"][i] for k in range(3)] + [
            servo[f"control[{k}]"][j] for k in range(6)
        ]
        if all(math.isfinite(x) for x in raw):
            accepted.append((t, decode(raw, uconf)))
    acct = [p[0] for p in accepted]
    ach = [p[1] for p in accepted]
    bridge = [decode([float(x["u" + str(k)]) for k in range(9)], uconf) for x in ap]
    actual = [u(r) for r in plant]
    chain = []
    for z in a:
        t = z["host_s"]
        i = bisect.bisect_right(ft, t) - 1
        if i < 0 or t > ft[-1] or trace[i]["phase"] in ("landed", "disarmed"):
            continue
        row = {"case": d.name, "phase": trace[i]["phase"], "host": t}
        cmd = z["actuators"]
        for label, ts, us in [
            ("px4", acct, ach),
            ("bridge", apclock, bridge),
            ("plant", host, actual),
        ]:
            indices = range(
                bisect.bisect_left(ts, t - 0.008), bisect.bisect_right(ts, t + 0.12)
            )
            if not indices:
                row.update({label + "_max_range_error": None, label + "_dt_ms": None})
                continue
            error = lambda j: max(abs(x - y) / p for x, y, p in zip(us[j], cmd, spans))
            j = min(indices, key=error)
            row.update(
                {
                    label + "_max_range_error": error(j),
                    label + "_dt_ms": (ts[j] - t) * 1000,
                }
            )
        chain.append(row)
    return tick, chain


if __name__ == "__main__":
    out = Path(sys.argv[1]).resolve()
    dest = out / "physics"
    stats = []
    for d in sorted((out / "flights").glob("plant-*/outcome.json")):
        d = d.parent
        if (
            all(
                (d / f"world/{name}").is_file()
                for name in ("plant.csv", "waypoint-trace.csv", "waypoints.json")
            )
            and (d / "world/waypoint-trace.csv").stat().st_size > 200
        ):
            tick, chain = analyze(d, out)
            write(dest / (d.name + "-integration.csv"), tick)
            write(dest / (d.name + "-channels.csv"), chain)
