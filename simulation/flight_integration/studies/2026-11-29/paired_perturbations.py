"""Evaluate nominal and condition-matched standalone models on the same SIL perturbation recordings."""

import bisect, collections, json, math, os, subprocess, sys
from pathlib import Path
from history import rows, write, vector, rms, nearest


def perform(repo, out):
    model = repo / "simulation/dynamics_model"
    sys.path.insert(0, str(model))
    from run import table, samples, TARGET

    stage = out / "matched-perturbations"
    stage.mkdir(exist_ok=True)
    exe = stage / "probe"
    src = Path(__file__).with_name("probe.cpp")
    subprocess.run(
        [
            "c++",
            "-O2",
            "-std=c++17",
            "-I" + str(model / "src"),
            "-I" + str(model / "src/pso"),
            "-I" + str(model / "build"),
            src,
            model / "build/libdynamics.a",
            "-o",
            exe,
        ],
        check=True,
    )
    total = []
    for f in sorted((out / "flights").glob("*/outcome.json")):
        d = f.parent
        c = json.loads((d / "case.json").read_text())
        r = json.loads(f.read_text())
        controls = c.get("tuning", {}).get("cost_function", {})
        variant = None
        if c.get("wind_n"):
            variant = "wind-head" if c["wind_n"] < 0 else "wind-tail"
        elif c.get("wind_e"):
            variant = "wind-cross"
        elif c.get("gust_e"):
            variant = "wind-gust"
        elif c.get("motor_bias"):
            variant = "live-motor-bias"
        elif c.get("surface_stuck"):
            variant = "stuck-surface"
        elif c.get("tilt_rate"):
            variant = "live-tilt-slew"
        elif "dt" in controls:
            variant = "horizon" + str(round(controls["dt"] * 100))
        if not variant:
            continue
        trace = d / "world/waypoint-trace.csv"
        status = d / "world/waypoints.json"
        capture = d / "world/applied.csv"
        if not trace.exists() or not status.exists() or not capture.exists():
            continue
        raw = rows(trace)
        a = rows(capture)
        t0 = json.loads(status.read_text()).get("start_monotonic_s")
        if len(raw) < 2 or not a or t0 is None:
            continue
        result = stage / (d.name + ".csv")
        if result.exists():
            total.extend(rows(result))
            continue
        aa = [x for x in a if x["sim_s"]]
        origin = aa[nearest([float(x["host_s"]) for x in aa], t0)]["sim_s"]
        env = dict(os.environ, VTOL_STUDY_WIND_T0=origin)
        onset = d / "world/wind-onset.txt"
        if c.get("wind_after_hover"):
            if not onset.is_file():
                continue
            env["VTOL_STUDY_WIND_ONSET"] = onset.read_text().strip()
        _, ts, ref = table(trace, TARGET, ("yaw_rad",))
        payload = "".join(
            " ".join(map(str, s)) + "\n" for s in samples(ts, ref, "hold")
        )
        records = []
        for typ in ("baseline", variant):
            proc = subprocess.run(
                [exe, "fly", typ, "26"],
                input=payload,
                text=True,
                capture_output=True,
                env=env,
            )
            pred = [list(map(float, l.split())) for l in proc.stdout.splitlines()]
            clock = [x[0] for x in pred]
            by = collections.defaultdict(list)
            for t, x in zip(ts, raw):
                if len(pred) < 2 or not clock[0] <= t <= clock[-1] + 1e-8:
                    continue
                j = max(0, min(len(pred) - 2, bisect.bisect_right(clock, t) - 1))
                fraction = (t - clock[j]) / (clock[j + 1] - clock[j])
                pos = [
                    u + (v - u) * fraction
                    for u, v in zip(pred[j][1:4], pred[j + 1][1:4])
                ]
                vals = (
                    math.dist(pos, vector(x, "target")),
                    math.dist(pos, vector(x, "gazebo")),
                )
                by[x["phase"]].append(vals)
                if x["phase"] not in ("landed", "landing", "disarmed", "aborted"):
                    by["all-route"].append(vals)
            for k, vals in by.items():
                records.append(
                    dict(
                        case=d.name,
                        route_completed=r.get("passed"),
                        hypothesis=typ,
                        phase=k,
                        n=len(vals),
                        model_rms_m=rms([v[0] for v in vals]),
                        gap_rms_m=rms([v[1] for v in vals]),
                        exit_code=proc.returncode,
                    )
                )
        write(result, records)
        total.extend(records)
    write(out / "condition-matched-replays.csv", total)


if __name__ == "__main__":
    perform(*[Path(x).resolve() for x in sys.argv[1:3]])
