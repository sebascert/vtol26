"""Score complete and aborted flights, with separate reference tracking, model agreement and timing metrics."""

import re, collections, json, math, subprocess, sys
from pathlib import Path
from history import rows, write, rms, percentile, vector, jl


def score(repo, out):
    sums = []
    phases = []
    clocks = []
    faults = []
    route_analysis = out / "comparisons"
    route_analysis.mkdir(exist_ok=True)
    for outcome in sorted((out / "flights").glob("*/outcome.json")):
        d = outcome.parent
        c = json.loads((d / "case.json").read_text())
        r = json.loads(outcome.read_text())
        folder = d / "world"
        sfile = folder / "waypoints.json"
        s = json.loads(sfile.read_text()) if sfile.exists() else {}
        statusfile = folder / "status.json"
        status = json.loads(statusfile.read_text()) if statusfile.exists() else {}
        info = dict(
            case=d.name,
            name=c["name"],
            seed=c["seed"],
            heading_deg=c.get("heading", 0),
            passed=bool(r.get("passed")),
            last_phase=s.get("phase"),
            arrivals=len(s.get("arrivals", [])),
            planned=len(c["legs"]),
            cycles=r.get("completed_cycles", int(bool(r.get("passed")))),
            disarmed=s.get("disarmed", False),
            duration_s=(
                s.get("end_monotonic_s") - s["start_monotonic_s"]
                if s.get("end_monotonic_s") and s.get("start_monotonic_s")
                else None
            ),
            rejected_packets=status.get("rejected"),
            accepted_packets=status.get("controls"),
            error=r.get("error"),
            compared_samples=0,
            route_sil_rms_m=None,
            route_theory_rms_m=None,
            route_gap_rms_m=None,
            reverse_sil_rms_m=None,
            reverse_gap_rms_m=None,
            ground_gap_rms_m=None,
        )
        hlog = (
            (d / "hil.log").read_text(errors="replace")
            if (d / "hil.log").exists()
            else ""
        )
        timing_abort = re.search(r"Gazebo is not keeping real time \(([0-9.]+)\)", hlog)
        info["stop_class"] = (
            "complete"
            if info["passed"]
            else "SSH output stream"
            if "BrokenPipeError" in str(r.get("error"))
            else "host-pacing"
            if timing_abort
            else "pre-arm on pad"
            if s.get("start_monotonic_s") is None and "at on pad" in str(r.get("error"))
            else "study-hold-window"
            if c["name"] == "takeoff-0.3"
            else "waypoint-timeout"
            if "did not hold waypoint" in str(r.get("error"))
            else "input-loss trial"
            if c.get("fault")
            else "other; see retained logs"
        )
        info["pacing_at_abort"] = timing_abort[1] if timing_abort else None
        if (folder / "waypoint-trace.csv").exists():
            data = rows(folder / "waypoint-trace.csv")
            groups = collections.defaultdict(list)
            for row in data:
                groups[row.get("cycle", "1")].append(row)
            allval = []
            by = collections.defaultdict(list)
            for cycle, group in groups.items():
                if len(group) < 2:
                    continue
                path = folder / "waypoint-trace.csv"
                dest = route_analysis / (d.name + "-c" + cycle)
                if len(groups) > 1:
                    path = route_analysis / (d.name + "-c" + cycle + ".csv")
                    write(path, group)
                try:
                    if not dest.exists():
                        execargs = [
                            sys.executable,
                            str(repo / "simulation/dynamics_model/run.py"),
                            "run",
                            str(path),
                            "--out",
                            str(dest),
                            "--flat-pad",
                            "--seed",
                            "26",
                            "--initial-yaw-rad",
                            str(math.radians(c.get("heading", 0))),
                        ]
                        p = subprocess.run(
                            execargs, capture_output=True, text=True, timeout=180
                        )
                        if p.returncode:
                            raise RuntimeError(p.stderr.strip())
                    aligned = rows(dest / "aligned.csv")
                    for x in aligned:
                        target = vector(x, "target")
                        gz = vector(x, "gazebo")
                        m = vector(x, "model")
                        vals = (
                            math.dist(gz, target),
                            math.dist(m, target),
                            math.dist(m, gz),
                            abs(gz[2] - target[2]),
                        )
                        by[x["phase"]].append(vals)
                        info["compared_samples"] += 1
                        if x["phase"] not in (
                            "landed",
                            "landing",
                            "disarmed",
                            "aborted",
                        ):
                            allval.append(vals)
                except (
                    OSError,
                    ValueError,
                    RuntimeError,
                    subprocess.TimeoutExpired,
                ) as e:
                    info["error"] = (info["error"] or "") + "; replay " + str(e)
                    # Preserve tracking evidence even for invalid or incomplete recordings.
                    for x in group:
                        vals = (
                            math.dist(vector(x, "gazebo"), vector(x, "target")),
                            None,
                            None,
                            abs(vector(x, "gazebo")[2] - vector(x, "target")[2]),
                        )
                        by[x["phase"]].append(vals)
            if allval:
                info.update(
                    zip(
                        ("route_sil_rms_m", "route_theory_rms_m", "route_gap_rms_m"),
                        (rms([x[i] for x in allval]) for i in range(3)),
                    )
                )
            for k, rr in by.items():
                rs = [
                    rms([v[i] for v in rr if v[i] is not None])
                    if any(v[i] is not None for v in rr)
                    else None
                    for i in range(4)
                ]
                phases.append(
                    dict(
                        case=d.name,
                        phase=k,
                        n=len(rr),
                        sil_rms_m=rs[0],
                        theory_rms_m=rs[1],
                        gap_rms_m=rs[2],
                        sil_vertical_rms_m=rs[3],
                        sil_peak_m=max(v[0] for v in rr),
                    )
                )
                if k == "reverse":
                    info.update(reverse_sil_rms_m=rs[0], reverse_gap_rms_m=rs[2])
                if k == "landed":
                    info["ground_gap_rms_m"] = rs[2]
        if (folder / "applied.csv").exists():
            a = rows(folder / "applied.csv")
            air = [
                x
                for x in a
                if x["armed"] == "1"
                and x["phase"] not in ("on pad", "waiting", "landed", "disarmed")
            ]
            a = [x for x in air if x["sim_s"] and x["host_s"] and x["age_s"]]
            if len(a) > 1:
                host = [float(x["host_s"]) for x in a]
                sim = [float(x["sim_s"]) for x in a]
                dt = [b - a for a, b in zip(host, host[1:])]
                [
                    (sim[k] - sim[k - 1]) / (host[k] - host[k - 1])
                    for k in range(1, len(a))
                    if host[k] > host[k - 1]
                ]
                sol = jl(d / "allocator.jsonl")
                dur = [x["solve_duration_ms"] for x in sol]
                age = [float(x["age_s"]) for x in a]
                clocks.append(
                    dict(
                        case=d.name,
                        host_span_s=host[-1] - host[0],
                        sim_span_s=sim[-1] - sim[0],
                        rtf=(sim[-1] - sim[0]) / (host[-1] - host[0]),
                        applied_gap_p95_ms=1000 * percentile(dt, 0.95),
                        applied_max_gap_ms=1000 * max(dt),
                        px4_source_age_p95_ms=1000 * percentile(age, 0.95),
                        solver_p95_ms=percentile(dur, 0.95) if dur else None,
                        solver_max_ms=max(dur) if dur else None,
                    )
                )
        if c.get("fault"):
            obs = (
                json.loads((d / "fault-observations.json").read_text())
                if (d / "fault-observations.json").exists()
                else []
            )
            fin = (
                json.loads((d / "fault-final.json").read_text())
                if (d / "fault-final.json").exists()
                else {}
            )
            faults.append(
                dict(
                    case=d.name,
                    **c["fault"],
                    samples=len(obs),
                    reason4_observed=any(x["reason"] == 4 for x in obs),
                    final_disarm_verified=bool(
                        r.get("passed") or fin.get("arming_state") == 1
                    ),
                    final_landing_verified=bool(r.get("passed") or fin.get("landed")),
                    route_passed=info["passed"],
                )
            )
            v = faults[-1]
            pause_file = d / "allocator-interruption.json"
            duration = None
            if pause_file.exists():
                duration = json.loads(pause_file.read_text()).get("actual_pause_s")
            target_start = re.search(r"STUDY target interruption ([0-9.]+)", hlog)
            target_resume = re.search(r"STUDY target resumed ([0-9.]+)", hlog)
            if target_start and target_resume:
                duration = float(target_resume[1]) - float(target_start[1])
            trips = [x for x in obs if x["reason"] == 4]
            v.update(
                stimulus_recorded=bool(pause_file.exists() or target_start),
                observed_interruption_s=duration,
                first_reason4_observed_s=min(
                    (x["elapsed"] for x in trips), default=None
                ),
                all_fault_samples_inactive=all(not x["active"] for x in trips)
                if trips
                else None,
                all_fault_samples_zero_motors=all(
                    x.get("controls", [])[:3] == [0, 0, 0] for x in trips
                )
                if trips
                else None,
            )
        sums.append(info)
    for n, l in [
        ("flight-summary", sums),
        ("phase-summary", phases),
        ("timing-summary", clocks),
        ("fault-summary", faults),
    ]:
        write(out / (n + ".csv"), l)


if __name__ == "__main__":
    score(*[Path(x).resolve() for x in sys.argv[1:3]])
