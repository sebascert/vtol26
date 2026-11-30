"""Identify the PX4 flight state and actual solve-stream gap at each applied interruption."""

from bisect import bisect_left, bisect_right
import json
from pathlib import Path
import re
from statistics import median
import sys

from pyulog import ULog
from history import jl, rows, write


def evaluate(out):
    records = []
    for f in sorted((out / "flights").glob("*/outcome.json")):
        d = f.parent
        case = json.loads((d / "case.json").read_text())
        fault = case.get("fault")
        if not fault:
            continue
        obs = d / "allocator-interruption.json"
        start = end = None
        if obs.is_file():
            v = json.loads(obs.read_text())
            start, end = v["start_monotonic_s"], v.get("resume_monotonic_s")
        else:
            log = (
                (d / "hil.log").read_text(errors="replace")
                if (d / "hil.log").is_file()
                else ""
            )
            a = re.search(r"STUDY target interruption ([0-9.]+)", log)
            b = re.search(r"STUDY target resumed ([0-9.]+)", log)
            if a:
                start = float(a[1])
            if b:
                end = float(b[1])
        record = dict(
            case=d.name,
            which=fault["which"],
            phase=fault["phase"],
            target_ms=round(fault["duration"] * 1000),
            actual_ms=None,
            armed_at_start=None,
            landed_at_start=None,
            previous_solve_age_ms=None,
            solve_gap_at_start_ms=None,
            max_solve_gap_in_window_ms=None,
            gazebo_height_m=None,
            landed_sample_age_ms=None,
            route_passed=bool(json.loads(f.read_text()).get("passed")),
        )
        records.append(record)
        if start is None:
            continue
        if end is not None:
            record["actual_ms"] = 1000 * (end - start)
        solver = d / "allocator.jsonl"
        ts = sorted(z["host_s"] for z in jl(solver)) if solver.is_file() else []
        before = bisect_left(ts, start)
        if before > 0:
            record["previous_solve_age_ms"] = 1000 * (start - ts[before - 1])
            if before < len(ts):
                record["solve_gap_at_start_ms"] = 1000 * (ts[before] - ts[before - 1])
        # A solve already started when the signal arrived may be logged with its pre-pause timestamp.
        window = ts[
            max(0, before - 1) : min(
                len(ts), bisect_right(ts, (end or start) + 0.20) + 1
            )
        ]
        if len(window) >= 2:
            record["max_solve_gap_in_window_ms"] = 1000 * max(
                b - a for a, b in zip(window, window[1:])
            )
        states = jl(d / "state.jsonl")
        if not states:
            continue
        offset = median(z["wall_time"] - 0.001 * z["boot_ms"] for z in states)
        ulg = next(d.glob("rootfs-*/log/*/*.ulg"), None)
        if ulg:
            u = ULog(str(ulg), ["actuator_armed", "vehicle_land_detected"])
            for dataset, key, dest in [
                ("actuator_armed", "armed", "armed_at_start"),
                ("vehicle_land_detected", "landed", "landed_at_start"),
            ]:
                ch = u.get_dataset(dataset).data
                clock = ch["timestamp"] * 1e-6 + offset
                i = bisect_right(clock, start) - 1
                if i >= 0:
                    record[dest] = bool(ch[key][i])
                    if key == "landed":
                        record["landed_sample_age_ms"] = 1000 * (start - clock[i])
        meta = json.loads((d / "world/waypoints.json").read_text())
        trace = rows(d / "world/waypoint-trace.csv")
        t0 = meta.get("start_monotonic_s")
        if t0 is not None and trace:
            i = bisect_right([float(x["elapsed_s"]) + t0 for x in trace], start) - 1
            if i >= 0:
                record["gazebo_height_m"] = -float(trace[i]["gazebo_d_m"])
    write(out / "fault-input-validation.csv", records)


if __name__ == "__main__":
    evaluate(Path(sys.argv[1]).resolve())
