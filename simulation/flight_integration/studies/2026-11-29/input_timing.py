"""Measure relative source age from same-clock PX4 timestamps echoed by the allocator."""

import json
from history import jl, percentile, rows, write


def audit(out, assets):
    flights = out / "flights"
    records = []
    for directory in [
        flights / "north-h0-s103",
        *sorted(flights.glob("allocator-age-*")),
    ]:
        status = directory / "world/waypoints.json"
        solves = directory / "allocator.jsonl"
        if (
            not (directory / "outcome.json").is_file()
            or not status.is_file()
            or not solves.is_file()
        ):
            continue
        route = json.loads(status.read_text())
        start = route.get("start_monotonic_s")
        if start is None:
            continue
        trace = directory / "world/waypoint-trace.csv"
        if not trace.is_file():
            continue
        active = [
            start + float(r["elapsed_s"])
            for r in rows(trace)
            if r["phase"] not in ("aborted", "landed", "landing", "disarmed")
        ]
        if not active:
            continue
        start, stop = min(active), max(active)
        deltas = []
        for solve in jl(solves):
            if start <= solve["host_s"] <= stop:
                target = min(
                    solve["position_target_boot_ms"], solve["attitude_target_boot_ms"]
                )
                state = solve["source_state_boot_ms"]
                if target > 0 and state > 0:
                    deltas.append(target - state)
        if deltas:
            records.append(
                dict(
                    case=directory.name,
                    transmitted_solves=len(deltas),
                    target_minus_state_p10_ms=percentile(deltas, 0.10),
                    target_minus_state_p50_ms=percentile(deltas, 0.50),
                    target_minus_state_p90_ms=percentile(deltas, 0.90),
                )
            )
    write(assets / "solver-input-timing.csv", records)
