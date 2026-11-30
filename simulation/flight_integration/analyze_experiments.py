#!/usr/bin/env python3
"""Compare a recorded SIL campaign against free flight and a frictionless flat pad."""

import argparse
import csv
import hashlib
import json
import math
import statistics
import subprocess
import sys
from collections import defaultdict
from pathlib import Path

MODEL = Path(__file__).resolve().parents[1] / "dynamics_model"
END_PHASES = {"landing", "landed", "disarmed", "aborted"}


def load(path):
    return json.loads(path.read_text())


def read_csv(path):
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


def write_csv(path, records):
    with path.open("w", newline="") as f:
        writer = csv.DictWriter(
            f, fieldnames=list(dict.fromkeys(k for row in records for k in row))
        )
        writer.writeheader()
        writer.writerows(records)


def rms(values):
    return math.sqrt(statistics.mean(x * x for x in values))


def separation(row, left, right):
    return math.dist(
        [float(row[f"{left}_{a}_m"]) for a in "ned"],
        [float(row[f"{right}_{a}_m"]) for a in "ned"],
    )


def compare_models(free, pad):
    groups = defaultdict(list)
    for a, b in zip(free, pad, strict=True):
        if any(a[k] != b[k] for k in a if not k.startswith("model_")):
            raise ValueError(
                "Replays disagree on recording times, positions or targets"
            )
        phase = a["phase"]
        errors = [
            separation(a, "gazebo", "target"),
            separation(a, "model", "target"),
            separation(a, "model", "gazebo"),
            separation(b, "model", "gazebo"),
        ]
        groups["whole_flight"].append(errors)
        groups[phase].append(errors)
        if phase not in END_PHASES:
            groups["route_tracking"].append(errors)
        if phase in ("landed", "disarmed"):
            groups["confirmed_ground"].append(errors)
    results = {}
    for name, samples in groups.items():
        sil, theory, free_gap, pad_gap = zip(*samples)
        results[name] = dict(
            samples=len(samples),
            sil_target_rms_m=rms(sil),
            free_target_rms_m=rms(theory),
            free_gap_rms_m=rms(free_gap),
            pad_gap_rms_m=rms(pad_gap),
            free_gap_peak_m=max(free_gap),
            pad_gap_peak_m=max(pad_gap),
        )
    return results


def evaluate(matrix, output, binary):
    manifest = load(matrix / "manifest.json")
    rows = load(matrix / "results.json")
    if not rows:
        raise ValueError("No completed flight attempts")
    output.mkdir(parents=True, exist_ok=False)
    flights, phases = [], []
    for r in rows:
        case = Path(r["directory"]).name
        source = matrix / case
        record = dict(
            case=case,
            path=r["path"],
            seed=r["seed"],
            reference_step_s=r["step_s"],
            passed=r.get("passed"),
            arrivals=r.get("arrivals"),
            last_phase=r.get("last_phase"),
            error=r.get("analysis_error") or r.get("error"),
            max_arrival_hold_error_m=r.get("hold_max_m"),
        )
        state = source / "world/waypoints.json"
        if state.exists():
            result = load(state)
            start, end = result.get("start_monotonic_s"), result.get("end_monotonic_s")
            if start is not None and end is not None:
                record["route_to_disarm_s"] = end - start
            if result.get("arrivals"):
                record["last_arrival_s"] = result["arrivals"][-1]["arrival_s"]
        allocator = source / "allocator.jsonl"
        if allocator.exists():
            with allocator.open() as f:
                durations = sorted(
                    float(json.loads(line)["solve_duration_ms"])
                    for line in f
                    if line.strip()
                )
            if durations:
                record["allocator_solves"] = len(durations)
                record["allocator_p95_ms"] = durations[
                    math.ceil(0.95 * len(durations)) - 1
                ]
        flights.append(record)
        if not r.get("full"):
            continue
        trace = source / "world/waypoint-trace.csv"
        pad = output / case
        subprocess.run(
            [
                sys.executable,
                MODEL / "run.py",
                "run",
                trace,
                "--executable",
                binary,
                "--flat-pad",
                "--seed",
                str(manifest["model_seed"]),
                "--out",
                pad,
            ],
            check=True,
        )
        free = source / "theory"
        before, after = load(free / "run.json"), load(pad / "run.json")
        for key in (
            "path_sha256",
            "vehicle_sha256",
            "tuning_sha256",
            "seed",
            "control_period_s",
            "interpolation",
        ):
            if before[key] != after[key]:
                raise ValueError(f"{case}: changed {key} between model runs")
        if not (
            r["matching_vehicle"]
            and r["matching_tuning"]
            and after["ground_contact"] == "frictionless_flat_pad"
        ):
            raise ValueError(f"{case}: vehicle, tuning or ground model mismatch")
        metrics = compare_models(
            read_csv(free / "aligned.csv"), read_csv(pad / "aligned.csv")
        )
        if not math.isclose(
            metrics["whole_flight"]["free_gap_rms_m"],
            r["full"]["theory_to_sil_m"],
            rel_tol=1e-10,
        ):
            raise ValueError(f"{case}: free-flight metrics inconsistent")
        for scope, stats in metrics.items():
            phases.append(dict(case=case, scope=scope, **stats))
        for scope in ("whole_flight", "route_tracking", "confirmed_ground"):
            if scope in metrics:
                record.update({f"{scope}_{k}": v for k, v in metrics[scope].items()})
        record["recording_sha256"] = before["path_sha256"]
    write_csv(output / "flights.csv", flights)
    write_csv(output / "phases.csv", phases)
    (output / "analysis.json").write_text(
        json.dumps(
            dict(
                planned=len(manifest["cases"]),
                analyzed_attempts=len(flights),
                model_seed=manifest["model_seed"],
                pad_executable_sha256=hashlib.sha256(binary.read_bytes()).hexdigest(),
            ),
            indent=2,
        )
        + "\n"
    )


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("matrix", type=Path)
    p.add_argument(
        "--out",
        required=True,
        type=Path,
        help="new directory for paired pad replays and summaries",
    )
    p.add_argument("--executable", type=Path, default=MODEL / "build/vtol_dynamics")
    args = p.parse_args()
    evaluate(args.matrix, args.out, args.executable.resolve())


if __name__ == "__main__":
    main()
