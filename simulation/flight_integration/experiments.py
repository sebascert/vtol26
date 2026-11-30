#!/usr/bin/env python3
"""Run independent desktop PX4/Gazebo flights and replay each recorded target in the offline model."""

import argparse
import csv
import fcntl
import hashlib
import json
import math
import statistics
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
CONTROLLER = REPO / "controller"
MODEL = HERE.parent / "dynamics_model"
sys.path.insert(0, str(CONTROLLER / "vtol_tests"))
from gazebo_closed_loop import OUTPUT, run
from waypoint_route import PATHS


def save(path, obj):
    pending = path.with_suffix(".tmp")
    pending.write_text(json.dumps(obj, indent=2, allow_nan=False) + "\n")
    pending.replace(path)


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def summarize(directory, model_seed, executable_hash):
    report = json.loads((directory / "result.json").read_text())
    route_status = directory / "world/waypoints.json"
    status = json.loads(route_status.read_text()) if route_status.exists() else {}
    arrivals = status.get("arrivals", [])
    row = dict(
        path=report.get("path"),
        seed=report.get("sensor_seed"),
        step_s=report.get("reference_step_s"),
        passed=report["passed"],
        last_phase=status.get("phase"),
        arrivals=len(arrivals),
        error=report.get("error"),
        plane_probe=report.get("plane_probe"),
        directory=str(directory.resolve()),
    )
    trace = directory / "world/waypoint-trace.csv"
    if not trace.is_file():
        return row
    with trace.open() as f:
        if sum(1 for _ in f) < 3:
            return row
    out = directory / "theory"
    subprocess.run(
        [
            sys.executable,
            str(MODEL / "run.py"),
            "run",
            str(trace),
            "--seed",
            str(model_seed),
            "--out",
            str(out),
        ],
        check=True,
    )
    if (
        json.loads((out / "run.json").read_text())["executable_sha256"]
        != executable_hash
    ):
        raise ValueError("theoretical executable changed during the campaign")
    comp = json.loads((out / "comparison.json").read_text())
    with (out / "aligned.csv").open() as f:
        data = list(csv.DictReader(f))

    def metrics(rows):
        def rms(a, b):
            return math.sqrt(
                statistics.mean(
                    sum(
                        (float(r[f"{a}_{axis}_m"]) - float(r[f"{b}_{axis}_m"])) ** 2
                        for axis in "ned"
                    )
                    for r in rows
                )
            )

        return dict(
            samples=len(rows),
            sil_to_target_m=rms("gazebo", "target"),
            theory_to_target_m=rms("model", "target"),
            theory_to_sil_m=rms("model", "gazebo"),
        )

    legs = [
        r
        for r in data
        if r["phase"] not in ("landing", "landed", "disarmed", "aborted")
    ]
    row.update(
        samples=comp["samples"],
        overlap_s=comp["overlap_s"],
        peak_m=comp["model_minus_recording"]["peak_3d_m"],
        full=metrics(data),
        route_tracking=metrics(legs) if legs else None,
        by_phase={
            phase: metrics([r for r in data if r["phase"] == phase])
            for phase in dict.fromkeys(r["phase"] for r in data)
        },
        matching_vehicle=comp["vehicle_files"]["identical_bytes"],
        matching_tuning=json.loads((directory / "pso.json").read_text())
        == json.loads((out / "tuning.json").read_text()),
        hold_max_m=max((r["max_hold_error_m"] for r in arrivals), default=None),
    )
    assert math.isclose(
        row["full"]["theory_to_sil_m"],
        comp["model_minus_recording"]["rmse_3d_m"],
        rel_tol=1e-10,
    )
    if not row["matching_vehicle"] or not row["matching_tuning"]:
        raise ValueError(
            "Model and SIL vehicle or tuning differ; inspect the captured inputs"
        )
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--out", type=Path, required=True, help="new campaign directory"
    )
    parser.add_argument("--paths", choices=tuple(PATHS), nargs="+", default=list(PATHS))
    parser.add_argument(
        "--seeds",
        nargs="+",
        type=int,
        default=[42, 87],
        help="Gazebo and sensor seeds; the live companion swarm uses platform entropy",
    )
    parser.add_argument(
        "--steps", nargs="+", type=float, choices=(0.1, 0.5), default=[0.5, 0.1]
    )
    parser.add_argument("--model-seed", type=int, default=26)
    parser.add_argument(
        "--probe-plane",
        action="store_true",
        help="send one desktop-only FW request during the repeated hover of the first vertical case",
    )
    args = parser.parse_args()
    if any(
        len(set(values)) != len(values)
        for values in (args.paths, args.seeds, args.steps)
    ):
        parser.error("each path, seed and reference interval must be unique")
    if any(not 0 <= seed < 2**32 for seed in [args.model_seed, *args.seeds]):
        parser.error("Gazebo and model seeds must fit in uint32")
    if args.probe_plane and "vertical" not in args.paths:
        parser.error("--probe-plane requires the vertical path")
    vehicle = Path.home() / ".local/share/vtol26/config/vehicle.json"
    if json.loads(vehicle.read_text()) != json.loads(
        (CONTROLLER / "build/sitl-hil/vehicle.json").read_text()
    ):
        parser.error("rebuild SIL with the installed vehicle first")
    args.out = args.out.resolve()
    OUTPUT.mkdir(parents=True, exist_ok=True)
    with (OUTPUT / ".run.lock").open("a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            parser.error("another desktop closed-loop run is active")
        args.out.mkdir(parents=True, exist_ok=False)
        # Reverse the interval order for alternate seeds to balance machine/order effects.
        cases = [
            (path, seed, step)
            for i, seed in enumerate(args.seeds)
            for path in args.paths
            for step in (args.steps if i % 2 == 0 else args.steps[::-1])
        ]
        inputs = [
            Path(__file__).resolve(),
            vehicle,
            MODEL / "run.py",
            MODEL / "build/vtol_dynamics",
            CONTROLLER / "build/sitl-hil/bin/px4",
            REPO / "companion/allocator/build/vtol_allocator",
            HERE / "build/libvtol_plant.so",
            HERE / "waypoint_route.py",
            HERE / "run_hil.py",
            CONTROLLER / "vtol_tests/gazebo_closed_loop.py",
            CONTROLLER / "vtol_tests/waypoint_demo.py",
        ]
        manifest = dict(
            model_seed=args.model_seed,
            probe_plane=args.probe_plane,
            cases=cases,
            inputs_sha256={str(p): sha(p) for p in inputs},
        )
        save(args.out / "manifest.json", manifest)
        results = []
        probe_pending = args.probe_plane
        executable_hash = manifest["inputs_sha256"][str(MODEL / "build/vtol_dynamics")]
        for path, seed, step in cases:
            dest = args.out / f"{path}-s{seed}-r{round(1000 * step)}"
            print(f"Flight {len(results) + 1}/{len(cases)} {dest.name}", flush=True)
            probe = probe_pending and path == "vertical"
            run_error = None
            try:
                run(
                    vehicle,
                    "waypoints",
                    dest,
                    path=path,
                    reference_step=step,
                    seed=seed,
                    probe_plane=probe,
                )
            except (
                RuntimeError,
                TimeoutError,
                AssertionError,
                OSError,
                ValueError,
                subprocess.SubprocessError,
            ) as exc:
                run_error = repr(exc)
                print(f"SIL failed: {exc!r}", flush=True)
            try:
                row = summarize(dest, args.model_seed, executable_hash)
            except (
                OSError,
                ValueError,
                KeyError,
                AssertionError,
                subprocess.SubprocessError,
            ) as exc:
                row = dict(
                    directory=str(dest),
                    path=path,
                    seed=seed,
                    step_s=step,
                    analysis_error=repr(exc),
                )
            if run_error and not row.get("error"):
                row["error"] = run_error
                row["passed"] = False
            if row.get("plane_probe"):
                probe_pending = False
            results.append(row)
            save(args.out / "results.json", results)
            print(
                f"{dest.name}: passed={row.get('passed')} route={row.get('route_tracking')} error={row.get('error') or row.get('analysis_error')}",
                flush=True,
            )
        if probe_pending:
            print("No fixed-wing probe observation was recorded", file=sys.stderr)
            return 1
        return (
            0
            if all(r.get("passed") and r.get("route_tracking") for r in results)
            else 1
        )


if __name__ == "__main__":
    sys.exit(main())
