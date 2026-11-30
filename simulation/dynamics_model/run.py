#!/usr/bin/env python3
"""Fly a timed NED path in the theoretical model, or compare existing traces."""

import argparse
import csv
import hashlib
import json
import math
import subprocess
import tempfile
from bisect import bisect_right
from itertools import pairwise
from pathlib import Path

HERE = Path(__file__).resolve().parent
TIME = "elapsed_s"
TARGET, MODEL, TRUTH = (
    tuple(f"{name}_{axis}_m" for axis in "ned")
    for name in ("target", "model", "gazebo")
)
PERIOD = 0.02


def table(path, required, optional=(), keep_phase=False):
    with path.open(newline="", encoding="utf-8-sig") as f:
        reader = csv.DictReader(f)
        header = reader.fieldnames or []
        if len(set(header)) != len(header) or not {TIME, *required} <= set(header):
            raise ValueError(
                f"{path}: expected unique headers including {TIME}, {', '.join(required)}"
            )
        fields = (TIME, *required, *(x for x in optional if x in header))
        times, rows = [], []
        for row in reader:
            try:
                if None in row or None in row.values():
                    raise ValueError("row width differs from header")
                data = {x: float(row[x]) for x in fields}
                if not all(map(math.isfinite, data.values())):
                    raise ValueError("nonfinite numeric field")
                t = data[TIME]
                if t < 0 or (times and t <= times[-1]):
                    raise ValueError(
                        "elapsed_s must be nonnegative and strictly increasing"
                    )
            except (TypeError, ValueError) as e:
                raise ValueError(f"{path}:{reader.line_num}: {e}") from e
            if keep_phase and "phase" in row:
                data["phase"] = row["phase"]
            times.append(t)
            rows.append(data)
    if len(rows) < 2:
        raise ValueError(f"{path}: need at least two samples")
    return header, times, rows


def reference(times, rows, t, mode):
    i = max(0, bisect_right(times, t) - 1)
    a = rows[i]
    position = [a[k] for k in TARGET]
    velocity = [0.0] * 3
    yaw = a.get("yaw_rad", 0.0)
    if mode == "linear" and times[i] <= t and i + 1 < len(rows):
        b = rows[i + 1]
        dt = times[i + 1] - times[i]
        velocity = [(b[k] - a[k]) / dt for k in TARGET]
        position = [x + v * (t - times[i]) for x, v in zip(position, velocity)]
        dyaw = math.remainder(b.get("yaw_rad", 0.0) - yaw, math.tau)
        yaw += dyaw * (t - times[i]) / dt
    return (*position, *velocity, yaw)


def samples(times, rows, mode):
    count = math.ceil(times[-1] / PERIOD)
    for i in range(count + 1):
        t = times[-1] if i == count else i * PERIOD
        if i < count and t >= times[-1]:
            continue
        yield (t, *reference(times, rows, t, mode))


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def save_json(path, data):
    path.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")


def simulate(path, directory, seed, mode, executable, flat_pad=False, initial_yaw=0.0):
    if not math.isfinite(initial_yaw):
        raise ValueError("initial yaw must be finite radians")
    path_hash = sha(path)
    header, times, rows = table(path, TARGET, ("yaw_rad",))
    if set(TRUTH).intersection(header) and not set(TRUTH) <= set(header):
        raise ValueError("incomplete Gazebo NED columns in recording")
    if mode == "auto":
        mode = "hold" if set(TRUTH) <= set(header) else "linear"
    executable_hash = sha(executable)
    profile = json.loads(subprocess.check_output([str(executable), "--profile"]))
    tuning = directory / "tuning.json"
    save_json(tuning, profile["tuning"])
    # Spool the command stream so long recordings do not fill a pipe or RAM.
    with (
        tempfile.TemporaryFile(mode="w+") as commands,
        (directory / "model.csv").open("w") as out,
    ):
        for sample in samples(times, rows, mode):
            print(*sample, file=commands)
        commands.seek(0)
        subprocess.run(
            [
                str(executable),
                str(seed),
                *(["--flat-pad"] if flat_pad else []),
                *(["--initial-yaw-rad", str(initial_yaw)] if initial_yaw else []),
            ],
            stdin=commands,
            stdout=out,
            check=True,
        )
    if sha(executable) != executable_hash:
        raise ValueError("simulation executable changed during run")
    if path_hash != sha(path):
        raise ValueError("input path changed during run")
    save_json(
        directory / "run.json",
        {
            "vehicle": profile["metadata"],
            "vehicle_sha256": profile["vehicle_sha256"],
            "path": str(path.resolve()),
            "path_sha256": path_hash,
            "seed": seed,
            "initial_yaw_rad": initial_yaw,
            "executable_sha256": executable_hash,
            "tuning_sha256": sha(tuning),
            "control_period_s": PERIOD,
            "ground_contact": "frictionless_flat_pad" if flat_pad else "free_flight",
            "interpolation": mode,
        },
    )
    if set(TRUTH) <= set(header):
        compare(directory / "model.csv", path, directory)
    else:
        _, ts, model = table(directory / "model.csv", (*TARGET, *MODEL))
        plot(directory / "trajectory.svg", ts, [(TARGET, model), (MODEL, model)])


def compare(model_path, recorded_path, directory):
    _, mt, model = table(model_path, MODEL)
    _, rt, truth = table(recorded_path, (*TARGET, *TRUTH), keep_phase=True)
    times, aligned, measurements = [], [], []
    for t, row in zip(rt, truth):
        if not mt[0] <= t <= mt[-1]:
            continue
        i = min(bisect_right(mt, t) - 1, len(mt) - 2)
        a = (t - mt[i]) / (mt[i + 1] - mt[i])
        aligned.append(
            {k: model[i][k] + a * (model[i + 1][k] - model[i][k]) for k in MODEL}
        )
        measurements.append(row)
        times.append(t)
    if len(times) < 2:
        raise ValueError("fewer than two recording timestamps overlap the model")

    def metrics(keys, left, other_keys, right):
        diffs = [
            tuple(l[k] - r[j] for k, j in zip(keys, other_keys))
            for l, r in zip(left, right)
        ]
        mse = [sum(x * x for x in col) / len(diffs) for col in zip(*diffs)]
        return {
            "axis_rmse_m": dict(zip("ned", map(math.sqrt, mse))),
            "rmse_3d_m": math.sqrt(sum(mse)),
            "peak_3d_m": max(math.hypot(*v) for v in diffs),
        }

    result = {
        "recording": str(recorded_path.resolve()),
        "recording_sha256": sha(recorded_path),
        "model_sha256": sha(model_path),
        "samples": len(times),
        "recorded_samples": len(rt),
        "overlap_s": [times[0], times[-1]],
        "max_recording_gap_s": max(b - a for a, b in pairwise(times)),
        "model_minus_recording": metrics(MODEL, aligned, TRUTH, measurements),
        "model_minus_target": metrics(MODEL, aligned, TARGET, measurements),
        "recording_minus_target": metrics(TRUTH, measurements, TARGET, measurements),
    }
    if "phase" in measurements[0]:
        result["by_phase"] = {}
        for phase in dict.fromkeys(r["phase"] for r in measurements):
            group = [
                (m, r) for m, r in zip(aligned, measurements) if r["phase"] == phase
            ]
            models, records = zip(*group)
            result["by_phase"][phase] = {
                "samples": len(group),
                **metrics(MODEL, models, TRUTH, records),
            }
    # The Gazebo preparation tool copies the exact vehicle file beside its world.
    run_info = model_path.parent / "run.json"
    snapshots = (
        recorded_path.parent / "vehicle.json",
        recorded_path.parent / "world/vehicle.json",
    )
    snapshot = next((p for p in snapshots if p.is_file()), None)
    if snapshot is not None and run_info.is_file():
        plant_hash = sha(snapshot)
        model_hash = json.loads(run_info.read_text()).get("vehicle_sha256")
        result["vehicle_files"] = {
            "gazebo_sha256": plant_hash,
            "model_sha256": model_hash,
            "identical_bytes": model_hash == plant_hash,
        }
    save_json(directory / "comparison.json", result)
    with (directory / "aligned.csv").open("w", newline="") as f:
        writer = csv.DictWriter(
            f,
            fieldnames=(
                TIME,
                *(("phase",) if "phase" in measurements[0] else ()),
                *TARGET,
                *MODEL,
                *TRUTH,
            ),
        )
        writer.writeheader()
        for r, m in zip(measurements, aligned):
            writer.writerow({**r, **m})
    plot(
        directory / "trajectory.svg",
        times,
        [(TARGET, measurements), (MODEL, aligned), (TRUTH, measurements)],
    )


def plot(path, times, series):
    names = {
        TARGET: ("Target", "#595959"),
        MODEL: ("Model", "#155ebc"),
        TRUTH: ("Gazebo", "#b84a14"),
    }
    svg = [
        '<svg xmlns="http://www.w3.org/2000/svg" width="920" height="605" viewBox="0 0 920 605">',
        '<rect width="100%" height="100%" fill="white"/><g font-family="sans-serif" font-size="14">',
    ]
    for i, (keys, _) in enumerate(series):
        name, color = names[keys]
        svg.append(f'<text x="{295 + 110 * i}" y="23" fill="{color}">{name}</text>')
    for axis, label in enumerate(("North", "East", "Down")):
        top = 45 + 180 * axis
        groups = [[row[keys[axis]] for row in rows] for keys, rows in series]
        low, high = min(min(g) for g in groups), max(max(g) for g in groups)
        pad = max(0.01, 0.05 * (high - low))
        low -= pad
        high += pad
        svg.append(f'<text x="8" y="{top + 75}">{label} (m)</text>')
        for j in (0, 1, 2):
            y = top + 70 * j
            svg.append(
                f'<path d="M140 {y}h750" stroke="#ddd"/><text x="130" y="{y + 5}" text-anchor="end">{high - j * (high - low) / 2:.2f}</text>'
            )
        for (keys, _), values in zip(series, groups):
            points = " ".join(
                f"{140 + 750 * (t - times[0]) / (times[-1] - times[0]):.2f},{top + 140 * (high - v) / (high - low):.2f}"
                for t, v in zip(times, values)
            )
            svg.append(
                f'<polyline points="{points}" fill="none" stroke="{names[keys][1]}" stroke-width="1.6"/>'
            )
    for j in range(6):
        svg.append(
            f'<text x="{140 + j * 150}" y="568" text-anchor="middle">{times[0] + j * (times[-1] - times[0]) / 5:.2f}</text>'
        )
    svg.append('<text x="495" y="595">Elapsed time (s)</text></g></svg>')
    path.write_text("\n".join(svg) + "\n")


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    sub = cli.add_subparsers(dest="action", required=True)
    run = sub.add_parser("run", help="simulate a path or replay a waypoint-trace.csv")
    run.add_argument("path", type=Path)
    run.add_argument(
        "--flat-pad",
        action="store_true",
        help="apply vertical contact at launch height for flat-pad comparisons",
    )
    run.add_argument("--seed", default=26, type=int)
    run.add_argument(
        "--interpolation", choices=("auto", "hold", "linear"), default="auto"
    )
    run.add_argument(
        "--initial-yaw-rad",
        type=float,
        default=0.0,
        help="launch heading clockwise from north in radians",
    )
    run.add_argument("--executable", type=Path, default=HERE / "build/vtol_dynamics")
    diff = sub.add_parser(
        "compare", help="compare a model.csv with a SIL or HIL recording"
    )
    diff.add_argument("model", type=Path)
    diff.add_argument("recording", type=Path)
    for cmd in (run, diff):
        cmd.add_argument("--out", required=True, type=Path, help="new result directory")
    args = cli.parse_args()
    try:
        if args.out.exists():
            raise ValueError(
                f"{args.out} already exists; choose a new result directory"
            )
        args.out.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=args.out.parent) as work:
            result = Path(work) / "result"
            result.mkdir()
            if args.action == "run":
                if not 0 <= args.seed < 2**32:
                    raise ValueError("seed must be uint32")
                simulate(
                    args.path,
                    result,
                    args.seed,
                    args.interpolation,
                    args.executable.resolve(),
                    args.flat_pad,
                    args.initial_yaw_rad,
                )
            else:
                compare(args.model, args.recording, result)
            result.rename(args.out)
        print(args.out)
    except (OSError, ValueError, subprocess.CalledProcessError) as e:
        cli.exit(1, f"{cli.prog}: {e}\n")


if __name__ == "__main__":
    main()
