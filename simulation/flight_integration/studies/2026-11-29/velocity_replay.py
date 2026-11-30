"""Replay the horizontal velocity that PX4 actually received during the held-out SIL comparisons."""

from bisect import bisect_right
from collections import defaultdict
import csv
import json
import math
from pathlib import Path
from statistics import median
import subprocess
import sys

from pyulog import ULog
from history import jl, rms, rows, vector, write


def analyze(repo, out):
    model = repo / "simulation/dynamics_model"
    sys.path.insert(0, str(model))
    from run import TARGET, compare, samples, table

    folder = out / "guidance-replay"
    folder.mkdir(exist_ok=True)
    results = []
    for status in sorted((out / "flights").glob("ff-*/outcome.json")):
        flight = status.parent
        if not json.loads(status.read_text()).get("passed"):
            continue
        trace = flight / "world/waypoint-trace.csv"
        raw = rows(trace)
        info = json.loads((flight / "world/waypoints.json").read_text())
        start = info["start_monotonic_s"]
        states = jl(flight / "state.jsonl")
        offset = median(r["wall_time"] - 0.001 * r["boot_ms"] for r in states)
        dataset = (
            ULog(
                str(next(flight.glob("rootfs-*/log/*/*.ulg"))), ["trajectory_setpoint"]
            )
            .get_dataset("trajectory_setpoint")
            .data
        )
        ulog_t = 1e-6 * dataset["timestamp"] + offset - start
        vx, vy = dataset["velocity[0]"], dataset["velocity[1]"]
        px, py = dataset["position[0]"], dataset["position[1]"]
        _, ref_t, ref = table(trace, TARGET, ("yaw_rad",))
        dest = folder / flight.name
        dest.mkdir(exist_ok=True)
        commands = dest / "inputs.csv"
        active = 0
        with commands.open("w") as f:
            writer = csv.writer(f)
            writer.writerow(["elapsed_s", "n", "e", "d", "vn", "ve", "vd", "yaw_rad"])
            for sample in samples(ref_t, ref, "hold"):
                t = sample[0]
                phase = raw[max(0, bisect_right(ref_t, t) - 1)]["phase"]
                idx = bisect_right(ulog_t, t) - 1
                vel = [0.0, 0.0]
                if (
                    idx >= 0
                    and t - ulog_t[idx] <= 0.5
                    and phase not in ("landing", "landed", "disarmed", "aborted")
                    and math.isfinite(px[idx])
                    and math.isfinite(py[idx])
                ):
                    vel = [
                        float(x) if math.isfinite(x) else 0.0
                        for x in (vx[idx], vy[idx])
                    ]
                active += bool(vel[0] or vel[1])
                writer.writerow((*sample[:4], *vel, *sample[6:]))
        stream = "\n".join(" ".join(row.values()) for row in rows(commands)) + "\n"
        native = dest / "model.csv"
        with native.open("w") as f:
            subprocess.run(
                [model / "build/vtol_dynamics", "26", "--flat-pad"],
                input=stream,
                stdout=f,
                text=True,
                check=True,
            )
        compare(native, trace, dest)
        values = defaultdict(list)
        for r in rows(dest / "aligned.csv"):
            if r["phase"] in ("landing", "landed", "disarmed", "aborted"):
                continue
            m, g, target = [vector(r, k) for k in ("model", "gazebo", "target")]
            errors = (math.dist(m, target), math.dist(g, target), math.dist(m, g))
            for key in (r["phase"], "all-route"):
                values[key].append(errors)
        for phase, triples in values.items():
            results.append(
                dict(
                    case=flight.name,
                    phase=phase,
                    n=len(triples),
                    nonzero_velocity_control_ticks=active,
                    model_tracking_rms_m=rms([r[0] for r in triples]),
                    sil_tracking_rms_m=rms([r[1] for r in triples]),
                    model_sil_rms_m=rms([r[2] for r in triples]),
                )
            )
    write(folder / "results.csv", results)
    print(
        f"{len({r['case'] for r in results})} completed SIL recordings replayed with observed PX4 velocity setpoints",
        flush=True,
    )


if __name__ == "__main__":
    analyze(*[Path(v).resolve() for v in sys.argv[1:3]])
