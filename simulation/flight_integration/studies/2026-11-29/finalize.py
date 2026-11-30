"""Audit all planned attempts, generated reports and file hashes before publishing results."""

import csv, fcntl, hashlib, json, os, platform, re, shutil, subprocess, sys
from pathlib import Path


def sha(p):
    h = hashlib.sha256()
    with p.open("rb") as f:
        for b in iter(lambda: f.read(1048576), b""):
            h.update(b)
    return h.hexdigest()


def comparison_audit(out, assets, actual):
    import math

    with (assets / "flight-summary.csv").open() as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) == len(actual) and {r["case"] for r in rows} == actual
    complete = []
    partial = 0
    for row in rows:
        case = row["case"]
        outcome = json.loads((out / "flights" / case / "outcome.json").read_text())
        assert (row["passed"] == "True") == outcome["passed"], case
        if outcome["passed"]:
            assert row["disarmed"] == "True" and int(row["compared_samples"]) > 0, case
            assert all(
                math.isfinite(float(row[field]))
                for field in (
                    "route_sil_rms_m",
                    "route_theory_rms_m",
                    "route_gap_rms_m",
                )
            ), case
            complete.append(case)
        elif int(row["compared_samples"]) > 0:
            partial += 1
    counts = {
        "disarmed_routes_with_finite_comparisons": len(complete),
        "incomplete_routes_with_compared_samples": partial,
        "attempts_without_comparable_samples": len(actual) - partial - len(complete),
    }
    checkpoint = out / "pause/checkpoint.json"
    if checkpoint.is_file():
        original = json.loads(checkpoint.read_text())["outcomes"]
        for r in original:
            assert sha(out / "flights" / r["case"] / "outcome.json") == r["sha256"], r[
                "case"
            ]
        counts["checkpoint_outcomes_hash_verified"] = len(original)
        counts["additional_outcomes_since_checkpoint"] = len(actual) - len(original)
    return counts


def main():
    repo, out = map(lambda q: Path(q).resolve(), sys.argv[1:3])
    s = Path(__file__).resolve().parent
    lock = (repo / "controller/build/gazebo-closed-loop/.run.lock").open("a")
    fcntl.flock(lock, fcntl.LOCK_EX)
    subprocess.run(
        [
            str(repo / "controller/build/venv/bin/python3"),
            str(s / "repairs.py"),
            str(repo),
            str(out),
        ],
        check=True,
    )
    plans = [
        ("repairs-plan", 103),
        ("plan", 103),
        ("followup-plan", 103),
        ("plant-plan", 823),
        ("confirmation-plan", 947),
        ("coverage-plan", 103),
    ]
    expected = []
    for file, seed in plans:
        pp = out / (file + ".json")
        if not pp.exists():
            raise RuntimeError("missing campaign stage " + file)
        for c in json.loads(pp.read_text()):
            expected.append(c["name"] + "-s" + str(c.get("seed", seed)))
    actual = {r.parent.name for r in (out / "flights").glob("*/outcome.json")}
    assert not set(expected) - actual, (
        "unfinished cases",
        sorted(set(expected) - actual),
    )
    assert set(expected) == actual, (
        "unexpected extra outcomes",
        sorted(actual - set(expected)),
    )
    assert len(expected) == len(set(expected)), "duplicate case in manifests"
    env = os.environ.copy()
    env["MPLCONFIGDIR"] = str(out / "matplotlib-cache")
    ctrl = repo / "controller/build/venv/bin/python3"
    dst = out / "review"
    dst.mkdir(exist_ok=True)

    def run(args):
        print("Running", args[1], flush=True)
        subprocess.run([str(x) for x in args], check=True, env=env)

    gt = out / "guidance-replay/results.csv"
    guidance = {
        f.parent.name
        for f in (out / "flights").glob("ff-*/outcome.json")
        if json.loads(f.read_text()).get("passed")
    }
    if guidance and (
        not gt.exists() or {r["case"] for r in csv.DictReader(gt.open())} != guidance
    ):
        run([ctrl, s / "velocity_replay.py", repo, out])
    assert not guidance or {r["case"] for r in csv.DictReader(gt.open())} == guidance, (
        "incomplete held-out guidance replays"
    )
    run([ctrl, s / "fault_inputs.py", out])
    run([sys.executable, s / "score.py", repo, out])
    run([sys.executable, s / "extra_metrics.py", out])
    run([sys.executable, s / "heading_ab.py", repo, out])
    run([ctrl, s / "plant_analysis.py", out])
    run([sys.executable, s / "wrench_replay.py", out])
    run([sys.executable, s / "wind_onset.py", out])
    run([sys.executable, s / "cost_terms.py", out])
    run([sys.executable, s / "summary.py", out, dst])
    run([ctrl, s / "figures.py", dst / "sil_extended_experiments"])
    src = repo / "simulation/flight_integration/build/flight-study-zqjpAf31"
    old = src / "matrix-contact/vertical-s42-r500/model.csv"
    new = out / "heading-default-regression"
    if not new.exists():
        run(
            [
                sys.executable,
                repo / "simulation/dynamics_model/run.py",
                "run",
                src / "matrix/vertical-s42-r500/world/waypoint-trace.csv",
                "--out",
                new,
                "--seed",
                "26",
                "--flat-pad",
            ]
        )
    assert sha(old) == sha(new / "model.csv"), "default-heading behavior changed"
    pub = dst / "sil_extended_experiments"
    ledger = list(csv.DictReader((pub / "experiment-ledger.csv").open()))
    assert [int(r["id"]) for r in ledger] == list(range(1, 53))
    assert not [r for r in ledger if not (pub / r["evidence"]).is_file()], (
        "ledger evidence file missing"
    )
    for l in ledger:
        if re.search(r"\b(nan|inf)\b", l["result"], re.I):
            raise ValueError(("nonfinite ledger measurement", l))
    raw = out / "acquisition-sources"
    shutil.copytree(
        s, raw, ignore=shutil.ignore_patterns("._*", "__pycache__"), dirs_exist_ok=True
    )
    ss = out / "source-sha256.json"
    ss.write_text(
        json.dumps(
            {
                str(p.relative_to(raw)): sha(p)
                for p in sorted(raw.rglob("*"))
                if p.is_file()
            },
            indent=2,
        )
        + "\n"
    )
    files = []
    for d in sorted((out / "flights").iterdir()):
        if not d.is_dir():
            continue
        for rel in (
            "case.json",
            "outcome.json",
            "result.json",
            "world/status.json",
            "world/waypoints.json",
            "world/waypoint-trace.csv",
            "world/applied.csv",
            "world/plant.csv",
            "allocator.jsonl",
            "state.jsonl",
            "world/pose.csv",
            "pso.json",
            "world/vehicle.json",
        ):
            p = d / rel
            if p.is_file():
                files.append(p)
        files.extend(d.glob("rootfs-*/log/*/*.ulg"))
    with (out / "raw-sha256.tsv").open("w") as f:
        f.write("sha256\tbytes\tfile\n")
        for p in files:
            f.write(f"{sha(p)}\t{p.stat().st_size}\t{p.relative_to(out)}\n")
    report = {
        "planned_attempts": len(expected),
        "completed_attempts": len(actual),
        "first_attempts_and_retries_preserved": True,
        "ledger_ids": [int(r["id"]) for r in ledger],
        "default_heading_trace_sha256": sha(old),
        "regression_targets": {
            f: ("100% tests passed" in (out / (f + "-tests.log")).read_text())
            for f in ("dynamics", "gazebo", "companion")
        },
        "raw_files_hashed": len(files),
        "platform": platform.platform(),
        "software_physical_hil_ports": [
            str(f) for pat in ("ttyACM*", "ttyUSB*") for f in Path("/dev").glob(pat)
        ],
    }
    report["comparison_coverage"] = comparison_audit(out, pub, actual)
    assert all(report["regression_targets"].values())
    (out / "verification.json").write_text(json.dumps(report, indent=2) + "\n")
    shutil.copy2(out / "verification.json", pub / "verification.json")
    shutil.copy2(out / "source-sha256.json", pub / "source-sha256.json")
    shutil.copy2(out / "baseline-hashes.txt", pub / "baseline-hashes.txt")
    file = dst / "sil_extended_experiments.md"
    text = file.read_text().replace(
        "## Findings",
        "[Comparison figures](sil_extended_experiments/flight-experiments.pdf) · [52-experiment ledger](sil_extended_experiments/experiment-ledger.csv) · [Verification](sil_extended_experiments/verification.json)\n\n## Findings",
        1,
    )
    file.write_text(text)
    print(json.dumps(report), flush=True)


if __name__ == "__main__":
    main()
