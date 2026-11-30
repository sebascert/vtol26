"""Snapshot the tested model and desktop instrumentation alongside the underlying project Git revisions."""

import hashlib
import json
import shutil
import subprocess


def snapshot(out):
    repo = next(
        p
        for p in out.parents
        if (p / "simulation/dynamics_model/src/main.cpp").is_file()
    )
    dest = out / "runtime-sources"
    dest.mkdir(exist_ok=True)

    def copy(base, label, patterns):
        for pat in patterns:
            for source in sorted(base.glob(pat)):
                if not source.is_file() or any(
                    k in source.parts for k in ("__pycache__", ".git")
                ):
                    continue
                file = dest / label / source.relative_to(base)
                file.parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(source, file)

    copy(
        repo,
        "project",
        [
            "config/vehicle.json",
            "simulation/dynamics_model/CMakeLists.txt",
            "simulation/dynamics_model/*.py",
            "simulation/dynamics_model/README.md",
            "simulation/dynamics_model/data/*",
            "simulation/dynamics_model/src/**/*",
            "simulation/dynamics_model/tests/*",
            "simulation/flight_integration/src/vtol_plant.cc",
            "simulation/flight_integration/worlds/pvtol.sdf",
            "simulation/flight_integration/models/stallion_vtol/model.sdf",
            "controller/ROMFS/px4fmu_common/init.d*/**/22001*",
        ],
    )
    copy(
        out / "overlay",
        "desktop-overlay",
        [
            "companion/allocator/CMakeLists.txt",
            "companion/allocator/src/**/*",
            "controller/vtol_tests/*.py",
            "simulation/flight_integration/*.py",
        ],
    )
    for name in ("capture-source", "wind-onset-source"):
        copy(out / name, name, ["CMakeLists.txt", "src/vtol_plant.cc"])
    revisions = {}
    for name, work in [("vtol26", repo), ("controller", repo / "controller")]:
        revisions[name] = subprocess.check_output(
            ["git", "-C", str(work), "rev-parse", "HEAD"], text=True
        ).strip()
    files = {
        str(f.relative_to(dest)): hashlib.sha256(f.read_bytes()).hexdigest()
        for f in sorted(dest.rglob("*"))
        if f.is_file() and f.name != "manifest.json"
    }
    info = {
        "revision_note": "Git IDs identify the base checkouts. The snapshot includes working-tree source used by the study. The final desktop overlay includes the later case-selectable instrumentation. Use the acquisition scripts for the earlier stage builds.",
        "git_head": revisions,
        "sha256": files,
    }
    (dest / "manifest.json").write_text(json.dumps(info, indent=2) + "\n")
    return dest


def replay_inputs(out, assets):
    """Verify the reference, vehicle, heading, tuning and executable for each nominal replay."""
    import math
    from pathlib import Path

    repo = next(
        p
        for p in out.parents
        if (p / "simulation/dynamics_model/src/main.cpp").is_file()
    )

    def digest(path):
        return hashlib.sha256(path.read_bytes()).hexdigest()

    executable = digest(repo / "simulation/dynamics_model/build/vtol_dynamics")
    checked = []
    for file in sorted((out / "comparisons").glob("*/run.json")):
        run = json.loads(file.read_text())
        name = file.parent.name.rsplit("-c", 1)[0]
        directory = out / "flights" / name
        case = json.loads((directory / "case.json").read_text())
        assert digest(directory / "world/vehicle.json") == run["vehicle_sha256"], name
        assert digest(file.with_name("tuning.json")) == run["tuning_sha256"], name
        assert digest(Path(run["path"])) == run["path_sha256"], name
        assert executable == run["executable_sha256"] and run["seed"] == 26, name
        assert math.isclose(
            run["initial_yaw_rad"], math.radians(case.get("heading", 0)), abs_tol=1e-12
        ), name
        checked.append(file.parent.name)
    initial = (out / "baseline-hashes.txt").read_text().splitlines()
    hashes = {}
    for line in initial:
        prior, path = line.split(maxsplit=1)
        hashes[(repo / path).name] = {
            "baseline": prior,
            "at_review": digest(repo / path),
        }
    report = {
        "verified_nominal_replays": len(checked),
        "replay_directories": checked,
        "baseline_and_final_hashes": hashes,
    }
    (assets / "replay-inputs.json").write_text(json.dumps(report, indent=2) + "\n")
