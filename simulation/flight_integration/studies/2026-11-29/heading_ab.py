import json, math, subprocess, sys
from pathlib import Path
from history import write, rows, rms, vector

repo, out = [Path(x).resolve() for x in sys.argv[1:3]]
rows_out = []
dest = out / "heading-ab"
dest.mkdir(exist_ok=True)
for fin in sorted((out / "flights").glob("*/outcome.json")):
    d = fin.parent
    c = json.loads((d / "case.json").read_text())
    heading = c.get("heading", 0)
    if not heading or not json.loads(fin.read_text()).get("passed"):
        continue
    for launch in (0, heading):
        q = dest / (d.name + "-yaw" + str(launch))
        if not q.exists():
            subprocess.run(
                [
                    sys.executable,
                    repo / "simulation/dynamics_model/run.py",
                    "run",
                    d / "world/waypoint-trace.csv",
                    "--initial-yaw-rad",
                    str(math.radians(launch)),
                    "--flat-pad",
                    "--out",
                    q,
                ],
                check=True,
                stdout=subprocess.DEVNULL,
            )
        x = rows(q / "aligned.csv")
        x = [
            r
            for r in x
            if r["phase"] not in ("landed", "landing", "disarmed", "aborted")
        ]
        rows_out.append(
            dict(
                case=d.name,
                actual_heading=heading,
                model_heading=launch,
                n=len(x),
                model_to_gazebo_rms_m=rms(
                    [math.dist(vector(r, "model"), vector(r, "gazebo")) for r in x]
                ),
            )
        )
write(out / "initial-heading.csv", rows_out)
