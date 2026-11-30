"""Measure when measured allocator states traverse the reverse-incidence branch in the directional experiment."""

import bisect, json, math, sys, statistics as st
from collections import defaultdict
from pathlib import Path
from history import jl, rows, write
from cost_terms import body

out = Path(sys.argv[1])
results = []
for f in sorted((out / "flights").glob("*/outcome.json")):
    d = f.parent
    case = json.loads((d / "case.json").read_text())
    if not d.name.startswith(("north-h", "south-h")) or not json.loads(
        f.read_text()
    ).get("passed"):
        continue
    r = rows(d / "world/waypoint-trace.csv")
    start = json.loads((d / "world/waypoints.json").read_text())["start_monotonic_s"]
    t = [float(x["elapsed_s"]) + start for x in r]
    groups = defaultdict(list)
    for a in jl(d / "allocator.jsonl"):
        tm = a["host_s"]
        i = bisect.bisect_right(t, tm) - 1
        if i < 0 or tm > t[-1]:
            continue
        phase = r[i]["phase"]
        v = body(a["velocity"], a["rpy"])
        alpha = math.degrees(math.atan2(v[2], v[0]))
        groups[phase].append((v[0], math.hypot(*v), alpha))
    for k, vs in groups.items():
        results.append(
            dict(
                case=d.name,
                phase=k,
                samples=len(vs),
                rearward_body_flow_fraction=st.mean(x[0] < 0 for x in vs),
                abs_incidence_over_150deg=st.mean(abs(x[2]) > 150 for x in vs),
                median_airspeed_m_s=st.median(x[1] for x in vs),
                max_airspeed_m_s=max(x[1] for x in vs),
                crossings_over_300deg=sum(
                    abs(x[2] - y[2]) > 300 for x, y in zip(vs, vs[1:])
                ),
            )
        )
write(out / "airflow-exposure.csv", results)
