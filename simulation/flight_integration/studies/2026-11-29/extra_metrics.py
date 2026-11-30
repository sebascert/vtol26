"""Duration, heading, servo travel and thrust-command proxies per airborne flight."""

import json, math, sys
from pathlib import Path
from history import rows, write, rms, percentile, nearest
from replay import mul, angles

p = Path(sys.argv[1])
summ = []
byphase = []
for fin in sorted((p / "flights").glob("*/outcome.json")):
    d = fin.parent
    wd = d / "world"
    case = json.loads((d / "case.json").read_text())
    passed = json.loads(fin.read_text()).get("passed", False)
    if not (wd / "applied.csv").exists() or not (wd / "waypoints.json").exists():
        continue
    a = [
        r
        for r in rows(wd / "applied.csv")
        if r["armed"] == "1"
        and r["phase"] not in ("waiting", "on pad", "aborted", "landed", "disarmed")
    ]
    route = rows(wd / "waypoint-trace.csv")
    pose = rows(wd / "pose.csv")
    status = json.loads((wd / "waypoints.json").read_text())
    t0 = status.get("start_monotonic_s")
    if len(a) < 2 or not route or not t0:
        continue
    ts = [float(r["host_s"]) for r in a]
    controls = [[float(r["u" + str(i)]) for i in range(9)] for r in a]
    travel = [
        sum(abs(x - y) for x, y in zip(b, c)) for b, c in zip(controls, controls[1:])
    ]
    imp = [
        2000 * (sum(x[:3]) + sum(y[:3])) * 0.5 * (tb - ta)
        for ta, tb, x, y in zip(ts, ts[1:], controls, controls[1:])
    ]
    summ.append(
        dict(
            case=d.name,
            passed=passed,
            span_s=ts[-1] - ts[0],
            collective_command_seconds=sum(imp),
            normalized_channel_travel=sum(travel),
            motor_peak=max(max(u[:3]) for u in controls),
        )
    )
    if case.get("cycles", 1) > 1:
        continue
    times = [float(x["monotonic_s"]) for x in pose]
    side = 2**-0.5
    origin = pose[nearest(times, t0)]
    old = None
    hold = []
    for row in route:
        t = t0 + float(row["elapsed_s"])
        r = pose[nearest(times, t)]
        v = angles(
            mul(
                mul([0, side, side, 0], [float(r["q" + k]) for k in "wxyz"]),
                [0, 1, 0, 0],
            )
        )
        goal = float(row.get("yaw_rad", 0))
        phase = row["phase"]
        err = math.degrees(math.remainder(v[2] - goal, 2 * math.pi))
        pos = [float(row["gazebo_" + k + "_m"]) for k in "ned"]
        ref = [float(row["target_" + k + "_m"]) for k in "ned"]
        hold.append(
            (
                phase,
                t,
                err,
                math.degrees(v[0]),
                math.degrees(v[1]),
                math.dist(pos, ref),
                pos[2],
            )
        )
    for ph in dict.fromkeys(x[0] for x in hold):
        rr = [x for x in hold if x[0] == ph]
        v = rr[-1]
        byphase.append(
            dict(
                case=d.name,
                phase=ph,
                samples=len(rr),
                duration_s=v[1] - rr[0][1],
                yaw_rms_deg=rms([x[2] for x in rr]),
                yaw_final_deg=v[2],
                roll_abs_p95_deg=percentile([abs(x[3]) for x in rr], 0.95),
                pitch_abs_p95_deg=percentile([abs(x[4]) for x in rr], 0.95),
                tracking_rms_m=rms([x[5] for x in rr]),
                vertical_excursion_m=max(x[6] for x in rr) - min(x[6] for x in rr),
            )
        )
write(p / "actuation-proxies.csv", summ)
write(p / "attitude-phases.csv", byphase)
