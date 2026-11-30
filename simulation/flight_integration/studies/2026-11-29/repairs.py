"""Final auditable retries for harness-invalid or host-pacing-aborted cases. The parent holds the flight lock."""

import json, os, traceback
from pathlib import Path
from passages import passage_counts
from campaign import out, overlay, run, save, route, H

p = overlay / "simulation/flight_integration/waypoint_route.py"
s = p.read_text()
key = "if elapsed > duration + 20:"
if key in s:
    p.write_text(
        s.replace(
            key,
            "if elapsed > duration + 20 + max(0., getattr(self,'hold_plan', {}).get(self.phase,4.) - 4.):",
        )
    )
p = overlay / "simulation/flight_integration/study_route.py"
s = p.read_text()
key = "        self.last_measure=None;self.measured_speed=None"
if key in s and "self.hold_plan" not in s:
    p.write_text(s.replace(key, key + "\n        self.hold_plan=case.get('holds',{})"))
elif "self.hold_plan" not in s:
    key = "        self.last_measure = None"
    assert key in s
    p.write_text(
        s.replace(key, key + '\n        self.hold_plan = case.get("holds", {})')
    )
flights = out / "flights"
plan = []
base = flights / "takeoff-0.3-s103"
c = json.loads((base / "case.json").read_text())
plan.append(dict(c, name="takeoff-0.3-hold20-corrected", repeat_of=base.name))
for f in sorted(flights.glob("*/outcome.json")):
    d = f.parent
    c = json.loads((d / "case.json").read_text())
    v = json.loads(f.read_text())
    log = d / "hil.log"
    if (
        not c.get("repeat_of")
        and c.get("flythrough")
        and passage_counts(c, d)["held_instead"]
    ):
        plan.append(dict(c, name=c["name"] + "-passage-repeat", repeat_of=d.name))
    if "BrokenPipeError" in str(v.get("error")) and not c["name"].endswith(
        "-transport-repeat"
    ):
        plan.append(dict(c, name=c["name"] + "-transport-repeat", repeat_of=d.name))
        continue
    if (
        v.get("passed")
        or not log.exists()
        or c.get("rtf")
        or c.get("cpu_load")
        or c.get("fault")
        or c.get("repeat_of")
        or not ("Gazebo is not keeping real time" in log.read_text(errors="replace"))
    ):
        continue
    if not (
        flights / (c["name"] + "-repeat-s" + str(c["seed"])) / "outcome.json"
    ).exists():
        plan.append(dict(c, name=c["name"] + "-clean-repeat", repeat_of=d.name))
for which in ("allocator", "target"):
    for ms in (160, 320):
        plan.append(
            dict(
                route(
                    f"loss-{which}-settled-hover-{ms}",
                    [("hold", H)],
                    holds={"hold": 6},
                    fault={"which": which, "phase": "hold", "duration": ms / 1000},
                ),
                seed=103,
            )
        )
from wind_onset import cases as wind_cases, install as install_wind

wind_trials = wind_cases(out)
if wind_trials:
    install_wind(out)
    plan.extend(wind_trials)
manifest = out / "repairs-plan.json"
previous = json.loads(manifest.read_text()) if manifest.is_file() else []
plan = list({(r["name"], r.get("seed", 103)): r for r in previous + plan}.values())
save(manifest, plan)
for c in plan:
    d = flights / (c["name"] + "-s" + str(c["seed"]))
    done = d / "outcome.json"
    if done.exists():
        continue
    d.mkdir(exist_ok=False)
    save(d / "case.json", c)
    os.environ["VTOL_STUDY_CASE"] = json.dumps(c)
    os.environ["VTOL_STUDY_AGE_INPUT"] = c.get("age_input", "")
    try:
        r = run(
            Path.home() / ".local/share/vtol26/config/vehicle.json",
            "waypoints",
            d,
            path="study",
            seed=c["seed"],
            reference_step=c.get("cadence", 0.5),
        )
    except Exception as exc:
        r = {"passed": False, "error": repr(exc), "traceback": traceback.format_exc()}
    save(done, r)
    print(d.name, r.get("passed"), r.get("error"), flush=True)
