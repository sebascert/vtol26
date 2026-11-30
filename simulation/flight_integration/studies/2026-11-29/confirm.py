"""Retry environmental aborts once and close single-factor coverage gaps using fresh runs and immutable first attempts."""

import fcntl, json, os, traceback
from pathlib import Path
from campaign import out, repo, save, run, shuttle, H, P


def main():
    lock = (repo / "controller/build/gazebo-closed-loop/.run.lock").open("a")
    fcntl.flock(lock, fcntl.LOCK_EX)
    plan = []
    for f in sorted((out / "flights").glob("*/outcome.json")):
        v = json.loads(f.read_text())
        src = f.parent
        log = src / "hil.log"
        c = json.loads((src / "case.json").read_text())
        if (
            not v.get("passed")
            and log.exists()
            and "Gazebo is not keeping real time" in log.read_text(errors="replace")
            and not c.get("rtf")
            and not c.get("cpu_load")
        ):
            plan.append(dict(c, name=c["name"] + "-repeat", repeat_of=src.name))
    plan += [
        dict(
            name="gentle-takeoff-only",
            speed=0.4,
            legs=[("hover", H), ("hold", H), ("touchdown", P)],
            leg_speeds={"hover": 0.15},
            holds={"hold": 4},
        ),
        dict(
            name="fast-takeoff-only",
            speed=0.4,
            legs=[("hover", H), ("hold", H), ("touchdown", P)],
            holds={"hold": 4},
        ),
    ]
    for speed in (0.05, 0.16):
        plan.append(
            shuttle("landing-speed" + str(speed), leg_speeds={"touchdown": speed})
        )
    for speed in (0.2, 0.3, 0.4):
        plan.append(
            shuttle(
                "energy-proxy-" + str(speed),
                leg_speeds={"forward": speed, "reverse": speed},
            )
        )
    plan.append(shuttle("bench-gap-surrogate", link_delay=0.086))
    save(out / "confirmation-plan.json", plan)
    for c in plan:
        c.setdefault("seed", 947)
        d = out / "flights" / (c["name"] + "-s" + str(c["seed"]))
        done = d / "outcome.json"
        if done.exists():
            continue
        d.mkdir(exist_ok=False)
        save(d / "case.json", c)
        os.environ["VTOL_STUDY_CASE"] = json.dumps(c)
        try:
            r = run(
                Path.home() / ".local/share/vtol26/config/vehicle.json",
                "waypoints",
                d,
                path="study",
                seed=c["seed"],
                reference_step=c.get("cadence", 0.5),
            )
        except Exception as e:
            r = {"passed": False, "error": repr(e), "traceback": traceback.format_exc()}
        save(done, r)
        print(d.name, r.get("passed"), r.get("error"), flush=True)


if __name__ == "__main__":
    main()
