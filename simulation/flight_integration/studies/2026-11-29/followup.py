"""Second serial experiment block. Called after the primary flight lock is released."""

import argparse, fcntl, json, os, shutil, subprocess, sys, traceback
from pathlib import Path
from campaign import H, shuttle, route, save, repo, out, overlay


def prepare_followup():
    flight = overlay / "simulation/flight_integration"
    control = overlay / "controller/vtol_tests"

    def edit(p, old, new):
        text = p.read_text()
        assert text.count(old) == 1, (p, old)
        p.write_text(text.replace(old, new))

    edit(
        flight / "run_hil.py",
        "from study_route import PATHS",
        "from flight_hooks import velocity_feedforward, exercise_modes, alter_reference, fault_reference, clock_log\nfrom study_route import PATHS",
    )
    edit(
        flight / "run_hil.py",
        "            bridge.link.mav.set_position_target_local_ned_send(",
        """            if fault_reference(now): return
            target = alter_reference(now,self.target)
            ff = velocity_feedforward()
            bridge.link.mav.set_position_target_local_ned_send(""",
    )
    edit(
        flight / "run_hil.py",
        "2520 if down_speed else 2552,\n                *self.target,\n                0,\n                0,",
        "(2520 if down_speed else 2552) & (~24 if ff is not None else -1),\n                *target,\n                *(ff if ff is not None else (0,0)),",
    )
    edit(
        flight / "run_hil.py",
        "                    bridge.receive(message, now)",
        "                    exercise_modes(bridge,message,now,output)\n                    bridge.receive(message, now)",
    )
    edit(
        flight / "run_hil.py",
        "                scenario.tick(bridge, now, down_speed)",
        "                clock_log(bridge,now,output)\n                scenario.tick(bridge, now, down_speed)",
    )
    edit(
        flight / "run_hil.py",
        '"gazebo_d_m", "yaw_rad",',
        '"gazebo_d_m", "yaw_rad", "cycle",',
    )
    edit(
        flight / "run_hil.py",
        "*route.measured(observation), route_yaw(),",
        '*route.measured(observation), route_yaw(), getattr(route,"cycle",1),',
    )
    edit(
        control / "gazebo_closed_loop.py",
        "                result.update(verify_flight(OUTPUT, pump, command, topic, set_phase,\n                                            probe if probe_plane else None))",
        """                from study_operator import operate
                result.update(operate(OUTPUT,pump,command,topic,set_phase,probe if probe_plane else None,allocator,study,verify_flight))""",
    )
    shutil.copy2(
        Path(__file__).with_name("flight_hooks.py"), flight / "flight_hooks.py"
    )
    shutil.copy2(
        Path(__file__).with_name("study_operator.py"), control / "study_operator.py"
    )


def cases():
    # Each pair uses an untouched baseline and the candidate on a new sensor seed.
    paths = {
        "fast": [("forward", (2.4, 0, -0.3)), ("hold", (2.4, 0, -0.3)), ("reverse", H)],
        "mirror": [("south", (-2, 0, -0.3)), ("west", (-2, -2, -0.3)), ("return", H)],
        "vertical": [("hold", H), ("climb", (0, 0, -0.65)), ("descend", H)],
        "diagonal": [("diagonal", (-1.4, 1.4, -0.3)), ("return", H)],
    }
    for seed in (601, 709):
        for path, legs in paths.items():
            for cand in (False, True) if seed == 601 else (True, False):
                c = route(
                    f"ff-{path}-" + ("candidate" if cand else "base"),
                    legs,
                    feedforward=cand,
                    seed=seed,
                )
                c["speed"] = 0.4 if path in ("fast", "diagonal") else 0.16
                yield c
    yield route("same-session", [("hold", H)], cycles=2)
    yield route(
        "mode-phases",
        [("hold", H), ("climb", (0, 0, -0.65)), ("descend", H)],
        mode_probe=True,
    )
    yield shuttle("target-latency", target_delay=0.035)
    yield shuttle("IMU-latency", state_delay=0.025)
    yield shuttle("gps-rate", gps_divisor=2)
    yield shuttle("rtf-085", rtf=0.85)
    yield shuttle("rtf-105", rtf=1.05)
    yield shuttle("cpu-loaded", cpu_load=True)
    yield shuttle("horizon50", tuning={"cost_function": {"dt": 0.5}})
    yield route(
        "yaw-motion",
        [
            ("north", (0.7, 0, -0.3)),
            ("east", (0.7, 0.7, -0.3)),
            ("south", (0, 0.7, -0.3)),
            ("west", H),
        ],
        phase_yaw={"east": 90, "south": 180, "west": -90},
    )
    yield route(
        "hover-after-turn",
        [
            ("north", (0.5, 0, -0.45)),
            ("east", (0.5, 0.5, -0.45)),
            ("hold", (0.5, 0.5, -0.45)),
            ("return", H),
        ],
        holds={"hold": 15},
    )
    for phase in ("hover", "forward", "reverse", "touchdown"):
        for which in ("allocator", "target"):
            for duration in (0.16, 0.32):
                yield shuttle(
                    f"loss-{which}-{phase}-{int(duration * 1000)}",
                    fault={"which": which, "phase": phase, "duration": duration},
                )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("repo")
    parser.add_argument("out")
    parser.add_argument(
        "--guidance-only",
        action="store_true",
        help="Run just the sixteen held-out guidance flights.",
    )
    args = parser.parse_args()
    lock = (repo / "controller/build/gazebo-closed-loop/.run.lock").open("a")
    fcntl.flock(lock, fcntl.LOCK_EX)
    stage = out / "followup-ready"
    if not stage.exists():
        prepare_followup()
        stage.write_text("prepared\n")
    import importlib, gazebo_closed_loop

    run = importlib.reload(gazebo_closed_loop).run
    plan = list(cases())
    if args.guidance_only:
        plan = [c for c in plan if c["name"].startswith("ff-")]
    plan_name = "guidance-plan.json" if args.guidance_only else "followup-plan.json"
    save(out / plan_name, plan)
    (out / "flights").mkdir(exist_ok=True)
    for c in plan:
        c.setdefault("seed", 103)
        d = out / "flights" / (c["name"] + "-s" + str(c["seed"]))
        done = d / "outcome.json"
        if done.exists():
            continue
        d.mkdir(exist_ok=False)
        save(d / "case.json", c)
        os.environ["VTOL_STUDY_CASE"] = json.dumps(c)
        load = []
        try:
            if c.get("cpu_load"):
                for _ in range(3):
                    load.append(
                        subprocess.Popen(
                            [
                                sys.executable,
                                "-c",
                                "while True: sum(i*i for i in range(1024))",
                            ]
                        )
                    )
            r = run(
                Path.home() / ".local/share/vtol26/config/vehicle.json",
                "waypoints",
                d,
                path="study",
                seed=c["seed"],
                reference_step=0.5,
            )
        except Exception as e:
            r = {"passed": False, "error": repr(e), "traceback": traceback.format_exc()}
        finally:
            for p in load:
                p.terminate()
                p.wait()
        save(done, r)
        print(d.name, r.get("passed"), r.get("error"), flush=True)


if __name__ == "__main__":
    main()
