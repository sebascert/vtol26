"""Supplemental desktop-only fault/rearm observations; preserve standard arming and landing checks."""

import json, os, signal, shutil, time, threading
from gazebo_sensors import scalar, vector


def operate(out, pump, command, topic, set_phase, probe, allocator, case, verify):
    status = out / "world/waypoints.json"
    fault = case.get("fault")
    started = None
    resumed = None
    paused = False
    phase_start = None
    phase = None
    record = []

    timer = None

    def resume():
        nonlocal paused, resumed
        if paused:
            os.killpg(allocator.pid, signal.SIGCONT)
            resumed = time.monotonic()
            paused = False

    def follow(seconds):
        nonlocal phase, phase_start, started, paused, timer
        pump(seconds)
        if not fault or not status.exists():
            return
        state = json.loads(status.read_text())
        now = time.monotonic()
        new = state["phase"]
        if phase != new:
            phase = new
            phase_start = now
        if started is None and phase == fault["phase"] and now - phase_start >= 0.50:
            started = now
            if fault["which"] == "allocator":
                os.killpg(allocator.pid, signal.SIGSTOP)
                paused = True
                # Reading a PX4 shell topic can block longer than the short interruption.
                timer = threading.Timer(fault["duration"], resume)
                timer.start()
        if started and fault["which"] == "allocator":
            (out / "allocator-interruption.json").write_text(
                json.dumps(
                    {
                        "start_monotonic_s": started,
                        "resume_monotonic_s": resumed,
                        "actual_pause_s": (resumed - started)
                        if resumed is not None
                        else None,
                    }
                )
            )
        if started and len(record) < 8 and now - started >= len(record) * 0.15:
            text = topic("pso_actuator_outputs")
            record.append(
                {
                    "elapsed": now - started,
                    "active": "active: True" in text,
                    "reason": scalar(text, "reason"),
                    "controls": vector(text, "controls"),
                    "phase": phase,
                }
            )
            (out / "fault-observations.json").write_text(json.dumps(record, indent=2))

    try:
        cycles = []
        for i in range(case.get("cycles", 1)):
            if i:
                end = time.monotonic() + 10
                while (
                    json.loads(status.read_text())["phase"] != "on pad"
                    and time.monotonic() < end
                ):
                    pump(0.05)
            try:
                r = verify(out, follow, command, topic, set_phase, probe)
            except (RuntimeError, AssertionError, TimeoutError):
                if fault and started:
                    if timer:
                        timer.join()
                    for _ in range(20):
                        follow(0.10)
                    landed = "landed: True" in [
                        s.strip() for s in topic("vehicle_land_detected").splitlines()
                    ]
                    if landed and scalar(topic("vehicle_status"), "arming_state") == 2:
                        command("commander disarm")
                        pump(0.5)
                    (out / "fault-final.json").write_text(
                        json.dumps(
                            dict(
                                landed=landed,
                                arming_state=scalar(
                                    topic("vehicle_status"), "arming_state"
                                ),
                                reason=scalar(topic("pso_actuator_outputs"), "reason"),
                            )
                        )
                    )
                raise
            cycles.append(r)
            if case.get("cycles", 1) > 1:
                shutil.copyfile(status, out / f"cycle-{i + 1}.json")
        r = dict(cycles[-1])
        r["completed_cycles"] = len(cycles)
        return r
    finally:
        if timer:
            timer.cancel()
            timer.join()
        resume()
