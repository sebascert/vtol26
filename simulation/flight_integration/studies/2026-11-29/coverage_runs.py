"""Single-factor comparisons for reference shape, heading, continuous curves and allocator input timing."""

import fcntl, math, os, subprocess, json, traceback
from pathlib import Path
from campaign import H, repo, out, overlay, route, shuttle, run, save


def prepare():
    overlay / "simulation/flight_integration"
    src = overlay / "companion/allocator/src/main.cpp"
    p = src.read_text()
    a = "        const auto inputs = state;"
    assert p.count(a) == 1
    p = p.replace(
        "#include <thread>", "#include <thread>\n#include <cstdlib>\n#include <deque>"
    )
    p = p.replace(
        "    bool was_ready = false;",
        """    bool was_ready = false;
    const char *mode = std::getenv("VTOL_STUDY_AGE_INPUT");
    const std::string age_mode = mode ? mode : "";
    std::deque<std::pair<DroneState::Clock::time_point, DroneState>> history;
    size_t tick = 0;""",
    )
    p = p.replace(
        a,
        """        auto inputs = state;
        if (!age_mode.empty()) {
          ++tick;
          history.emplace_back(now, state);
          while (history.size() > 1 && now - history[1].first >= std::chrono::milliseconds(100)) history.pop_front();
          const auto lag = std::chrono::milliseconds(age_mode.find("jitter")!=std::string::npos ? (tick%2 ? 0 : 60) : 30);
          auto i=history.rbegin();
          while(std::next(i)!=history.rend() && now-i->first<lag) ++i;
          const auto &old=i->second;
          if(age_mode.find("state")==0) {
            const auto target=inputs; inputs=old;
            inputs.target=target.target; inputs.position_target_received=target.position_target_received;
            inputs.attitude_target_received=target.attitude_target_received;inputs.position_target_boot_ms=target.position_target_boot_ms;inputs.attitude_target_boot_ms=target.attitude_target_boot_ms;
          } else { inputs.target=old.target;inputs.position_target_received=old.position_target_received;
            inputs.attitude_target_received=old.attitude_target_received;inputs.position_target_boot_ms=old.position_target_boot_ms;inputs.attitude_target_boot_ms=old.attitude_target_boot_ms; }
        }""",
    )
    src.write_text(p)
    subprocess.run(
        [
            "cmake",
            "--build",
            overlay / "companion/allocator/build",
            "--target",
            "vtol_allocator",
            "--parallel",
            "2",
        ],
        check=True,
    )


def cases():
    for h in (90, 270):
        yield shuttle("axis-north-h" + str(h), heading=h)
    yield shuttle("axis-east-h180", 0, 2.4, heading=180)
    for shape in ("step", "linear", "smooth"):
        yield shuttle(
            "timed-" + shape,
            shape=shape,
            timed_shape=True,
            shaped_legs=["forward", "reverse"],
        )
    for curve in ("circle", "eight"):
        for sign in (-1, 1):
            for mode in ("stop", "fly"):
                pts = []
                for i in range(1, 9):
                    angle = 2 * math.pi * i / 8
                    e = (
                        1 - math.cos(angle)
                        if curve == "circle"
                        else 0.65 * math.sin(2 * angle)
                    )
                    pts.append(
                        (
                            f"arc{i}",
                            (round(math.sin(angle), 8), round(sign * e, 8), -0.3),
                        )
                    )
                yield route(
                    f"continuous-{curve}-{sign}-{mode}",
                    pts,
                    curve=curve,
                    sign=sign,
                    flythrough=[k for k, p in pts[:-1]] if mode == "fly" else [],
                    cadence=0.1,
                )
    for mode in ("state", "state-jitter", "target", "target-jitter"):
        yield shuttle("allocator-age-" + mode, age_input=mode)
    yield route("cold-cycle-control", [("hold", H)])


def main():
    lock = (repo / "controller/build/gazebo-closed-loop/.run.lock").open("a")
    fcntl.flock(lock, fcntl.LOCK_EX)
    flag = out / "coverage-ready"
    if not flag.exists():
        prepare()
        flag.touch()
    plan = list(cases())
    save(out / "coverage-plan.json", plan)
    for c in plan:
        c.setdefault("seed", 103)
        d = out / "flights" / (c["name"] + "-s" + str(c["seed"]))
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
        except Exception as e:
            r = {"passed": False, "error": repr(e), "traceback": traceback.format_exc()}
        save(done, r)
        print(d.name, r.get("passed"), r.get("error"), flush=True)


if __name__ == "__main__":
    main()
