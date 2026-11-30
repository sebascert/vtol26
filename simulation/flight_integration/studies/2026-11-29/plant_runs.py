import fcntl, json, os, traceback
from campaign import out, repo, save, shuttle, run
from plant_capture import install

if __name__ == "__main__":
    lock = (repo / "controller/build/gazebo-closed-loop/.run.lock").open("a")
    fcntl.flock(lock, fcntl.LOCK_EX)
    if not (out / "capture-ready").exists():
        install(repo, out)
        (out / "capture-ready").touch()
    plan = []
    for n in (2.4, -2.4):
        for name, wind in [
            ("still", {}),
            ("head", {"wind_n": -2}),
            ("tail", {"wind_n": 2}),
            ("cross", {"wind_e": 2}),
            ("gust", {"gust_e": 2}),
        ]:
            plan.append(
                shuttle(
                    f"plant-{name}-" + ("north" if n > 0 else "south"),
                    n,
                    capture_plant=True,
                    **wind,
                )
            )
    save(out / "plant-plan.json", plan)
    for c in plan:
        c["seed"] = 823
        d = out / "flights" / (c["name"] + "-s823")
        done = d / "outcome.json"
        if done.exists():
            continue
        d.mkdir(exist_ok=False)
        save(d / "case.json", c)
        os.environ["VTOL_STUDY_CASE"] = json.dumps(c)
        try:
            r = run(
                __import__("pathlib").Path.home()
                / ".local/share/vtol26/config/vehicle.json",
                "waypoints",
                d,
                path="study",
                seed=c["seed"],
            )
        except Exception as e:
            r = {"passed": False, "error": repr(e), "traceback": traceback.format_exc()}
        save(done, r)
        print(d.name, r.get("passed"), r.get("error"), flush=True)
