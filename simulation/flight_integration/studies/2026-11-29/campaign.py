"""Run each fresh PX4/Gazebo case under the existing desktop flight lock."""

import fcntl, json, math, os, sys, traceback
from pathlib import Path

repo, out = map(lambda x: Path(x).resolve(), sys.argv[1:3])
overlay = out / "overlay"
sys.path.insert(0, str(overlay / "controller/vtol_tests"))
from gazebo_closed_loop import run

H = (0, 0, -0.3)
P = (0, 0, 0)


def route(name, points, **options):
    legs = [("hover", H), *points, ("touchdown", P)]
    return dict(name=name, legs=legs, speed=0.4, **options)


def shuttle(name, n=2.4, e=0, **kw):
    p = (n, e, -0.3)
    return route(name, [("forward", p), ("hold", p), ("reverse", H)], **kw)


def cases():
    for seed in (103, 307, 509):
        for n, heading in ((2.4, 0), (-2.4, 180), (2.4, 180), (-2.4, 0)):
            yield shuttle(
                f"{'north' if n > 0 else 'south'}-h{heading}",
                n,
                heading=heading,
                seed=seed,
            )
    for e in (2.4, -2.4):
        for h in (0, 90, 270):
            yield shuttle(f"{'east' if e > 0 else 'west'}-h{h}", 0, e, heading=h)
    for label, kw in [
        ("hold-zero", dict(holds={"hold": 0}, flythrough=["forward"])),
        ("hold-settled", dict(settled=True)),
        ("speed20", dict(leg_speeds={"forward": 0.2, "reverse": 0.2})),
        ("speed30", dict(leg_speeds={"forward": 0.3, "reverse": 0.3})),
        ("smooth", dict(shape="smooth", shaped_legs=["forward", "reverse"])),
        ("step", dict(shape="step", shaped_legs=["forward", "reverse"])),
        (
            "smooth100",
            dict(shape="smooth", shaped_legs=["forward", "reverse"], cadence=0.1),
        ),
        ("fast100", dict(cadence=0.1)),
    ]:
        yield shuttle(label, **kw)
    for l in (1.2, 3.6):
        yield shuttle(f"length{l}", l)
    for height, speed, hold in ((0.15, 0.1, 1), (0.3, 0.4, 20), (0.65, 0.2, 12)):
        elev = (0, 0, -height)
        yield dict(
            name=f"takeoff-{height}",
            speed=speed,
            legs=[("hover", elev), ("hold", elev), ("touchdown", P)],
            holds={"hold": hold},
        )
    yield route(
        "stairs",
        [
            ("up", (0, 0, -0.55)),
            ("down", (0, 0, -0.4)),
            ("upwest", (0, -0.6, -0.7)),
            ("downnorth", (0.65, -0.6, -0.3)),
            ("return", H),
        ],
    )
    for kind in ("square", "circle", "eight"):
        for sign in (1, -1):
            pts = (
                [(1, 0), (1, 1), (0, 1), (0, 0)]
                if kind == "square"
                else [
                    (
                        math.sin(2 * math.pi * i / 8),
                        1 - math.cos(2 * math.pi * i / 8)
                        if kind == "circle"
                        else 0.65 * math.sin(4 * math.pi * i / 8),
                    )
                    for i in range(1, 9)
                ]
            )
            legs = [
                (f"leg{i}", (round(n, 6), round(sign * e, 6), -0.3))
                for i, (n, e) in enumerate(pts)
            ]
            for mode in ["stop", "fly"] if kind == "square" else ["fly"]:
                yield route(
                    f"{kind}-{sign}-{mode}",
                    legs,
                    flythrough=[k for k, p in legs[:-1]] if mode == "fly" else [],
                )
    yield route(
        "yaw-wrap",
        [("turn", H), ("wrap", H), ("forward", (0.8, 0, -0.3)), ("reverse", H)],
        heading=175,
        phase_yaw={"turn": 179, "wrap": -179, "forward": -160},
        holds={"turn": 3, "wrap": 3},
    )
    yield route(
        "interrupted-landing",
        [("approach", (0, 0, -0.09)), ("recover", H), ("return", H)],
    )
    yield route(
        "landing-braking",
        [("forward", (0.65, 0, -0.3)), ("reverse", H)],
        flythrough=["reverse"],
    )
    for label, kw in [
        ("mag-noise", dict(mag_scale=3)),
        ("mag-bias", dict(mag_bias=0.000005)),
        ("gps-gap", dict(gps_gap=2)),
        ("link20", dict(link_delay=0.02)),
        ("jitter20", dict(link_jitter=0.02)),
        ("apply20", dict(actuator_delay=0.02)),
        ("stale120", dict(link_delay=0.12)),
        ("dupes", dict(duplicate_every=20)),
        ("drops", dict(drop_every=5)),
        ("reorder", dict(link_delay=0.02, reorder_every=10)),
        ("motor-bias", dict(motor_bias=0.015)),
        ("tilt-slew", dict(tilt_rate=0.6)),
        ("stuck-surface", dict(surface_stuck=True)),
        ("physics-half", dict(physics_step=0.0005)),
        ("horizon20", dict(tuning={"cost_function": {"dt": 0.20}})),
        ("horizon30", dict(tuning={"cost_function": {"dt": 0.30}})),
    ]:
        yield shuttle(label, **kw)


def save(p, data):
    tmp = p.with_suffix(".tmp")
    tmp.write_text(json.dumps(data, indent=2) + "\n")
    tmp.replace(p)


if __name__ == "__main__":
    lock = (repo / "controller/build/gazebo-closed-loop/.run.lock").open("a")
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    target = Path.home() / ".local/share/vtol26/config/vehicle.json"
    flights = out / "flights"
    flights.mkdir(exist_ok=True)
    plan = list(cases())
    save(out / "plan.json", plan)
    for c in plan:
        c = (
            dict(seed=103, **{k: v for k, v in c.items() if k != "seed"})
            if "seed" not in c
            else c
        )
        d = flights / (c["name"] + "-s" + str(c["seed"]))
        done = d / "outcome.json"
        if done.exists():
            continue
        d.mkdir(exist_ok=False)
        save(d / "case.json", c)
        os.environ["VTOL_STUDY_CASE"] = json.dumps(c)
        try:
            r = run(
                target,
                "waypoints",
                d,
                path="study",
                seed=c["seed"],
                reference_step=c.get("cadence", 0.5),
            )
        except Exception as ex:
            r = {
                "passed": False,
                "error": repr(ex),
                "traceback": traceback.format_exc(),
            }
        save(done, r)
        print(d.name, r.get("passed"), r.get("error"), flush=True)
