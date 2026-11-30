"""Test one periodic continuation of the synthetic low-incidence lift law, confined to a research executable."""

import bisect, math, subprocess, sys
from pathlib import Path
from history import rows, write, vector, rms
from replay import genline, probe

repo, out = map(lambda x: Path(x).resolve(), sys.argv[1:3])
m = repo / "simulation/dynamics_model"
sys.path.insert(0, str(m))
from run import table, samples, TARGET

stage = out / "reverse-flow"
stage.mkdir(exist_ok=True)
src = (m / "src/pso/vehicle_model.cpp").read_text()
a = "    const double V ="
assert src.count(a) == 1
src = src.replace(
    a, "    const double incidence = std::sin(alpha) * std::cos(alpha);\n" + a
)
for origin in ("cl_alpha_ala * alpha", "alpha + gamma_I", "alpha + gamma_D"):
    assert src.count(origin) == 1
    src = src.replace(
        origin,
        origin.replace("alpha +", "incidence +")
        if " + " in origin
        else "cl_alpha_ala * incidence",
    )
cpp = stage / "vehicle_model.cpp"
cpp.write_text(src)
exe = stage / "probe"
subprocess.run(
    [
        "c++",
        "-O2",
        "-std=c++17",
        "-I" + str(m / "src"),
        "-I" + str(m / "src/pso"),
        "-I" + str(m / "build"),
        Path(__file__).with_name("probe.cpp"),
        cpp,
        m / "build/libdynamics.a",
        "-o",
        exe,
    ],
    check=True,
)
outputs = []
wr = []
for name, binary in [("nominal", out / "probe"), ("periodic-sensitivity", exe)]:
    for vx in (-0.4, 0.4):
        for vz in (-0.000001, 0.000001):
            w = probe(binary, "wrench", [genline([vx, 0, vz], [0] * 9)])[0]
            wr.append(
                dict(hypothesis=name, vx_m_s=vx, vz_m_s=vz, fz_N=w[3], my_Nm=w[5])
            )
    for case in [
        "forward-brake-s42-r500",
        "forward-brake-s87-r500",
        "mirror-s87-r500",
        "vertical-s42-r500",
    ]:
        track = (
            repo
            / "simulation/flight_integration/build/flight-study-zqjpAf31/matrix"
            / case
            / "world/waypoint-trace.csv"
        )
        _, ts, ref = table(track, TARGET, ("yaw_rad",))
        data = rows(track)
        payload = "".join(genline(row) + "\n" for row in samples(ts, ref, "hold"))
        r = subprocess.run(
            [binary, "fly", "baseline", "26"],
            input=payload,
            text=True,
            capture_output=True,
            check=True,
        )
        raw = [list(map(float, x.split())) for x in r.stdout.splitlines()]
        clock = [v[0] for v in raw]
        by = {}
        for t, obs in zip(ts, data):
            j = max(0, min(len(clock) - 2, bisect.bisect_right(clock, t) - 1))
            f = (t - clock[j]) / (clock[j + 1] - clock[j])
            p = [a + (b - a) * f for a, b in zip(raw[j][1:4], raw[j + 1][1:4])]
            by.setdefault(obs["phase"], []).append(
                (
                    math.dist(p, vector(obs, "target")),
                    math.dist(p, vector(obs, "gazebo")),
                )
            )
        for phase, values in by.items():
            outputs.append(
                dict(
                    hypothesis=name,
                    case=case,
                    phase=phase,
                    n=len(values),
                    track_rms_m=rms([x[0] for x in values]),
                    gap_rms_m=rms([x[1] for x in values]),
                )
            )
write(stage / "phase-results.csv", outputs)
write(stage / "continuity.csv", wr)
