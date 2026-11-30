"""Record aborted transitions as outcomes. Research thresholds apply only to the synthetic plant."""

import subprocess, sys
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
from history import write, rows

p = Path(sys.argv[1])
out = p / "transitions"
out.mkdir(exist_ok=True)


def test(args):
    name, sign, wind = args
    file = out / f"{name}-{sign}-{wind}.csv"
    with file.open("w") as f:
        res = subprocess.run(
            [p / "transition", p / "physics/trim.csv", name, str(sign), str(wind)],
            stdout=f,
            stderr=subprocess.PIPE,
            text=True,
        )
    r = rows(file)
    streak = longest = 0
    for v in r:
        ok = (
            v["phase"] == "cruise"
            and abs(float(v["airspeed"]) - 12) < 0.6
            and abs(float(v["height"]) - 1.2) < 0.25
            and float(v["aero_fraction"]) >= 0.9
        )
        streak = streak + 0.02 if ok else 0
        longest = max(longest, streak)
    return dict(
        case=file.stem,
        wind_east_m_s=wind,
        scope="standalone synthetic plant",
        last_phase=r[-1]["phase"],
        last_time_s=r[-1]["t"],
        peak_track_error_m=max(float(x["error_m"]) for x in r),
        peak_height_error_m=max(
            abs(float(x["height"]) - float(x["ref_height"])) for x in r
        ),
        peak_aero_support=max(float(x["aero_fraction"]) for x in r),
        qualifying_cruise_s=longest,
        wing_supported_cruise=longest >= 3,
        ended_on_pad=float(r[-1]["height"]) < 0.055 and float(r[-1]["t"]) >= 90,
        exit_code=res.returncode,
        stop_reason=res.stderr.strip(),
    )


if __name__ == "__main__":
    with ThreadPoolExecutor(max_workers=2) as pool:
        write(
            out / "results.csv",
            list(
                pool.map(
                    test,
                    [
                        (a, s, w)
                        for a in ("straight", "turn", "interrupt")
                        for s, w in ((1, 0), (-1, 0), (1, 1))
                    ],
                )
            ),
        )
