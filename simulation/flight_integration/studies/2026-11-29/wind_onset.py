"""Apply a previously tested wind after the route confirms hover, preserving normal launch gates."""

from pathlib import Path
import json
import shutil
import subprocess


def cases(out):
    planned = []
    for f in sorted((out / "flights").glob("plant-*/outcome.json")):
        d = f.parent
        c = json.loads((d / "case.json").read_text())
        status = d / "world/waypoints.json"
        if (
            c.get("wind_after_hover")
            or c.get("contact_feet")
            or not any(c.get(k) for k in ("wind_n", "wind_e", "gust_e"))
            or not status.is_file()
        ):
            continue
        r = json.loads(status.read_text())
        if r.get("start_monotonic_s") is None and not r.get("arrivals"):
            planned.append(
                dict(
                    c,
                    name=c["name"] + "-after-hover",
                    wind_after_hover=True,
                    comparison_to=d.name,
                )
            )
            if c["name"] in ("plant-head-north", "plant-cross-north"):
                planned.append(
                    dict(
                        c,
                        name=c["name"] + "-four-contacts",
                        contact_feet=True,
                        comparison_to=d.name,
                    )
                )
    return planned


def install(out):
    installed = out / "wind-onset-ready"
    if installed.exists():
        return
    project = out / "wind-onset-source"
    build = out / "wind-onset-build"
    shutil.copytree(out / "capture-source", project, dirs_exist_ok=True)
    src = project / "src/vtol_plant.cc"
    s = src.read_text()
    key = "    const auto velocity_flu = pose->Rot().RotateVectorReverse(*velocity - wind_ - gz::math::Vector3d(gust_*std::sin(1.3*std::chrono::duration<double>(info.simTime).count()),0,0));"
    assert s.count(key) == 1
    s = s.replace("#include <fstream>", "#include <fstream>\n#include <filesystem>")
    s = s.replace(
        "  double gust_{};",
        "  double gust_{};\n  std::filesystem::path wind_signal_;\n  bool wind_enabled_{};",
    )
    s = s.replace(
        "      study_.open(path);",
        '      study_.open(path);\n      wind_signal_ = std::filesystem::path(path).parent_path() / "enable-wind";',
    )
    s = s.replace(
        key,
        """    const double sim_seconds = std::chrono::duration<double>(info.simTime).count();
    if (!wind_enabled_ && std::filesystem::exists(wind_signal_)) {
      wind_enabled_ = true;
      std::ofstream measured(wind_signal_.parent_path() / "wind-onset.txt");
      measured << std::setprecision(17) << sim_seconds << '\\n';
    }
    const gz::math::Vector3d air = wind_enabled_ ? wind_ + gz::math::Vector3d(gust_ * std::sin(1.3 * sim_seconds), 0, 0) : gz::math::Vector3d::Zero;
    const auto velocity_flu = pose->Rot().RotateVectorReverse(*velocity - air);""",
    )
    src.write_text(s)
    subprocess.run(
        [
            "cmake",
            "-S",
            project,
            "-B",
            build,
            "-DCMAKE_BUILD_TYPE=Release",
            "-DBUILD_TESTING=OFF",
        ],
        check=True,
    )
    subprocess.run(
        ["cmake", "--build", build, "--target", "vtol_plant", "--parallel", "2"],
        check=True,
    )
    bridge = out / "overlay/simulation/flight_integration/run_hil.py"
    s = bridge.read_text()
    key = "str(SIMULATION.parents[2]/'capture-build')"
    assert s.count(key) == 1
    bridge.write_text(
        s.replace(
            key,
            "str(SIMULATION.parents[2]/('wind-onset-build' if case.get('wind_after_hover') else 'capture-build'))",
        )
    )
    s = bridge.read_text()
    key = '    model.write(model_path, encoding="utf-8", xml_declaration=True)'
    assert s.count(key) == 1
    feet = """    if case.get('contact_feet'):
        link_element = model.find('model/link')
        for i, (x, y) in enumerate(((.18,.12),(.18,-.12),(-.18,.12),(-.18,-.12))):
            foot = ET.SubElement(link_element, 'collision', name=f'study_contact_{i}')
            ET.SubElement(foot, 'pose').text = f'{x} {y} -0.225 0 0 0'
            sphere = ET.SubElement(ET.SubElement(foot,'geometry'),'sphere')
            ET.SubElement(sphere,'radius').text = '0.025'
"""
    bridge.write_text(s.replace(key, feet + key))
    hooks = bridge.with_name("flight_hooks.py")
    s = hooks.read_text()
    key = "def clock_log("
    a = s.index(key)
    j = s.index("\n", a)
    s = (
        s[:j]
        + """\n    if ctx.case.get('wind_after_hover') and ctx.active and ctx.active.arrivals:
        signal = output/'enable-wind'
        if not signal.exists():signal.touch()"""
        + s[j:]
    )
    hooks.write_text(s)
    installed.touch()


def audit(out):
    import math, re
    from history import rows, write
    from replay import angles, mul

    records = []
    for fin in sorted((out / "flights").glob("plant-*/outcome.json")):
        d = fin.parent
        v = json.loads(fin.read_text())
        w = d / "world"
        f = w / "pose.csv"
        if not f.is_file():
            continue
        p = rows(f)
        start = json.loads((w / "waypoints.json").read_text()).get("start_monotonic_s")
        p = [r for r in p if start is None or float(r["monotonic_s"]) <= start]
        if not p:
            continue
        rpy = [
            angles(
                mul(
                    mul(
                        [0.0, 2**-0.5, 2**-0.5, 0.0],
                        [float(r["q" + k]) for k in "wxyz"],
                    ),
                    [0.0, 1.0, 0.0, 0.0],
                )
            )
            for r in p
        ]
        x0, y0 = float(p[0]["north_m"]), float(p[0]["east_m"])
        delta = [
            math.hypot(float(r["north_m"]) - x0, float(r["east_m"]) - y0) for r in p
        ]
        message = re.findall(
            r"Preflight Fail: ([^\x1b\r\n]+)",
            (d / "px4.log").read_text(errors="replace"),
        )
        onset = w / "wind-onset.txt"
        record = dict(
            case=d.name,
            route_started=start is not None,
            passed=bool(v.get("passed")),
            pad_observation_s=float(p[-1]["monotonic_s"]) - float(p[0]["monotonic_s"]),
            peak_abs_roll_deg=max(abs(math.degrees(a[0])) for a in rpy),
            peak_abs_pitch_deg=max(abs(math.degrees(a[1])) for a in rpy),
            peak_horizontal_displacement_m=max(delta),
            onset_sim_s=onset.read_text().strip() if onset.exists() else None,
            final_preflight_diagnostic=message[-1]
            if message and start is None
            else None,
        )
        records.append(record)
    write(out / "physics/wind-pad-observations.csv", records)


if __name__ == "__main__":
    import sys

    audit(Path(sys.argv[1]).resolve())
