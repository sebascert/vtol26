"""Build an instrumented, desktop-only copy of the existing flight harness. No installed flight software is changed."""

import argparse, shutil, subprocess
from pathlib import Path


def prepare(repo, out):
    repo, out = repo.resolve(), out.resolve()
    out.mkdir(parents=True, exist_ok=False)
    overlay = out / "overlay"

    def copy(rel):
        src, dst = repo / rel, overlay / rel
        dst.parent.mkdir(parents=True, exist_ok=True)
        if src.is_dir():
            shutil.copytree(src, dst)
        else:
            shutil.copy2(src, dst)

    def link(rel):
        dst = overlay / rel
        dst.parent.mkdir(parents=True, exist_ok=True)
        dst.symlink_to(repo / rel)

    def edit(rel, before, after):
        dst = overlay / rel
        text = dst.read_text()
        if text.count(before) != 1:
            raise ValueError(f"{rel}: unexpected source near {before[:60]}")
        dst.write_text(text.replace(before, after))

    companion = "companion/allocator/"
    flight = "simulation/flight_integration/"
    controller = "controller/vtol_tests/"
    for rel in (
        "controller/build",
        "controller/run-gazebo-pso.sh",
        "simulation/dynamics_model",
        flight + "build",
        flight + "models",
        flight + "worlds",
        companion + "prepare_hil.py",
    ):
        link(rel)
    for rel in (
        companion + "src",
        companion + "CMakeLists.txt",
        controller,
        flight + "run-hil.sh",
        flight + "run_hil.py",
        flight + "hil_bridge.py",
        flight + "gazebo_sensor_model.py",
        flight + "waypoint_route.py",
    ):
        copy(rel)
    src = companion + "src/"
    edit(
        src + "pso/pso_runtime.hpp",
        "  double fitness",
        "  unsigned int replay_seed{};\n  double fitness",
    )
    edit(
        src + "pso/pso_environment.cpp",
        "  EntornoPSO()",
        "  explicit EntornoPSO(unsigned int seed = std::random_device{}())",
    )
    edit(
        src + "pso/pso_environment.cpp",
        "generadorAleatorio(std::random_device{}())",
        "generadorAleatorio(seed)",
    )
    edit(
        src + "pso/pso_environment.cpp",
        "  EntornoPSO environment;",
        "  const auto seed = std::random_device{}();\n  EntornoPSO environment(seed);",
    )
    edit(
        src + "pso/pso_environment.cpp",
        "  Result result;",
        "  Result result;\n  result.replay_seed = seed;",
    )
    edit(
        src + "pso_interface.hpp",
        "  void reset();",
        "  const auto &center() const { return center_; }\n  void reset();",
    )
    edit(
        src + "main.cpp",
        "        const auto solution",
        "        const auto center = pso.center();\n        const auto solution",
    )
    edit(src + "main.cpp", "std::setprecision(12)", "std::setprecision(17)")
    edit(
        src + "main.cpp",
        'std::cout << ",\\"state_position_ned',
        """std::cout << ",\\"seed\\":" << solution.replay_seed << ",\\"center\\":[";
          for (size_t i=0;i<center.size();++i) std::cout << (i ? "," : "") << center[i];
          std::cout << "],\\"velocity\\":[" << inputs.velocity_x << ',' << inputs.velocity_y << ',' << inputs.velocity_z
                    << "],\\"rpy\\":[" << inputs.roll << ',' << inputs.pitch << ',' << inputs.yaw
                    << "],\\"rates\\":[" << inputs.gyro_x << ',' << inputs.gyro_y << ',' << inputs.gyro_z
                    << "],\\"host_s\\":" << std::chrono::duration<double>(solve_started.time_since_epoch()).count();
          std::cout << ",\\"state_position_ned""",
    )
    edit(
        controller + "gazebo_closed_loop.py",
        '    (OUTPUT / "pso.json").write_text',
        """    study = json.loads(os.environ.get("VTOL_STUDY_CASE", "{}"))
    for section, keys in study.get("tuning", {}).items(): tuning[section].update(keys)
    (OUTPUT / "pso.json").write_text""",
    )
    bridge = flight + "run_hil.py"
    edit(
        bridge,
        "from waypoint_route import PATHS, WaypointRoute",
        "from study_route import PATHS, WaypointRoute, case, route_yaw, configure_world, StudyBridge, StudySensors",
    )
    edit(
        bridge,
        "    values[2] = str(radius)",
        "    configure_world(element, values)\n    values[2] = str(radius)",
    )
    edit(bridge, "sensors = GazeboSensors(", "sensors = StudySensors(")
    edit(
        bridge,
        "bridge = Bridge(link, config, publisher)",
        "bridge = StudyBridge(link, config, publisher, output)",
    )
    edit(
        bridge,
        "                0,\n                0,\n            )\n            self.last_target",
        "                route_yaw(),\n                0,\n            )\n            self.last_target",
    )
    edit(
        bridge,
        '                    "gazebo_d_m",',
        '                    "gazebo_d_m", "yaw_rad",',
    )
    edit(
        bridge,
        "                                    *route.measured(observation),",
        "                                    *route.measured(observation), route_yaw(),",
    )
    edit(
        flight + "waypoint_route.py",
        "        duration = math.dist(previous, destination) / speed",
        "        speed = self.leg_speed(speed, index)\n        duration = math.dist(previous, destination) / speed",
    )
    edit(
        flight + "waypoint_route.py",
        "        self.offset = tuple(",
        "        fraction = self.shape(fraction, elapsed, duration)\n        self.offset = tuple(",
    )
    edit(
        flight + "waypoint_route.py",
        '(4.0 if self.phase == "hold" else 1.0)',
        "self.hold_time()",
    )
    shutil.copy2(
        Path(__file__).with_name("study_route.py"), overlay / flight / "study_route.py"
    )
    build = overlay / companion / "build"
    subprocess.run(
        [
            "cmake",
            "-S",
            str(overlay / companion),
            "-B",
            str(build),
            "-DCMAKE_BUILD_TYPE=Release",
            "-DBUILD_TESTING=OFF",
            "-DFETCHCONTENT_SOURCE_DIR_MAVLINK="
            + str(repo / companion / "build/_deps/mavlink-src"),
        ],
        check=True,
    )
    subprocess.run(
        [
            "cmake",
            "--build",
            str(build),
            "--target",
            "vtol_allocator",
            "--parallel",
            "4",
        ],
        check=True,
    )
    return overlay


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("repo", type=Path)
    p.add_argument("out", type=Path)
    a = p.parse_args()
    prepare(a.repo, a.out)
