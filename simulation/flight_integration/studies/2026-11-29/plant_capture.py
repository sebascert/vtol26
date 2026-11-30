"""Build a case-selectable desktop plugin using the installed model and flight stack."""

from pathlib import Path
import shutil, subprocess, sys


def install(repo, out):
    overlay = out / "overlay"
    flight = overlay / "simulation/flight_integration"
    actual = repo / "simulation/flight_integration"
    project = out / "capture-source"
    project.mkdir()
    shutil.copytree(actual / "src", project / "src")
    p = project / "CMakeLists.txt"
    s = (
        (actual / "CMakeLists.txt")
        .read_text()
        .replace(
            "${CMAKE_CURRENT_SOURCE_DIR}/../../companion/allocator/src/pso",
            str(repo / "companion/allocator/src/pso"),
        )
    )
    p.write_text(s)
    dst = project / "src/vtol_plant.cc"
    text = dst.read_text()
    text = text.replace(
        "#include <iostream>",
        "#include <iostream>\n#include <fstream>\n#include <iomanip>\n#include <cstdlib>",
    )
    text = text.replace(
        "  std::mutex mutex_;",
        "  std::mutex mutex_;\n  std::ofstream study_;\n  gz::math::Vector3d wind_;\n  double gust_{};",
    )
    text = text.replace(
        "    link_ = model.LinkByName",
        """    if (const auto path = std::getenv("VTOL_STUDY_PLANT_TRACE")) {
      study_.open(path);
      if (!study_) throw std::runtime_error("cannot open study plant capture");
      study_ << std::setprecision(17) << "sim_s,host_s,n,e,d,vn,ve,vd,qw,qx,qy,qz,wx,wy,wz,u0,u1,u2,u3,u4,u5,u6,u7,u8,fx,fy,fz,mx,my,mz\\n";
      if (const auto w=std::getenv("VTOL_STUDY_WIND_E")) wind_.X(std::stod(w));
      if (const auto w=std::getenv("VTOL_STUDY_WIND_N")) wind_.Y(std::stod(w));
      if (const auto w=std::getenv("VTOL_STUDY_GUST_E")) gust_=std::stod(w);
    }
    link_ = model.LinkByName""",
    )
    text = text.replace(
        "pose->Rot().RotateVectorReverse(*velocity)",
        "pose->Rot().RotateVectorReverse(*velocity - wind_ - gz::math::Vector3d(gust_*std::sin(1.3*std::chrono::duration<double>(info.simTime).count()),0,0))",
    )
    text = text.replace(
        "    // The force model",
        """    if(study_.is_open()) {
      const auto world_rate=link.WorldAngularVelocity(ecm);
      if(world_rate){
        const auto rate=pose->Rot().RotateVectorReverse(*world_rate);
        study_ << std::chrono::duration<double>(info.simTime).count() << ',' << std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
        for(double x : {pose->Pos().Y(),pose->Pos().X(),-pose->Pos().Z(),velocity->Y(),velocity->X(),-velocity->Z(),pose->Rot().W(),pose->Rot().X(),pose->Rot().Y(),pose->Rot().Z(),rate.X(),-rate.Y(),-rate.Z()})study_<<','<<x;
        for(auto x:command)study_<<','<<x;
        for(auto x:wrench.force)study_<<','<<x;
        for(auto x:wrench.moment)study_<<','<<x;
        study_<<'\\n';
      }
    }
    // The force model""",
    )
    dst.write_text(text)
    build = out / "capture-build"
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
        ["cmake", "--build", build, "--target", "vtol_plant", "--parallel", "3"],
        check=True,
    )
    dst = flight / "run_hil.py"
    text = dst.read_text()
    key = "    link = mavutil.mavlink_connection("
    assert text.count(key) == 1
    text = text.replace(
        key,
        """    if case.get('capture_plant'):
        env['VTOL_STUDY_PLANT_TRACE']=str(output/'plant.csv')
        env['GZ_SIM_SYSTEM_PLUGIN_PATH']=str(SIMULATION.parents[2]/'capture-build')
        for key in ('wind_e','wind_n','gust_e'):env['VTOL_STUDY_'+key.upper()]=str(case.get(key,0))
    link = mavutil.mavlink_connection(""",
    )  # project is out/overlay/simulation/flight_integration
    dst.write_text(text)


if __name__ == "__main__":
    install(*[Path(x).resolve() for x in sys.argv[1:3]])
