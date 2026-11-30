"""Run the unmodified archived functions with Octave in an extracted prefix; install nothing system-wide."""

import json, os, re, shutil, subprocess, sys
from pathlib import Path
from history import rows, write

out = Path(sys.argv[1]).resolve()
legacy = out / "physics/legacy"
work = out / "octave"
debs = work / "debs"
prefix = work / "root"
debs.mkdir(parents=True, exist_ok=True)
prefix.mkdir(exist_ok=True)
octave = shutil.which("octave-cli")
env = os.environ.copy()
if not octave:
    ubuntu = [
        "apt-get",
        "-o",
        "Dir::Etc::sourcelist=/etc/apt/sources.list.d/ubuntu.sources",
        "-o",
        "Dir::Etc::sourceparts=-",
    ]
    result = subprocess.check_output(
        [*ubuntu, "-s", "--no-install-recommends", "install", "octave"], text=True
    )
    pkgs = re.findall(r"^Inst (\S+)(?: \[[^\]]+\])? \((\S+)", result, re.M)
    assert pkgs
    if not (work / "extracted").exists():
        cache = Path("/var/cache/apt/archives")
        missing = []
        for name, version in pkgs:
            cached = list(
                cache.glob(name + "_" + version.replace(":", "%3a") + "_*.deb")
            )
            if cached:
                shutil.copyfile(cached[0], debs / cached[0].name)
            else:
                missing.append(name + "=" + version)
        if missing:
            subprocess.run([*ubuntu, "download", *missing], cwd=debs, check=True)
        for archive in sorted(debs.glob("*.deb")):
            subprocess.run(["dpkg-deb", "-x", archive, prefix], check=True)
        (work / "extracted").write_text(json.dumps(pkgs))
    runtime = prefix / "usr/lib/x86_64-linux-gnu"
    libroot = prefix / "usr/lib"
    dirs = [runtime, libroot, *sorted({f.parent for f in libroot.rglob("*.so*")})]
    env.update(
        OCTAVE_HOME=str(prefix / "usr"),
        LD_LIBRARY_PATH=":".join(str(p) for p in dirs),
        HOME=str(work),
        OCTAVE_HISTFILE="/dev/null",
        OPENBLAS_NUM_THREADS="1",
    )
    octave = str(prefix / "usr/bin/octave-cli")
program = """p=crear_parametros_vtol(); x=zeros(13,1); x(7)=1; for row=[0,0;0,p.m*p.g;30,p.m*p.g;90,p.m*p.g]'; u=zeros(9,1); u(1)=row(2); u(2)=row(1)*pi/180; [F,M]=modelo_fuerzas_momentos_vtol(x,u,p); fprintf('%.17g %.17g %.17g %.17g %.17g %.17g\\n',row(1),u(1),F(1)/p.m,F(3)/p.m-p.g,M(2),M(3)); end;"""
p = subprocess.run(
    [octave, "--no-init-file", "--no-site-file", "--quiet", "--eval", program],
    cwd=legacy,
    env=env,
    capture_output=True,
    text=True,
)
(work / "execution.txt").write_text(p.stdout + p.stderr)
p.check_returncode()
source = rows(out / "physics/legacy-special-cases.csv")
values = [
    list(map(float, line.split()))
    for line in p.stdout.splitlines()
    if re.match(r"^[-0-9]", line)
]
assert len(values) == len(source)
records = []
for row, v in zip(source, values):
    h = [float(x) for x in row.values()]
    records.append(
        dict(
            tilt_deg=v[0],
            thrust_N=v[1],
            actual_ax=v[2],
            actual_az_up=v[3],
            actual_pitch_moment=v[4],
            actual_yaw_moment=v[5],
            max_abs_reference_difference=max(abs(a - b) for a, b in zip(v, h)),
        )
    )
write(out / "physics/legacy-octave.csv", records)
assert max(r["max_abs_reference_difference"] for r in records) < 1e-12
