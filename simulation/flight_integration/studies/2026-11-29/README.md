# VTOL26 extended simulation study

This desktop study isolates PX4 guidance, the companion PSO, the MAVLink bridge
and the Gazebo plant. The self-contained theoretical simulator remains in
`simulation/dynamics_model`. The consolidated report covers all 52 experiment
families.
[Flight experiment findings](../../../../docs/experiments/flight_experiment_findings.md)

## Inputs and dependencies

- The Linux flight host needs the existing PX4 profile 22001 SIL build, Gazebo
  Harmonic plugin and venv, installed `synthetic-1` vehicle, controller venv
  with pymavlink/pyulog, companion allocator CMake build and its cached MAVLink
  headers. Use the existing [flight integration setup](../../README.md). The
  theoretical simulator uses C++17, CMake and Python 3.10+ with its standard
  library. The bridge uses the Gazebo-compatible system Python interpreter. The
  finalizer uses Matplotlib from the controller venv to render the comparison
  PDF.
- Archival analysis expects the 28 November `matrix/` and `speed/` acquisitions,
  including their `theory/` directories and original logs. For legacy
  validation, extract `backup/simulation/simulink/crear_parametros_vtol.m` and
  `modelo_fuerzas_momentos_vtol.m` from `legacy_simulation_context.zip` to the
  new output's `physics/legacy/` directory. The optional legacy check runs these
  MATLAB sources in Octave. When no `octave-cli` is installed, it downloads
  standard public Ubuntu packages, verifies them through apt and extracts them
  into the study output.
- Each fresh desktop run owns a Gazebo partition, two pairs of pseudo-terminals
  and a PX4 working directory. Campaigns share the project's exclusive desktop
  lock and run flights serially. Use an empty output directory for a new study.
  Full plant captures sample every physics step and consume substantially more
  disk than trajectory CSVs.

## Reproduction on itesm

From the repository root, set `out` to a fresh build directory and `study` to
this directory. The preparation step copies the live sources, adds
instrumentation only to that copy and builds a separate desktop allocator. No
Git command is required.

```sh
set -eu
study=simulation/flight_integration/studies/2026-11-29
out=simulation/flight_integration/build/my-extended-study
model=simulation/dynamics_model
python3 "$study/prepare.py" . "$out"
ctest --test-dir "$model/build" --output-on-failure > "$out/dynamics-tests.log"
ctest --test-dir simulation/flight_integration/build --output-on-failure > "$out/gazebo-tests.log"
ctest --test-dir companion/allocator/build --output-on-failure > "$out/companion-tests.log"
sha256sum "$model/build/vtol_dynamics" "$model/build/libdynamics.a" config/vehicle.json \
    controller/build/sitl-hil/bin/px4 "$out/overlay/companion/allocator/build/vtol_allocator" \
    simulation/flight_integration/build/libvtol_plant.so > "$out/baseline-hashes.txt"
for block in campaign followup plant_runs confirm coverage_runs; do
    controller/build/venv/bin/python3 "$study/$block.py" . "$out"
done
```

To reproduce just the sixteen held-out comparisons, prepare a fresh output
directory with `prepare.py` as above, then run the following commands.
`flight-summary.csv` contains completion and tracking errors for every baseline
and candidate. The four geometries have identical paired speeds, positions,
headings and sensor seeds. The candidate adds horizontal velocity along moving
legs through the standard MAVLink setpoint interface. PX4 retains guidance and
the companion retains allocation.

```sh
controller/build/venv/bin/python3 "$study/followup.py" . "$out" --guidance-only
python3 "$study/score.py" . "$out"
controller/build/venv/bin/python3 "$study/velocity_replay.py" . "$out"
```

The blocks add directional and path experiments, held-out feedforward
comparisons, state/fault probes, Gazebo force capture, timing retries and
single-factor tests. They retain failed attempts. Every flight has `case.json`
and `outcome.json`; `world/` contains the commanded path, Gazebo pose, observed
arrivals and applied normalized commands. PX4 ULogs, solver input/seed/center
and channel results are kept in the case directory. The `plant-*` cases
additionally write `world/plant.csv` in simulation time. Their command fields
are the values actually used by the Gazebo force computation.

For the offline programs, link the standalone model's existing library using the
same compiler and C++ runtime used to build that library.

```sh
for source in probe trim transition; do
    c++ -O2 -std=c++17 -I"$model/src" -I"$model/src/pso" -I"$model/build" \
        "$study/$source.cpp" "$model/build/libdynamics.a" -o "$out/$source"
done
cp "$out/probe" "$out/sweep-probe"
mkdir -p "$out/physics"
"$out/trim" > "$out/physics/trim.csv"
python3 "$study/history.py" simulation/flight_integration/build/flight-study-zqjpAf31 "$out/history"
python3 "$study/offline.py" . "$out"
python3 "$study/more_offline.py" . "$out"
python3 "$study/replay.py" "$out" north-h0-s103 south-h180-s103 north-h180-s307 south-h0-s103
python3 "$study/cost_terms.py" "$out"
python3 "$study/transition_runs.py" "$out"
python3 "$study/independent.py" "$out"
python3 "$study/legacy_check.py" "$out"
simulation/flight_integration/build/venv/bin/python3 "$study/packet_replay.py" . "$out"
python3 "$study/airflow_exposure.py" "$out"
python3 "$study/reverse_flow.py" . "$out"
python3 "$study/finalize.py" . "$out"
python3 "$study/bundle.py" "$out"
```

The build outputs under `simulation/flight_integration/build/extended-20261129`
contain the original acquisition. The actuator channel values use either model
motor commands and radians, or explicitly normalized units in `applied.csv`.
Ground truth and route positions are launch-relative NED. PX4 source times,
Gazebo simulation times and host monotonic receipt times are distinct. The exact
solver comparisons use captured internal inputs and per-call RNG seed. Estimator
substitutions use a boot-to-host alignment and finite-difference Gazebo
velocity/rates. Tick-level plant replay uses native Gazebo state, rates, applied
controls and simulation time. Electrical energy, physical fixed-wing performance
and new bench HIL results require their own measurements.

The finalizer holds the desktop lock and preserves each attempted flight under
its original name. It repeats host-pacing and terminal-stream aborts, allows
acquisition time in addition to the 20-second hold, and repeats four
interruptions after a confirmed hover. For wind conditions that prevented launch
it builds an isolated plugin and enables the same wind after the first measured
hover arrival. `world/wind-onset.txt` records that instant in Gazebo simulation
seconds. Original on-pad failures count as separate attempts. It builds the
matched-condition, ULog and physics-tick comparisons, writes the 52-row ledger
and PDF, checks all ledger links and verifies the default-heading trace
byte-for-byte. The original acquisition used the study source versions recorded
in `acquisition-sources/` and `source-sha256.json`. The reviewable source
consolidates the case-dependent route hooks into `study_route.py`. The standard
hardware and desktop launchers use their existing route implementation.

`velocity_replay.py` reads the PX4 `trajectory_setpoint` ULog topic, aligns boot
and host clocks against recorded telemetry, then sends the observed horizontal
velocity and recorded position and yaw to the standalone binary.
`fault_inputs.py` checks the land detector, arming state, measured height and
actual solve gaps at the interruption. `wrench_replay.py` compares a whole phase
on the native 1 ms tick with an independent translation calculation using the
recorded force and attitude. The applied wrench excludes ground-contact
reactions. The complete evidence ZIP includes the original scripts, logs, ULogs,
native captures and tables. The earlier 22-flight acquisition is a separate
input archive.

The scheduled-passage audit records each planned fly-through that became a
measured hold or was never reached. Two early polygonal circles each held at one
unintended waypoint because the interpolated endpoint differed by a
floating-point rounding unit. Both original runs were retained, and the same
configurations were repeated with a 1e-12 m numerical endpoint tolerance. The
physical arrival radius is 0.055 m. The evidence ZIP includes the earlier
harness sources, the interrupted flight from the pause checkpoint and the
per-flight nominal model comparisons.
