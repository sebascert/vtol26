# Theoretical VTOL dynamics model

This directory is a complete offline simulation. It takes a timed path, computes
position and quaternion attitude feedback, allocates nine actuator commands
using particle swarm optimization (PSO), and integrates the aircraft state. Each
control tick receives the motion caused by the preceding command. The model uses
the same installed vehicle as PX4, the allocator and Gazebo. Its source,
optimizer tuning, sample paths, recorded SIL flight, tests and plotting code
travel together.

## Build and fly a path

You need a C++17 compiler, CMake 3.22 or newer, a build backend such as Make or
Ninja, and Python 3.10 or newer. On Ubuntu install `build-essential`, `cmake`,
`python3` and `python3-venv`. From the VTOL26 checkout run `./config/install.sh`
once for the current user. It installs the vehicle, schema and validator,
including the validator's `jsonschema` dependency. The first install needs
internet access. [Shared vehicle setup](../../config/README.md#install)

After setup, run the commands below inside this directory or a copy of it. The
build works offline. The executable embeds the vehicle profile and links to the
platform C/C++ runtime. The runner uses the Python standard library for CSV,
JSON and SVG. Each run writes to a new output directory.

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel 2
ctest --test-dir build --output-on-failure
python3 run.py run examples/rectangle.csv --seed 26 --out build/my-rectangle
python3 run.py run examples/sil/waypoint-trace.csv --seed 26 --out build/my-sil-replay
```

Open `trajectory.svg` in a browser to see the reference and trajectories.
`model.csv` contains the state and all nine actuator commands at each control
tick. `run.json` records the vehicle revision, interpolation mode, seed, control
period and SHA-256 hashes of the path, executable, vehicle and tuning.
`tuning.json` records the solver settings and derived hover trim. The SIL
example also produces `aligned.csv` and `comparison.json`.

### Replay landing on a level pad

The default integrates free flight throughout the recording. During the landing
sequence PX4 continues to request descent below the pad until it confirms ground
contact. Select `--flat-pad` when comparing that part of a level-pad recording.

```sh
python3 run.py run examples/sil/waypoint-trace.csv --seed 26 --flat-pad --out build/my-pad-replay
```

The pad is a horizontal plane extending across the path. At each integration
substep it bounds the launch-relative down coordinate at zero and removes
downward velocity at the surface. The aircraft can lift off again. Horizontal
motion and attitude remain free. This approximates normal support only. Gazebo
models collisions, while PX4 supplies landing detection and disarm. The offline
model keeps computing actuator commands through the last sample. `run.json`
records which ground model was used.

### Change the vehicle or optimizer

Edit `~/.local/share/vtol26/config/vehicle.json` for mass, principal inertias,
force locations relative to the centre of gravity, aerodynamic coefficients,
propulsion and actuator bounds. Edit `data/tuning.json` for the offline model's
PSO settings and cost weights. Run `cmake --build build` after changing either
file. The build validates the shared vehicle and recalculates the three motor
commands that balance weight and pitch moment in hover and embeds the resulting
profile in the executable. `build/vtol_dynamics --profile` prints the vehicle
identity, exact vehicle file hash and effective tuning. The runner reads this
information from the binary it actually executes. Keep the seed, compiler and
C++ standard library fixed for byte-identical replays.
[Vehicle configuration](../../config/README.md#configuration) ·
[Tuning](data/tuning.json) · [Profile generator](model_config.py)

The force evaluator and PSO sources are local copies of the companion
implementation. To compare a change to those algorithms, update the local
sources, rebuild and replay the same recording. `examples/sil/vehicle.json`
preserves the exact vehicle used to record that flight. Replay uses its hash to
identify differences from the vehicle compiled into the model.

## Specify a path

Use CSV with the following header and at least two rows. The supplied rectangle
climbs, flies four horizontal legs and finishes at hover altitude. Extend the
last hold by adding another row with the same position at a later time.
[Example path](examples/rectangle.csv)

```csv
elapsed_s,target_n_m,target_e_m,target_d_m,yaw_rad
0,0,0,0,0
2,0,0,-0.3,0
6,2,0,-0.3,0
9,2,0,-0.3,0
```

- Elapsed time is in seconds. Use finite, strictly increasing, nonnegative
  timestamps. The last row sets the simulation duration.
- Positions are in metres relative to the launch point, in north, east, down
  order. A negative down coordinate commands a climb. Optional `yaw_rad` is
  heading clockwise from north and defaults to zero.
- For a path, positions interpolate linearly and each segment supplies reference
  velocity. Yaw follows the shortest arc. `--interpolation hold` selects step
  commands with zero reference velocity. Before the first timestamp the first
  reference is held. Simulation starts level and at rest with the CG at the
  origin. The default launch heading is north. Set `--initial-yaw-rad` to the
  measured or configured launch heading when replaying a rotated flight, for
  example `3.141592653589793` for a south-facing launch. The first yaw request
  remains independent of the initial attitude. `run.json` records the selected
  heading.
- The controller samples at 50 Hz and also emits the exact endpoint. Each CSV
  row contains the state at its timestamp and the command selected for the
  following interval. Quaternion columns are `qw,qx,qy,qz`. Rates are FRD body
  radians/s. Motor columns are model commands and the six servo columns are
  radians. `fitness` and `evaluations` describe that tick's PSO solve.

## Compare a SIL or HIL flight

The bundled example is a full Gazebo/PX4 desktop SIL flight recorded as
`waypoint-flight-ddcf707s`. Its CSV retains the original elapsed times, targets,
phase labels and measured positions, including landing and disarm. Its sibling
`vehicle.json` is the exact Gazebo snapshot used for that flight.
[Recorded flight](examples/sil/waypoint-trace.csv) ·
[Recorded vehicle](examples/sil/vehicle.json)

To compare your own SIL or HIL flight, supply its `waypoint-trace.csv`. In the
VTOL26 checkout, desktop `--waypoint-demo` writes to
`controller/build/waypoint-flight-*/` and Pixhawk `--waypoints` writes to
`simulation/flight_integration/build/hil/` by default. The second command below
compares an existing prediction against a recording on the same route and time
basis.

```sh
TRACE=/path/to/run/waypoint-trace.csv
python3 run.py run "$TRACE" --seed 26 --out build/my-replay
python3 run.py compare build/my-replay/model.csv "$TRACE" --out build/my-comparison
```

A recording supplies `elapsed_s`, `target_{n,e,d}_m` and `gazebo_{n,e,d}_m`,
with optional `phase`. The replay holds recorded targets until their next
timestamp. Only target columns enter the controller. Measured positions enter
the comparison after simulation. The bridge measures elapsed host monotonic time
since route start. The model treats one recorded second as one simulated second.
A slow real-time factor or different command timing can contribute to the
discrepancy.

- `aligned.csv` contains the target, model and recorded positions at measurement
  timestamps in their common time interval. Model positions interpolate linearly
  between simulation samples. There is no fitted time lag, frame translation or
  extrapolation.
- `comparison.json` records the number of included and total measurements,
  overlap, maximum measurement gap, per-axis RMSE, 3D RMSE and peak 3D distance.
  It reports model versus recording and tracking error for each against the
  recorded target. Each measurement has equal weight. The 3D RMSE is
  `sqrt(mean(dN² + dE² + dD²))`. Phase groups show model-versus-recording errors
  during flight, landing and disarm. When both run metadata and a recorded
  Gazebo `vehicle.json` are available, their file hashes are included.
- `trajectory.svg` shows all three trajectories as north, east and down against
  time. Keep the CSV files for analysis at full precision. The HIL measurement
  is Gazebo truth with a physical flight controller in the loop.

## Dynamics and control

The 13 states are NED position `p`, NED velocity `v`, scalar-first unit
quaternion `q` rotating FRD body vectors into NED, and body angular velocity
`ω`. Let `R` be the rotation represented by `q`, `I` the configured diagonal
inertia about the CG, and `u` the nine actuator commands. The plant evaluates

```text
(F, M) = bodyWrench(vehicle, Rᵀ v, u)
ṗ = v                         v̇ = R F / m + [0, 0, g]
q̇ = ½ q ⊗ [0, ω]              ω̇ = I⁻¹ (M − ω × Iω)
```

The evaluator computes wing, tail, ruddervator and aileron aerodynamics in still
air, tilted front rotor thrust and rear rotor thrust. Moments include `r × F`
about the CG and configured rotor reaction torques. The integrator uses explicit
midpoint steps of at most 5 ms, holding commands between control ticks and
normalizing the quaternion. Gravity enters once in NED.
[Rigid-body implementation](src/dynamics.cpp) ·
[Local force and moment evaluator](src/pso/vehicle_model.cpp)

1. Position feedback commands `a = 2(p_ref − p) + 2.8(v_ref − v)`, limited to ±3
   m/s² per axis. The desired attitude aligns negative body Z with `a − [0,0,g]`
   at the desired heading. These gains and limits are model choices for
   near-hover path tracking.
2. The shortest-arc rotation vector of `conjugate(q) ⊗ q_des` gives the attitude
   error `e`. Body angular acceleration demand is `α = 16e − 8ω`. The controller
   converts its demands to the companion's pose interface at horizon
   `h = 0.25 s`. The position target is `p + hv + ½h²a`. The attitude target is
   `q ⊗ rotation(hω + ½h²α)`, where `rotation` converts a rotation vector to a
   unit quaternion. Only the allocator interface converts attitude to roll,
   pitch and yaw.
3. The local copy of the companion solver scores candidate actuator vectors by
   one-step predicted position error, shortest quaternion angular error, and a
   penalty on predicted displacement and moment magnitude. It retains the
   previous best command, samples within actuator limits and contracts the
   search across cycles. For the reference vehicle the local profile uses
   balanced hover trim, 96 particles, 15 iterations and two cycles. With the
   supplied tuning the objective is
   `10‖p_pred − p_goal‖² + 50θ² + 0.05(‖p_pred − p‖² + ‖M‖²)`, where `θ` is the
   quaternion angular distance. Each solve evaluates 3,073 candidates including
   the retained command and initial swarms. A seeded generator supplies a new
   seed for each solve. The aircraft inputs are three motor commands, two front
   tilt angles, two ruddervator deflections and two aileron deflections.
   [Local tuning and trim](model_config.py) ·
   [Solver and objective](src/pso/pso_environment.cpp)

**Scope.** The 4.0 kg `synthetic-1` vehicle used in the example recording is
synthetic. The outer controller uses exact plant state and ideal actuators.
Detailed contact dynamics, actuator lag, sensor noise, estimator error, PX4
modes, arming and transport delays belong to the integration environment. The
trim generator currently requires symmetric front motors, a centred rear motor,
zero configured reaction torque and sufficient thrust. The theoretical and
Gazebo evaluators have common source ancestry. Replay therefore checks
closed-loop consistency. Aircraft measurements are needed to establish
aerodynamic accuracy. The recorded descent target can extend below the pad after
touchdown. The model continues toward that target while Gazebo supports the
aircraft on the ground.

## How the legacy simulations informed this model

The archived Simulink runner (`simular_y_graficar_vtol.m`) holds its inputs
constant. Its default is 20 seconds with thrust equal to the aircraft’s weight
and all other inputs zero. The C++ runner follows a timed path. Every 20 ms the
controller observes the simulated motion and the PSO chooses new actuator
commands. This lets a path test exercise the controller’s ability to correct a
tracking error.

The force calculation also changes in two places that affect trajectory
comparisons.

- **Control surfaces.** MATLAB uses one command for the left and right ailerons
  and takes each ruddervator’s airflow angle as an input. C++ commands the
  ailerons separately, rotates their forces with the airflow, and calculates
  each ruddervator’s effective angle from the body airflow angle plus that
  side’s deflection.
- **Backward flight.** MATLAB uses the magnitude of forward speed when it
  calculates the wing’s airflow angle. C++ keeps the sign. For a level aircraft
  moving 5 m/s backward and 1 m/s down in still air, MATLAB gives about 11° and
  C++ about 169°. Both feed that angle into a linear lift equation. At 169° the
  C++ equation extrapolates far beyond ordinary forward flight. Measured forces
  in reverse airflow would be needed to tell which prediction is closer.

| Source in the archives                                                                                                    | What the standalone model takes from it                                                                                                                                                                                                                   | What changed and why                                                                                                                                                                                                                                                                                                                             |
| ------------------------------------------------------------------------------------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| `backup/simulation/simulink/construir_planta_vtol.m`                                                                      | The 13 states are inertial position and velocity, a scalar-first body-to-world quaternion and body rates. The script integrates Newton–Euler translation and rotation, including the gyroscopic term `ω × Iω`.                                            | The archived script builds a Simulink `ode45` plant. `src/dynamics.cpp` integrates the same state structure with midpoint steps of at most 5 ms and normalizes the quaternion. The fixed steps divide the 20 ms control period. The two saved `VTOL_SIMULINK.slx` files match byte for byte and contain the serial I/O diagram.                  |
| `modelo_fuerzas_momentos_vtol.m`, `crear_parametros_vtol.m`, `fuerzas_v4.m` and the project’s `vtol_model` TeX derivation | Resolve airflow into body coordinates, assemble wing, rotor, tail and control-surface forces, and sum lever-arm moments about the CG. The numerical MATLAB template and symbolic derivation are separate sources.                                         | The 1.80 kg MATLAB example used one thrust, one tilt, tail and ruddervator angles, and one aileron input, with positive body-Z thrust and negative world-Z gravity. The local C++ evaluator follows the 4.0 kg `synthetic-1` reference used in SIL, with NED/FRD frames, negative body-Z hover thrust and three independently commanded motors.  |
| `backup/simulation/pso/`, `backup/vtol_integrador/sim/PSO/`, and the Raspberry Pi `mavlink_uart` variant                  | The historical experiments define a nine-dimensional actuator search, particle velocities, personal/global bests and a neighbourhood around the preceding actuator vector. Historical Python programs display particle/pose JSON or CSV generated by C++. | The Pi wrapper returns fixed commands. `src/pso/` instead copies the working VTOL26 companion force evaluator and bounded optimizer, with a reproducible seed. The objective scores predicted position and quaternion error plus displacement and moment. The project paper also discusses energy terms, which the running companion cost omits. |
| Project paper (sections III–IV), overview presentation (slide 17), and the Abaunza González thesis                        | The paper motivates the six-DOF plant and PSO allocation. The thesis provides quaternion tracking theory. The presentation lists unified-controller implementation and gain tuning as future work.                                                        | To fly a path, `src/dynamics.cpp` closes the loop from desired NED acceleration to desired attitude and from quaternion error to angular acceleration. Position gains 2 and 2.8, attitude gains 16 and 8, and the 50 Hz schedule are choices for this simulation. The archives contain no calibrated closed-loop gain set for this aircraft.     |

The timed-path format, target interpolation, seedable replay, CSV/SVG output and
alignment against measured SIL/HIL timestamps were added for this simulation.
Measured positions are used only after the predicted trajectory is complete. The
control law, force evaluator and optimizer can each be inspected locally.
[Dynamics and control](src/dynamics.cpp) ·
[Forces and moments](src/pso/vehicle_model.cpp) ·
[PSO](src/pso/pso_environment.cpp) · [Replay and comparison](run.py)

The names above refer to `legacy_simulation_context.zip`, which indexes 76
sources in `MANIFEST.csv` and contains both historical files and a
`current_project/` comparison snapshot. Overlapping sources were checked against
`backup_original_zips.zip`. Its three inner archives contain Stallion VTOL
files, fixed-wing Stallion vendor files and the full integrator backup. The
fixed-wing manual gives a 1.34 m span, 0.265 m² wing area and a CG 60 mm aft of
the root leading edge. The VTOL manual describes differential tilt for yaw.
These documents, CAD, meshes, wiring diagrams and archived plots provide
hardware context. Neither the manuals nor the backups establish measured
coefficients for the `synthetic-1` vehicle.

## Implementation choice

| Approach                         | Benefit for this project                                                                                                                          | Cost for this project                                                                                                                                                                        |
| -------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| MATLAB / Simulink                | Closest to the old plant builder, with variable-step integration, scopes and a dashboard. Useful for reproducing the 1.80 kg historical template. | Requires licensed MATLAB and Simulink, plus Symbolic Math Toolbox for the symbolic derivation. Matching the current nine channels, frames and C++ optimizer would require a port or wrapper. |
| Standalone C++17                 | Builds local copies of the allocator and force evaluator, supports bounded swarm solves at every simulated tick and runs headless.                | Requires a compiler and numerical regression tests. Local source copies must be synchronized deliberately when flight-side physics changes.                                                  |
| Python for dynamics and graphing | Convenient for path handling, analysis and plotting. A full port could be explored interactively.                                                 | Reimplementing the force model and swarm creates a second physics/solver implementation. Binding the C++ code adds a build interface. Legacy plotting requires NumPy and Matplotlib.         |

C++ runs the dynamics, feedback and PSO in one process. Python handles file
formats and SVG output with the standard library. The model can run
independently of Gazebo, PX4, MAVLink, MATLAB and scientific Python packages.

## Verification

`rigid_body` checks vacuum free fall, balanced hover, thrust rotation, constant
angular rate, gyroscopic coupling and quaternion sign equivalence.
`paths_and_comparison` checks reference interpolation, malformed timestamps,
asynchronous trace alignment, clipping to overlap, known numerical errors and a
repeatable closed-loop flight through the public CLI. `compiled_profile` checks
vehicle identity, effective tuning, force and moment balance at hover, actuator
order and invalid model settings.

For an observed baseline, the desktop SIL recording `waypoint-flight-193qsyz6`
contains 1,173 samples over 0.023–59.796 s. With `synthetic-1` and seed 26,
model versus Gazebo RMSE was 0.083 m north, 0.024 m east, 0.066 m down and 0.109
m in 3D. Peak separation was 0.397 m in the disarmed phase. The two plant
configuration files were byte-identical. The model and SIL each had 3D tracking
RMSE of 0.197 m and 0.167 m respectively. These values describe one recorded
flight and include the ground-contact phases.

The bundled `waypoint-flight-ddcf707s` recording completed five arrivals,
landing and disarm. Replaying all 1,174 samples with seed 26 gives
model-minus-Gazebo RMSE of 0.082 m north, 0.027 m east, 0.064 m down and 0.107 m
in 3D. Peak separation is 0.397 m during disarm. On the same Linux toolchain,
the self-contained build reproduced the pre-separation `model.csv` and
`tuning.json` byte for byte.
