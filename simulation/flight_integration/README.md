# Gazebo VTOL plant

Nine ideal actuator commands drive a rigid aircraft body in Gazebo Harmonic. The
plant and allocator share
[the force evaluator](../../companion/allocator/src/pso/vehicle_model.cpp).
Gazebo integrates motion and applies gravity once.

Dependencies:

- Gazebo Harmonic development libraries (`gz-sim8`)
- CMake 3.22+
- C++17 compiler
- pkg-config
- json-c development headers
- TinyXML2 development headers
- Python 3
- Python venv and pip support (`python3-venv` on Ubuntu)
- Ubuntu system Python 3.12 and virtual environment support
- Gazebo Python bindings (`python3-gz-transport13`, `python3-gz-msgs10`)

`build.sh` prepares `build/venv` using `/usr/bin/python3` and installs
[requirements.txt](requirements.txt). It uses system Gazebo bindings so their
Python ABI matches Ubuntu's interpreter.

From the repository root:

```sh
./simulation/flight_integration/build.sh
ctest --test-dir simulation/flight_integration/build --output-on-failure
./simulation/flight_integration/run.sh
```

Use `./simulation/flight_integration/run.sh -s` for the server without a GUI.
Without actuator commands the vehicle falls onto the ground.

Install the shared contract first with `./config/install.sh` from the repository
root. Build and launch scripts read `~/.local/share/vtol26/config/vehicle.json`
using `~/.local/share/vtol26/config/validate_vehicle.py` and its adjacent
schema. There is no vehicle-path option. See
[config/README.md](../../config/README.md) for updates.

Preparation validates the installed file, snapshots it to
`simulation/flight_integration/build/vehicle.json`, and generates SDF mass,
diagonal inertia, CG and gravity inside `simulation/flight_integration/build/`.
Restart after editing the configuration. Force positions are relative to the CG
in FRD; the plugin converts to Gazebo's FLU body and ENU world axes. The initial
vehicle heading is north. Aerodynamics assume still air and ideal actuators.

## Actuator input

Publish `gz.msgs.Double_V` with exactly nine `data` entries to
`/model/controlled_drone/actuators`, in this order:

1. Left front motor command
2. Right front motor command
3. Rear motor command
4. Left rotor tilt, radians
5. Right rotor tilt, radians
6. Left ruddervator angle, radians
7. Right ruddervator angle, radians
8. Left aileron angle, radians
9. Right aileron angle, radians

Motor values use the JSON's linear thrust law, not PWM or RPM. Send continuously
(for example, 10 Hz): after 0.5 seconds without a valid command, the plugin uses
the configured disarmed values. Wrong-sized, nonfinite or out-of-range messages
immediately invalidate the previous command. Resetting simulation time also
invalidates it. Passive aerodynamic forces still apply while disarmed.

The Python SIL/HIL bridge publishes on
`/model/controlled_drone/actuators_normalized`: `gz.msgs.Actuators.normalized`
carries three motor values in `[0,1]` and six servo values in `[-1,1]`. The
bridge checks the PX4 packet age using MAVLink time sync, then stamps its Gazebo
output with the current simulation time. The plant checks both source age and
receive age, then inverts the normalization using the selected vehicle limits.

## Verification and remaining work

The headless tests exercise all nine controls with airflow, free fall, balanced
hover, shifted CG and invalid/stale commands. They compare Gazebo velocity and
angular-rate changes with the shared evaluator. Save detailed evidence with:

```sh
ctest --test-dir simulation/flight_integration/build -V --output-log simulation/flight_integration/build/plant-tests.log
```

This checks implementation agreement, not real-aircraft accuracy: configuration
values remain synthetic. The model uses STL visuals and a spherical collision;
the virtual controls are applied as forces and moments without articulated
joints.

Print-mesh origins and axes are corrected by visual assembly poses in the SDF.
See the [mesh notes](models/stallion_vtol/meshes/README.md) for provenance and
placement limits. These visual offsets do not change physical calibration.

The [closed-loop SIL test](../../controller/vtol_tests/gazebo_closed_loop.py)
uses the same Python bridge and PX4 profile 22001 as
[hardware HIL](../../docs/guides/hil_simulation.md). `run_hil.py` starts Gazebo,
forwards ground-station traffic and handles optional target commands.
`gazebo_sensor_model.py` samples Gazebo and generates the body-frame
magnetometer readings. `hil_bridge.py` translates sensors and actuator controls,
checks the PX4 profile and timestamps, and maps the nine actuator channels. In
SIL, two PTY pairs carry the HIL and companion links. On hardware those links
use USB and TELEM2. The constant world magnetic field, Gaussian magnetic sensor
noise (0.02/0.02/0.03 gauss standard deviation in body axes, matching PX4's
`sensor_mag_sim`) and GPS accuracy are synthetic sensor assumptions. The noise
keeps stationary magnetic samples from triggering PX4's stuck-sensor detector.

The stock X500 and the
[sensor-only profile 4500 diagnostic](../../controller/vtol_tests/gazebo_sensors.py)
use the `sitl-native` build. In profile 4500, PX4 receives IMU, pressure and GPS
through its native Gazebo bridge and simulates magnetic readings from Gazebo
truth.

Run the serial/Gazebo transport regression without a board:

```sh
simulation/flight_integration/build/venv/bin/python3 simulation/flight_integration/tests/hil_transport_test.py
```

This uses a simulated MAVLink board endpoint and saves evidence in
`simulation/flight_integration/build/hil-transport-test/`. Physical HIL and
actuator calibration still require hardware validation.

Validator calls use `~/.local/share/vtol26/config/venv/bin/python3`, created by
`./config/install.sh` with the dependencies in `config/requirements.txt`.

## Record a waypoint flight

With the SIL builds and the installed vehicle configuration in place, run this
from the project root:

```sh
controller/build/venv/bin/python3 controller/vtol_tests/gazebo_closed_loop.py --waypoint-demo
```

On the [Pixhawk HIL bench](../../docs/guides/hil_simulation.md), run
`./simulation/flight_integration/run-hil.sh` with one Pixhawk 6C on USB. The
desktop demo requests the same route with `--port <virtual-port> --waypoints`.
Desktop PX4 and the companion allocator fly a 0.30 m hover, 2.0 m north, 2.0 m
east, and back to the launch pad. The demo requires one second within 0.055 m of
each requested position in Gazebo, then PX4 landing and disarm. The recording
uses the run's measured Gazebo position and attitude at each video timestamp. A
second, headless Gazebo process renders the aircraft after the flight. The
renderer uses the saved waypoints to place the home (teal), north (amber) and
east (blue) pads and frame the route with a fixed camera. The overlay gives
displacement and height relative to launch. During landing the controller
continues to request descent until PX4 detects ground contact and low thrust.
The resulting positive-down setpoints and the measured ground position are both
visible in the trace.

The renderer uses Pillow, the DejaVu Sans font and an H.264-enabled FFmpeg. On
the project VM, Pillow and the font are provided by Ubuntu. When `ffmpeg` is
absent, install the optional encoder in the simulation environment:

```sh
simulation/flight_integration/build/venv/bin/python3 -m pip install imageio-ffmpeg
```

The runner prints its `controller/build/waypoint-flight-*` directory. It holds
`waypoints.mp4`, `result.json` with the requested and measured arrivals,
`waypoint-trace.csv` with commanded and measured NED offsets, and
`world/pose.csv` with timestamped positions and Gazebo world quaternions. To
render an existing successful flight again:

```sh
simulation/flight_integration/build/venv/bin/python3 simulation/flight_integration/render_waypoints.py /path/to/waypoint-flight-run
```

Replay the recorded targets through the standalone controller and compare its
predicted positions with the measured Gazebo trace.
[Dynamics model comparison](../dynamics_model/README.md#compare-a-sil-or-hil-flight)

## Repeat a SIL flight study

Use the installed vehicle, the desktop PX4/HIL build, the companion allocator
and Gazebo Harmonic. Build the native dynamics model in
`simulation/dynamics_model/build`. The campaign runs on Linux with the
controller's existing Python environment and uses its normal desktop closed-loop
entry point. The offline analysis requires Python 3.10+ and the native model. No
board or additional Python packages are required for the campaign.
[PX4 builds](../../controller/README_VTOL.md) ·
[Allocator](../../companion/allocator/README.md) ·
[Standalone model](../dynamics_model/README.md)

From the project root, use a new output directory for each campaign and
analysis.

```sh
study=simulation/flight_integration/build/my-study
controller/build/venv/bin/python3 simulation/flight_integration/experiments.py \
  --paths vertical forward-brake reference mirror climb-turn --seeds 42 87 \
  --steps 0.5 0.1 --model-seed 26 --probe-plane --out "$study/matrix"
python3 simulation/flight_integration/analyze_experiments.py "$study/matrix" \
  --out "$study/pad"
```

Each combination starts fresh PX4, allocator and Gazebo processes. Flights run
serially under the desktop runner's lock. The second seed reverses the interval
order. `--steps` controls how often the commanded path position changes along a
ramp. The bridge keeps its existing target broadcast rate. `--probe-plane` sends
one desktop-only fixed-wing transition request during a vertical hover hold and
captures the PX4 response. Its result is recorded separately from route
completion. A route passes after all measured arrivals, PX4 landing confirmation
and disarm. Use `forward-gentle` for the 0.20 m/s version of `forward-brake`.

`manifest.json` records cases and input hashes. `results.json` is updated after
each attempt. Each case retains Gazebo truth, requested positions, PX4 state,
allocator output, arrival evidence and a theoretical replay. The analysis
replays the same trace with flat-pad contact, checks matching inputs and writes
`flights.csv` and `phases.csv`. Tracking and model separation are in metres. The
run directories contain the full-resolution traces and plots. The consolidated
findings compare the baseline, the 52-family extended study and the hardware
bench.
[Flight experiment findings](../../docs/experiments/flight_experiment_findings.md) ·
[Study dependencies and reproduction](studies/2026-11-29/README.md)
