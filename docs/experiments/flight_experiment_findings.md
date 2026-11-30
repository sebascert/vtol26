# VTOL26 flight experiment findings

27–30 November 2026 · Desktop flight simulation, theoretical model and hardware
bench

## Core findings and improvements

1. **Give the controller the requested horizontal velocity.** On the fast
   shuttle, this guidance change (velocity feedforward) cut desktop return-leg
   error from **39.1 to 18.8 cm** across two sensor seeds. A fresh build
   repeated one seed and gave **40.8 to 17.9 cm**. The hardware effect remains
   untested.
   [Paired flights](flight_experiment_data/extended/feedforward-pairs.csv) ·
   [Fresh-build flights](flight_experiment_data/reproduction/flight-summary.csv)
2. **Slow the shuttle when accuracy matters more than time.** Halving the
   requested speed from 0.40 to 0.20 m/s cut whole-route error by **42%** (23.9
   to 14.0 cm) and added **10.5 s**. Shortening the interval between path
   updates improved only three of ten comparisons.
   [Baseline flights](flight_experiment_data/baseline/flights.csv)
3. **Use the recorded launch heading and model the landing pad.** The correct
   starting heading reduced the average gap between the model and the desktop
   flight from **24.0 to 17.7 cm** over 14 recordings. Adding pad support
   reduced separation **after landing from 33.5 to 1.9 cm** over 22 flights.
   [Heading comparison](flight_experiment_data/extended/initial-heading.csv) ·
   [Ground comparison](flight_experiment_data/baseline/flights.csv)
4. **The model misses the difference between nose-first and tail-first flight.**
   At the same speed, desktop tracking error was **11.2 cm nose-first** and
   **41.3 cm tail-first**. Theory predicted about **46 cm both ways**. Guidance
   requests and front-motor tilt differed, even though the allocator reproduced
   all nine commands across 4,709 replayed baseline solves.
   [Directional flights](flight_experiment_data/extended/directional-legs.csv) ·
   [Allocator replay](flight_experiment_data/extended/matched-summary.csv)
5. **The bench verified hover. A full hardware route and plane mode remain
   open.** Both hardware runs held hover and timed out at the north waypoint.
   Only 4/8 desktop routes finished with wind switched on after hover. None of
   nine theoretical missions sustained the required wing support.
   [Physical HIL](#physical-hil) · [Wind trials](#wind-timing-and-faults) ·
   [Transition tests](#fixed-wing-transition)

**Reading the numbers.** _Tracking error_ measures how far a flight was from its
commanded path. _Model–SIL separation_ measures how far the two simulated
flights were from each other at the same times. Both use root-mean-square (RMS)
distance in three dimensions. A lower number means a closer match to the named
reference. [Glossary](#glossary)

[Study coverage](#how-to-read-the-results) ·
[Baseline routes](#baseline-flight-paths) ·
[Guidance and path tests](#direction-guidance-and-flight-paths) ·
[Allocator and physics](#allocator-dynamics-and-contact) ·
[Reproduction](#reproduction-and-evidence)

## How to read the results

In **software-in-the-loop (SIL)**, PX4 guides the flight, the companion
allocator chooses nine actuator commands, and Gazebo calculates how the aircraft
moves. The **standalone theoretical model** flies the recorded requests with its
own guidance and the same nominal allocator tuning. Both simulations use a
synthetic 4.0 kg aircraft and related force equations. In **hardware-in-the-loop
(HIL)**, a physical Pixhawk and Raspberry Pi run the control software while
Gazebo still supplies the aircraft motion.
[Replay inputs](flight_experiment_data/extended/replay-inputs.json)

| Run set                 | Coverage                                                                                                                                                                                       |
| ----------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Physical HIL, 27 Nov    | Two armed waypoint attempts and a separate prediction-horizon trial.                                                                                                                           |
| Baseline SIL, 28 Nov    | **22/22** took off, held five waypoints, landed and disarmed. Five paths, two sensor seeds and two reference intervals accounted for 20 flights. Two more flew the slower shuttle.             |
| Extended SIL, 29–30 Nov | **120/161** completed and disarmed. Another 32 supplied a partial trajectory and nine stopped before comparison. These 161 include 38 attempts after the study resumed, of which 25 completed. |
| Standalone model        | 135 primary and 57 additional combinations of case, setting and seed, with some baselines in both sets. Nine separate missions tested transition demands.                                      |
| Fresh-build SIL check   | Two additional flights completed, one baseline and one with velocity feedforward. They are separate from the 161 extended attempts.                                                            |

Of **52 experiment families**, 46 were executed. Four had partial results
because calibration, electrical power or fixed-wing evidence was missing (37,
40, 49 and 50). Two required a connected hardware bench (51 and 52). Families
can share flights. Of the 41 incomplete extended attempts, 26 timed out at a
waypoint, eight stopped on the pad, two lost the remote logging connection, two
stopped during input-loss tests, two exceeded host timing limits and one ran out
of time to hold position. The total includes deliberate faults and stress tests.
[Family-by-family ledger](flight_experiment_data/extended/experiment-ledger.csv)
· [All extended attempts](flight_experiment_data/extended/flight-summary.csv)

## Baseline flight paths

Each row averages two flights (sensor seeds 42 and 87) using a 500 ms reference
interval. The errors cover takeoff through the touchdown hold. Duration ends at
disarm.

| Route                               | SIL tracking (cm) | Theory tracking (cm) | Model–SIL separation (cm) | Duration (s) |
| ----------------------------------- | ----------------: | -------------------: | ------------------------: | -----------: |
| Vertical hover, climb and descent   |               4.0 |                 11.1 |                       8.2 |         22.0 |
| North, east, diagonal return        |              14.2 |                 19.9 |                       9.6 |         59.0 |
| South, west, diagonal return        |              14.8 |                 19.7 |                       8.4 |         60.0 |
| Climbing turn and descending return |              17.5 |                 24.1 |                      11.9 |         35.5 |
| 2.4 m out and back at 0.40 m/s      |              23.9 |                 35.9 |                      21.1 |         31.5 |
| Same shuttle at 0.20 m/s            |              14.0 |                 22.6 |                      12.6 |         42.0 |

The slower shuttle also reduced reverse-leg error from 41.0 to 21.6 cm.
Shortening the ramp interval from 500 to 100 ms increased median SIL error by
0.27 cm. Both settings transmitted commands about 50 times per second. All
18,023 position samples overlapped the theoretical replay. Across 110 accepted
holds, the largest measured error was 5.496 cm against a 5.5 cm limit.
[Individual flights](flight_experiment_data/baseline/flights.csv) ·
[Phase errors](flight_experiment_data/baseline/phases.csv) ·
[Comparison plots](flight_experiment_data/baseline/comparison.pdf)

## Direction, guidance and flight paths

### Horizontal velocity feedforward

Family 32 gave PX4 the horizontal velocity requested along the path in addition
to the position target. All eight baseline/changed pairs completed. Whole-route
tracking improved in seven. Each row averages two sensor seeds, 601 and 709. The
vertical control route requested zero horizontal speed.
[Paired flights](flight_experiment_data/extended/feedforward-pairs.csv)

| Route            | Baseline SIL tracking (cm) | With feedforward (cm) |
| ---------------- | -------------------------: | --------------------: |
| Fast shuttle     |                       23.3 |                  11.3 |
| Mirrored route   |                       15.0 |                   5.2 |
| Vertical control |                        4.1 |                   4.1 |
| Diagonal route   |                       28.9 |                  10.5 |

On the fast return, the model replayed the velocity requests recorded by PX4.
Its tracking error fell from **46.4 to 8.8 cm**, a larger gain than the **39.1
to 18.8 cm** measured in SIL. Both flights followed the route more closely, yet
their separation grew from **8.8 to 12.7 cm**. The separate seed-601 repeat gave
46.0 to 9.6 cm in theory and 40.8 to 17.9 cm in SIL.
[Recorded-velocity replay](flight_experiment_data/extended/observed-velocity-replay.csv)
·
[Fresh-build replay](flight_experiment_data/reproduction/observed-velocity-replay.csv)

### Direction, speed and arrival

- **Flying tail-first (13–14).** Of 25 directional routes, 22 completed. In all
  13 paired forward and rearward flights, the tail-first leg had higher SIL
  error, including when the launch heading was turned 180°. Median model–SIL
  separation was 37.4 cm nose-first and 6.9 cm tail-first.
  [Directional legs](flight_experiment_data/extended/directional-legs.csv)
- **Lag at the turn (1–5).** On fast seed 42, the aircraft lagged the command by
  10.6 cm outbound and 50.3 cm on return in the middle half of each leg. After
  the command reached the endpoint, the aircraft took 0.31 s outbound and 1.63 s
  on return to enter the arrival radius. The analysis aligned 100 leg starts and
  measured 990 combinations of flight phase and actuator channel. Weighting
  samples by elapsed time changed RMS by at most 0.1 cm.
  [Leg measurements](flight_experiment_data/extended/leg-windows.csv) ·
  [Reversal plot](flight_experiment_data/extended/reversal.svg)
- **Speed and command shape (15–17).** With takeoff and touchdown fixed, one
  shuttle at each of 0.20, 0.30 and 0.40 m/s gave reverse errors of 22.0, 30.7
  and 41.1 cm and durations of 43, 35 and 31 s. At equal travel time, jumping
  straight to the next target timed out at the first forward hold. Linear and
  smooth ramps completed. Overall, 5/7 reversal, 7/7 speed or leg-length, and
  5/7 command-shape trials completed.
  [Flight phases](flight_experiment_data/extended/phase-summary.csv)

### Takeoff, hover, curves and landing

Takeoff completed in 5/6 trials, hover in 5/6 and combined horizontal and
altitude changes in 2/2 (families 18–20). The first long hover allowed exactly
20 s both to reach the target and to hold there for 20 s. Allowing extra time to
reach it produced the full hold and disarm at the original 5.5 cm limit.
[Flight phases](flight_experiment_data/extended/phase-summary.csv)

For families 21–24, 21/22 geometry routes, 1/2 yaw routes and 4/4 landing or
interrupted-descent routes completed. Both rearm cases passed, including two
cycles in one session. All four continuous circle and figure-eight routes passed
their 28 timed intermediate waypoints. With a measured stop at every waypoint,
three of four routes completed. One figure eight missed its last curve hold.
[Passage records](flight_experiment_data/extended/scheduled-passages.csv) ·
[Heading and altitude](flight_experiment_data/extended/attitude-phases.csv)

| Curve, complete flights only | SIL tracking, stops / fly-throughs (cm) | Theory tracking, stops / fly-throughs (cm) |
| ---------------------------- | --------------------------------------: | -----------------------------------------: |
| Circle                       |                             22.1 / 34.6 |                                28.4 / 43.3 |
| Figure eight                 |                             25.1 / 37.8 |                                29.9 / 41.0 |

Two earlier circles accidentally stopped at a scheduled fly-through because of
numerical rounding. After allowing a rounding difference of 10⁻¹² m when
comparing commanded endpoints, both repeats flew every scheduled passage. The
separate 5.5 cm test still governed measured holds.
[Curve traces](flight_experiment_data/extended/curve-traces.csv) ·
[Passage audit](flight_experiment_data/extended/scheduled-passages.csv)

## Allocator, dynamics and contact

**Where the commands diverged (6–8, 10–12).** Across four flights, all nine
actuator commands matched exactly when the particle swarm optimizer (PSO)
replayed 4,709 recorded solves. The two guidance systems nevertheless requested
positions a median 4.7 cm apart outbound and 30.9 cm apart in reverse on the
north-facing shuttle. On fast outbound legs, the 95th percentile of average
front-motor tilt was 17.6–31.0° in SIL and at most 0.06° in theory.
[Matched solver inputs](flight_experiment_data/extended/matched-summary.csv) ·
[Front tilt](flight_experiment_data/baseline/direction.csv)

Across 13 optimizer seeds, fast-return model–SIL separation ranged from 7.11 to
7.91 cm. PX4’s estimated position was within 1.2–3.0 cm RMS of Gazebo across
16,106 aligned route samples. Substituting all estimated state inputs changed
median achieved force by 0.193 N on one reverse leg. The study also compared
16,927 allocations along the command path and examined the individual terms in
the optimizer’s score.
[Position estimates](flight_experiment_data/baseline/estimator.csv) ·
[Command path](flight_experiment_data/extended/channel-chain.csv) ·
[Optimizer scores](flight_experiment_data/extended/pso-cost.csv)

**Which optimizer settings mattered (25–31).** Small, standard and large search
budgets took median 0.62, 2.43 and 19.31 ms on the study computer. In the
baseline flights, the 95th-percentile solve time was 2.90–3.06 ms. Larger-budget
restarts covered 336 solves. Changing the starting commands, search radius or
objective weights gave fast-return errors of 45.6–46.3 cm in theory. Increasing
the prediction horizon from 0.25 to 0.50 s had a much larger effect, worsening
error from 46.2 to 168.4 cm. Two of three SIL horizon trials completed. Limiting
how quickly tilt could change gave 46.1 cm in theory, and its dedicated SIL
flight timed out.
[Tuning sweeps](flight_experiment_data/extended/offline-conditions.csv) ·
[Search variants](flight_experiment_data/extended/offline-additional.csv)

**How long the physics prediction held (9, 33–34).** Replaying applied commands
on two still-air flights gave median endpoint errors of 0.0002 mm after one
physics step, 0.004 mm after 20 ms and 0.03 mm after 250 ms. Over a full leg the
independent simulation drifted by up to 15.417 m. Using the recorded force and
orientation instead reproduced the endpoint to the reported precision. Maximum
integration steps of 5, 2.5 and 1.25 ms gave reverse tracking errors of 46.2,
46.0 and 46.4 cm respectively. The study also ran three analytical checks and
four original MATLAB force cases in Octave. All four legacy cases matched hand
calculations.
[Physics rollouts](flight_experiment_data/extended/native-wrench-replay.csv) ·
[Integration steps](flight_experiment_data/extended/plant-rollouts.csv) ·
[Legacy force checks](flight_experiment_data/extended/legacy-octave.csv)

**Which aircraft measurements matter (35–37).** Moving the assumed center of
gravity 15 mm forward gave 168.4 cm reverse error with the original allocator
geometry and 46.1 cm when both used the shifted geometry. The study also varied
mass by ±8% and inertia by ±20%. An 80 ms motor lag, servo deadband and a left
tilt bias gave 46.5, 47.3 and 50.0 cm respectively. Reducing one motor’s thrust
coefficient by 4% gave 95.5 cm. These are sensitivity tests using assumed
values.
[Vehicle and actuator variations](flight_experiment_data/extended/offline-conditions.csv)

At 0.40 m/s rearward, changing vertical speed from −1 to +1 µm/s made the
equations jump from −0.386 to +0.402 N of vertical aerodynamic force. A periodic
lift curve removed the jump and reduced theoretical reverse tracking error from
about 46.2 to 44.0 cm. The aircraft’s lift in reverse airflow remains
unmeasured.
[Force probes](flight_experiment_data/extended/reverse-polar-forces.csv) ·
[Paired replays](flight_experiment_data/extended/reverse-polar-phases.csv)

**Landing contact and energy (38, 40).** Adding ground support reduced
whole-flight model–SIL separation from 13.4 to 11.0 cm over the baseline
flights. In one fast case, separation after landing was 28.7 cm with free
flight, 1.7 cm with upward pad support and 1.4 cm with added friction (assumed
coefficient 0.3). The 152 airborne traces record cumulative motor commands and
actuator travel (how far each actuator was commanded to move). Converting this
effort to electrical energy requires power measurements or a calibrated power
model. [Contact tests](flight_experiment_data/extended/offline-conditions.csv) ·
[Actuator use](flight_experiment_data/extended/actuation-proxies.csv)

## Wind, timing and faults

**Wind and landing gear (39).** Seven of 20 SIL trials completed. The starting
condition changed the outcome.
[Wind observations](flight_experiment_data/extended/wind-pad-observations.csv) ·
[Flight outcomes](flight_experiment_data/extended/flight-summary.csv)

| Wind condition                          | Completed | Observation                                                                                                                           |
| --------------------------------------- | --------: | ------------------------------------------------------------------------------------------------------------------------------------- |
| Still air                               |       2/2 | Both routes completed.                                                                                                                |
| Wind from startup, standard pad contact |       0/8 | The model rested on a single sphere and rolled to 180° before starting the route.                                                     |
| Same wind switched on after hover       |       4/8 | Both routes completed in steady southward wind and in an east–west gust. Neither route finished in steady northward or eastward wind. |
| Wind from startup, four modeled feet    |       1/2 | Both launched without pad roll. Only the southward-wind flight completed.                                                             |

The tests used wind of 2 m/s, or a gust peaking at 2 m/s. For the four completed
after-hover routes, adding the prescribed wind at its measured start time in
theory increased mean model–SIL separation from 21.7 to 29.0 cm. The actual
landing-gear dimensions and wind response remain unmeasured.
[Matched wind replays](flight_experiment_data/extended/condition-matched-replays.csv)

**Sensor, message and actuator limits (41–43, 45–46).** Completed flights
numbered 4/6 with sensor changes, 6/9 with delayed or irregular messages, 2/4
with missing or reordered packets, 2/3 under computer load or timing changes,
and 1/3 with individual actuator restrictions. Twenty bridge replays checked
packet acceptance at four flight phases. Delaying state or target inputs by 30
ms produced median differences between their timestamps of +40 or −40 ms
respectively. Positive means the state was older. Both flights timed out. Of
four delayed-input cases, only the target delay alternating between 0 and 60 ms
completed.
[Input timestamps](flight_experiment_data/extended/solver-input-timing.csv) ·
[Timing trials](flight_experiment_data/extended/timing-summary.csv) ·
[Packet tests](flight_experiment_data/extended/packet-boundaries.csv)

**Signal interruptions (44).** Twenty trials briefly interrupted either the
allocator or the position requests during hover, outbound flight, return or
touchdown. Eight recorded a latched fault (PX4 reason 4), and 14 had
independently confirmed final disarm. In established hover on one sensor seed,
both 160 ms interruptions completed the route. Both 320 ms interruptions
triggered the fault and the aircraft was still armed and airborne when
observation ended. Earlier baseline loss tests recorded safe outputs, landing
and fault clearance on disarm for both interrupted sources.
[Fault outcomes](flight_experiment_data/extended/fault-summary.csv) ·
[Flight state at interruption](flight_experiment_data/extended/fault-input-validation.csv)

## Fixed-wing transition

**PX4 mode requests (47).** A request to switch to plane mode on the pad, in a
hold, during climb or during landing produced no observed fixed-wing state.
Aircraft profile 22001 selects multicopter guidance and landing detection.
During the earlier hover request, PX4 still reported rotary-wing operation and
its MAVLink VTOL state was 0 (undefined).
[Mode requests](flight_experiment_data/extended/transition-requests.json)

**Wing support (48–50).** The theoretical trim grid tested 15 airspeeds from 0
to 24 m/s. Maximum modeled aerodynamic support was 55.2% of the aircraft’s
weight at 12 m/s and 71.8% at 24 m/s. A successful transition required 90%
support while staying within ±0.6 m/s of the requested airspeed and ±0.25 m of
the requested height for three seconds. None of nine synthetic missions met that
criterion. None ended within 5.5 cm of pad height. Plane-mode flight, return to
hover and subsequent landing remain open.
[Trim grid](flight_experiment_data/extended/trim.csv) ·
[Nine missions](flight_experiment_data/extended/transition-results.csv)

## Physical HIL

On 27 November the companion produced over 1,000 allocations. The longest
observed gap was 86 ms. Both armed bench attempts held hover for one second
within 5.5 cm. Both timed out on the north hold, where the first flight
oscillated 20–30 cm in height. The last independent disarm check preceded the
second attempt. Neither attempt verified a completed route through landing and
disarm. A separate 0.50 s prediction-horizon trial triggered a roll failsafe,
and the bench returned to 0.25 s.

For families 51–52, imposing an 86 ms delay on desktop SIL caused a timeout at
the _initial hover_, one waypoint earlier than on the bench. The largest
observed gap alone does not reproduce the hardware timing sequence. A connected
Pixhawk and Raspberry Pi were unavailable for a matched repeat or a comparison
across restarts.
[Desktop timing trial](flight_experiment_data/extended/timing-summary.csv) ·
[Study verification](flight_experiment_data/extended/verification.json)

## Reproduction and evidence

The baseline commands are in `simulation/flight_integration/README.md`. The
extended study software, dependencies and instructions are in
`simulation/flight_integration/studies/2026-11-29/README.md`. The study checked
123 saved outcomes by file hash, hashed 2,114 raw files and passed three
standalone dynamics, six Gazebo and five companion regression checks.
[Baseline figures](flight_experiment_data/baseline/comparison.pdf) ·
[Extended figures](flight_experiment_data/extended/flight-experiments.pdf) ·
[Verification record](flight_experiment_data/extended/verification.json)

Raw runs on `itesm` are under `simulation/flight_integration/build/` in
`flight-study-zqjpAf31/` (baseline), `extended-20261129/` (extended study) and
`extended-source-check-lgzU686m/validation/` (fresh-build repeat).

## Glossary

[Flight and paths](#flight-and-paths) ·
[Simulation and hardware](#simulation-and-hardware) ·
[Control and timing](#control-and-timing) ·
[Aircraft physics](#aircraft-physics) ·
[Measurements and evidence](#measurements-and-evidence)

### Flight and paths

- **Airspeed and ground speed.** Airspeed is speed relative to the surrounding
  air. Ground speed is speed relative to the ground. Wind can make them differ
  on the same path.
- **Armed, disarmed and rearm.** Armed means the controller permits motor
  commands. Disarm removes that permission. Rearm enables it again for another
  flight. The land detector separately reports whether the aircraft is on the
  ground.
- **Heading, yaw, roll and attitude.** Heading is the compass direction the nose
  points. Yaw turns the nose left or right. Roll tilts the aircraft sideways.
  Attitude is its overall orientation.
- **Hover, takeoff, landing and touchdown.** Hover holds position in the air.
  Takeoff leaves the pad, landing is the descent and settling process, and
  touchdown is contact with the pad. In an established hover the aircraft has
  already reached and held its hover target.
- **Leg, phase, shuttle and reversal.** A leg joins successive waypoints. A
  phase is a part of the flight such as climb, hold or return. A shuttle goes
  out and back. At a reversal it changes direction. Outbound and return describe
  the route. Nose-first and tail-first describe movement relative to the
  aircraft’s heading.
- **Mirrored route and vertical control.** A mirrored route reflects the path
  directions. The vertical control is a comparison flight with no commanded
  horizontal motion, so horizontal feedforward contributes zero.
- **Multicopter, rotary-wing and fixed-wing.** A multicopter uses several rotors
  to support its weight. PX4 reports this as rotary-wing operation here. In
  fixed-wing or plane mode, forward airflow over the wing is intended to support
  the aircraft.
- **VTOL, transition and wing-borne flight.** VTOL means vertical takeoff and
  landing. In this project a forward transition transfers support from the
  rotors toward the wing. A back-transition returns to rotor-supported hover.
  Wing-borne flight means the wing carries most of the weight.
- **Waypoint, arrival radius, hold and fly-through.** A waypoint is a target
  position. A measured hold requires staying inside its arrival radius for a
  specified time. A timed fly-through advances the command on schedule. A
  timeout means the test’s time allowance expired.

### Simulation and hardware

- **Bridge, MAVLink and packet.** The bridge exchanges messages between the
  simulator and flight controller. MAVLink (Micro Air Vehicle Link) is the
  message protocol they use. A packet carries a message. MAVLink VTOL state 0
  means the reported flight mode is undefined.
- **Companion and Raspberry Pi.** The companion is the computer running the
  allocator alongside the flight controller. A Raspberry Pi fills that role on
  the hardware bench.
- **Gazebo and simulated truth.** Gazebo computes motion, ground contact and
  sensor readings. Its calculated aircraft position is the reference for the SIL
  trajectory and for checking PX4’s position estimate.
- **Hardware-in-the-loop (HIL) and bench.** The bench connects real control
  computers to a simulated aircraft. It exercises hardware timing while Gazebo
  supplies flight physics.
- **MATLAB and Octave.** MATLAB is the computing language of the original force
  equations. Octave can run those equations and was used to check them against
  hand calculations.
- **PX4, Pixhawk and aircraft profile.** PX4 is the flight-control software.
  Pixhawk is the board running PX4 on the bench. An aircraft profile, such as
  22001, chooses the software and settings PX4 starts for a vehicle.
- **Software-in-the-loop (SIL) and host.** In SIL, the flight controller,
  companion software and simulated aircraft run on a computer. The _host_ is
  that computer. Host timing limits check whether the computer keeps up with the
  test.
- **Standalone or theoretical model.** An independent program that calculates
  how the modeled aircraft moves under its own guidance and allocation.
  _Offline_ means it can run from stored inputs without a live PX4 or Gazebo
  session. _Synthetic_ means the aircraft parameters or conditions were
  specified for simulation.

### Control and timing

- **Actuator, channel and front-motor tilt.** An actuator changes the forces on
  the aircraft. A channel carries one command. The allocator has nine channels
  for three motors, two motor-tilt servos and four control surfaces that
  redirect airflow. Front-motor tilt changes the direction of front-rotor
  thrust.
- **Allocator, allocation and solve.** The allocator chooses a combination of
  actuator commands to meet the flight controller’s request. One solve is one
  search for that combination. The resulting set of commands is an allocation.
- **Estimator, state and target.** The estimator uses sensor readings to infer
  state, including position, orientation and velocity. A target or demand
  describes what the controller wants the aircraft to do.
- **Guidance, reference and setpoint.** Guidance turns a requested path into
  control targets. The reference is the requested path over time. A setpoint is
  a particular requested value, such as position, yaw or velocity, at a given
  time.
- **Horizontal velocity feedforward.** The controller receives the intended
  horizontal speed and direction along with the target position. This lets it
  act on requested motion before a position error accumulates.
- **Latched fault, reason 4 and failsafe.** A latched fault stays active after
  the condition that triggered it has passed. PX4’s allocator-output reason 4
  reports that latch. A failsafe is a protective controller response. The bench
  recorded a protective response to roll.
- **Motor lag, servo deadband and tilt bias.** Lag is a delay in motor response.
  A servo sets an angle. Deadband is a range of small changes it does not
  respond to. Tilt bias is an angle offset. A tilt rate limit caps how quickly
  the angle can change.
- **Particle swarm optimization (PSO) and tuning.** PSO tries groups of
  candidate actuator commands and favors those with better scores. The search
  budget sets how much work a solve can do. Search radius sets how far
  candidates can vary around the starting commands. Objective weights set the
  importance of individual parts of the score. Tuning selects these settings.
- **Prediction horizon.** How far ahead the allocator predicts the effects of a
  candidate command when scoring it. The report compares 0.25 s with 0.50 s.
- **Ramp, step and reference interval.** A step requests the next target
  immediately. A ramp moves the target over time, at a constant rate for a
  linear ramp or with gradual starts and stops for a smooth ramp. The reference
  interval sets when the requested position advances. The same position may be
  transmitted many times between advances.
- **Timestamp, delay and interruption.** A timestamp records when an input was
  generated or observed. Delay makes a received value older. An interruption
  temporarily removes the signal. State and target can have different ages in
  the same solve.

### Aircraft physics

- **Aerodynamic force, lift and wing support.** Airflow exerts force on the
  aircraft. Lift is the component perpendicular to the airflow. The study’s
  wing-support percentage compares the upward aerodynamic force with the
  aircraft’s weight.
- **Calibration, nominal value and sensitivity.** Calibration uses measurements
  to set model parameters. A nominal value is the study’s standard assumption. A
  sensitivity test changes an assumption to measure its effect on the result.
- **Center of gravity (CG), geometry and inertia.** The center of gravity is the
  balance point. Allocator geometry describes the actuators’ positions and
  directions relative to the aircraft. Inertia describes how strongly the mass
  distribution resists changes in rotation.
- **Force, power and energy.** Force changes the motion of a mass. Electrical
  power is the rate of energy use. Energy consumed is power accumulated over
  time. A motor command records what was requested and needs calibration to
  estimate power.
- **Ground contact, pad support and friction.** The pad is the modeled landing
  surface. Contact supplies an upward force that prevents the aircraft from
  falling through it. Friction resists sliding along it. The friction
  coefficient controls the modeled strength of that resistance. Free flight
  omits pad support.
- **Physics step, integration step and rollout.** A step is one small advance in
  simulated time. Integration updates velocity and position using forces over
  each step. A rollout repeats those updates from a chosen starting state to
  predict a trajectory.
- **Reverse airflow and periodic lift curve.** In tail-first motion, air
  approaches the aircraft from the rear. A lift curve maps airflow angle to
  predicted lift. A periodic curve gives the same value when equivalent angles
  differ by a full revolution.
- **Thrust and thrust coefficient.** Thrust is the force a powered rotor
  produces. The thrust coefficient sets how much force the model predicts for a
  given rotor speed.
- **Trim and trim grid.** Trim is a condition in which forces and turning
  effects balance for steady flight. The trim grid examines candidate actuator
  settings at a range of airspeeds to estimate the support available.
- **Wind direction and gust.** Wind directions here name where the air moves.
  Southward wind blows toward the south. A gust varies over time, as in the
  alternating east–west test.

### Measurements and evidence

- **Baseline, changed condition and matched pair.** The baseline is the
  comparison setting. A pair runs the baseline and a changed setting on the same
  route and sensor seed so their outcomes can be compared.
- **Experiment family and attempt.** A family groups tests of one question, such
  as the effect of wind. An attempt is one run. The same recorded run can answer
  several questions.
- **File hash and regression check.** A hash is a fingerprint of a file’s
  contents. Matching hashes check that saved records agree byte for byte. A
  regression check exercises known behavior again after a change.
- **Fresh build, replay and reproduction.** A fresh build compiles the software
  again. A replay feeds recorded inputs into a model or solver. A reproduction
  repeats an earlier comparison to see whether its finding holds again.
- **Mean, median and 95th percentile.** The mean is the arithmetic average. The
  median is the middle value after sorting. About 95% of observations fall at or
  below the 95th percentile.
- **RMS, tracking error and model–SIL separation.** Root-mean-square (RMS)
  distance squares each three-dimensional position error, averages those squares
  and takes the square root. Larger errors therefore weigh more. Tracking
  compares a trajectory with the requested path. Separation compares the two
  simulated trajectories at shared times.
- **Sample, trajectory and time weighting.** A sample is one recorded
  observation. A trajectory is the sequence of positions over time. Time
  weighting gives each error a weight proportional to the time it represents.
- **Seed.** A number that initializes a repeatable sequence of random values.
  The sensor seed controls simulated sensor variation. A separate optimizer seed
  controls the PSO search. Reusing the sensor seed alone does not reproduce
  every live solve.
- **Tolerance and rounding.** A tolerance specifies how much difference a check
  accepts. Numerical rounding occurs because a computer stores numbers with
  finite precision. In the curve tests, commanded endpoints and measured
  aircraft positions had separate tolerances.
- **Units.** Distance uses metres (m), centimetres (cm) and millimetres (mm).
  Time uses seconds (s) and milliseconds (ms). Speed uses metres per second
  (m/s) or micrometres per second (µm/s). Kilograms (kg) measure mass, newtons
  (N) measure force, and degrees (°) measure angles. The symbol ± gives the
  allowed or tested change in either direction.
