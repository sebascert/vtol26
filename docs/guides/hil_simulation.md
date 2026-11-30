# HIL simulation

Gazebo runs on the Linux host, PX4 on the Pixhawk 6C, and the allocator on the
Raspberry Pi. Run host commands from the project root on the Linux machine that
sees the Pixhawk USB device. If the simulator runs in a VM, the Pixhawk must
appear as a USB serial device inside the VM. Use QGroundControl on the simulator
host for the default setup. Remove propellers and keep motor and servo power
disconnected throughout the bench run.

## One-time configuration

1. Install the
   [simulator dependencies](../../simulation/flight_integration/README.md#gazebo-vtol-plant),
   including Gazebo Harmonic and the system Python bindings. Install the shared
   vehicle configuration and build the host simulator.

   ```sh
   ./config/install.sh
   ./simulation/flight_integration/build.sh
   ```

   The installer preserves an existing
   `~/.local/share/vtol26/config/vehicle.json`. Use that same file for the
   simulator, firmware and Pi image builds.

2. If the Pixhawk already has flight parameters you need, export them from
   QGroundControl before flashing or switching profiles.
   [Build and flash the Pixhawk](flash_pixhawk.md) and
   [flash the project Pi image](flash_raspberry_pi.md) using the same vehicle
   configuration. `./controller/build.sh firmware` defaults a board with no
   saved airframe to Stallion HIL **22001**. That profile sets `SYS_HITL=1`, USB
   MAVLink Config mode and TELEM2 at **230400 baud**. The Pi image starts the
   matching allocator at boot. Reuse these builds for repeat runs. Rebuild and
   reflash the affected components when their software or vehicle configuration
   changes. The November 27 bench fix was installed directly on the Pi. For a
   fresh SD card, build the image from source that includes the allocator fix.
   Earlier images can drop allocations when attitude targets change during a
   solve. The image generates HIL tuning with a 0.25 s prediction horizon.

   To check a cached firmware file, compare these two hashes on the build host.
   After flashing, `ver all` in the Pixhawk console should report the same **PX4
   git-hash**.

   ```sh
   git -C controller rev-parse HEAD
   python3 -c 'import json; print(json.load(open("controller/build/firmware/px4_fmu-v6c_default.px4"))["git_hash"])'
   ```

   **Previously configured Pixhawk only.** Flashing preserves an explicitly
   saved airframe. If switching from another airframe, connect QGroundControl
   directly by USB, open **Q icon → Analyze → MAVLink Console** and select the
   HIL airframe once.

   ```text
   param set SYS_AUTOSTART 22001
   param save
   reboot
   ```

3. [Wire TELEM2 to the Pi](connect_companion_uart.md#1-connect-the-wires) with
   both boards powered off. Use USB for the Pixhawk and a separate USB-C supply
   for the Pi.
4. In **QGroundControl → Settings → Comm Links → Auto-Connect**, disable
   **Pixhawk** and enable **UDP**. Quit QGroundControl once to release the USB
   port. The launcher uses USB and forwards QGroundControl traffic over loopback
   UDP port **14550**.
   [QGroundControl Comm Links reference](https://docs.qgroundcontrol.com/master/en/qgc-user-guide/settings_view/comm_links.html)

## Repeat a waypoint run

1. **Start with a fresh Pixhawk boot.** Confirm the previous run is disarmed,
   quit QGroundControl and stop the old launcher with Ctrl+C. Power-cycle the
   Pixhawk (disconnect and reconnect USB on this USB-powered bench) and wait for
   it to reappear. Restart the Pi allocator after the Pixhawk boots so it
   accepts the new PX4 timestamps. On the Pi, run:

   ```sh
   sudo systemctl restart vtol_allocator@vtol.service
   systemctl is-active vtol_allocator@vtol.service
   ```

   The service should report `active`. For
   [companion SSH access](../../companion/README.md#connect-to-the-companion),
   use `ssh vtol-companion` if configured, or `ssh vtol@192.168.76.2` over the
   direct Ethernet link.
2. **Start the bridge.** Run `./simulation/flight_integration/run-hil.sh` from
   the project root on the simulator host. Reopen QGroundControl with Pixhawk
   USB auto-connect disabled and UDP enabled. The bridge owns USB and forwards
   telemetry only while the launcher is running. Wait for `Waypoint: on pad` and
   `"ready": true` before checking PX4.
3. **Check PX4 on the pad.** In QGroundControl's **Analyze → MAVLink Console**,
   enter `commander mode offboard`, then `commander check`. Wait for
   `Preflight check: OK`. In `listener vehicle_status`, confirm `nav_state: 14`,
   `arming_state: 1` and `pre_flight_checks_pass: True`. In
   `listener vehicle_local_position`, check that `xy_valid`, `z_valid`,
   `v_xy_valid` and `v_z_valid` are all true and that position and velocity
   agree with the stationary pad. See the [pad checks](#sanity-checks) for the
   expected Pi link and output state.
4. **Arm normally.** Enter `commander arm` only after these checks pass. Confirm
   `arming_state: 2` and `Waypoint: hover`. Never force arm. The route commands
   a 0.30 m climb, 2 m north, 2 m east, a diagonal return and descent. Gazebo
   must measure one continuous second within 5.5 cm of each destination. If the
   vehicle stays on the pad or outputs stay inactive, use the
   [active=0 checks](#if-pso_control-reports-active0).
5. **Disarm and save the result.** At `Waypoint: landed`, enter
   `commander disarm`. Confirm `Waypoint: disarmed` and zero motor outputs, then
   stop the launcher. If the route aborts, request normal disarm and verify
   `arming_state: 1`. If PX4 refuses, use the bench recovery procedure under
   [troubleshooting](#overrides-and-troubleshooting). A passing
   `simulation/flight_integration/build/hil/waypoints.json` records five
   arrivals and `"passed": true`. An aborted route file cannot establish final
   disarm. Save it with `status.json`, `waypoint-trace.csv` and `pose.csv`, or
   select `--output-dir PATH` before the next run.

For the outcomes of the two armed bench attempts, see the
[physical HIL findings](../experiments/flight_experiment_findings.md#physical-hil).

## Sanity checks

- **Host, on the pad.** Look for `"ready": true`, increasing `imu`, `gps` and
  `controls` counts, and `Waypoint: on pad`. The counts include disarmed USB
  packets. Check the Pi separately on TELEM2.
- **Pixhawk, on the pad.** In the MAVLink Console,
  `listener vehicle_local_position` should show `xy_valid`, `z_valid`,
  `v_xy_valid` and `v_z_valid` all true. `mavlink status` should show received
  traffic from system **245**, component **191**, on `/dev/ttyS3` at **230400
  baud** with flow control off. The Pi sends a heartbeat even while waiting for
  targets. `pso_control status` should say `running, active=0`.
  `listener pso_actuator_outputs` should show `reason: 1` and zero for the first
  three controls (motors). This is the expected state before arming, including
  after selecting Offboard.
- **During the route.** Once armed in Offboard with a usable allocation,
  `pso_control status` changes to `active=1`. `listener pso_actuator_outputs`
  shows `active: True`, `reason: 0` and a nonzero `timestamp_sample`. Watch the
  launcher advance through `hover`, `north`, `east`, `return` and `touchdown`.
- **After disarm.** Confirm `arming_state: 1`, `active: False`, `reason: 1` and
  zero motor outputs.

## If pso_control reports active=0

In the **Pixhawk MAVLink Console**, capture these from the same attempt. If PX4
has already disarmed, also read the arming and mode-change messages in
QGroundControl. Disarming clears the fault latch and returns the reason to 1.

```text
listener pso_actuator_outputs
listener vehicle_status
```

Use `reason` in the first output to choose the next check.

- **1 — Outputs inhibited.** Check `arming_state` (1 disarmed, 2 armed),
  `nav_state` (14 Offboard), and `hil_state` (1 HIL). If PX4 stayed disarmed,
  run `commander check` and read the preflight failure in QGroundControl. For
  `Press safety button first`, use the Pixhawk's safety button with actuator
  power disconnected. If it armed and then disarmed, look for the first mode
  change or auto-disarm message. If armed in Offboard/HIL,
  `listener actuator_armed` should show `armed: True` with `lockdown`, `kill`,
  `termination` and `in_esc_calibration_mode` all false.
- **2 — State or setpoint unavailable.** Check `listener vehicle_local_position`
  for the four validity flags above and `listener vehicle_attitude` for fresh
  attitude. Check `listener trajectory_setpoint`,
  `listener vehicle_local_position_setpoint` and
  `listener vehicle_attitude_setpoint`. The waypoint sender must stay running.
  PX4 requires state and reference timestamps less than 250 ms old, a finite
  local position target and a valid attitude target quaternion.
- **3 — Waiting for a usable allocation.** Run `listener pso_allocation` twice.
  Look for advancing `timestamp_remote`, `protocol_version: 1`, source system
  245, component 191, and nine actuator values. If the topic is missing or the
  timestamp stops, check the [Pi service and UART](#pi-service-and-uart). If
  packets arrive, PX4 requires an allocation from the current arming period,
  receipt and echoed state age under 250 ms, actuator values within the vehicle
  limits, and position and attitude targets matching PX4's current setpoints.
- **4 — Fault latched.** PX4 had applied an allocation and then lost valid
  inputs or left an eligible state while armed. Capture the host phase, Pi logs
  and PX4 messages. A returning packet alone cannot clear the latch. Resolve the
  cause and disarm before a fresh run.

If `pso_control status` reports that the module is **not running**, verify the
custom firmware with `ver all`, then check `param show SYS_AUTOSTART` (22001)
and `param show SYS_HITL` (1). The HIL profile starts the module at boot.

### Pi service and UART

Run these on the **Pi**. The project image runs one allocator on `/dev/serial0`
at 230400 baud with `--pso-period-ms 20`.

```sh
systemctl status vtol_allocator@vtol.service --no-pager
systemctl show vtol_allocator@vtol.service -p ExecStart
sudo journalctl -u vtol_allocator@vtol.service -b -n 30 --no-pager
```

`Waiting for fresh PX4 state and pose targets.` is expected on startup. Once
state and targets are available, look for allocation JSON with advancing
`source_state_boot_ms`. If the Pi keeps waiting, use `mavlink status streams` on
the Pixhawk and check the TELEM2 instance for `LOCAL_POSITION_NED`, `ATTITUDE`,
`POSITION_TARGET_LOCAL_NED` and `ATTITUDE_TARGET` (configured at 50 Hz). If the
Pi produces allocations but PX4 receives none, check Pi TX to TELEM2 RX. If the
Pi receives no telemetry, check TELEM2 TX to Pi RX. Both boards need a common
ground. [TELEM2 wiring and link checks](connect_companion_uart.md)

## Overrides and troubleshooting

- **Pi SSH after a reflash.** Check the Ethernet cable and host interface if the
  Pi is unreachable. If SSH reports a changed host key, verify the new
  fingerprint on the Pi before replacing the entry for that host. Reflashing
  also clears installed login keys. Re-run `./companion/connect-companion.sh` to
  set up key login again.
- **USB detection.** On the simulator host, run
  `simulation/flight_integration/build/venv/bin/python3 -m serial.tools.list_ports -v`.
  Wait for the running firmware (`PX4 FMU v6C.x`) if the board shows up as a
  bootloader. With multiple boards or missing USB metadata, choose the device
  with
  `./simulation/flight_integration/run-hil.sh --port /dev/serial/by-id/YOUR_PIXHAWK --waypoints`.
  `--port` alone preserves bridge-only operation for external target senders.
  Use a path your account can read and write. For a busy port, check
  `sudo fuser -v /dev/serial/by-id/YOUR_PIXHAWK` and close its owner.
- **Other modes.** Add `--headless` for a host without a display. Use
  `--bridge-only` for an external target sender or `--target 0 0 -0.3` for fixed
  hover. A fixed target is absolute in PX4 local NED. Check its height against
  the pad and disarm manually at the end of the hover.
- **Wrong profile or no QGroundControl console.** The launcher exits on a
  mismatched `SYS_AUTOSTART` or `SYS_HITL`. With the launcher stopped,
  temporarily enable Pixhawk USB auto-connect in QGroundControl, connect
  directly and follow [one-time configuration](#one-time-configuration). Disable
  USB auto-connect and quit QGroundControl before restarting the launcher.
  Reopen QGroundControl for the UDP console.
- **No bridge readiness or controls.** With profile 22001 running,
  `mavlink status` and `mavlink status streams` should show USB in Config mode
  with `HIL_ACTUATOR_CONTROLS` and TELEM2 in Onboard mode at 230400 baud with
  flow control off. Initial clock synchronization can increment `rejected`.
  Check that the count stops rising while sensor and control counts advance.
- **Preflight fails on a stationary pad.** A ready bridge can coexist with a
  divergent PX4 estimate. If position, velocity or roll errors persist while
  Gazebo stays on the pad, keep the board disarmed, stop the bridge and repeat
  the fresh Pixhawk boot, allocator restart and preflight checks above.
- **Invalid position.** Check `listener estimator_gps_status`,
  `listener estimator_status_flags` and `listener vehicle_magnetometer`. Look
  for passing GPS checks, `cs_yaw_align: True` and recent magnetometer
  timestamps. `heading_good_for_control: False` can be normal on the ground.
- **Gazebo falls behind or the route aborts.** For a real-time pacing error, try
  `./simulation/flight_integration/run-hil.sh --headless` on the next run. For a
  route abort, read the launcher's `Waypoint: aborted` message or `error` in
  `waypoints.json`. Save these and `status.json` before reusing the output
  directory. If PX4 refuses a normal disarm while airborne in simulation, keep
  actuator power disconnected, stop the bridge, reboot the Pixhawk and confirm
  disarm before restarting from the pad.

Before returning the board to physical operation, restore the saved flight
airframe and parameters, set `SYS_HITL=0` and reboot with actuator power
disconnected. The Stallion HIL profile uses simulated outputs and synthetic
vehicle values. For a board-free rehearsal of this route, see the
[desktop waypoint demo](../../simulation/flight_integration/README.md#record-a-waypoint-flight).

To compare a recorded `waypoint-trace.csv` with the six-degree-of-freedom model,
replay the same timestamped targets offline.
[Dynamics model comparison](../../simulation/dynamics_model/README.md#compare-a-sil-or-hil-flight)

### Compare a named route on the bench

The HIL host and desktop SIL use the same route generator, arrival radius,
landing confirmation and disarm checks. Select a route with `--waypoints PATH`.
With the bench configured as above, the following records the vertical hover,
climb, descent and landing sequence to a fresh directory. Arming and disarming
on the hardware follow the operator procedure above.

```sh
./simulation/flight_integration/run-hil.sh --headless --waypoints vertical \
  --seed 42 --reference-step 0.5 --output-dir simulation/flight_integration/build/hil-vertical-42
python3 simulation/dynamics_model/run.py run \
  simulation/flight_integration/build/hil-vertical-42/waypoint-trace.csv \
  --seed 26 --flat-pad --out simulation/dynamics_model/build/hil-vertical-42-pad
```

Use the same route, reference interval, vehicle and sensor seed as the desktop
case. Compare errors within the same named phases using each run's elapsed time
and measured Gazebo truth. Record PX4 and companion versions along with the HIL
trace. The published desktop results give a bench comparison baseline.
[Baseline flight paths](../experiments/flight_experiment_findings.md#baseline-flight-paths)
