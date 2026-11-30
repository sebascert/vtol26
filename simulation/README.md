# VTOL26 simulations

| Question                                               | Environment                                        | Inputs and results                                                                                                                                                    |
| ------------------------------------------------------ | -------------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| How does the theoretical controller move the aircraft? | [Dynamics model](dynamics_model/README.md)         | Timed NED paths, quaternion rigid-body dynamics and a bundled copy of the companion PSO. Produces state and actuator histories, plots and SIL/HIL comparison metrics. |
| How does the complete flight stack behave?             | [Flight integration](flight_integration/README.md) | Gazebo Harmonic, PX4 and the companion allocator. Desktop SIL and Pixhawk HIL record the same launch-relative waypoint trace.                                         |

The dynamics model, Gazebo and the flight stack all use the installed vehicle
configuration. Once it is installed, the theory directory can be copied and
built on its own. It includes the evaluator, optimizer and a recorded SIL
flight. Replay compares the compiled vehicle hash with the recording snapshot
when available. [Standalone build and replay](dynamics_model/README.md) ·
[Flight configuration](../config/README.md)

Gazebo now builds in `simulation/flight_integration/build/`. Existing outputs in
`simulation/build/` can still be inspected. The `models` symlink preserves mesh
references in previously generated Gazebo worlds.
