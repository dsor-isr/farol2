# Simulation configuration and integration

See the [README](../README.md), complete [template](../config/sim.yaml) and
[model equations](model.md). The template covers both nodes and conditional
actuator/sensor choices; its numbers are illustrative.

## Vehicle model

Use positive mass and a symmetric positive-definite inertia tensor about CG.
Inertia accepts 3 diagonal or 9 row-major entries. Added mass and linear damping
accept 6 diagonal or 36 row-major entries and must be symmetric positive
semidefinite. Quadratic damping is nonnegative diagonal. Component order is
u,v,w,p,q,r. `active_dofs` contains unique indices 0..5 and defines constrained
water-relative motion; initial velocity must respect it after any ground-to-water
conversion. CG/CB offsets are body metres. Displaced volume is m³; positive
`sphere_radius` enables the simplified near-surface immersion model.

Initial position is local north/east/down relative to the geographic origin.
`initial_state.velocity_reference` chooses whether the configured body velocity
is water- or ground-relative. Initial RPY and p/q/r use radians and rad/s.
Published ground-truth orientation/rates instead use degrees and degrees/s.

## Actuators and TF readiness

Thruster `frames` order must match RPM arrays and allocation. Their TF origins
provide moment arms; local +X supplies force direction. Frame names get the
vehicle prefix. Geometry waits for **all** listed thruster and mounted sensor
transforms before any physics/sensor output; successful geometry is cached.
The simulator publishes world-to-body pose, not the static mount tree.

All thrusters share one parameter set. Choose `polynomial` with signed forward/
reverse triples `[a,b,c]`, or `propeller` with thrust coefficient, diameter, pitch
and scale. Zero RPM gives zero force. Bounds must be ordered; deadzone, delay and
pole are nonnegative. Pole zero means ideal delayed RPM tracking. Fixed-RPM mode
uses one configured value for every thruster, irrespective of commands.

Rudder geometry is explicit in YAML, separate from thruster/sensor TF lookup.
Match its force origin and zero-angle axes to the physical model. Its command
mode is `angle` (degrees on the shared command topic) or `rate`: normalized input
above +0.5/below −0.5 moves at ±`command_speed`, otherwise holds. Angle/rate limits
and joint-state output use radians. Rate mode requires positive command speed;
zero angle-tracking `rate_limit` means ideal tracking. Disabled rudders do not
read their remaining parameter group.

## Sensors, noise and world

Only names in `sensor_list` are instantiated. Configure exactly one intended
publisher of each velocity measurement: GNSS and bottom-track DVL can both publish
ground velocity; water-track DVL and odometer can both publish water velocity.
GNSS velocity can be disabled. DVL `output_frame` is `sensor`, `body` or `inertial`;
body output is compensated to the body origin, inertial output remains at the
sensor origin. Navigation expects sensor/body velocity semantics; inertial output
needs an appropriate adapter before that input.

Noise uses three-component bias/standard-deviation vectors, with nonnegative
standard deviations. `noise_enabled=false` disables both bias and random noise;
the vectors are still required for enabled sensor classes that declare them.
Draws use fixed per-sensor seeds; there is no seed parameter. Angular noise uses
radians/rad/s. Actuator feedback and altimeter have no added measurement noise.

The world (`world` launch argument, `worlds/<world>.yaml`) sets the geographic
origin of local NED zero; `current_speed` and `current_angle` set the current.
Both load after vehicle settings. Sea-water density (1028 kg/m³), gravity
(9.8 m/s²) and the water surface (NED z = 0) are built-in defaults of the
`environment.*` parameters. Current is a uniform prescribed horizontal flow,
degrees clockwise from north toward the flow direction. There
is no shear, changing current, seabed or wave model. `sim_clock` increments by
`1/node_frequency` (default 100 Hz) simulated seconds on a wall timer adjusted
by the world launcher's `speedup`.
The normal launch checks one advancing clock and compatible domain; the clock
also fails if another publisher appears. See the [running guide](../../docs/running.md).

## Interfaces and measurement limits

The [README](../README.md#ros-interfaces) lists vehicle-relative endpoints.
Ground-truth acceleration uses body water-relative dynamics (linear m/s²,
angular rad/s²); orientation rate is p/q/r, not Euler derivatives. Sensor IMU
acceleration is specific force with gravity and mounting-offset terms, without
additional accelerometer noise. Sensor timestamps use the current ROS clock.

`sensor/depth` uses `farol2_interfaces/msg/Depth`; its uncertainty field
currently contains configured standard deviation, despite being named variance.
IMU covariance arrays remain zero. DVL uses standard Vector3Stamped, with no beam,
validity/covariance or dropout model; it does not publish shared Dvl messages.
GNSS direct UTM encodes northing/easting/zone in vector x/y/z.
ThrusterRPM and ControlSurfaceAngle feedback describe actual actuator state,
not the last command. Angle feedback requires an enabled rudder.

The synthetic altimeter oscillates from 2 to 4 m with configured `period`, independent
of vehicle pose. It is suitable for interface/control exercises, not terrain
clearance validation. Model simplifications and sensor limits must be considered
when interpreting navigation/control results.

## Maintenance history

[Refactor notes](refactor_plan.md) preserve earlier findings and proposed work.
They are historical snapshots; current behavior is described by these pages and
source, rather than the old checklist's present-tense statements.
