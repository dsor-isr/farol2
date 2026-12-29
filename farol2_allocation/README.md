# farol2_allocation

## Introduction

`farol2_allocation` converts the a body force and torque request into
thruster RPM and, for vehicles with a rudder, a rudder angle. One node,
`allocation_node`, named `actuator_allocation` in the vehicle stack, combines
thruster geometry with vehicle-specific actuator models.

## Functional description

The node assembles a wrench **[Fx, Fy, Fz, Tx, Ty, Tz]**, distributes thruster
forces, then converts them to RPM. Separating geometry from actuator conversion
allows different layouts to share the allocation code.

| Strategy | Behaviour |
| --- | --- |
| `thrust` | Uses a fixed pseudoinverse to distribute the requested wrench across all thrusters. See [thruster allocation](docs/static_thruster_allocation.md). |
| `thrust_rudder` | Assigns surge to the thrusters and yaw torque to one rudder. Other wrench components are ignored. See [rudder allocation](docs/thruster_rudder_allocation.md). |

Thruster positions and directions come from TF, using each thruster frame's
positive X axis as its thrust direction. The node retries missing transforms
every 0.5 wall seconds and publishes no actuator commands until all are available.
Geometry is cached once; moving thruster mounts are not supported.

Each wrench component becomes zero after two allocation periods without an update
(`2 / node_frequency` seconds). Allocation and expiry use ROS time.

In inner-loop `open_loop` mode, the inner loop publishes RPM directly; allocation
can still control the rudder. Missing open-loop status for two periods causes
zero RPM and a neutral rudder. Before the first status, allocation assumes
feedback control. Transitions clear old wrench timestamps.

In `thrust_rudder`, mission status zero neutralizes the rudder and feedback-mode
RPM. Direct-RPM mission gating belongs to the inner loop. Navigation and mission
status are cached without timeouts.

Two rudder methods are available: `fixed_gain` retains the existing constant
torque-to-angle gain; `flow_model` inverts the lift/drag model using flow speed,
sideslip, and yaw motion. It neutralizes below the configured flow cutoff or with
invalid feedback. A zero-torque request can require deflection to cancel sideslip.
Both enforce angle limits. See the [rudder theory](docs/thruster_rudder_allocation.md).

[RPM conversion](docs/rpm_conversion.md) limits each thruster after allocation;
saturated forces are not redistributed. Computed rudder drag is not added to
the propulsion request.

## Configuration

Start from [config/allocation.yaml](config/allocation.yaml) when creating
`farol2_bringup/config/<vehicle>/<profile>/allocation.yaml`. Replace its example
geometry, limits, and model constants for the intended vehicle. The template is
not loaded automatically.

The current vehicle launch reads only the vehicle's **default** `allocation.yaml`;
its `config_to_use` argument does not load an override. Settings are read at startup
except `allocation.rudder.method`, which can change through ROS parameters. Most
settings have no built-in defaults.

### Common parameters

| Parameter | Meaning |
| --- | --- |
| `node_frequency` | Positive allocation rate in Hz; also determines the two-period request/status timeout. |
| `allocation.type` | `thrust` or `thrust_rudder`. Legacy names are listed in the supporting pages. |
| `allocation.thrusters.base_frame` | Nonempty body frame for forces and moment arms. |
| `allocation.thrusters.frames` | Nonempty thruster-frame list, in RPM-array order. |
| `frame_prefix` | Prepended unless already present; default empty. Bringup supplies `<vehicle>/`. |
| `use_sim_time` | Standard ROS clock selection; default false. Supplied by bringup. |
| `rpm_conversion.coef_fwd`, `rpm_conversion.coef_bwd` | Three finite doubles `[a, b, c]` per signed curve: `force = a·RPM² + b·RPM + c`. Always required. |
| `rpm_conversion.min_rpm`, `rpm_conversion.max_rpm` | Shared reverse/forward RPM bounds, normally negative/positive. |

### Additional parameters for `thrust_rudder`

All fields below except the defaulted method and cutoff must be supplied, even
when a selected model does not use them.

| Parameter | Meaning |
| --- | --- |
| `allocation.rudder.method` | `fixed_gain` (default) or `flow_model`; selectable at startup or while running. |
| `allocation.rudder.min_flow_speed` | Positive flow cutoff in m/s; default 0.05. Below it, `flow_model` commands zero angle. Startup only. |
| `allocation.rudder.limits.min`, `.max` | Finite ordered angle bounds in degrees, including zero. |
| `allocation.rudder.cm_distance` | Positive distance in metres to a rudder directly aft of the body origin. |
| `allocation.model.K_s` | Positive effective torque coefficient for `fixed_gain`: `delta = torque / (K_s·distance·1.75)` radians. |
| `allocation.model.K_L` | Positive lift coefficient for `flow_model`; includes the physical scaling in the lift law. |
| `allocation.model.K_D0`, `.K_D1` | Nonnegative constant and angle-squared drag coefficients for `flow_model`. |
| `rpm_conversion.mode` | Integer: `0` uses the surge-dependent propeller model; any other value uses calibrated curves (`1` conventionally). |
| `rpm_conversion.rho` | Fluid density in kg/m³ for mode 0. |
| `rpm_conversion.K_T_BP` | Dimensionless bollard-pull thrust coefficient for mode 0. |
| `rpm_conversion.prop_pitch`, `.D` | Propeller pitch and diameter in metres for mode 0. |

Rudder selection validates the loaded coefficients. Existing configurations with
`K_L: 0.0` must be calibrated and restarted before selecting `flow_model`.
Other converter validation is limited; see [model requirements](docs/rpm_conversion.md).

## ROS interfaces

Names below use the vehicle-stack remappings; `<vehicle>` is the vehicle name
plus ID, such as `magicelectric0`. Forces and torques use body axes: forward,
starboard, down, in N and N·m.

| Direction | Topic | Type | Purpose |
| --- | --- | --- | --- |
| Subscribe | `/<vehicle>/allocation/thrust_x`, `thrust_y`, `thrust_z` | `std_msgs/msg/Float32` | Independently timed body-force requests. |
| Subscribe | `/<vehicle>/allocation/torque_x`, `torque_y`, `torque_z` | `std_msgs/msg/Float32` | Independently timed body-torque requests. |
| Subscribe | `/<vehicle>/inner_loop/status` | `farol2_inner_loop/msg/InnerLoopStatus` | Selects which node owns RPM output. |
| Subscribe, rudder only | `/<vehicle>/nav/filter/state` | `farol2_interfaces/msg/NavigationState` | Body through-water velocity and yaw rate for rudder flow; surge for RPM mode 0. |
| Subscribe, rudder only | `/<vehicle>/mission_status` | `std_msgs/msg/Int8` | Zero inhibits rudder-mode actuation. Starts at zero. |
| Subscribe, rudder only | `/<vehicle>/allocation/pre_check/rpm` | `farol2_interfaces/msg/ThrusterRPM` | RPM of each thruster during a [pre-check](#pre-check). |
| Subscribe, rudder only | `/<vehicle>/allocation/pre_check/control_surface_angle` | `farol2_interfaces/msg/ControlSurfaceAngle` | Rudder angle in degrees during a pre-check. |
| Publish | `/<vehicle>/allocation/rpm_command` | `farol2_interfaces/msg/ThrusterRPM` | RPM vector in configured thruster order, except while the inner loop owns it. |
| Publish, rudder only | `/<vehicle>/allocation/control_surface_angle` | `farol2_interfaces/msg/ControlSurfaceAngle` | One-element angle array in degrees. |

Topic endpoints use reliable QoS with depth 1. The status subscription also uses
transient-local durability. TF is consumed through the standard TF listener.
There are no package-specific services or actions.

### Pre-check

With `mission_status` 9, an operator drives the propellers and the rudder directly,
to test them before a mission. The `pre_check` references are clamped to the
configured limits and forwarded; body-force requests and the inner loop's
open-loop RPM are ignored. Publish each reference at 10 Hz: 0.5 s after one stops,
the RPM goes to zero, or the rudder command stops. Any other `mission_status` ends it.
Real vehicles still need to be unpaused.
