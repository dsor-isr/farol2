# farol2_inner_loop

## Introduction

`farol2_inner_loop` turns motion references from guidance or an operator into body
force and torque requests for [actuator allocation](../farol2_allocation/README.md).
It uses navigation feedback and independent scalar PID controllers for the axes
the vehicle supports. An optional open-loop mode commands propeller RPM directly.

## Functional description

Velocity, attitude and vertical control are selected independently. Each channel
has its own gains; water/ground modes share the same velocity gains, and heading
and course share yaw gains.

| Selection | Behavior |
| --- | --- |
| `velocity_water_3d`, `velocity_ground_3d` | Track body x/y/z velocity relative to water or ground. |
| `velocity_water_2d`, `velocity_ground_2d` | Track body x/y only; these remain body axes when tilted. |
| `survey_speed_ground` | Track a nonnegative ground-speed magnitude supplied in x; ignore y/z. |
| `open_loop` | Interpret x as an RPM fraction from 0 to 1; ignore y/z. |
| `attitude` | Track roll, pitch and yaw on supported axes. |
| `survey_course_ground` | Interpret the z attitude reference as course over ground; control yaw only. |
| Vertical `idle`, `depth`, `altitude` | Leave heave to velocity control, or track depth/bottom clearance. |

A fresh body-rate command overrides attitude/course **on its own axis**. When it
expires or becomes invalid, a fresh attitude reference resumes. Body rates are
p/q/r; scalar attitude control assumes small enough tilt for these to approximate
the angle rates.

Depth/altitude requires heave capability and owns Fz while selected, even without
a valid vertical reference. A fresh nonzero heave reference in a 3D velocity mode
forces vertical control to `idle`; depth/altitude must be selected again afterward.
Survey speed/course modes must be selected at runtime, never as startup defaults.

**Zero is an active setpoint; NaN means no command on that component.** PID
channels need fresh references, fresh navigation and finite feedback. Losing
either stops the channel, resets its history and sends one zero request.
Changed mode groups discard their cached references and await new commands.

Open-loop propulsion needs no navigation. It publishes
`rpm[i] = velocity_ref.x * open_loop.max_rpm[i]`; invalid, expired or out-of-range
x commands zero RPM. It owns the entire thruster vector, so allocation does not
mix in force/torque requests. With thrust/rudder allocation, yaw torque still
controls the rudder.

See [operation](docs/operation.md) for priorities, transitions and RPM handover,
and [PID theory](docs/pid-theory.md) for control laws, reference filtering,
anti-windup and gain design.

## Configuration

Use the commented [config/inner_loop.yaml](config/inner_loop.yaml) as a reference
when creating `farol2_bringup/config/<vehicle>/<profile>/inner_loop.yaml`.
The stack loads `default/inner_loop.yaml` first, then the selected profile as
overrides. The package template is not loaded automatically; its zero gains and
wide output limits need vehicle-specific tuning.

| Parameters | Meaning |
| --- | --- |
| `vehicle.linear_axes`, `vehicle.angular_axes` | Controllable axes; defaults `[surge]` and `[yaw]`. Use `[none]` for an unused group. |
| `available_modes.*`, `startup_modes.*` | Allowed and initial velocity/attitude/vertical selections. Startup choices must be available; vertical modes must include `idle`. |
| `node_frequency` | Control frequency, positive Hz; default 10. |
| `ref_timeout`, `nav_timeout` | Maximum reference/navigation age, positive seconds; both default 2. |
| `lpf_order`, `lpf_design`, `lpf_method` | Reference filter order (default 2), design (`bessel`/`butterworth`) and discretization (`tustin`/`zoh`/`euler`). |
| `<channel>.kp`, `.ki`, `.kd` | PID gains, default zero. Angular calculations use radians. |
| `<channel>.tau_min`, `.tau_max` | Force/torque limits in N/N·m; defaults −1e9/+1e9. |
| `<channel>.delta_implementation` | Incremental PID when true (default), positional PID when false. |
| `<channel>.use_rate_limiter`, `.rate_limit` | Limit reference changes; disabled by default. |
| `<channel>.use_ref_lpf`, `.use_filtered_ref_for_control`, `.lpf_wc` | Reference filtering, reference used for error, and filter/differentiator cutoff in rad/s. Defaults true, false and 1. |
| `<channel>.kffv_lin`, `.kffv_sq`, `.kffa` | Feed-forward terms; default zero. See theory for their inputs. |
| `<channel>.debug` | Enable PID diagnostics; default false. |
| `open_loop.max_rpm`, `.require_mission_active` | Per-thruster RPM scales and optional mission gating. Enabling `open_loop` requires finite nonnegative scales, at least one positive. |

The [configuration reference](docs/configuration.md) gives complete defaults,
channel names, units and dependencies. Configure these at startup; use
`set_modes` and `change_pid_params` for runtime changes. Service tuning is not
saved to YAML. Stack startup is covered by the [running guide](../docs/running.md).

## ROS interfaces

Names below are relative to `/<vehicle>/`, where `<vehicle>` is name plus ID
(for example, `mblack0`).

| Direction | Name | Type and purpose |
| --- | --- | --- |
| Subscribe | `inner_loop/ref/velocity` | `geometry_msgs/msg/Vector3`: body m/s, survey speed, or RPM fraction. |
| Subscribe | `inner_loop/ref/attitude` | `geometry_msgs/msg/Vector3`: roll/pitch/yaw or course, degrees. |
| Subscribe | `inner_loop/ref/angular_velocity` | `geometry_msgs/msg/Vector3`: body p/q/r, degrees/s. |
| Subscribe | `inner_loop/ref/depth`, `inner_loop/ref/altitude` | `std_msgs/msg/Float32`: metres; depth positive down. |
| Subscribe | `nav/filter/state` | `farol2_interfaces/msg/NavigationState`: control feedback. |
| Subscribe | `mission_status` | `std_msgs/msg/Int8`: zero inhibits RPM when mission gating is enabled. |
| Subscribe | `pause_status` | `std_msgs/msg/Bool`: `true` holds the integral of every controller. |
| Publish | `allocation/thrust_{x,y,z}`, `allocation/torque_{x,y,z}` | `std_msgs/msg/Float32`: body forces (N) and torques (N·m). |
| Publish | `allocation/rpm_command` | `farol2_interfaces/msg/ThrusterRPM`: complete open-loop RPM vector. |
| Publish | `inner_loop/status` | `farol2_inner_loop/msg/InnerLoopStatus`: modes, active channels and stop reasons. |
| Publish | `inner_loop/pid/<channel>/debug` | `farol2_inner_loop/msg/PidDebug`: optional diagnostics, angular values in radians. |
| Service | `inner_loop/set_modes` | `farol2_inner_loop/srv/SetModes`: select modes; empty fields keep current choices. |
| Service | `inner_loop/change_pid_params` | `farol2_inner_loop/srv/ChangePidParams`: replace one channel's gains/limits and reset it. |

Topic QoS is reliable, depth 1; status is also transient-local. Freshness uses
receipt time. See the [interface reference](docs/interfaces.md) for status fields,
service response semantics and usage examples.
