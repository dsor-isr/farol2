# farol2_inner_loop

## Introduction

`inner_loop_node` converts motion references from guidance, path following or an
operator into body force and torque requests for actuator allocation. It controls
only the axes supported by the vehicle and selects the feedback appropriate to
the task: motion relative to the water, motion relative to the ground, heading,
body rotation, depth or altitude.

The node uses independent scalar PID controllers for each channel. It also offers
an open-loop velocity mode that interprets the forward reference as a fraction of
maximum propeller RPM. Actuator allocation remains responsible for publishing the
final actuator commands.

## What it does

### Controllers and mode selection

There are three mode selections: **velocity**, **attitude** and **vertical**.
The configuration sets the available modes and startup choices; the
[`set_modes` service](#set_modes) changes those choices at runtime. References
stay on the same topics when the mode changes.

Each supported channel uses its own PID gains.
See [PID theory](pid-theory.md) for the control laws, anti-windup and gain design.

| Velocity mode | Reference meaning | Feedback | Output |
| --- | --- | --- | --- |
| `velocity_water_3d` | Body x/y/z velocity through water | `velocity_through_water` | Fx/Fy/Fz |
| `velocity_ground_3d` | Body x/y/z velocity over ground | `velocity_over_ground` | Fx/Fy/Fz |
| `velocity_water_2d` | Body x/y velocity through water; z ignored | `velocity_through_water` | Fx/Fy |
| `velocity_ground_2d` | Body x/y velocity over ground; z ignored | `velocity_over_ground` | Fx/Fy |
| `survey_speed_ground` | Nonnegative speed magnitude in x; y/z ignored | Absolute `speed_over_ground` | Fx only |
| `open_loop` | RPM fraction in x, from 0 to 1; y/z ignored | None | Direct RPM output |

Only supported axes execute: for example, an ASV configured for surge ignores
sway and heave references. The 2D modes select **body x/y**, not a projection onto
the earth-horizontal plane when the vehicle is tilted. Survey speed is a
magnitude, not the body-x component of ground velocity.

| Attitude feedback selection | Reference and feedback | Output |
| --- | --- | --- |
| `attitude` | Roll/pitch/yaw reference and attitude feedback | Tx/Ty/Tz on supported axes |
| `survey_course_ground` | z attitude reference interpreted as course over ground | Tz only |

A finite, fresh **angular-velocity reference takes priority on its own axis**.
For example, a yaw-rate command overrides yaw/course while roll and pitch can
continue tracking attitude. When that rate command expires or becomes NaN, a
fresh attitude reference resumes; otherwise that axis stops.
Switching is automatic; no service call is needed to enter or leave body-rate
control. Status `attitude_mode` reports what is actually executing:

| Reported attitude mode | Active control |
| --- | --- |
| `attitude` | Attitude references only |
| `survey_course_ground` | Course reference only |
| `angular_velocity` | Body-rate references only |
| `mixed` | Body-rate and attitude/course references on different axes |
| `idle` | No angular controller executing |

`attitude_reference_mode` retains the configured attitude/course selection for
fallback. `angular_velocity`, `mixed` and `idle` are automatic execution states,
not values to select through `set_modes` or startup configuration.

Body-rate commands
are p/q/r, not Euler-angle derivatives. The scalar attitude PIDs use those body
rates for damping; this is not a full SO(3) attitude controller.

Survey speed/course modes must be selected explicitly once underway. Neither can
be a startup default, and the node does not automatically decide when to enter
them.

| Vertical mode | Reference and feedback | Output |
| --- | --- | --- |
| `idle` | No separate vertical controller | Heave can belong to 3D velocity |
| `depth` | Depth, positive down | Fz |
| `altitude` | Clearance above the bottom | Fz, with output sign reversed |

Depth/altitude requires heave capability. It can coexist with 3D velocity only
when the heave reference is absent, invalid, expired or exactly zero. A fresh
nonzero heave reference in a 3D mode forces vertical mode to `idle`; requests to
select depth/altitude in that situation are rejected. Clearing heave does not
restore the previous vertical mode automatically. Ignored z values in 2D,
survey-speed and open-loop modes do not affect vertical selection.

While depth/altitude is selected, it exclusively owns Fz—even if its reference
expires. Zero-heave velocity control does not take over until vertical mode is
explicitly set to `idle`.

### Reference validity and transitions

**Zero is an active setpoint; NaN means no command on that component.** An
infinite value is invalid too. Publish references continuously within
`ref_timeout`; an invalid component immediately invalidates its previous value.
For heading-only control, publish `{x: NaN, y: NaN, z: heading}` on the attitude
topic. Other components remain independent.

PID execution also requires fresh navigation and finite feedback. On loss of a
reference or feedback, the channel stops and its PID/filter history is reset. A
previously active channel publishes one zero request, then stops publishing.
Allocation expires stale requests independently. Navigation must populate the
feedback fields needed by the selected mode: a default finite zero cannot be
distinguished from a measured zero.

Mode changes are validated together before being applied. Changed velocity,
attitude or vertical groups discard their corresponding cached references and
require new ones. Body-rate references retain their independent priority when
attitude mode changes. Transitions reset affected PID/filter state; commands are
not blended between modes.

### Open-loop RPM

In `open_loop`, `{x: 0.3, y: 0, z: 0}` and
`{x: 0.3, y: NaN, z: NaN}` both request 30% RPM. The node bypasses the velocity
PIDs and publishes each thruster RPM directly to `allocation/rpm_command` as:

```text
rpm[i] = velocity_ref.x * open_loop.max_rpm[i]
```

Out-of-range, invalid or expired x commands zero RPM. Navigation is unnecessary
for RPM control. Optional mission gating also commands zero when mission status
is zero. Switching out of open-loop publishes one zero-RPM command, then stops
publishing RPM so the allocator can take over in feedback modes.

Attitude and vertical selection remain independent. In open-loop, the inner
loop owns the complete thruster vector; force/torque requests are not mixed into
it. The allocator reads the existing `inner_loop/status` and suppresses its RPM
output in this mode. With thrust/rudder allocation, yaw torque still controls the
rudder; this is how MagicElectric combines open-loop propulsion and heading
control. If open-loop status stops updating for two allocation periods, the
allocator commands zero RPM until status recovers or selects a feedback mode.
Cached forces are cleared on changes between open-loop and feedback control.

The path-following node requests the matching 2D water/ground velocity mode when
[starting a path](../../farol2_path_following/docs/StartPF.md), leaving attitude
and vertical selections unchanged. To follow a path at depth, call the planning
[vertical manager](../../farol2_planning/docs/vertical_manager.md)'s
`/<vehicle>/planning/dive_to_depth` service. It selects `depth` through `set_modes`
and continuously publishes the reference; path following supplies horizontal
references independently.

For attitude, depth and altitude feedback, a NaN measured state rate falls back
to the PID's filtered derivative of its controlled state. A finite measured
rate takes priority as soon as it is available. The differentiator uses `lpf_wc`
and keeps its history current while measured rates are available. The controlled
state itself must still be finite and navigation fresh; infinite rates remain
invalid. `PidDebug.state_rate_used` reports the rate actually used by the PID.

## Configuration

Vehicle settings live in
[`farol2_bringup/config/<vehicle>/default/inner_loop.yaml`](../../farol2_bringup/config).
The supplied launch loads these defaults followed by the selected `config_to_use`
folder, whose values override them.

Launch the node alongside the vehicle's navigation and allocation nodes, or use
the normal vehicle bringup that starts them together:

```sh
ros2 launch farol2_inner_loop farol2_inner_loop.launch.py \
  vehicle_name:=mblack vehicle_id:=0 config_to_use:=default use_sim_time:=true
```

`vehicle_name` and `vehicle_id` select the configuration and namespace;
`config_to_use` selects the override folder. Use `use_sim_time:=false` for a
wall-clock deployment. The `inner_loop` launch argument defaults to true and
controls whether this node is started.

A minimal surge/yaw vehicle configuration is:

```yaml
/**:
  inner_loop:
    ros__parameters:
      node_frequency: 10.0
      ref_timeout: 2.0
      nav_timeout: 2.0
      vehicle.linear_axes: [surge]
      vehicle.angular_axes: [yaw]
      available_modes.velocity: [velocity_water_2d, velocity_ground_2d]
      available_modes.attitude: [attitude]
      available_modes.vertical: [idle]
      startup_modes.velocity: velocity_water_2d
      startup_modes.attitude: attitude
      startup_modes.vertical: idle
      surge:
        kp: 2.9875
        ki: 3.03125
        kd: 0.0
        tau_min: -30.0
        tau_max: 30.0
      yaw:
        kp: 2.2736
        ki: 0.2784
        kd: 4.212
        delta_implementation: false
        tau_min: -6.0
        tau_max: 6.0
```

These example gains describe the mblack simulation model, not an arbitrary
vehicle. Use the [gain-design procedure](pid-theory.md#gain-design-from-channel-dynamics)
with the intended model and operating point.

### Vehicle and node parameters

| Parameter | Meaning / default when omitted |
| --- | --- |
| `vehicle.linear_axes` | Supported PID force axes: `surge`, `sway`, `heave`. Default `[surge]`. |
| `vehicle.angular_axes` | Supported torque axes: `roll`, `pitch`, `yaw`. Default `[yaw]`. |
| `available_modes.velocity` | Allowed velocity selections. Default is all five feedback modes, excluding `open_loop`. |
| `available_modes.attitude` | Allowed attitude selections. Default `[attitude, survey_course_ground]`. |
| `available_modes.vertical` | Allowed vertical selections. Default `[idle]`; must include `idle`. |
| `startup_modes.velocity` | Initial velocity mode; default `velocity_water_2d`. |
| `startup_modes.attitude` | Initial attitude mode; default `attitude`. |
| `startup_modes.vertical` | Initial vertical mode; default `idle`. |
| `node_frequency` | Control timer frequency in Hz; default 10. |
| `ref_timeout` | Maximum reference age in seconds; default 2. |
| `nav_timeout` | Maximum navigation age in seconds; default 2. |
| `lpf_order` | Reference low-pass filter order, at least 1; default 2. |
| `lpf_design` | Reference filter design: `bessel` (default) or `butterworth`. |
| `lpf_method` | Filter discretization: `tustin` (default), `zoh` or `euler`. |
| `use_sim_time` | Use ROS simulation time for the timer and freshness checks. |

Use `[none]` for an axis group with no PID capability. Supported axes determine
which controllers exist: each angular axis creates both an attitude and a rate
PID. Depth/altitude controllers exist when offered in the vertical modes and
heave is supported. Startup modes must be available; survey startup selections
are rejected. Frequency and timeouts must be positive.

For RPM control, include `open_loop` in `available_modes.velocity` and set:

| Parameter | Meaning |
| --- | --- |
| `open_loop.max_rpm` | Nonnegative RPM scale per thruster, in allocation's thruster order. At least one entry must be positive. Zero entries keep those thrusters stopped. Required when offering `open_loop`. |
| `open_loop.require_mission_active` | Require nonzero `mission_status` for RPM output; default false. |

MagicElectric uses `[2200.0, 2200.0]` and enables mission gating.

### Per-channel PID parameters

Use blocks named `surge`, `sway`, `heave`, `roll`, `pitch`, `yaw`, `roll_rate`,
`pitch_rate`, `yaw_rate`, `depth` or `altitude`. Water, ground and survey velocity
modes share their axis gains; course shares the yaw gains. There are no separate
per-mode gain sets.

| Parameter within a channel | Meaning / default |
| --- | --- |
| `kp`, `ki`, `kd` | PID gains, each default 0. Angular calculations use radians internally. |
| `tau_min`, `tau_max` | Output saturation limits in N or N·m; defaults −1e9/+1e9. Set realistic vehicle limits. |
| `delta_implementation` | Incremental PID with back-calculation when true (default); positional PID with conditional integration when false. |
| `kffv_lin`, `kffv_sq`, `kffa` | Feed-forward coefficients; default 0. Their exact inputs are defined in [PID theory](pid-theory.md#control-law-and-signs). |
| `use_rate_limiter` | Limit reference changes after initialization; default false. |
| `rate_limit` | Maximum reference change per second; default 0 disables limiting. Attitude channels accept degrees/s; linear/depth/altitude channels use their state units/s. Body-rate channels currently use internal rad/s². |
| `use_ref_lpf` | Generate a filtered reference and its derivatives; default true. `use_lpf` is a fallback alias. |
| `use_filtered_ref_for_control` | Use filtered rather than rate-limited reference for the PID error; default false. |
| `lpf_wc` | Positive reference-filter cutoff and PID state-differentiator cutoff, rad/s; default 1. |
| `debug` | Publish this channel's PID debug topic; default false. |

The first reference initializes the generator directly, without ramping from
zero. Disabling reference filtering makes reference derivatives zero. With
filtering enabled but `use_filtered_ref_for_control: false`, the PID tracks the
rate-limited reference while its derivative inputs come from the filter.
See [reference processing](pid-theory.md#reference-and-feedback-processing).

These are startup settings, except the gains/output limits exposed by
`change_pid_params`. Generic ROS parameter writes do not reconfigure a running
controller. Service tuning lasts for the node process; save desired values to
YAML for the next launch.

## Interfaces

Names below are those exposed by the supplied launch. `<vehicle>` is the vehicle
name plus ID, such as `mblack0`. When running the executable directly, its local
names are the remapping sources in
[the launch file](../launch/farol2_inner_loop.launch.py).

### Subscribed topics

| Topic | ROS message type | Meaning |
| --- | --- | --- |
| `/<vehicle>/inner_loop/ref/velocity` | `geometry_msgs/msg/Vector3` | Body x/y/z, m/s; x is speed magnitude in survey mode or RPM fraction in open-loop. |
| `/<vehicle>/inner_loop/ref/attitude` | `geometry_msgs/msg/Vector3` | Roll/pitch/yaw in degrees; z is course in course mode. |
| `/<vehicle>/inner_loop/ref/angular_velocity` | `geometry_msgs/msg/Vector3` | Body p/q/r in degrees/s. |
| `/<vehicle>/inner_loop/ref/depth` | `std_msgs/msg/Float32` | Depth in metres, positive down. |
| `/<vehicle>/inner_loop/ref/altitude` | `std_msgs/msg/Float32` | Bottom clearance in metres. |
| `/<vehicle>/nav/filter/state` | `farol2_interfaces/msg/NavigationState` | Selected velocity, attitude, body rates, depth, altimeter, speed and course feedback. |
| `/<vehicle>/mission_status` | `std_msgs/msg/Int8` | Zero inhibits RPM when mission gating is enabled. Does not gate the PID channels. |

Reference messages have no timestamp; freshness is measured from receipt.
Navigation freshness also uses receipt time. Topics use reliable QoS with depth 1.

For example, continuously request heading 90° without roll/pitch commands:

```sh
ros2 topic pub -r 10 /mblack0/inner_loop/ref/attitude geometry_msgs/msg/Vector3 \
  '{x: .nan, y: .nan, z: 90.0}'
```

### Published topics

| Topic | ROS message type | Meaning |
| --- | --- | --- |
| `/<vehicle>/allocation/thrust_x`, `thrust_y`, `thrust_z` | `std_msgs/msg/Float32` | Body force requests, N. |
| `/<vehicle>/allocation/torque_x`, `torque_y`, `torque_z` | `std_msgs/msg/Float32` | Body torque requests, N·m. |
| `/<vehicle>/allocation/rpm_command` | `farol2_interfaces/msg/ThrusterRPM` | Inner loop publishes the final RPM vector in open-loop. Allocation publishes it in feedback modes. |
| `/<vehicle>/inner_loop/status` | `farol2_inner_loop/msg/InnerLoopStatus` | Mode selections, per-axis execution and RPM state. |
| `/<vehicle>/inner_loop/pid/<channel>/debug` | `farol2_inner_loop/msg/PidDebug` | Enabled per-channel state, error, reference, PID terms and output diagnostics. Internal angular values use radians. |

All publishers use reliable QoS, depth 1. Status additionally uses transient-local
durability so new subscribers can receive the latest sample.

Status arrays are ordered **Fx, Fy, Fz, Tx, Ty, Tz**. `source` names the selected
channel, `active` indicates execution, and `reason` explains tracking, priority,
missing/invalid/expired references, navigation loss, idle or unsupported axes.
`attitude_mode` reports effective angular control, while `attitude_reference_mode`
reports the selected attitude/course feedback. `vertical_reason` records why the
vertical mode was selected; `rpm_active` and
`rpm_reason` describe the separate RPM path. Debug P/I/D fields are increments
in delta mode and positional contributions in positional mode. Some reserved
message fields are not populated; see the [theory page](pid-theory.md#debug-values).

### Services

#### `set_modes`

`/<vehicle>/inner_loop/set_modes` — `farol2_inner_loop/srv/SetModes`.

Request fields are `velocity_mode`, `attitude_mode` and `vertical_mode`. Empty
strings keep the current selection. The response provides `success` and `message`;
an unavailable mode or a heave/vertical conflict rejects the whole request.

```sh
ros2 service call /mblack0/inner_loop/set_modes farol2_inner_loop/srv/SetModes \
  '{velocity_mode: velocity_ground_2d}'
```

Continue publishing references after a successful change; changed groups await
fresh commands.

#### `change_pid_params`

`/<vehicle>/inner_loop/change_pid_params` —
`farol2_inner_loop/srv/ChangePidParams` tunes one named scalar PID channel,
including a supported channel that is not currently active.

| Request field | Behavior |
| --- | --- |
| `controller` | Channel name from the PID parameter blocks above. Unsupported channels are rejected. |
| `kp`, `ki`, `kd` | Replacement gains. **Supply all three:** omitted values default to zero. Gains must be finite and nonnegative. |
| `tau_min`, `tau_max` | Replacement output limits; zero preserves the corresponding current limit. Final minimum must be less than maximum. |
| `lpf_wc` | Currently ignored; configure filter cutoff at startup. |
| `w0`, `xi`, `mr` | When all are positive, override explicit gains using the service's legacy attitude formula. This calculation omits damping and is not appropriate for velocity channels; use explicit gains from [theory](pid-theory.md#gain-design-from-channel-dynamics). |

A successful call resets that channel's PID and reference generator. Updated
gains/limits survive subsequent mode changes. Both services return `success` and
an explanatory `message`; neither writes configuration files.

```sh
ros2 service call /mblack0/inner_loop/change_pid_params \
  farol2_inner_loop/srv/ChangePidParams \
  '{controller: surge, kp: 2.9875, ki: 3.03125, kd: 0.0, tau_min: -30.0, tau_max: 30.0}'
```
