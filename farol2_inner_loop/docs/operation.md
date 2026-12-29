# Inner-loop operation

Mode selection, reference validity and allocation handover. See the
[package README](../README.md) for the overview and
[ROS interfaces](interfaces.md) for service calls and status fields.

## Controllers and mode selection

There are three mode selections: **velocity**, **attitude** and **vertical**.
The configuration sets the available modes and startup choices; the
[`set_modes` service](interfaces.md#set_modes) changes those choices at runtime.
References stay on the same topics when the mode changes.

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

Body-rate commands are p/q/r, not Euler-angle derivatives. The scalar attitude
PIDs use those body rates for damping; this is not a full SO(3) attitude controller.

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

## Reference validity and transitions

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

For attitude, depth and altitude feedback, a NaN measured state rate falls back
to the PID's filtered derivative of its controlled state. A finite measured
rate takes priority as soon as it is available. The differentiator uses `lpf_wc`
and keeps its history current while measured rates are available. The controlled
state itself must still be finite and navigation fresh; infinite rates remain
invalid. `PidDebug.state_rate_used` reports the rate actually used by the PID.

## Pause

While `pause_status` is `true`, for example because someone took a throttle lever,
the integral of every controller keeps its value. P, D and feed-forward stay
active, references are still tracked and the mission goes on, so unpausing
continues it without windup. Changing modes, a lost reference or lost navigation
still reset the controllers as usual.

A vehicle is not paused until a driver says so: simulated vehicles, and vehicles
whose driver cannot pause, need nothing. If the first message is `false`, the
vehicle had been paused without saying so, and the controllers start again from
zero integral.

The inner loop only listens. The thruster driver decides who has the motors.

## Open-loop RPM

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

## Guidance integration

The path-following node requests the matching 2D water/ground velocity mode when
[starting a path](../../farol2_path_following/docs/StartPF.md), leaving attitude
and vertical selections unchanged. To follow a path at depth, call the planning
[vertical manager](../../farol2_planning/docs/vertical_manager.md)'s
`/<vehicle>/planning/dive_to_depth` service. It selects `depth` through `set_modes`
and continuously publishes the reference; path following supplies horizontal
references independently.
