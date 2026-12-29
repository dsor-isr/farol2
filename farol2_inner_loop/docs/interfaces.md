# Inner-loop ROS interfaces

See the [package README](../README.md) for the overview and
[operation](operation.md) for mode priorities and transitions.

Names below are those exposed by the supplied launch. `<vehicle>` is the vehicle
name plus ID, such as `mblack0`. When running the executable directly, its local
names are the remapping sources in
[the launch file](../launch/farol2_inner_loop.launch.py).

## Subscribed topics

| Topic | ROS message type | Meaning |
| --- | --- | --- |
| `/<vehicle>/inner_loop/ref/velocity` | `geometry_msgs/msg/Vector3` | Body x/y/z, m/s; x is speed magnitude in survey mode or RPM fraction in open-loop. |
| `/<vehicle>/inner_loop/ref/attitude` | `geometry_msgs/msg/Vector3` | Roll/pitch/yaw in degrees; z is course in course mode. |
| `/<vehicle>/inner_loop/ref/angular_velocity` | `geometry_msgs/msg/Vector3` | Body p/q/r in degrees/s. |
| `/<vehicle>/inner_loop/ref/depth` | `std_msgs/msg/Float32` | Depth in metres, positive down. |
| `/<vehicle>/inner_loop/ref/altitude` | `std_msgs/msg/Float32` | Bottom clearance in metres. |
| `/<vehicle>/nav/filter/state` | `farol2_interfaces/msg/NavigationState` | Selected velocity, attitude, body rates, depth, altimeter, speed and course feedback. |
| `/<vehicle>/mission_status` | `std_msgs/msg/Int8` | Zero inhibits RPM when mission gating is enabled. 9 (pre-check) leaves the RPM to allocation. Does not gate the PID channels. |
| `/<vehicle>/pause_status` | `std_msgs/msg/Bool` | `true` [holds the integral](operation.md#pause) of every controller. Not paused until something is received. |

Reference messages have no timestamp; freshness is measured from receipt.
Navigation freshness also uses receipt time. Topics use reliable QoS with depth 1.

For example, continuously request heading 90° without roll/pitch commands:

```sh
ros2 topic pub -r 10 /mblack0/inner_loop/ref/attitude geometry_msgs/msg/Vector3 \
  '{x: .nan, y: .nan, z: 90.0}'
```

## Published topics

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

## Services

### `set_modes`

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

### `change_pid_params`

`/<vehicle>/inner_loop/change_pid_params` —
`farol2_inner_loop/srv/ChangePidParams` tunes one named scalar PID channel,
including a supported channel that is not currently active.

| Request field | Behavior |
| --- | --- |
| `controller` | Channel name from the [PID parameter blocks](configuration.md#per-channel-pid-parameters). Unsupported channels are rejected. |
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
