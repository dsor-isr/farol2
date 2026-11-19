# Inner-loop controllers

The `inner_loop` node receives `farol2_interfaces/msg/NavigationState` on
`nav_state` and scalar `std_msgs/msg/Float32` references on `<channel>_ref`.
Launch remaps these to the vehicle's `/nav/filter/state` and
`/inner_loop/ref/<channel>` topics. Linear references use SI units; angle and
angular-rate references use degrees and degrees/s and are converted to radians
inside the node.

## Feedback and output routing

| Channels | Feedback | Output |
| --- | --- | --- |
| surge, sway, heave | Selected body velocity x, y, z | thrust_x, thrust_y, thrust_z |
| depth | depth; ground vertical velocity | thrust_z |
| altitude | altimeter; negative ground vertical velocity | negative thrust_z |
| yaw, pitch, roll | attitude; angular velocity | torque_z, torque_y, torque_x |
| yaw_rate, pitch_rate, roll_rate | angular velocity | torque_z, torque_y, torque_x |

`linear_velocity_source` selects `water` (default, `velocity_through_water`)
or `ground` (`velocity_over_ground`) for surge/sway/heave. Both navigation
vectors are already expressed in the body frame. Choose the source according
to the available estimator and the meaning of the speed reference. Ground speed
and water speed differ in current; the controller does not convert between them.

**mblack uses `ground`.** Its simulator publishes GNSS ground velocity, and its
navigation configuration does not subscribe to a through-water sensor or run a
water-velocity estimator. Previously, surge used the unpopulated through-water
field and therefore kept integrating an error even as the vehicle accelerated.

## Configuration

Global parameters:

- `node_frequency`: positive control frequency in Hz.
- `ref_timeout`: reference validity in seconds, default 2.0.
- `linear_velocity_source`: `water` or `ground`.
- `course_instead_of_yaw`: select course over ground instead of heading for yaw.
- `lpf_order`, `lpf_method`, `lpf_design`: reference-filter settings.
- `controllers`: optional list limiting the channels considered for activation.

Each channel has `enabled`, optional `debug`, `kp`, `ki`, `kd` (default zero),
`tau_min`, and `tau_max`. `lpf_wc` sets the reference-filter cutoff and the
measured-state differentiator cutoff in rad/s. Channels without a measured
state rate use a Tustin filtered differentiator.

Reference preprocessing options are `use_ref_lpf` (default true; legacy alias
`use_lpf`), `use_filtered_ref_for_control` (default false), `use_rate_limiter`
(default false), and `rate_limit`. Angular-position rate limits use degrees/s;
other channels use their reference units/s. The current generator initializes
at the first reference, so limiting and filtering apply to subsequent changes.

`delta_implementation` defaults to true. The delta controller integrates
increments of the P, D and feed-forward terms and the integral input, with
saturation back-calculation. Its debug P/I/D values are per-cycle increments.
The positional controller reports absolute P/I/D contributions and uses
conditional integration: increments that deepen output saturation are blocked;
increments that recover from saturation remain allowed.

Optional feed-forward gains are `kffv_lin`, `kffv_sq`, and `kffa`. The compensation
is `kffv_lin * state_rate + kffv_sq * state_rate * abs(state_rate) + kffa * ddref`.
For heading control, state rate is yaw rate; for surge control it is acceleration,
so these coefficients must not be interpreted as surge-speed drag coefficients.
Both PID implementations now apply this compensation. All feed-forward gains
in the current mblack config are zero.

## Execution and tuning

Only enabled channels with a navigation sample and a recent real reference
execute. Reference expiry stops publishing that channel and resets its PID and
reference-generator state. Downstream allocation handles command expiry. Invalid
or delayed timer intervals (`dt <= 0` or `dt > 2/node_frequency`) are skipped.
Multiple active channels on one axis currently add their outputs; angle and
angular-rate channels are parallel controllers, not a cascade.

`change_params` (`farol2_inner_loop/srv/ChangeParams`) updates the named enabled
controller. It accepts direct gains or positive `w0`, `xi`, `mr` for the existing
pole-placement formula. Negative lower output limits are supported; zero limit
fields leave the corresponding limit unchanged. Invalid gains or limits are
rejected before applying any changes. Successful updates reset PID history.
`lpf_wc` in this service remains unsupported; configure the reference filter at
startup. `course_instead_of_yaw` (`std_srvs/srv/SetBool`) is remapped to
`/inner_loop/course_control` by the launch file.

With `debug: true`, `debug_<channel>` publishes
`farol2_inner_loop/msg/PidDebug`, remapped to
`/inner_loop/pid/<channel>/debug`. `tau` and `tau_sat` report the actual saturated
controller output. Error uses the convention `state - reference`.

## Package organization and remaining improvements

`ControllerPID` contains controller math and no ROS interfaces;
`ReferenceGenerator` owns reference conditioning; `InnerLoopNode` owns ROS I/O,
channel state access and wrench routing. Controllers are owned by name, and
execution, tuning and debug messages use the same channel descriptor. There is
no separate axis switch for PID execution or copied per-axis debug formatter.

Further useful changes are explicit arbitration for channels sharing an axis,
a navigation freshness/validity policy, typed validated channel configuration
instead of nested numeric maps, and a complete tuning interface for reference
filter parameters. `use_heading_rate_as_yaw_rate` is currently not consumed by
the node; yaw uses `NavigationState.angular_velocity.z`.

## Validation

`test_controller_pid.cpp` covers both implementations, saturation recovery,
wrapped state differentiation, reset behavior, feed-forward, invalid samples, and
forward/reverse tracking using mblack's reduced surge mass/drag model. This model
isolates controller behavior and does not include thruster lag, allocation or
6-DOF coupling.

`test_inner_loop_launch.py` starts the actual node with mblack parameters and
synthetic navigation. It checks ground-speed feedback with the through-water
field left zero, output direction, debug values, surge tuning without changing
yaw, rejected tuning requests, reference expiry and restart. It requires working
ROS DDS communication. Run these after building and sourcing the workspace:

```sh
colcon test --packages-select farol2_inner_loop --ctest-args -R 'test_controller_pid|test_inner_loop_launch' --output-on-failure
colcon test-result --verbose
```

A complete mblack simulator run is still needed to assess the existing gains
against actuator delay and coupled vehicle motion. The feedback fix preserves
those gains.
