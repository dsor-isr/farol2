# Inner-loop configuration

See the [package README](../README.md) for the overview. The complete commented
[template](../config/inner_loop.yaml) uses code defaults, including zero gains and
very wide output limits. Choose gains and limits for the vehicle using the
[gain-design procedure](pid-theory.md#gain-design-from-channel-dynamics).

Vehicle settings live in `farol2_bringup/config/<vehicle>/<profile>/inner_loop.yaml`.
The stack loads `default` first, then the selected `config_to_use` profile. The
package template is a reference and is not loaded automatically. Vehicle name
and ID select the configuration and namespace; they do not tune the controllers.

## Vehicle and node parameters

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
| `use_sim_time` | Use ROS simulation time for the timer and freshness checks; default false. Supplied by bringup. |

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

## Per-channel PID parameters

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
| `use_ref_lpf` | Generate a filtered reference and its derivatives; default true. `use_lpf` is a fallback alias when `use_ref_lpf` is absent; both default true. |
| `use_filtered_ref_for_control` | Use filtered rather than rate-limited reference for the PID error; default false. |
| `lpf_wc` | Positive reference-filter cutoff and PID state-differentiator cutoff, rad/s; default 1. |
| `debug` | Publish this channel's PID debug topic; default false. |

The first reference initializes the generator directly, without ramping from
zero. Disabling reference filtering makes reference derivatives zero. With
filtering enabled but `use_filtered_ref_for_control: false`, the PID tracks the
rate-limited reference while its derivative inputs come from the filter.
See [reference processing](pid-theory.md#reference-and-feedback-processing).

Treat these as startup settings. Use [`change_pid_params`](interfaces.md#change_pid_params)
for live gain/output-limit tuning. Generic ROS parameter writes do not immediately
reconfigure active controllers; some channel values are read again on a reset.
Service tuning lasts for the node process; save desired values to YAML for the
next launch.

