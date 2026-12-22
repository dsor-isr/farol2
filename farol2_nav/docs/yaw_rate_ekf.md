# yaw_rate_ekf

## Purpose

`yaw_rate_ekf` estimates a smoother and dynamically consistent yaw rate and yaw angle by combining:

- IMU yaw-rate measurements,
- rudder-angle-driven yaw torque model,
- through-water velocity from upstream state.

It writes the estimated yaw rate to shared state. Estimated yaw is diagnostic;
upstream attitude and its rotation matrix remain unchanged. See the [README](../README.md).

## State and model

Internal state:

- $x = [r, b, g, \psi]^T$

with:

- $r$: yaw rate (rad/s)
- $b$: torque-bias/disturbance term
- $g$: torque gain scale term
- $\psi$: yaw angle (rad, wrapped to $[-\pi, \pi]$ internally)

Continuous model used in prediction:

$$
\dot{r} = \frac{g\tau_r + b + m_{uv}uv - d_1 r - d_2 r|r|}{I}
$$
$$
\dot{b} = 0
$$
$$
\dot{g} = 0
$$
$$
\dot{\psi} = r
$$

where:

- $I$ is yaw inertia,
- $d_1, d_2$ are linear/quadratic damping,
- $\tau_r$ is a rudder-induced torque proxy.

Measurement model:

$$
z_r = r + v_r
$$
$$
z_{\psi} = \psi + v_{\psi}
$$

## Delay-aware correction strategy

The IMU yaw-rate and IMU orientation yaw are each prefiltered with moving-average windows.

The filter keeps `floor((window - 1)/2)` history intervals plus the current step.
A joint correction with $z=[z_r,z_{\psi}]^T$ is applied to the oldest buffered
state, then predictions are replayed to the present. The history advances on
pipeline ticks, while averages advance on accepted IMU snapshots. The timing
approximation is best when IMU updates and pipeline ticks have matching cadence;
it does not align updates using measurement timestamps.

## Input dependencies

- IMU angular velocity (`imu.angular_velocity.z`).
- IMU orientation quaternion (`imu.orientation`) used to extract yaw measurement.
- Control surface angle measurement (`control_surface_angle`).
- Through-water velocity (`velocity_through_water`) from shared state, expressed in the body frame.

## Outputs written/published

Shared state:

- `angular_velocity.z` (deg/s) is replaced by EKF estimate.
- `attitude.yaw` and `rotation_bn` are left unchanged.

Debug topics:

- `yaw_rate_ekf/debug` (`farol2_nav/msg/YawRateEkfDebug`): estimated/measured yaw
  and yaw rate, estimated torque bias/gain, and model torque. Published angular
  values use degrees and degrees/s; calculations use radians.

## Parameters

All parameters are under `plugins.yaw_rate_ekf.*`.

Noise and covariance:

- `process_noise_yaw_rate`
- `process_noise_bias`
- `process_noise_gain`
- `process_noise_yaw`
- `measurement_noise_yaw_rate`
- `measurement_noise_yaw`
- `init_cov_yaw_rate`
- `init_cov_bias`
- `init_cov_gain`
- `init_cov_yaw`

Dynamics:

- `inertia`
- `damping`
- `damping_quadratic`
- `m_uv` (surge/sway coupling), `rudder_arm`
- `K_L`, `K_D0`, `K_D1` (lift/drag coefficients in the rudder-flow model)

`torque_gain` is declared but currently unused. The estimated gain state starts
at 1 regardless of that parameter. Model values must match the vehicle; see
[the complete template](../config/nav.yaml) for defaults and units.

Measurement prefilter:

- `measurement_window_samples` (must be >= 1)
- `yaw_measurement_window_samples` (must be >= 1 and currently matched to `measurement_window_samples`)

## Runtime tuning service

Service: `yaw_rate_ekf/tune` (`farol2_nav/srv/TuneYawRateEkf`)

Request fields:

- `process_noise_yaw_rate`
- `process_noise_bias`
- `process_noise_gain`
- `process_noise_yaw`
- `measurement_noise_yaw_rate`
- `measurement_noise_yaw`

Supply all six noise values as finite positive variances. Tuning does not reset
state/history or save parameters. See [service semantics](pipeline.md#diagnostics-and-tuning).

## Assumptions and limitations

- Rudder torque model is intentionally simple and should be treated as an approximation.
- This stage writes yaw rate only; downstream attitude/rotation still come from
  the earlier stage.
- Quality depends on realistic damping/inertia parameters and consistent rudder units.

The rudder input is the first control-surface angle in degrees. Its flow uses
`[u, v - r*rudder_arm]`, so local flow and yaw rate affect the torque. There is
no rudder-angle clamp in this stage.

Valid water velocity and rudder feedback are needed on every compute tick; held
values count as available. Before initialization, valid upstream yaw/rate or an
accepted raw IMU sample is also needed. After initialization, prediction continues
without new IMU; correction happens only on a valid IMU snapshot.

Unlike sample-and-hold, this filter reads raw IMU z rate and quaternion yaw without
sensor-mount rotation or quaternion normalization. Use an aligned, normalized IMU
input. Noise/covariance parameters use internal units: rad/s, rad, N·m and a
dimensionless gain; process values specify variance growth per second.
