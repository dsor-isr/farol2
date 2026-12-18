# Position-current estimator

`current_estimator` estimates horizontal current from position fixes and upstream
body-frame water velocity. It writes only current to shared state; its smoothed
position is diagnostic. It is an alternative to the broader
[horizontal filter](horizontal_ckf.md). See the [README](../README.md).

## Model and inputs

The state is $x=[N,E,c_N,c_E]^T$. With water-relative surge/sway $(u,v)$ and heading
$\psi$ from the body-to-NED rotation, prediction uses

$$
\dot N=u\cos\psi-v\sin\psi+c_N,\qquad
\dot E=u\sin\psi+v\cos\psi+c_E,\qquad
\dot c_N=\dot c_E=0.
$$

This planar heading projection does not use a full tilted 3D velocity rotation.
The stage contains no RPM/propulsion model. Put a water-velocity source such as
[the predictor](water_velocity_predictor.md) before it when no water measurement exists.

The transition matrix has $F_{0,2}=F_{1,3}=\Delta t$ in addition to its identity
diagonal. Covariance propagates as

$$
P^-=FPF^T+Q\Delta t,\qquad Q=\operatorname{diag}(q_p,q_p,q_c,q_c).
$$

A newly accepted position supplies $z=[N_{meas},E_{meas}]^T$, with

$$
H=\begin{bmatrix}1&0&0&0\\0&1&0&0\end{bmatrix},\qquad R=r_pI_2.
$$

The Kalman innovation/gain update corrects all four states through their
cross-covariance. Held position is not repeatedly fused.

Initialization needs a newly accepted finite position, finite horizontal water
velocity and valid rotation. Subsequent ticks predict without new position if
water velocity, rotation and the time interval remain valid. There is no water-age
check here; held water velocity can keep driving prediction. Missing inputs skip
this stage and preserve upstream output fields.

## Parameters

Prefix: `plugins.current_estimator.`. Values below are code defaults. Use finite
positive noise/covariance values; process noise is variance growth per second.

| Parameter | Default | Meaning |
| --- | ---: | --- |
| `process_noise_pos` | 0.1 | Position variance growth, m²/s. |
| `process_noise_current` | 0.01 | Current-velocity variance growth, (m/s)²/s. |
| `measurement_noise_pos` | 1.0 | Position measurement variance, m². |
| `init_cov_pos` | 25.0 | Initial position variance, m². |
| `init_cov_current` | 1.0 | Initial current variance, (m/s)². |
| `init_current_speed` | 0.0 | Initial current magnitude, m/s. |
| `init_current_direction` | 0.0 | Flow direction, degrees clockwise from north. |

Older entries such as `override_position_state`, `init_current_x`, `init_current_y`
and propulsion parameters under this stage are not read. Published position is
always left unchanged.

## Output and tuning

The stage sets `current_velocity_ned` to $(c_N,c_E,0)$.
`current_estimator/debug` exposes internal position and most recent innovations;
`gain_correction` contains projection heading in radians, not a gain.

`current_estimator/tune` uses `farol2_nav/srv/TuneCurrentEstimator` and replaces the
three noise values without resetting the estimate. See
[service semantics](pipeline.md#diagnostics-and-tuning). Model bias and
water-velocity error can appear as current; calibration and position observability
limit the result.
