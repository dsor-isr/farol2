# Horizontal Complementary Kalman Filter

`horizontal_ckf` estimates horizontal position, ground velocity and water current.
See the [package README](../README.md) and [input retention rules](pipeline.md).

## Inputs and outputs

- **Inputs:** GNSS/UTM position, GNSS or bottom-track DVL ground velocity,
  water-track DVL or odometer water velocity, body-to-inertial attitude, and an earlier
  `water_velocity_predictor` output.
- **Outputs:** UTM/geographic position, body-frame ground velocity, course over
  ground (degrees clockwise from north), horizontal current in $\mathcal{I}$, and the selected
  through-water velocity in shared state.

## Theory

Superscripts $\mathcal{B}$ and $\mathcal{I}$ indicate body and inertial coordinates;
subscripts $g$, $w$ and $c$ denote ground, water and current velocities.
Inertial vectors below contain the horizontal north/east components. The state is

$$
\boldsymbol{x} =
\begin{bmatrix}
\boldsymbol{p}^{\mathcal{I}} \\
\boldsymbol{v}_{g}^{\mathcal{I}} \\
\boldsymbol{v}_{c}^{\mathcal{I}}
\end{bmatrix}
\in \mathbb{R}^{6}.
$$

Through-water velocity is rotated into the inertial frame, giving the relationship

$$
\boldsymbol{v}_{w}^{\mathcal{I}} =
\left(R_{\mathcal{B}}^{\mathcal{I}}\boldsymbol{v}_{w}^{\mathcal{B}}\right)_{N,E},
\qquad
\boldsymbol{v}_{g}^{\mathcal{I}} =
\boldsymbol{v}_{w}^{\mathcal{I}} + \boldsymbol{v}_{c}^{\mathcal{I}}.
$$

A fresh measured water velocity takes priority over the model. Prediction uses

$$
\boldsymbol{p}_{k+1}^{\mathcal{I},-} =
\boldsymbol{p}_{k}^{\mathcal{I}} + \Delta t\,\boldsymbol{v}_{g,k}^{\mathcal{I}},
\qquad
\boldsymbol{v}_{c,k+1}^{\mathcal{I},-} = \boldsymbol{v}_{c,k}^{\mathcal{I}},
$$

$$
\boldsymbol{v}_{g,k+1}^{\mathcal{I},-} =
\begin{cases}
\boldsymbol{v}_{w,\mathrm{model},k}^{\mathcal{I}} + \boldsymbol{v}_{c,k}^{\mathcal{I}},
& \text{model selected}, \\
\boldsymbol{v}_{g,k}^{\mathcal{I}}, & \text{otherwise}.
\end{cases}
$$

Covariance propagates as $P^{-} = FPF^{T} + Q_d$,
with process noise scaled by $\Delta t$ and model velocity variance added during
fallback. The measurement vector $\boldsymbol{z}$ contains the components listed
below for the active input, expressed in $\mathcal{I}$:

| Input | Measurement vector $\boldsymbol{z}$ | Observation $\boldsymbol{h}(\boldsymbol{x})$ |
|---|---|---|
| Position | $\boldsymbol{p}_{\mathrm{meas}}^{\mathcal{I}}$ | $\boldsymbol{p}^{\mathcal{I}}$ |
| Ground velocity | $\boldsymbol{v}_{g,\mathrm{meas}}^{\mathcal{I}}$ | $\boldsymbol{v}_{g}^{\mathcal{I}}$ |
| Water velocity | $\boldsymbol{v}_{w,\mathrm{meas}}^{\mathcal{I}}$ | $\boldsymbol{v}_{g}^{\mathcal{I}} - \boldsymbol{v}_{c}^{\mathcal{I}}$ |

$$
K = P^{-}H^{T}
\left(HP^{-}H^{T} + R\right)^{-1},
\qquad
\boldsymbol{x}^{+} = \boldsymbol{x}^{-} +
K\bigl(\boldsymbol{z} - \boldsymbol{h}(\boldsymbol{x}^{-})\bigr).
$$

Position and ground velocity initialize independently from available inputs;
current starts from its configured prior.

## Parameters

Parameters use the prefix `plugins.horizontal_ckf.`. Noise and covariance values
are **variances**; process noise specifies variance growth per second.

| Parameter | Default | Description |
|---|---:|---|
| `overwrite_position` | true | Write filtered UTM/geographic position. |
| `overwrite_velocity_over_ground` | true | Write filtered ground velocity and course over ground. |
| `overwrite_current` | true | Write estimated current in $\mathcal{I}$. |
| `process_noise_pos` | 0.1 | Position process noise. |
| `process_noise_velocity` | 0.2 | Ground-velocity process noise. |
| `process_noise_current` | 0.01 | Current process noise. |
| `measurement_noise_pos` | 1.0 | Position measurement variance. |
| `measurement_noise_velocity_over_ground` | 0.01 | Ground-velocity measurement variance. |
| `measurement_noise_velocity_through_water` | 0.01 | Water-velocity measurement variance. |
| `model_velocity_variance` | 1.0 | Model contribution to ground-velocity prediction variance. |
| `init_cov_pos` | 25.0 | Initial position covariance. |
| `init_cov_velocity` | 1.0 | Initial ground-velocity covariance. |
| `init_cov_current` | 1.0 | Initial current covariance. |
| `init_current_speed` | 0.0 | Initial current speed (m/s). |
| `init_current_direction` | 0.0 | Initial current direction (degrees clockwise from north). |
| `water_velocity_timeout` | 1.0 | Maximum accepted water-measurement age (s). |
| `utm_northp` | true | Hemisphere for UTM-only position input. |

The overwrite flags can be changed live. Disabling one preserves the incoming
state fields while estimation continues internally. Other parameters are read
at startup.

## Source selection and limits

Measured water velocity wins while its tracked age is at most
`water_velocity_timeout`; a nonnegative timeout defaults to 1 s. If it expires, an
earlier predictor output is selected. If neither source is available, the
water-velocity output becomes NaN. Only newly accepted sensor measurements are
fused; a held measurement is not a new independent observation. Model velocity
is instead a process input with `model_velocity_variance` added each prediction.

Position-only updates can establish horizontal ground velocity. Body velocity
inputs need valid body-to-NED attitude. Current becomes available after a water
source participates; before that, a configured current prior is internal only.
Current accuracy requires enough information to separate water motion from
ground motion. A model bias can appear as current.

Filtered ground velocity preserves the last measured NED down component. Without
that, it uses water down velocity when available, otherwise zero. This is a
horizontal estimator, not a heave filter. A position block is reinitialized on
UTM-zone/hemisphere changes. With direct UTM input and no latitude, `utm_northp`
selects the hemisphere.

All numerical settings must be finite. Process noise, water timeout and initial
current speed may be zero; measurement/model variances and initial covariances
must be positive. Position variances use m²; velocity/current variances use
(m/s)². Process values express the corresponding variance growth per second;
model variance is added per prediction, without time scaling.
