# Water-velocity predictor

`water_velocity_predictor` integrates planar surge/sway/yaw dynamics from measured
actuator feedback. It supplies a separate model prediction for
[horizontal-filter fallback](horizontal_ckf.md), preserving a measured water
velocity while it is available. See the [README](../README.md).

## Propulsion choices

`plugins.water_velocity_predictor.propulsion_model` selects one of two models:

| Model | Inputs and force calculation |
| --- | --- |
| `propeller_rudder` (default) | First RPM and first surface angle. Two identical propellers supply surge; rudder flow supplies yaw torque. |
| `thrusters` | One measured RPM per configured frame. Signed thrust curves and TF geometry provide body surge/sway force and yaw torque. No surface-angle input required. |

Thruster mode requires unique, nonempty `thruster_frames`, ordered like RPM
feedback, and finite three-element `thrust_curve_forward`/`thrust_curve_reverse`
arrays. Frame names receive `frame_prefix` when needed. For each nonzero RPM,

$$
T=a\,RPM^2+b\,|RPM|+c.
$$

Choose the curve by RPM sign; zero RPM gives exactly zero force. Coefficients
must return signed thrust along each thruster's local +X axis. Reverse curves
normally return negative force. Static TF supplies positions and axes, using
allocation's geometry convention. Prediction waits for all required geometry
and an exact-length finite RPM vector. Geometry is cached after success.
Measured shaft feedback already includes actuator lag; this branch clamps RPM
but does not apply the propeller branch's rate limiter.

For propeller/rudder mode, RPM is clamped then rate-limited using
`rpm_rate_limit` in RPM/s. The first accepted RPM initializes directly, without
ramping from zero. A zero/negative rate limit holds that initial model RPM;
it does not disable limiting. With $n=RPM/60$, positive-RPM surge thrust is

$$
\tau_u=2\rho n^2D^4K_{T,BP}\left(1-\frac{u}{np}\right),
$$

with sign reversed for negative RPM and zero thrust when $|np|<10^{-6}$.
The factor 2 assumes two identical propellers represented by the first RPM.
The rudder uses its first measured angle, converted from degrees and clamped to
`±abs(control_surface_angle_limit_deg)`.

## Planar dynamics

With $m_v=m_u-m_{uv}$, the model integrates forward Euler:

$$
\dot u=\frac{\tau_u+m_v v r+x_u u+x_{uu}|u|u}{m_u},
$$

$$
\dot v=\frac{\tau_v-m_u u r+Y_v v+Y_{vv}|v|v}{m_v},
$$

$$
\dot r=\frac{\tau_r+\tau_{bias}+m_{uv}uv-d_1r-d_2r|r|}{m_r}.
$$

Here the products $x_u u$ and $Y_v v$ use the linear damping coefficients;
$x_{uu}|u|u$ and $Y_{vv}|v|v$ are quadratic damping. Translational damping
coefficients are normally negative; yaw damping is subtracted and normally
positive. Parameters use kg, kg·m², N, N·m, metres and radians as appropriate.
There is no restoring force, roll/pitch/heave dynamics, or measurement correction
of the model's internal $(u,v,r)$.

In propeller mode, rudder flow is $V=[u,v-r\ell]^T$ with arm $\ell$.
Let $\gamma=\operatorname{atan2}(V_y,V_x)$ and
$\alpha=\operatorname{wrap}(\delta+\gamma)$. Then

$$
L=K_L\alpha|V|^2,\quad
D=(K_{D0}+K_{D1}\alpha^2)|V|^2,\quad
\tau_r=\ell(L\cos\gamma+D\sin\gamma).
$$

No rudder sway/drag force is added to the translational equations in this branch.

## Configuration and availability

The [template](../config/nav.yaml) lists every parameter with units and code
values. Physical defaults describe an illustrative hull/propulsion model, not
universal calibration. Set RPM limits, inertia, damping, geometry/thrust curves
or propeller/rudder coefficients from the vehicle model. `m_u` and computed
`m_v` must be positive; `abs(m_r)` must be at least 1e-9. Initial `u/v` use m/s;
`init_r` uses rad/s. These are startup settings.

The predictor starts only when required actuator feedback is available. It then
continues using sample-and-hold feedback, including between messages; there is no
actuator-age timeout. Missing inputs or invalid intervals skip prediction.
A mismatched RPM vector or unavailable TF prevents thruster-mode prediction.
Long intervals or unsuitable coefficients can make this Euler model unstable.

The model always keeps `predicted_water_velocity_body=(u,v,0)` separate. It fills
the published water channel only if that channel is unavailable; the horizontal
filter later handles measured-water expiry and source selection. A measured
water update does not reset the model. Predicted yaw rate is diagnostic and is
not written to navigation angular velocity.

`water_velocity_predictor/uvr` contains u/v in m/s and r in rad/s.
`water_velocity_predictor/tau` contains surge force, yaw torque and yaw rate in
degrees/s, despite its name. See [diagnostics](pipeline.md#diagnostics-and-tuning).
