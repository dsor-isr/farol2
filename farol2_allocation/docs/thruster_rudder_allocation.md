# Thruster and rudder allocation

The `thrust_rudder` strategy is intended for a vehicle driven forward by fixed
thrusters and steered by one rudder. It runs inside `allocation_node`; it is not
a separate ROS node. `thruster_rudder` and `thruster_rudder_allocation` are legacy
aliases. See the [README](../README.md) for parameters and interfaces.

## Splitting propulsion and steering

The node sends only $[F_x,0,0,0,0,0]^\mathsf{T}$ to the
[thruster allocator](static_thruster_allocation.md), then converts those forces
to [RPM](rpm_conversion.md). Requested yaw torque $T_z$ controls the rudder.
Sway, heave, roll, and pitch requests are ignored.

## Fixed-gain method

`allocation.rudder.method: fixed_gain` is the default. It retains the existing
command law:

$$
\delta = \operatorname{clip}\left(
\frac{T_z}{K_s\,l\,1.75},\delta_{\min},\delta_{\max}\right).
$$

$l$ is `allocation.rudder.cm_distance`; $K_s$ is `allocation.model.K_s`.
The calculation uses radians internally. Configuration bounds and published
angles use degrees. A positive torque gives a positive angle when $K_s$ and $l$
are positive. Neither denominator may be zero.

The factor **1.75 is fixed (Because it is a quick fix for Magic Electric nominal speef and avoids division by zero)**, not a measured flow quantity. Steering gain must be
calibrated for the vehicle and operating conditions. This method does not require
valid navigation feedback to produce a rudder command.

## Flow-dependent method

`allocation.rudder.method: flow_model` calls `solveDeltaFromTau()`, the inverse
lift/drag model. This accounts for changing rudder effectiveness with flow speed
and direction, instead of assuming a fixed gain. It requires calibrated `K_L`,
`K_D0`, and `K_D1`; `K_s` is not used by this method.

For a rudder a distance $l$ directly aft of the body origin, the local planar
velocity through water in body axes is

$$
v_s = \begin{bmatrix}u\\v-rl\end{bmatrix},
\qquad U^2 = v_s^\mathsf{T}v_s,
\qquad \gamma = \operatorname{atan2}(v-rl,u).
$$

$u,v$ are body surge and sway in m/s; $r$ is yaw rate in rad/s. Navigation supplies
yaw rate in degrees/s, which is converted before this calculation. Absolute
heading is unnecessary because the velocity is already expressed in body axes.

For angle of attack $\alpha=\delta+\gamma$, the model is

$$
L = K_L\alpha U^2,\qquad
D=(K_{D0}+K_{D1}\alpha^2)U^2,
\qquad T_z=l(L\cos\gamma+D\sin\gamma).
$$

The coefficients include the scaling needed to obtain lift and drag in N. They
must match the vehicle's rudder; values copied from a simulator are not a
hardware calibration. Substituting the force laws gives a quadratic in $\alpha$:

$$
a\alpha^2+b\alpha+c=0,\qquad
a=K_{D1}\sin\gamma,\quad
b=K_L\cos\gamma,\quad
c=K_{D0}\sin\gamma-\frac{T_z}{lU^2}.
$$

The solver uses a linear solution when the quadratic coefficient is negligible;
otherwise it evaluates the quadratic roots and chooses the one requiring the
smaller absolute deflection $\delta=\alpha-\gamma$. The result is clipped to the
same mechanical angle limits as `fixed_gain`. Saturation prevents exact torque
tracking when the requested torque exceeds rudder authority.

With straight flow and zero drag projection, the law reduces to
$\delta=T_z/(lK_LU^2)$. Doubling speed therefore quarters the angle needed for the
same torque. With sideslip, a zero-torque request can still require nonzero
deflection to cancel the flow angle.

### Low flow and invalid data

If local speed is below `allocation.rudder.min_flow_speed` (default 0.05 m/s),
or the required velocity/yaw-rate values are nonfinite, `flow_model` commands zero
angle. It does not substitute artificial flow or fall back to `fixed_gain`.
An unsolvable model equation or nonfinite torque also gives zero angle.

The model assumes planar flow at an aft rudder and a small-angle lift law. It
does not model stall, propeller wash, or arbitrary rudder mounting geometry.
Navigation is cached without a freshness timeout, so finite but old feedback can
still be used.

## Selecting a method

Set `allocation.rudder.method` in the vehicle's `allocation.yaml`, or change it
through the running node's ROS parameter service:

```sh
ros2 param set /magicelectric0/actuator_allocation allocation.rudder.method flow_model
```

Only `fixed_gain` and `flow_model` are accepted. Changes use the coefficients
loaded at startup and take effect on the next allocation cycle without blending.
An invalid method or unsuitable calibration is rejected without changing the
current selection. `flow_model` requires finite `K_L > 0` and `K_D0/K_D1 >= 0`;
`fixed_gain` requires finite `K_s > 0`. Distance must be positive, and angle limits
must be finite, ordered, and include zero. Restart after changing calibration
coefficients or the flow cutoff.

## Surge drag

Both methods also calculate rudder surge drag when flow data is available. The
node stores this result but does not add it to the propulsion request. In
`fixed_gain`, changing lift/drag coefficients therefore leaves commands unchanged;
in `flow_model`, those coefficients determine steering as described above.

## Mission state and RPM ownership

The node starts with mission status zero. While it remains zero, the rudder is
commanded to zero degrees and feedback-mode RPM is zero. Any nonzero status
allows allocation. Status is cached without a timeout; there is no arming service
in this package.

With inner-loop `open_loop` selected, allocation still computes the rudder
command but leaves RPM publication to the inner loop. It does not combine force
requests with that direct RPM vector. The inner loop must apply any required
mission gating to its own output. Missing open-loop status for two allocation
periods makes allocation publish zero RPM and a neutral rudder until status
recovers or selects feedback control.

Propeller RPM mode 0 additionally uses the latest through-water surge; RPM mode 1
uses the static force calibration independently of the rudder-method selection.
