# PID theory and gain design

This page describes the scalar PID used by `farol2_inner_loop`, including the
implemented discrete equations and model-based initial gains. For mode selection,
configuration and ROS interfaces, see the [package README](../README.md).

## Channel model and scope

Each PID controls one scalar channel and produces force or torque. Velocity
channels regulate body linear velocity or body angular velocity; attitude and
vertical channels regulate a coordinate using its rate for damping. Channels
share no controller state. Coupling between axes is left to the vehicle dynamics
and allocation.

The gain formulas below approximate each velocity channel around an operating
point. They assume diagonal inertia/damping and neglect coupling, restoring
forces, actuator dynamics and saturation. Attitude formulas additionally assume
that the controlled angle rate can be approximated by the corresponding body
rate. For large roll/pitch motion, p/q/r are not Euler rates and this approximation
must be reconsidered.

## Control law and signs

Let $y_k$ be the measured state, $r_k$ the reference used for control, $v_k$ its
measured or estimated state rate, $\dot r_k$ and $\ddot r_k$ the generated reference
derivatives, and $h_k>0$ the controller interval. The implementation uses:

$$
e_k=y_k-r_k, \qquad e^v_k=v_k-\dot r_k.
$$

For attitude/course channels, $e_k$ is wrapped to $[-\pi,\pi]$; calculations use
radians internally. With this state-minus-reference convention the PID terms
carry negative signs:

$$
u=-K_p e-K_i\int e\,dt-K_d e^v+f.
$$

The output is limited by:

$$
u^s_k=\operatorname{clip}(u_k,u_{\min},u_{\max}).
$$

For linear channels the result is force in N; for angular channels it is torque
in N·m. The altitude channel negates the PID result before publishing Fz, because
increasing clearance requires motion opposite to positive-down heave.

The implemented feed-forward term is:

$$
f_k=k_{ffv,lin}v_k+k_{ffv,sq}v_k|v_k|+k_{ffa}\ddot r_k.
$$

Here **$v_k$ is the rate of the controlled state**. For yaw control it is body yaw
rate, while for a surge-velocity PID it is an estimate of surge acceleration.
These coefficients therefore do not automatically provide velocity-drag
compensation on a velocity PID. The model-based gains below assume these
coefficients are zero.

## Reference and feedback processing

The reference generator first limits successive reference changes, when enabled:

$$
r^L_k=r^L_{k-1}+\operatorname{clip}
  (r^{raw}_k-r^L_{k-1},-Lh_k,Lh_k).
$$

Attitude reference differences and resulting angles are wrapped. On the first
sample after reset, the generator initializes directly to the incoming reference;
it does not ramp from zero or from measured state.

An optional Bessel or Butterworth low-pass filter produces $r^F$, $\dot r$ and
$\ddot r$, using the configured order, cutoff and discretization. The PID uses
$r=r^F$ only when `use_filtered_ref_for_control` is true; otherwise it uses $r^L$.
Disabling `use_ref_lpf` sets both reference derivatives to zero, including when
the rate limiter is enabled.

Attitude PIDs receive the corresponding p/q/r measurement as $v$. Depth receives
body-z ground velocity and altitude receives its negative. If a measured rate
is NaN, the PID falls back to differentiating its controlled state. Course and
velocity PIDs also estimate their state rate using this filtered differentiator:

$$
H(s)=\frac{\omega_c s}{s+\omega_c},
$$

$$
v_k=\frac{2-\omega_c h_k}{2+\omega_c h_k}v_{k-1}
   +\frac{2\omega_c}{2+\omega_c h_k}(y_k-y_{k-1}).
$$

This is the Tustin discretization; angle state differences are wrapped. The
first estimated rate after reset is zero. `lpf_wc` supplies this differentiator
cutoff as well as the reference-filter cutoff. Finite measured-rate inputs take
priority and are used directly. The differentiator also updates on those samples
so its history stays current when a rate becomes NaN. A finite measured rate is
used again immediately when it returns. Infinite rates, invalid states, stale
navigation and invalid controller intervals still inhibit control.

## Positional PID and conditional integration

With `delta_implementation: false`, compute:

$$
P_k=-K_p e_k,\qquad D_k=-K_d e^v_k,\qquad
\Delta I_k=-K_i e_k h_k.
$$

Form the candidate output using the proposed integral update:

$$
\tilde u_k=P_k+I_{k-1}+\Delta I_k+D_k+f_k.
$$

Reject that integral update only when it would drive saturation further:

$$
I_k=\begin{cases}
I_{k-1},&\tilde u_k>u_{\max}\ \land\ \Delta I_k>0,\\
I_{k-1},&\tilde u_k<u_{\min}\ \land\ \Delta I_k<0,\\
I_{k-1}+\Delta I_k,&\text{otherwise}.
\end{cases}
$$

Then $u_k=P_k+I_k+D_k+f_k$, followed by output clipping. This conditional
integration prevents accumulation into saturation while permitting recovery,
including with asymmetric output limits. The integral state is zero after reset.

While the vehicle is [paused](operation.md#pause), $I_k=I_{k-1}$.

## Delta PID and back-calculation

With `delta_implementation: true`, the controller accumulates increments:

$$
\Delta P_k=-K_p(e_k-e_{k-1}),\qquad
\Delta I_k=-K_i e_k h_k,
$$

$$
\Delta D_k=-K_d(e^v_k-e^v_{k-1}),\qquad
\Delta f_k=f_k-f_{k-1}.
$$

The derivative increment is initialized to zero on the first call. Previous
error, feed-forward and output states otherwise start at zero. The proportional
increment is the difference of the stored wrapped errors; it is not separately
wrapped after subtraction.

The unsaturated requested output rate and back-calculation correction are:

$$
\dot u^{req}_k=
 \frac{\Delta P_k+\Delta I_k+\Delta D_k+\Delta f_k}{h_k},
$$

$$
K_a=\frac1{h_k},\qquad
\dot u_k=\dot u^{req}_k-K_a(u_{k-1}-u^s_{k-1}),
$$

$$
u_k=u_{k-1}+h_k\dot u_k,\qquad
u^s_k=\operatorname{clip}(u_k,u_{\min},u_{\max}).
$$

The correction removes the previous sample's saturation excess in one control
interval. $K_a$ is derived from the current interval, not a configurable gain.
Away from saturation, each update adds changes in P, D and feed-forward together
with the integral input. Initial derivative handling follows the initialization
above. Under saturation the back-calculation update differs from positional
conditional integration.

The delta form has no integral of its own: it is what the command has beyond P, D
and feed-forward. While the vehicle is [paused](operation.md#pause), the controller
computes it once, $I=u_{k-1}-P_{k-1}-D_{k-1}-f_{k-1}$ clipped to the output limits,
and uses $u_k=P_k+I+D_k+f_k$. It holds zero if the last command was saturated,
because the difference then says nothing about the integral.

The node resets PID and reference-generator history on source changes or loss of
usable commands/feedback. Neither anti-windup implementation receives downstream
thruster saturation feedback; its limits are the configured channel limits.

## Gain design from channel dynamics

### Linearize one channel

Use the model convention in which added mass and resistive damping coefficients
are positive. For linear or angular velocity $v$:

$$
M\dot v+d_1v+d_2|v|v=\tau,
$$

where $M$ is rigid-body mass plus added mass, or rigid-body inertia plus added
inertia for rotation. Around an operating velocity $v_0$:

$$
D=d_1+2d_2|v_0|,\qquad
\delta\dot v=-\beta\delta v+\alpha\delta\tau,
\qquad \alpha=\frac1M,\quad\beta=\frac D M.
$$

The equilibrium force/torque is $d_1v_0+d_2|v_0|v_0$. An integral term can supply
this steady demand; the pole calculation concerns perturbations about that
operating point. Choose the water-relative operating velocity when using
hydrodynamic damping. Ground-velocity tracking assumes locally constant current
for the same channel linearization.

### Velocity PI gains

For linear velocity or body angular velocity, take $K_d=0$. The closed-loop
characteristic polynomial is:

$$
s^2+(\beta+\alpha K_p)s+\alpha K_i.
$$

Matching $s^2+2\xi\omega_n s+\omega_n^2$ gives thesis Eq. (5.8):

$$
\boxed{K_p=\frac{2\xi\omega_n-\beta}{\alpha}
             =2\xi\omega_n M-D},\qquad
\boxed{K_i=\frac{\omega_n^2}{\alpha}=M\omega_n^2},\qquad K_d=0.
$$

### Attitude PID gains

Approximating $\dot q=v$ for the controlled angle $q$ adds an integrator to the
plant. The characteristic polynomial becomes:

$$
s^3+(\beta+\alpha K_d)s^2+\alpha K_p s+\alpha K_i.
$$

Place the third pole at $-10\xi\omega_n$, alongside the desired second-order
pair:

$$
(s+10\xi\omega_n)(s^2+2\xi\omega_n s+\omega_n^2)
=s^3+12\xi\omega_n s^2+(20\xi^2+1)\omega_n^2s+10\xi\omega_n^3.
$$

Matching coefficients gives thesis Eq. (5.12):

$$
\boxed{K_p=(20\xi^2+1)\omega_n^2 M},\qquad
\boxed{K_i=10\xi\omega_n^3 M},\qquad
\boxed{K_d=12\xi\omega_n M-D}.
$$

### Depth and altitude PID gains

For a submerged, approximately level vehicle above a flat bottom, depth obeys
$\dot z\approx w$. Linearize the heave dynamics at $w_0=0$ m/s:

$$
M_z=m+m_{a,z},\qquad D_z=d_{1,z}+2d_{2,z}|w_0|=d_{1,z}.
$$

Use the position-controller formula (thesis Eq. 5.12) with $M=M_z$ and $D=D_z$.
Both vehicles use $\xi=0.75$ and $\omega_n=0.2$ rad/s:

| Vehicle | $M_z$ (kg) | $D_z$ (N·s/m) | $K_p$ (N/m) | $K_i$ (N/(m·s)) | $K_d$ (N·s/m) | Output limits (N) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| myellow | 98.5 | 4.1879 | 48.265 | 5.91 | 173.1121 | ±30 |
| bluerov | 41.4081 | 1.113 | 20.289969 | 2.484486 | 73.42158 | ±6 |

Altitude $h=z_{bottom}-z$ has $\dot h\approx-w$ over a flat bottom. Its PID uses
negative heave rate and its output is negated before publication, so it uses the
**same positive gains** as depth. Both channels use positional PID with conditional
integration and reference filtering disabled in these vehicle configurations.

At full submergence, net buoyancy is a constant disturbance, so it changes the
required integral equilibrium but not the local poles. The default world uses
$\rho=1028$ kg/m³ and $g=9.8$ m/s². Holding depth requires
$F_{z,eq}=(\rho V-m)g$: +10.1467 N for myellow and −1.3375824 N for BlueROV.
Myellow's depth/altitude limits are therefore ±30 N; the former ±6 N limits
could not balance its buoyancy. BlueROV retains ±6 N.

Focused checks used the current PID and simulator dynamics/thruster classes,
constraining motion to heave, with the configured damping, buoyancy, motor delay,
lag and deadzone. Depth steps 0 → 2 → 1 → 3 m and the corresponding altitude
steps over a flat bottom converged for both vehicles. These checks exercise the
channel model, not the complete navigation, sensor and allocation system.

Near the surface the simulator varies displaced volume with immersion; the
constant-buoyancy linearization no longer applies. Vehicle tilt, vertical current
and changing bottom height also affect the depth/altitude kinematic approximation.

### Choosing a starting point

1. Read the channel's mass/inertia, added mass/inertia and damping from the vehicle
   model in `farol2_bringup/config/<vehicle>/default/sim.yaml`.
2. Choose the operating velocity and compute $M$ and $D$.
3. Start with $\xi$ between 0.7 and 0.8 and $\omega_n=0.2$ rad/s. Higher bandwidth
   needs sufficient actuator authority and allowance for sampling and delays.
4. Check the resulting gains and channel output limits. Nonnegative velocity
   $K_p$ requires $\omega_n\ge D/(2\xi M)$; nonnegative attitude $K_d$ requires
   $\omega_n\ge D/(12\xi M)$. Clamping a negative gain changes the designed poles.
5. Check step tracking and disturbance recovery in simulation, including saturation
   and actuator delay, before increasing bandwidth.

For example, mblack surge at $v_0=0.3$ m/s has $M=28.5+20=48.5$ kg and
$D=0.2+2(25)(0.3)=15.2$. Choosing $\xi=0.75$, $\omega_n=0.25$ rad/s gives
$K_p=2.9875$, $K_i=3.03125$, $K_d=0$.

These are local pole-placement gains, not a guarantee of nonlinear step
performance. Reference zeros, restoring moments, coupling and allocation can
change the response. In particular, BlueROV's buoyancy-center offset creates
roll/pitch restoring moments absent from this mass/drag model.

The `change_pid_params` service's optional `w0/xi/mr` shortcut currently computes
$K_p=(20\xi^2+1)\omega_n^2M$, $K_i=10\xi\omega_n^3M$ and
$K_d=12\xi\omega_nM$ for **every** channel. It omits $D$ and does not select the
velocity PI formula. Supply explicit gains to apply the formulas above.

The vehicle YAML starting gains use $\xi=0.75$, operating surge 0.3 m/s, and
zero operating sway, heave and angular rates. Bandwidth starts at 0.2 rad/s;
where a gain would be negative, it is rounded up to the next 0.05 rad/s increment
above 1.05 times the corresponding zero-gain boundary. Identical model parameters
yield identical gains. The YAML files are the source of truth for configured
values. MagicElectric's surge PID gains apply only in feedback velocity modes;
its startup propulsion mode is open-loop RPM.

## Debug values

`PidDebug` uses internal SI units, including radians. In positional mode,
`p_term`, `i_term` and `d_term` are output contributions. In delta mode they are
the increments defined above. `ff_term` is the current feed-forward contribution.
The node publishes the clipped output in both `tau` and `tau_sat`; `tau_d` and
`tau_dot` expose the requested/corrected output-rate diagnostics described by the
implementation. In positional mode `tau_d` is the integral input rate and
`tau_dot` is the unsaturated output difference divided by the control interval.
`a_term` reports $K_a(u_k-u^s_k)$ after the update: the current saturation excess
scaled by the anti-windup gain. It is not the conditional-integration decision.
The message fields `error_rate_dot`, `ffv_term` and `ffa_term` are currently not
populated by the node and remain zero.
