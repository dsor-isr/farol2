# Force-to-RPM conversion

`ThrusterRpmConverter` is called by `allocation_node`; it is not a separate ROS
node. It maps each signed thruster force to RPM, retaining the configured
thruster order. All thrusters share one calibration and pair of RPM limits.
See the [README](../README.md) for the parameter names.

## Calibrated curves

The `thrust` strategy always uses a static curve. `thrust_rudder` uses the same
curve when `rpm_conversion.mode` is nonzero (conventionally `1`). For coefficients
$[a,b,c]$, the signed force is represented by

$$
F = aN^2+bN+c,
\qquad
N = \frac{-b+\sqrt{b^2-4a(c-F)}}{2a},
$$

where $F$ is in N and $N$ is in RPM. Coefficient units are N/RPM², N/RPM, and N.
Forward and reverse thrust have separate coefficient arrays, selected by force
sign. The forward root is capped by `max_rpm`; the reverse root is floored by
`min_rpm`. Exactly zero force gives zero RPM, regardless of the constant term.

The selected root must have the intended RPM sign across the operating range.
For a pure quadratic, positive forward $a$ and negative reverse $a$ give this
behaviour. There is no linear-model fallback when $a=0$, dead-zone compensation,
or general root-selection logic.

## Propeller model

With `thrust_rudder` and mode `0`, conversion also uses the latest through-water
surge $u$ from navigation. Define

$$
A=\rho D^4 K_{T,BP}, \qquad B=-Au/P,
$$

where $\rho$ is fluid density, $D$ diameter, and $P$ pitch. The implemented
forward and reverse roots, in revolutions per second, are

$$
n =
\begin{cases}
\dfrac{-B+\sqrt{B^2+4AF}}{2A}, & F>0,\\[6pt]
-\dfrac{-B+\sqrt{B^2+4A|F|}}{2A}, & F<0,\\[6pt]
0, & F=0.
\end{cases}
$$

The command is $N=60n$, capped or floored by the corresponding RPM bound. Positive
and negative force use the same propeller constants. Surge-dependent conversion
accounts for propeller advance speed without changing the thruster geometry.
It uses the latest cached surge, with no navigation timeout.

## Model requirements and limits

The coefficient arrays must each contain three finite doubles; the parameter
loader checks this. Other model relationships are not fully validated. Use
finite, nonzero quadratic coefficients with nonnegative discriminants, positive
propeller constants, and physically meaningful RPM bounds. A bad calibration or
nonfinite command can propagate invalid values into the RPM message.

RPM limits are applied per thruster after allocation. They do not trigger another
allocation solve, and the node does not report achieved versus requested wrench.
