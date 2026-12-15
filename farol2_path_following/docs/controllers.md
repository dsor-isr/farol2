# Controller selection and gains

See the [README](../README.md) for the available controllers and
[UpdateGains](UpdateGainsPF.md) for runtime vector layouts. Values in the
[template](../config/path_following.yaml) are starting examples, not vehicle tuning.
All controllers are horizontal; their formulas use metres, seconds and radians
internally. Supply finite navigation/path fields and a nonzero path derivative.
The node does not validate freshness or all numerical preconditions.

## Heading controllers

- **Breivik:** line-of-sight heading from cross-track error and `delta_h` lookahead
  in metres. Larger lookahead gives gentler convergence. Surge is clamped to
  [0, 1.5] m/s, gamma rate to [−0.5, 0.5]. Its virtual target adjusts to along-track
  error. `delta_h` is loaded at construction; runtime gain updates are rejected.
- **Fossen:** closest-point LOS with a fixed initial lookahead of 2 m. It has no
  gain YAML block; `UpdateGains [lookahead]` changes it. Surge is clamped to
  [0, 1.5] m/s. Its publisher currently converts heading back to radians, although
  the inner-loop attitude topic expects degrees.
- **ILOS:** closest-point LOS with integral cross-track correction. `delta` is
  positive lookahead in metres; `ki` scales the integrated correction (m/s in
  this implemented normalization). The integral derivative is
  `e*delta / ((e + ki*integral)^2 + delta^2)`. Integration currently uses the
  one-sided condition `e < delta/2`, rather than an absolute corridor. Reset
  sets `ki` to zero as well as clearing references: reapply `[delta, ki]` after
  a stop if integral action is wanted again.
- **Pramod:** closest-point integral guidance with a smoothed saturation and
  anti-windup. `kp` weights cross-track error (1/s), `ki` weights its integral
  (1/s²). The implementation uses a fixed 1.618 m/s design speed. The saturation
  bound `es` is uninitialized at construction and has no YAML parameter. Before
  starting, call `UpdateGains [kp, ki, es]` with a meaningful bound below 1
  (for example 0.9); the two-element form leaves it unchanged. Keep `kp` and
  the controller interval positive.
- **Ravi:** closest-point guidance with current feed-forward and integral action
  inside a corridor. `e_turn` is an outer convergence distance in metres;
  `min_corridor` is minimum integral half-width in metres. `xi` is dimensionless
  damping ratio; `w0_min` is the inner-corridor bandwidth in rad/s.
  `epsilon_current` is a dimensionless multiplier on estimated cross-current
  uncertainty. The controller uses fixed design speed 1.72 m/s. It needs finite
  current, and `abs(cross_current*epsilon_current/1.72) <= 1` for its integral-bound
  calculation. No node-level check enforces this domain.

ILOS, Pramod and Ravi publish heading in degrees and use planning's closest-point
mode. Their gamma topic reports planning's gamma instead of integrating a target.

## Yaw-rate controllers

**Lapierre** and **Samson** use cross-track and heading error with curvature
feed-forward. `k1` damps heading error (1/s); `k2` couples cross-track error to
turn rate (1/m²); `theta` is the asymptotic approach angle in radians;
`k_delta` scales cross-track error (1/m). Lapierre's `k3` (1/s) adjusts virtual
progress from along-track error. Samson accepts `k3` but does not use it in the
closest-point law. Both clamp surge to [0, 1.5] m/s. Samson's denominator
`1 - curvature*cross_track` must remain away from zero.

**Aguiar** and **Marcelo** control an offset point using surge and yaw rate.
`delta` is its signed longitudinal offset in metres and must be nonzero;
`kx/ky` weight saturated body-position errors (m/s in the implemented tanh
normalization), `kz` damps virtual-progress error (1/s). `k_pos` and `k_currents`
are position/current observer gains (1/s and 1/s²). Marcelo additionally accepts
`rd`, a three-element reference direction, and `d`, a path-frame offset in metres.
`rd` must not be parallel to the path tangent. These vectors are startup-only.
Aguiar currently forces its estimated current components to zero each cycle;
its observer gains therefore do not provide current compensation.
Marcelo publishes its observer components on `current/x` and `current/y`.

All four yaw-rate controllers currently undo their degrees/s conversion when
publishing, so their topic values are **rad/s**. The inner loop interprets these
as degrees/s. They require a separate runtime correction before those commands
match the intended physical rate; this documentation pass leaves code unchanged.

## Surge/sway controllers

**Romulo** requires independent surge/sway capability. `ke` is a four-element
row-major 2×2 position-feedback matrix (1/s); `kz` damps virtual-progress error.
Both velocity commands are clamped to [−0.5, 0.5] m/s. It supplies no heading
command, so heading ownership remains with another reference source if needed.

**RelativeHeading** requires surge/sway capability and commands heading equal to
the path tangent plus `yaw_offset` in radians. `kx/ky` are position-feedback gains
(1/s); `kz` damps virtual-progress error. `p_sat` contains positive longitudinal
and lateral error-saturation scales in metres. CPF correction affects virtual
progress but is not included in its direct velocity feed-forward term.

## Progress and compatibility

Virtual-target controllers integrate their own gamma, seed planning with it on
Start, and publish it each cycle. Their reverse-progress guard prevents crossing
an integer section boundary backward; it assumes the planning section
parameterization. They do not explicitly select planning's gamma mode on Start,
so configure/reset planning appropriately when changing from closest-point control.
`ResetVT` affects these controllers only; closest-point controllers inherit a
successful no-op reset.

CPF adds `vc` in gamma/s to nominal progress rate. Converting that to speed
requires the path derivative norm; there is no universal metres-per-gamma scale.
Fossen and Samson do not publish gamma, so consumers needing a local progress
topic must use planning data or another compatible controller.

Start preserves open-loop and survey-speed inner-loop modes. This is not a unit
conversion: these algorithms calculate linear velocity references, while the
inner loop interprets open-loop x as an RPM fraction. Choose the inner-loop mode
and speed profile deliberately; Start's success does not establish semantic
compatibility for every algorithm/mode pair.

For broader theory, the original documentation links this
[review of path-following control strategies](https://arxiv.org/abs/2204.07319).
The descriptions here follow the current source, including its limitations.
