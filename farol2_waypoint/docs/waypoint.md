# Waypoint controllers

See the [README](../README.md) and [service reference](sendWpType1.md).

## Standard and loose

For distance d outside `cdist`, the unsuppressed surge is
`ku * asin((d-cdist)/(abs(d-cdist)+ks)) * 2/pi`. Positive `ks` controls how gently
it approaches the speed scale `ku`; heading error then reduces forward motion.
The bearing-to-target heading is published in degrees. Inside the arrival radius,
surge is zero and the previous heading reference is retained. This is a radius
hold, not a drift-free station-keeping controller.

Loose control additionally bounds heading-reference change using `speed_turn`
in degrees/s and the configured period. A new controller begins with zero heading
output, so the first turn is limited from that reference rather than the measured
heading. The `turn_radius_flag` affects standard only: true selects a fixed 0.5
surge multiplier. Loose/heading ignore that flag.

With `open_loop=true`, standard instead commands x=0.3 while outside the radius,
independent of the distance and heading scaling. This is an RPM fraction only if
the inner loop is already in open-loop mode; otherwise it is interpreted as
velocity. Loose and heading ignore this setting. The node never calls set_modes.

## Position plus heading

Heading control applies `k1/k2` to tanh-saturated position errors after the
implemented yaw rotation, producing independently commanded surge/sway. Inside
`cdist` both are zero. Yaw rate is `-k3 * wrapped_yaw_error_degrees`, including
inside the arrival radius. Request yaw and navigation yaw use degrees, while the
wrapped calculation uses radians. The heading vehicle must support both force
axes and yaw-rate control.

The current position-error rotation uses the positive-yaw matrix directly.
Verify its response for the intended frame/vehicle in simulation; this pass does
not change that legacy law. Changing services reconstructs the controller and
clears its internal reference history. Switching between yaw-rate and heading
outputs also depends on the inner loop expiring the old rate command before
attitude fallback can take ownership.

## Feedback and stopping

No readiness, freshness or finiteness gate is applied before control. The
initial retained state is zero until navigation arrives; a service can start
against it. Valid navigation and compatible modes are therefore prerequisites,
not service-validated conditions. There is no explicit reached message, automatic
idle transition or controller timeout. Mission status different from 4 stops the
timer; sentinel stop also publishes idle. Stopping leaves old references to
expire through the inner-loop timeout.

## Original interface diagram

![Original waypoint interface diagram](img/waypoint.png)

The retained diagram uses legacy Flag/topic names. Use the README for current
ROS 2 message types, vector references and mission_status naming.
