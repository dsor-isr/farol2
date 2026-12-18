# Static thruster allocation

This is the geometry-based force allocation used inside `allocation_node`, not a
separate ROS node. See the [package README](../README.md) for configuration and
interfaces. The strategy name is `thrust`; `static_thruster_allocation` is a
supported legacy alias.

## From geometry to wrench

For thruster i, let $d_i$ be its unit thrust direction and $r_i$ its position
relative to the configured body origin, both expressed in body axes. The
corresponding allocation-matrix column is

$$
T_i = \begin{bmatrix}d_i \\ r_i \times d_i\end{bmatrix},
\qquad
\tau = T f.
$$

Here $f$ contains signed thruster forces in N and
$\tau=[F_x,F_y,F_z,T_x,T_y,T_z]^\mathsf{T}$ contains N and N·m.
The moment is **position crossed with force direction**.

The TF transform from each thruster frame into `allocation.thrusters.base_frame`
supplies $r_i$ and rotates the thruster's local positive X axis to obtain $d_i$.
The frame-list order determines matrix-column order and RPM-array order. TF
geometry and the actuator driver's ordering must agree.

## Solving for forces

`StaticThrusterAllocator` computes the Moore–Penrose pseudoinverse once, using
Eigen's complete orthogonal decomposition. Each allocation cycle then evaluates

$$
f = T^+\tau.
$$

This gives a minimum-norm least-squares force vector, including for layouts that
cannot produce all six wrench components. An unachievable request is projected
onto the available wrench space; it does not cause a configuration rejection.
An underactuated vehicle must therefore request only the motion it can support.

The fixed matrix keeps per-cycle work small and uses the same geometry described
by the vehicle's TF tree. Geometry changes after initialization are not tracked.

## Limits

There are no optimization weights, failed-thruster handling, or force constraints
in the solve. [RPM conversion](rpm_conversion.md) applies actuator limits
afterwards. Saturation can change the achieved wrench, and the allocator does
not redistribute the remaining demand.

In `thrust_rudder`, this same solver receives only the surge request; the rudder
handles yaw separately.
