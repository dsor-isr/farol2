# TF and ROS parameter helpers

See the [README](../README.md) and [API reference](farol_utils.md).

## StaticTransformLookup

Construct `StaticTransformLookup(node)` and call `lookup(target, source)` to get
an `Eigen::Isometry3d` mapping source coordinates into target coordinates. The
helper requests the latest TF, then caches successful transforms until `clear()`.
It is intended for fixed mounts, not continuously changing vehicle pose.

Empty/equal frame names return identity. Unavailable transforms also return
identity, warn once per missing pair and retry on later calls. Thus a returned
identity is not proof of readiness or successful lookup. Consumers needing strict
geometry gating should use a lookup with explicit failure handling instead.
`clear()` discards cached transforms and warning history; references to cleared
cached entries must not be retained.

The helper creates a TF listener on the caller's ROS node and uses its clock.
It declares no configuration parameters of its own.

## Parameter arrays

`declareVectorParameter`, `declareVector3Parameter` and `declareMatrixParameter`
declare required values on a node. Their `get*` counterparts read already-declared
values; the direct `vectorParameter`, `vector3Parameter`, `matrixParameter` forms
decode an `rclcpp::Parameter`.

Values must be finite double arrays, not integer arrays. Vectors require the
expected length; Vector3 requires exactly three. An n×n matrix accepts n diagonal
entries or n² row-major entries. Matrix loading does not enforce symmetry or
positive definiteness: apply the corresponding validation helper afterward.
Declaration helpers preserve ROS redeclaration errors; use getters when overrides
were automatically declared. Model-specific units and constraints belong to the
consuming package's configuration.
