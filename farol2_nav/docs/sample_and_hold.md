# Sample and hold

`sample_and_hold` is the implicit first navigation stage. It centralizes sensor
mount compensation, validity checks and unit conversion. See the [README](../README.md)
and [pipeline timing/initialization](pipeline.md).

## Sensor mapping

The target body frame is `frame_prefix + base_link`. Sensor headers identify
their mounted frame; static TF supplies its rotation and position in the body.

| Input | Processing |
| --- | --- |
| IMU | Convert NED-referenced sensor orientation to body-to-NED attitude. Rotate angular velocity to body axes and convert rad/s to degrees/s. |
| GNSS | Require a fix and valid latitude/longitude. Convert via GeographicLib UTM/UPS, subtract the rotated mounting offset, then recover body-origin geographic coordinates. Correct finite altitude separately. |
| Direct UTM | x=northing, y=easting, z=zone (integer 0–60). Subtract mounting offset. Overrides GNSS UTM coordinates within a tick; does not itself update geographic coordinates. |
| Ground/water velocity | Rotate sensor-origin velocity to body axes and subtract the angular lever-arm contribution. Each stream has independent retention/timestamp checks. |
| Depth | Subtract sensor NED-down mounting offset from depth. |
| Altimeter | Accept finite range within message min/max limits. Store directly, without tilt or mounting-height correction. |
| RPM / surface angles | Accept a nonempty finite array; retain ordering and angle units of degrees. |

For sensor-origin velocity $v_s$ in sensor axes,

$$
v_b=R_{bs}v_s-\omega_b\times p_{bs},
$$

where $p_{bs}$ is sensor position in the body and $\omega_b$ is body angular
velocity in rad/s. **Both** velocity inputs use this convention. A source already
reporting body-origin velocity must identify the body frame.

IMU orientation/rate are accepted independently. Covariance entry `[0]` of −1
marks that part unavailable. Orientation additionally needs a finite nonzero
quaternion, which is normalized. An IMU initializer needs both parts valid in
the same sample. Position-offset correction needs valid attitude unless the
sensor is exactly colocated with the body origin. Velocity lever-arm correction
needs valid angular velocity unless its offset is exactly zero.

Empty sensor frame names or unavailable transforms cause an identity-transform
fallback; missing nonempty transforms also warn. Lookup retries until successful,
then caches the mount. Ensure mounting TF is available before relying on
initialization: fallback can accept an uncompensated sample.

## Retention and initialization

`plugins.sample_and_hold.initializer_measurements` defaults to `measurements`.
Every listed source must be accepted once before state publication. Afterward,
accepted fields persist without a general timeout. The exception is
`gnss_fix_quality`: it follows every GNSS message, also those without a fix, and
becomes `GNSS_FIX_UNKNOWN` after 2 s without one. Invalid updates retain prior
values; never-observed channels remain NaN or empty arrays. Measurement covariance
is not propagated by this stage.

Position/velocity flags mark new data for estimators. Ground/water velocity
reject duplicate/out-of-order nonzero timestamps. Water-sample age is tracked
for horizontal-filter selection; it does not expire sample-and-hold's stored
velocity. See [freshness](pipeline.md#freshness-and-output-state).
