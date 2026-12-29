# Shared message reference

See the [package README](../README.md) for the interface inventory. Topic names
below are relative to `/<vehicle>/`, where `<vehicle>` is name plus ID, such as
`mblack0`. The publishing package defines timestamps, QoS and freshness rules;
the type alone does not impose them.

## NavigationState and coordinate types

Navigation publishes `farol2_interfaces/msg/NavigationState` on
`nav/filter/state`. Controllers and guidance consume the selected navigation
result. The message has no covariance or per-field validity/age flags.

| Field | Meaning and units |
| --- | --- |
| `header` | Navigation publication time. The current navigation node leaves `frame_id` empty because the fields use different frames. |
| `global_position` | `GCS`: latitude in [−90, 90] and longitude in [−180, 180), degrees. |
| `utm_position` | `UTM`: `northing`/`easting` in metres, `utm_zone` and `northp` (true for northern hemisphere). |
| `depth` | Body-origin depth below the water surface, positive down, metres. |
| `altimeter` | Bottom clearance, metres. |
| `altitude_wgs84` | Ellipsoidal altitude above WGS84, metres. |
| `altitude_local_datum` | `LocalDatum`: `altitude` in metres and `altitude_local_datum_reference` naming the datum. The current navigation node does not fill the datum name. |
| `velocity_over_ground` | Ground-relative velocity expressed in body forward/right/down axes, m/s. |
| `velocity_through_water` | Water-relative velocity expressed in body axes, m/s. |
| `speed_over_ground`, `speed_through_water` | Current navigation output uses the corresponding **3D** velocity norm, m/s. |
| `course_over_ground` | Ground-track direction in degrees, measured clockwise from north. |
| `attitude` | `Attitude`: roll/pitch/yaw in degrees. Yaw is measured clockwise from north; current navigation wraps it to [0, 360). |
| `angular_velocity` | Body p/q/r, degrees/s; these are not Euler-angle derivatives. |
| `current_velocity_ned` | Estimated north/east/down current velocity, m/s. |
| `current_speed`, `current_direction` | Horizontal current magnitude in m/s and direction of flow in degrees, clockwise from north. Current navigation reports NaN direction for zero/unavailable horizontal current. |
| `thruster_rpm` | Measured/retained actuator RPM vector. |
| `control_surface_angle` | Measured/retained surface-angle vector, degrees. |
| `gnss_fix_quality` | Quality of the last GNSS message, one of the `GNSS_FIX_*` constants below. |

| Constant | Value | Meaning |
| --- | --- | --- |
| `GNSS_FIX_UNKNOWN` | −2 | No GNSS message for 2 s, or no GNSS |
| `GNSS_FIX_NONE` | −1 | The receiver has no fix; the position is the last known one |
| `GNSS_FIX_STANDALONE` | 0 | Fix without corrections |
| `GNSS_FIX_SBAS` | 1 | Satellite corrections |
| `GNSS_FIX_DIFFERENTIAL` | 2 | Differential corrections |
| `GNSS_FIX_RTK_FIXED` | 4 | RTK fixed |
| `GNSS_FIX_RTK_FLOAT` | 5 | RTK float |

GNSS drivers publish these values in `NavSatFix.status.status`. Up to 2 they are
the `NavSatStatus` constants; ROS has none for RTK, so 4 and 5 are the NMEA GGA
numbers.

`Attitude`, `GCS`, `UTM` and `LocalDatum` are unstamped component types; their
containing message provides timing. UTM metadata must be meaningful before using
the position; the initial zone can be zero while position is unavailable.

Navigation starts unavailable floating-point fields as NaN and actuator arrays
as empty. Selected filters can retain or predict values between measurements.
Check finiteness and the navigation configuration rather than interpreting a
fresh aggregate timestamp as a new sample of every field. See
[navigation](../../farol2_nav/) for the filter pipeline and timeout rules.

## Sensor and actuator types

### Depth

`sensor/depth` uses `Depth` with a measurement `header`, `depth` in metres
positive down from the water surface, and `depth_variance` for uncertainty.
`header.frame_id` identifies the depth sensor. Navigation uses its mounting
transform and attitude to compensate depth to the body origin.

The uncertainty field needs care: a variance would have units m², but the current
FAROL2 simulator fills `depth_variance` with the configured depth-noise **standard
deviation**, or zero with noise disabled. Current navigation does not read this
field. Check the producer before using it as a variance.

### ThrusterRPM

`rpm` is a signed RPM array in the configured thruster order. Allocation publishes
commands on `allocation/rpm_command`; inner loop publishes there during open-loop
propulsion. The simulator publishes actual actuator feedback on
`sensor/thruster_rpm`. Command and feedback can differ because of actuator
dynamics.

The message has a `header` but no actuator IDs, limits or validity flags. Match
array length/order to the vehicle's allocation and simulator/driver configuration;
do not infer the order from TF traversal or a header frame.

### ControlSurfaceAngle

`angle` is an array in degrees, following the configured surface order. Allocation
publishes commands on `allocation/control_surface_angle`; the simulator reports
feedback on `sensor/control_surface_angle`. The current thrust/rudder
allocator commands one rudder. Positive angle follows the configured rudder's
physical convention; it is not an angle in radians for TF joint states.

### Thruster

`id` and `value` are parallel arrays of driver-specific identifiers and control
signals, with a `header`. The definition mentions Medusa drivers but defines no
universal units or scaling for `value`. No current publisher or subscriber exists
inside this repository. Use `ThrusterRPM` for the current allocation RPM interface.

### Dvl and DvlBeam

[Dvl](../msg/Dvl.msg) describes a bottom-tracking measurement;
[DvlBeam](../msg/DvlBeam.msg) describes each acoustic beam.

#### Frame, origin and timing

`header.frame_id` identifies the sensor axes **and sensor origin**. `velocity`
is sensor motion relative to the static bottom in m/s, expressed in those axes.
It is not already compensated to the body origin. Account for mounting rotation
and the angular-velocity lever arm when converting to body-origin velocity.
FAROL sensor axes use forward/right/down; an external simulator or driver using
forward/left/up must transform velocity, covariance and beam directions together.

`header.stamp` is measurement time. `sequence` is a producer-supplied sample
counter. When publishing a companion velocity-vector sample, use the same time,
frame and XYZ values.

`velocity_covariance` is a row-major 3×3 matrix in sensor axes, in (m/s)².
`min_range` and `max_range` are configured slant-range limits in metres.

#### Beams

Each beam has an instrument-specific `id` and a unit `direction` along the
outgoing acoustic beam, expressed in the parent header frame. Beam count and array
order depend on the instrument; identify beams by ID rather than array position.

`range` is slant range in metres, not vertical altitude. `radial_velocity` is
positive when the sensor moves along the outgoing direction toward the static
bottom. `range_variance` has units m² and `radial_velocity_variance` has units
(m/s)². Keep configured IDs and directions present even when a beam drops out.

#### Validity

| Status constant | Value | Meaning |
| --- | --- | --- |
| `STATUS_VALID` | 0 | Valid bottom-track velocity. |
| `STATUS_DRY` | 1 | Sensor is not submerged. |
| `STATUS_INSUFFICIENT_BEAMS` | 2 | Too few usable independent beams for velocity. |
| `STATUS_INVALID_VELOCITY` | 3 | Velocity solution is invalid. |
| `STATUS_NO_MEASUREMENT` | 4 | No measurement is available. |

Check `velocity_valid`, `status`, `submerged` and each beam's `valid` flag before
using numeric fields. The message can still report beam information when XYZ
velocity is invalid. Invalid XYZ velocity/covariance and invalid beam velocities
and variances use NaN; missing beam ranges use positive infinity. A default zero
range or velocity is not proof of a valid measurement.

#### Navigation integration

The current navigation node consumes
`/<vehicle>/sensor/velocity_over_ground` as
`geometry_msgs/msg/Vector3Stamped`; it does not subscribe to `Dvl`. A detailed-DVL
publisher therefore needs a valid velocity-vector output or an adapter for that
navigation input. A conventional detailed topic is
`/<vehicle>/sensor/dvl`; the external publisher chooses whether to provide it.

FAROL2's own vehicle simulator currently publishes standard velocity vectors,
with configurable bottom/water tracking and output frame. It does not publish
these detailed DVL/beam messages. Check the producer's documentation for its
dropout model, beam geometry, noise and velocity-solution criteria.

## Mission-parser reports

The planning mission parser publishes these reports. They describe its mission
format; the planning path services and `PathData` remain separate interfaces in
`farol2_planning`. Current CPF exchanges progress through its own types and does
not consume `Formation` directly.

Mission-parser x/y coordinates use **east/north**, in metres. They must be swapped
when creating north/east path coordinates. Do not assume they follow the body or
NED x/y convention just because they are named x and y.

### Section

`addons/path_section` reports an active line or arc:

| Fields | Meaning |
| --- | --- |
| `xrefpoint`, `yrefpoint` | East/north reference origin; point coordinates below are offsets from it. |
| `xs`, `ys`; `xc`, `yc`; `xe`, `ye` | Start, arc centre and end coordinates, metres. |
| `vl` | Desired vehicle speed, m/s. |
| `direction` | Arc direction: −1 clockwise, +1 counterclockwise in the east/north plane. |
| `r0` | Arc radius, metres. |
| `gamma_s`, `gamma_e` | Start/end mission progress values, not necessarily distances. |

There is no section-type field; context distinguishes line from arc. The current
parser does not populate this message's `header`.

### MultiSection

`addons/full_mission` reports the parsed mission. `ref_point` is the east/north
reference point. `type`, `start_point`, `center_point`, `end_point`, `adirection`,
`gamma_s` and `gamma_e` are parallel per-section arrays. Type codes used by the
parser are 1 point, 2 line, 3 arc, 4 depth and 5 altitude. `adirection` uses the
same sign convention as `Section.direction`.

This is a legacy report, not a complete mission command. The current publisher
sets point z values to zero, does not fill the single `velocity` field and does
not carry the per-section depth/altitude settings. Its header stamp is set on
publication, but the frame is not filled. Use the mission input or planning
services when constructing a mission.

### Formation

`addons/formation` or `addons/biased_formation` contains parallel `id`, `x` and
`y` arrays for vehicle IDs and path-relative offsets. x is along the path and y
is perpendicular to its left, in metres. `gamma_e` and `length` are paired arrays
for section end progress and section length in metres; they are indexed by
section, **not by vehicle**. The current parser leaves the header unset.

## ManageProcess service

`farol2_interfaces/srv/ManageProcess` contains request fields `action` (`uint8`)
and `name` (`string`), and response fields `status` (`int32`) and `message`
(`string`). Its comment lists start, stop, restart, kill, start-all and stop-all,
but no numeric action/status constants are defined.

There is no server in the current repository, so no endpoint or working action
mapping can be documented. This definition does not provide a bringup process
manager. An external server must specify its own action codes and status meanings.
