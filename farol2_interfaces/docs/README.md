# Farol Msgs Package

## Description

The *farol2_interfaces* package houses all custom ROS messages and services created for the FAROL stack.

| Message    | Description |
| -------- | ------- |
| ProcessState | To be used by the *farol2_bringup* node, containing the internal state of a single process launched by the aforementioned node. |
| NavigationState | Defines the state of the vehicle, populated by a navigation filter. |
| UTM | Part of the NavigationState. Defines the UTM position and zone. |
| LocalDatum | Part of the NavigationState. A local reference for the altitude. |
| GCS | Part of the NavigationState. Position in latitude and longitude. |
| Measurement | Defines the possible types of measurement that feed back to the navigation filter. |
| Dvl | Bottom-tracking DVL sample: stamped sensor-origin velocity, XYZ covariance, status, submergence, configured range limits and individual beams. |
| DvlBeam | One beam's id, direction, validity, slant range, radial velocity and their variances. |

| Service    | Description |
| -------- | ------- |
| ProcessState | To be used by the *farol2_bringup* node, containing the service that handles processes (start, kill, restart, etc.). |

## DVL conventions

`Dvl.header.frame_id` identifies the sensor axes and sensor origin. XYZ velocity
is relative to the bottom, in m/s. `velocity_covariance` is a row-major 3x3 matrix
in the same axes, in `(m/s)^2`. Farol Isaac converts its local FLU axes to Farol's
FRD axes before publishing, including covariance and beam directions.

Each `DvlBeam.direction` is a unit vector along the outgoing acoustic beam in
the header frame. Radial velocity is positive when the sensor moves along this
direction toward the static bottom. Ranges are slant ranges in metres. Beam
range variance is in `m^2`; radial velocity variance is in `(m/s)^2`. The simulator
reports the configured independent Gaussian per-beam noise variances.

The detailed message is published even when velocity is invalid. Invalid XYZ
velocity/covariance and invalid beam velocities/variances are NaN; missing beam
ranges are positive infinity. Beam ids and directions remain present on dropout.
Check `velocity_valid`, `status` and each beam's `valid` flag before using values.

Farol Isaac publishes this message on `<vehicle>/measurement/dvl`, alongside
valid-only `geometry_msgs/Vector3Stamped` samples on
`<vehicle>/measurement/velocity_over_ground`. Both outputs share the measurement
timestamp, sensor frame and XYZ velocity. Three accepted independent beams are
sufficient for a valid sample. The navigation filter continues to consume the
standard vector topic; it does not consume `Dvl` directly.
