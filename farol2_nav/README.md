# farol2_nav

## Introduction

`farol2_nav` combines sensor measurements and vehicle models into the
`NavigationState` used by guidance, controllers and allocation. It runs filters
in sequence: a shared measurement stage handles mounts and units, then each
estimator refines the fields it owns.

## Functional description

`sample_and_hold` always runs first. It accepts valid measurements, transforms
them to the body origin/axes where needed, and retains them between updates.
The ordered `filters` list selects the remaining stages.

![Navigation filter pipeline](docs/architecture.png)

The filter names in the diagram are examples; the available stages are listed below.

| Stage | Role |
| --- | --- |
| [sample_and_hold](docs/sample_and_hold.md) | Map IMU, position, velocity, depth, range and actuator feedback into state. |
| [water_velocity_predictor](docs/water_velocity_predictor.md) | Predict planar water-relative motion from measured RPM using thruster geometry or a propeller/rudder model. |
| [horizontal_ckf](docs/horizontal_ckf.md) | Fuse position, ground velocity and measured/modelled water velocity to estimate horizontal position, ground velocity and current. |
| [current_estimator](docs/current_estimator.md) | Estimate horizontal current from position changes and upstream water velocity; leave published position unchanged. |
| [yaw_rate_ekf](docs/yaw_rate_ekf.md) | Refine yaw rate using IMU and rudder dynamics. Its yaw estimate is diagnostic; published attitude stays unchanged. |

All supplied vehicles use `water_velocity_predictor` followed by `horizontal_ckf`.
The horizontal filter prefers measured water velocity until it expires, then
uses the model prediction if available. Position and ground-velocity estimation
can continue without a water source. Filters share state, so their order matters;
avoid stacking competing estimators for the same output without a clear reason.

Publication starts after every configured initializer measurement has been
accepted once. Vehicle defaults wait for GNSS and IMU. Afterward the pipeline
runs at its configured rate using ROS time, including simulation time when enabled.

**There is no general sensor timeout.** Sample-and-hold retains accepted values;
an invalid or missing update leaves the previous value in place. Only measured
water velocity has an age limit for horizontal-filter source selection. A fresh
state timestamp therefore does not guarantee fresh sensor data. Fields without
an accepted source or estimator remain NaN; zero remains a valid value.

Body vectors use forward/right/down axes; current uses NED. Published attitude
and body rates use degrees and degrees/s. See [pipeline behavior](docs/pipeline.md)
for timing, initialization and stage inspection, and the
[shared message reference](../farol2_interfaces/docs/message-reference.md) for
state fields and units.

## Configuration

The commented [config/nav.yaml](config/nav.yaml) covers all filter parameters.
Use it to create settings in `farol2_bringup/config/<vehicle>/default/nav.yaml`;
its physical model values need vehicle-specific calibration. The package template
is not loaded automatically. Navigation currently loads **only the default vehicle
file**; `config_to_use` does not apply profile overrides.

| Parameters | Meaning |
| --- | --- |
| `node_frequency` | Pipeline frequency in Hz, default 10; the timer clamps values below 0.1 Hz. |
| `measurements` | Enabled subscriptions; default `[gnss, imu]`. Use the selector names below. |
| `filters` | Ordered additional stages; default empty. `sample_and_hold` is implicit. |
| `publish_all_steps` | Publish intermediate states, default true. |
| `frame_prefix` | Body/sensor frame prefix, normally supplied by bringup as `<vehicle>/`. |
| `plugins.sample_and_hold.initializer_measurements` | Sources required once before publication; defaults to `measurements`. Choose only subscribed sources that can become valid. |
| `plugins.horizontal_ckf.*` | Noise variances, initial uncertainty/current, measured-water timeout and independent output switches. |
| `plugins.water_velocity_predictor.*` | Propulsion choice, RPM limits, geometry/thrust curves, inertia, damping, rudder coefficients and initial planar motion. |
| `plugins.current_estimator.*`, `plugins.yaw_rate_ekf.*` | Alternative current/yaw-rate estimator noise, initialization and dynamics. |

Stage pages explain parameters and units. Most settings require a restart. The
horizontal filter's three `overwrite_*` switches apply live; current/yaw-rate
noise can be changed through tuning services. Service changes do not save YAML.
Whole-stack startup is in the [system guide](../docs/system-bringup.md).

## ROS interfaces

Names are relative to `/<vehicle>/`, where `<vehicle>` is name plus ID.
Subscriptions exist only when their selector is in `measurements`.

| Selector | Subscribed topic | Type / meaning |
| --- | --- | --- |
| `imu` | `measurement/imu` | `sensor_msgs/msg/Imu`: NED-referenced orientation and sensor angular velocity, rad/s. |
| `gnss` | `measurement/gnss` | `sensor_msgs/msg/NavSatFix`: geographic position. |
| `utm_ned` | `measurement/ned_utm` | `geometry_msgs/msg/Vector3Stamped`: x=northing, y=easting, z=UTM zone. |
| `velocity_over_ground`, `velocity_through_water` | `measurement/<selector>` | `geometry_msgs/msg/Vector3Stamped`: sensor-origin velocity in sensor axes, m/s. |
| `depth` | `measurement/depth` | `farol2_interfaces/msg/Depth`: sensor depth, metres positive down. |
| `altimeter` | `measurement/altimeter` | `sensor_msgs/msg/Range`: bottom range, metres. |
| `thruster_rpm` | `measurement/thruster_rpm` | `farol2_interfaces/msg/ThrusterRPM`: measured shaft RPM. |
| `control_surface_angle` | `measurement/control_surface_angle` | `farol2_interfaces/msg/ControlSurfaceAngle`: measured angles, degrees. |

Final `nav/filter/state` and intermediate `nav/<stage>/state` topics use
`farol2_interfaces/msg/NavigationState`. Intermediate output excludes the last
stage. Topic QoS is reliable, depth 10; TF topics supply sensor mounts.

Enabled current/yaw-rate estimators expose `<stage>/debug` and `<stage>/tune`
directly under the vehicle namespace. The predictor publishes
`water_velocity_predictor/uvr` and `water_velocity_predictor/tau`. See
[interface details](docs/pipeline.md#diagnostics-and-tuning) for types, units,
service semantics and the predictor's diagnostic field layout.
