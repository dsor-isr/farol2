# Navigation pipeline

See the [package README](../README.md) for configuration and interfaces.

## Measurements, timing and initialization

The node keeps the latest message of each subscribed type until the next timer
tick. Several arrivals before a tick replace each other. Each tick passes that
snapshot through the stages in order, then clears it. `sample_and_hold` retains
its accepted state between ticks; estimators retain their estimates/covariances.

Both timer and elapsed interval use ROS time. `use_sim_time` makes them follow
`/clock`. The first interval is the configured timer period. Estimators skip
nonpositive/nonfinite intervals; a paused clock does not advance normal estimates.

The sample stage gates all state publication until every name in
`plugins.sample_and_hold.initializer_measurements` has been accepted once. They
need not arrive together. The default list is `measurements`; vehicle configs
explicitly use `[gnss, imu]` so switching between bottom/water DVL tracking does
not block startup. An empty initializer list permits immediate publication with
unavailable fields as NaN. Initialization is not rechecked after sensor loss.

Unknown `filters` entries warn and are skipped; an empty entry is ignored.
Unknown measurement names do not create subscriptions and cannot satisfy an
initializer. Do not include `sample_and_hold` in `filters`: it is implicit. Use
each optional stage once.

## Freshness and output state

There are no `timeouts.*` parameters or general stale-sample rejection. Invalid
input leaves the last accepted field unchanged. Held actuator values can keep
model predictions running after feedback stops. Checking only the age of
`NavigationState` cannot detect this sensor loss. Only GNSS loss is reported, by
`gnss_fix_quality`.

Nonzero velocity timestamps must strictly increase independently for each stream.
Zero-stamped velocity samples bypass that check. Other sample-and-hold inputs
do not enforce increasing timestamps.

Only water-velocity age is retained for horizontal-filter source selection. A
stamped sample starts with `max(0, now - stamp)` age; a zero-stamped sample starts
at zero. Positive tick intervals advance its age. Invalid/duplicate samples do
not refresh it. The horizontal filter accepts the measured source while age is
at most `water_velocity_timeout`, then selects the separately retained model
prediction. Without either source it clears the water-velocity output; other
horizontal estimation can continue.

Position and velocity update flags prevent the horizontal/current filters from
repeatedly fusing held measurements. The horizontal filter uses model predictions
as process inputs with their configured variance, rather than sensor samples.

Publication timestamps describe the aggregate state. `header.frame_id` is empty;
frames are defined per field. Ground/water speed is the corresponding 3D norm;
current speed is horizontal. Unavailable fields are NaN, except explicit model
assumptions such as horizontal current's zero down component. See the
[message reference](../../farol2_interfaces/docs/message-reference.md).

## Diagnostics and tuning

With `publish_all_steps=true`, `nav/<stage>/state` exposes results after every
stage except the last, whose result is `nav/filter/state`. Sample-and-hold alone
produces only final state. Intermediate topics are advertised even when their
publication is disabled.

The following paths are relative to `/<vehicle>/`, **without** an added `nav/`.
They exist only when their stage is enabled.

| Topic | Type | Meaning |
| --- | --- | --- |
| `current_estimator/debug` | `farol2_nav/msg/CurrentEstimatorDebug` | Estimated northing/easting and most recent position innovations, metres. `gain_correction` contains projection heading, radians. |
| `yaw_rate_ekf/debug` | `farol2_nav/msg/YawRateEkfDebug` | Estimated/measured yaw and yaw rate (degrees/degrees/s), torque bias/used torque (N·m), dimensionless estimated gain. Measurements are NaN on prediction-only ticks. |
| `water_velocity_predictor/uvr` | `geometry_msgs/msg/Vector3` | x=u, y=v in m/s; z=r in **rad/s**. |
| `water_velocity_predictor/tau` | `geometry_msgs/msg/Vector3` | x=surge force in N, y=yaw torque in N·m, z=model yaw rate in **degrees/s**. It is not a force vector. |

`current_estimator/tune` uses
[`farol2_nav/srv/TuneCurrentEstimator`](../srv/TuneCurrentEstimator.srv) and replaces
all three noise values. `yaw_rate_ekf/tune` uses
[`farol2_nav/srv/TuneYawRateEkf`](../srv/TuneYawRateEkf.srv) and replaces all six.
Supply every field as a finite positive value; omitted fields default to zero
and are rejected. Responses return `success` and `message`. Successful changes
preserve estimator state/history and do not update ROS parameters or YAML.

## Adding a filter

For maintainers: implement `BaseFilter` (`name`, `configure`, `compute`, optionally
`initialized`), add its source to CMake, and register its key in `build_pipeline`.
Add its stage-state remapping to launch and document its inputs, parameters and
outputs. These stages are compiled into the node, rather than dynamically loaded.
