# farol2_nav

`farol2_nav` provides a modular navigation-estimation pipeline in ROS 2.

The package runs one node (`filter_node`) with chained filters over a shared state:

1. `sample_and_hold` maps asynchronous sensor data into state.
2. Optional refinement filters (for example `current_estimator`, `yaw_rate_ekf`) run sequentially.
3. Final fused `NavigationState` is published.

This design allows small specialized filters to be stacked, compared, and extended without turning the navigation stack into one monolithic estimator.

Unavailable floating-point state fields are published as NaN until an accepted
measurement or configured estimator supplies them. Valid zeros and explicit model
assumptions remain zero. Sample-and-hold retains accepted measurements between
messages; this does not imply a freshness timeout.

Estimators skip processing when required inputs are unavailable, preserving
measurements already in the shared state. The water-velocity predictor requires accepted
RPM feedback; its propeller/rudder mode also requires control-surface feedback.
The current and yaw-rate estimators require
horizontal through-water velocity. Speeds require valid velocity inputs, and
current direction is NaN when horizontal current speed is at most 1e-9 m/s.

Vehicle configurations enable `water_velocity_predictor` followed by
`horizontal_ckf`, a position/ground-velocity/current filter. It uses
GNSS or bottom-track DVL velocity directly and prefers measured water velocity,
falling back to an earlier model prediction only after the measurement expires.
It can filter position and ground velocity without a water input. The predictor
keeps its model output separate and preserves measured water velocity in state.

![farol2_nav architecture](docs/architecture.png)

## Documentation

- Implementation-focused overview: [docs/README.md](docs/README.md)
- Filter theory pages:
  - [docs/sample_and_hold.md](docs/sample_and_hold.md)
  - [docs/current_estimator.md](docs/current_estimator.md)
  - [docs/horizontal_ckf.md](docs/horizontal_ckf.md)
  - [docs/yaw_rate_ekf.md](docs/yaw_rate_ekf.md)

## Where to configure

Typical parameters are in vehicle `nav.yaml` files under `farol2_bringup/config/<vehicle>/default/nav.yaml`.
