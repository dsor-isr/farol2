# Start path following

See the [package README](../README.md).

Start the selected path-following algorithm through
`/<vehicle>/path_following/Start` (`std_srvs/srv/Trigger`).

```srv
---
bool success
string message
```

Before starting, the node reads the latest inner-loop status and calls
`/<vehicle>/inner_loop/set_modes` to select horizontal velocity control:

| Current velocity mode | Requested velocity mode |
| --- | --- |
| `velocity_water_3d` | `velocity_water_2d` |
| `velocity_ground_3d` | `velocity_ground_2d` |
| A 2D velocity mode | Same mode |
| `open_loop` or `survey_speed_ground` | Same mode; both already ignore heave |

Attitude and vertical selections are left unchanged. This allows path following
to control surge/sway and heading/rate while an independently enabled depth or
altitude controller controls heave. Path following does not enable depth itself
or publish a depth reference.

The path starts only after the mode request succeeds. Missing/stale inner-loop
status (older than two wall-clock seconds), an unavailable service, a rejected request or a
two-second wall-clock service timeout returns `success: false` and leaves path following
stopped; the node logs the reason. Calling Start while already running succeeds
without restarting the algorithm. Stopping does not restore the former 3D mode.

For example, with myellow navigation, allocation, planning and a path already configured:

```sh
ros2 service call /myellow0/planning/dive_to_depth farol2_planning/srv/DiveToDepth \
  '{depth: 2.0}'
ros2 service call /myellow0/path_following/Start std_srvs/srv/Trigger '{}'
```

The [vertical manager](../../farol2_planning/docs/vertical_manager.md) holds the
2 m depth reference after the service returns. The path-following node selects
the matching 2D water/ground velocity mode on start and keeps publishing its
horizontal motion references. Stopping path following leaves the depth target
held; call `/myellow0/planning/surface` to surface and release vertical control on arrival.

After a successful Start, execution still waits for navigation and path messages
received while running. Start does not validate path geometry or all feedback.
Closest-point mode requests to planning are asynchronous and are not included in
the service's success check. Virtual-target controllers only seed gamma, so
planning must already be in gamma mode. See [controller compatibility](controllers.md#progress-and-compatibility).
