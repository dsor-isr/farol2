# Vertical manager

See the [package README](../README.md) and [complete configuration reference](../config/planning.yaml).

`vertical_manager_node` provides per-vehicle depth, altitude and surface commands.
Its source is in `src/vertical_manager/vertical_manager_node.cpp`. The planning
launch starts it in `/<vehicle>/planning`, alongside the path node.

The manager requests only the inner loop's vertical mode, preserving velocity
and attitude selections. After the inner loop accepts a dive command, the manager
continuously publishes its reference. Surface references stop on arrival.
No active path or UI heartbeat is required.
The inner loop retains responsibility for PID control, navigation freshness,
vehicle capabilities and nonzero-heave priority.

## Services

All names below are relative to `/<vehicle>/planning`.

| Service | Type | Request |
| --- | --- | --- |
| `dive_to_depth` | `farol2_planning/srv/DiveToDepth` | `depth`: finite, nonnegative metres, positive down |
| `dive_to_altitude` | `farol2_planning/srv/DiveToAltitude` | `altitude`: finite, strictly positive metres above the seabed |
| `surface` | `std_srvs/srv/Trigger` | Empty; selects zero depth, then releases vertical control near the surface |

Each response contains `success` and `message`. Success means the inner loop
accepted the command, not that the vehicle has arrived. `surface` leaves
horizontal motion running. Once fresh, finite navigation depth is at or below
`target_tolerance` (default 0.1 m), it immediately stops publishing references
and requests vertical `idle`. Completion stays latched until another command;
depth fluctuations do not restart surfacing. A vehicle already near the surface
requests `idle` directly, without publishing a zero-depth pulse. If the final
`idle` request fails, references remain stopped and status reports failure.
Normal depth and altitude commands keep holding their targets, including an
explicit `dive_to_depth` request for zero metres.

```bash
ros2 service call /myellow0/planning/dive_to_depth farol2_planning/srv/DiveToDepth '{depth: 2.0}'
ros2 service call /myellow0/planning/dive_to_altitude farol2_planning/srv/DiveToAltitude '{altitude: 3.0}'
ros2 service call /myellow0/planning/surface std_srvs/srv/Trigger '{}'
```

Depth and altitude are mutually exclusive. A successful new command replaces
the held target. Invalid requests, busy responses and explicit inner-loop
rejections leave the previous target running. During mode selection, its
reference stream continues until the new command is accepted. Surface completion
preempts an outstanding mode request and stops publishing immediately, even when
the inner-loop service cannot be contacted. Pending requests superseded by
completion receive a failure response; late replies cannot restart references.

If a mode request times out, the remote outcome is uncertain; the manager stops
all reference publication and reports failure. A late reply cannot reactivate
the command. A new explicit command is required to resume. Stale inner-loop
status or an observed external vertical-mode change also withdraws the stream.
The manager does not fight manual overrides by reselecting its mode. If an
acknowledged mode is not subsequently observed within `service_timeout`, it
also fails. Stopping publication lets the inner loop's reference timeout expire;
it does not guarantee that the remote mode changed to `idle`.

The node starts idle and does not restore targets after restarting. Each vehicle
should have one vertical manager; direct publications to its reference topics
would compete with its held target. Vehicles configured without vertical modes
(including the current `magicelectric` defaults) reject dive commands and active
surfacing; releasing to `idle` when already near the surface remains available.

## Status for the UI

`/<vehicle>/planning/vertical_status` publishes
`farol2_planning/msg/VerticalManagerStatus` at `node_frequency`, using reliable,
transient-local QoS with depth 1. It includes the held mode/target, measurement,
signed error (`target - measurement`), `reference_active`, `reached` and a message.
Target/measurement/error use NaN when unavailable.

| State | Meaning |
| --- | --- |
| `idle` | No held reference |
| `selecting` | Waiting for the inner-loop service reply; target fields still describe the previously held reference, if any |
| `waiting` | Streaming a reference while waiting for valid navigation or an active controller |
| `tracking` | Controller active; target outside tolerance |
| `reached` | Dive target inside tolerance with reference still streaming, or surface completed with reference stopped and mode `idle` |
| `failed` | Reference withdrawn after failure, or a command was rejected while idle |

For dive commands, `reached` is a current tolerance check and can return to
`tracking` or `waiting`. It requires fresh navigation, fresh inner-loop status
and an active vertical controller. Surface completion instead latches `reached`
with `reference_active = false` after `idle` is accepted. Altitude measurement uses
`NavigationState.altimeter`; zero or negative clearance cannot report arrival.
Before completion, stale or invalid navigation cannot count as surface arrival.
Navigation loss leaves the target held, reports `waiting`, and lets the inner
loop inhibit thrust until navigation recovers.

## Configuration and wiring

Each vehicle sets these in the `vertical_manager` block of
`farol2_bringup/config/<vehicle>/default/planning.yaml`, with
[config/planning.yaml](../config/planning.yaml) as the reference. A parameter
left out falls back to the default below. Parameters are read at startup.

| Parameter | Default | Meaning |
| --- | --- | --- |
| `node_frequency` | 10 Hz | Reference and status publication rate; choose a period shorter than inner-loop `ref_timeout` |
| `service_timeout` | 2 s | Maximum wait for a mode reply and subsequent mode confirmation |
| `status_timeout` | 2 s | Inner-loop status freshness limit |
| `nav_timeout` | 2 s | Navigation freshness limit for feedback and surface arrival |
| `target_tolerance` | 0.1 m | Absolute dive error threshold for `reached`, and maximum depth for surface completion |

All parameters must be finite and positive. Timeouts use monotonic receipt time;
reference publication continues when simulation time is paused. The inner loop
still applies its own ROS-time control and freshness checks.

The planning launch remaps these relative node endpoints:

| Endpoint | Vehicle endpoint |
| --- | --- |
| `depth_ref` | `/<vehicle>/inner_loop/ref/depth` |
| `altitude_ref` | `/<vehicle>/inner_loop/ref/altitude` |
| `inner_loop_set_modes` | `/<vehicle>/inner_loop/set_modes` |
| `inner_loop_status` | `/<vehicle>/inner_loop/status` |
| `nav_state` | `/<vehicle>/nav/filter/state` |
