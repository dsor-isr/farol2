# farol2_waypoint

## Introduction

`farol2_waypoint` drives a vehicle toward a horizontal waypoint using navigation
feedback and inner-loop motion references. It offers bearing-based approaches
for surge/heading vehicles and a position-plus-heading controller for vehicles
that can command surge and sway independently.

## Functional description

| Controller / service suffix | Behavior |
| --- | --- |
| `standard` | Point toward the waypoint; reduce surge as distance and heading error decrease. |
| `loose` | Use the same approach, with a limited rate of change of the heading reference for gentler turns. |
| `heading` | Command surge/sway from position error and yaw rate from a specified final heading. Requires lateral control. |

A waypoint service selects a controller, stores the target, publishes mission
status 4 and starts the timer. Requests replace the active target. Another
mission status stops the controller. Reaching `cdist` commands zero translation
but keeps the timer and mission status active; standard/loose retain their last
heading, while heading control continues correcting yaw. If the vehicle drifts
outside the radius, translation resumes. There is no separate arrival event.

Coordinates are UTM northing/easting, metres. Heading is degrees clockwise from
north; references use body m/s and degrees/degrees/s. Special coordinate pairs
request hold-current-position, projected hold, or stop; see
[service semantics](docs/sendWpType1.md).

The node does not negotiate inner-loop modes or wait for fresh navigation.
Configure compatible velocity/angular modes and provide valid feedback before
sending a waypoint. Accepted state is retained without a timeout. No depth or
altitude reference is generated. See [controller details](docs/waypoint.md) for
gains, open-loop behavior and limitations.

## Configuration

Use [config/waypoint.yaml](config/waypoint.yaml) to create vehicle settings at
`farol2_bringup/config/<vehicle>/default/waypoint.yaml`. The package template is
not loaded automatically. The launch currently loads only the vehicle default;
`config_to_use` does not apply profile overrides.

| Parameters | Meaning |
| --- | --- |
| `node_frequency` | Required positive control frequency in Hz; template uses 10. Timer follows ROS time. |
| `cdist` | Required arrival radius, metres; template 1.5. |
| `delta_t` | Required projection horizon for the (−3,−3) target, seconds; template 5. |
| `open_loop` | Standard controller uses fixed x=0.3 outside arrival radius when true; default false. It does not change the inner-loop mode. |
| `type1.gains.ku`, `.ks` | Standard/loose maximum surge scale and distance-response shaping; template 1 m/s and 4 m. |
| `type1.gains.speed_turn` | Loose heading-reference rate limit, degrees/s; template 5. |
| `type2.gains.k1`, `.k2`, `.k3` | Heading-controller saturated position feedback (m/s) and yaw-error feedback (1/s); template 0.05, 0.1, 0.1. |

Except `open_loop`, values have no code defaults and must be supplied. Settings
are startup-only; generic parameter writes do not retune existing controllers.
Use finite values and positive frequency, shaping and saturation scales.

## ROS interfaces

Names below are relative to `/<vehicle>/`.

| Direction | Name | Type / meaning |
| --- | --- | --- |
| Subscribe | `nav/filter/state` | `farol2_interfaces/msg/NavigationState`: north/east position, yaw and body ground velocity. |
| Both | `mission_status` | `std_msgs/msg/Int8`, latched: published as 0 at startup; 4 enables waypoint execution; another received value stops it. |
| Subscribe | `turn_radius_flag` | `std_msgs/msg/Bool`: standard controller uses a fixed 0.5 surge multiplier when true. |
| Publish | `inner_loop/ref/velocity` | `geometry_msgs/msg/Vector3`: surge/sway; unused components NaN. |
| Publish | `inner_loop/ref/attitude` | `geometry_msgs/msg/Vector3`: z=heading in degrees for standard/loose. |
| Publish | `inner_loop/ref/angular_velocity` | `geometry_msgs/msg/Vector3`: z=yaw rate in degrees/s for heading control. |

The services `waypoint/send_wp_standard`, `waypoint/send_wp_loose` and
`waypoint/send_wp_heading` all use
[`farol2_waypoint/srv/SendWpType1`](srv/SendWpType1.srv). Topics use reliable QoS,
depth 1. Stopping publishes no final zero references; inner-loop timeout handling
releases prior commands. See [request/response details](docs/sendWpType1.md).
