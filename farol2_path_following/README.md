# farol2_path_following

## Introduction

`farol2_path_following` turns a geometric path and navigation state into horizontal
motion references for the inner loop. Planning supplies the path geometry and
speed profile; this package chooses how the vehicle converges to and progresses
along it. CPF can add a progress-rate correction for cooperation.

## Functional description

Controllers use either an integrated virtual target (gamma) or the closest point
computed by planning. Gamma is a path parameter, not necessarily metres.

![Original path-following controller families](docs/img/path_following.png)

The diagram shows the original controller families. The current choices also
include `marcelo`, `ravi`, `relative_heading` and `ilos`.

| Controllers | References | Path progress |
| --- | --- | --- |
| `breivik` | Surge and heading | Virtual target |
| `ilos`, `pramod`, `ravi`, `fossen` | Surge and heading | Closest point |
| `aguiar`, `marcelo`, `lapierre` | Surge and yaw rate | Virtual target |
| `samson` | Surge and yaw rate | Closest point |
| `romulo` | Surge and sway | Virtual target |
| `relative_heading` | Surge, sway and heading offset from path tangent | Virtual target |

Choose a controller compatible with the vehicle's controllable axes and inner-loop
mode. The [controller reference](docs/controllers.md) explains gains and current
limitations: Fossen and the yaw-rate controllers publish angular values in radians
on interfaces expecting degrees; Pramod needs its saturation bound initialized
through the gain service before use.

The node starts stopped. `Start` checks fresh inner-loop status, requests the
matching 2D velocity mode, and preserves attitude/vertical selections. Execution
waits for new navigation and path messages after starting. Path following does
not supply depth/altitude references. It retains navigation/path inputs without
an age timeout; CPF correction alone expires through `vc_timeout`.

`Stop` publishes idle mission status; the status callback stops and resets the
controller and requests **deletion of the planning path**. It is not a pause.
Stopping sends no final zero references; inner-loop freshness rules release
expired commands. On path completion the node requests waypoint hold and a
legacy dead-reckoning reset. See [Start](docs/StartPF.md) and [Stop](docs/StopPF.md)
for the complete lifecycle.

## Configuration

Use [config/path_following.yaml](config/path_following.yaml) to create vehicle
settings in `farol2_bringup/config/<vehicle>/<profile>/path_following.yaml`.
The stack loads `default` first, then the selected profile as overrides. The
package template is a reference and is not loaded automatically.

| Parameter | Meaning |
| --- | --- |
| `node_frequency` | Required positive control frequency in Hz; template uses 10. Timing follows ROS time. |
| `default_algorithm` | Startup selection, default `breivik`; selection is case-insensitive. An invalid/unconstructable choice attempts a Breivik fallback. |
| `vc_timeout` | Finite positive CPF-correction lifetime in ROS seconds, default 1. |
| `controller_gains.<algorithm>.*` | Named gains required to construct each selected controller; see [gain meanings](docs/controllers.md) and the commented template. |

YAML key order does not matter. Runtime `UpdateGains` uses an ordered vector,
with a different layout for each controller. Changes last only for that controller
instance; switching reconstructs it from ROS parameter values. Most gain setters
check vector length only. See [gain updates](docs/UpdateGainsPF.md).

## ROS interfaces

Names below are relative to `/<vehicle>/`, where `<vehicle>` is name plus ID.

| Direction | Name | Type / meaning |
| --- | --- | --- |
| Subscribe | `nav/filter/state` | `farol2_interfaces/msg/NavigationState`: north/east position, attitude, body velocity and current. |
| Subscribe | `path_following/path_data` | `farol2_planning/msg/PathData`: evaluated path geometry, progress bounds and speeds. |
| Subscribe | `path_following/vc` | `std_msgs/msg/Float32`: additional progress rate, gamma/s. |
| Subscribe | `inner_loop/status` | `farol2_inner_loop/msg/InnerLoopStatus`: velocity mode for Start. |
| Both | `mission_status` | `std_msgs/msg/Int8`, latched: 6 means path following; other received values stop an active controller. |
| Subscribe | `pause_status` | `std_msgs/msg/Bool`: `true` holds the cross-track integral of ILOS, Pramod and Ravi. |
| Publish | `inner_loop/ref/velocity` | `geometry_msgs/msg/Vector3`: body surge/sway in m/s; unused components NaN. |
| Publish | `inner_loop/ref/attitude`, `inner_loop/ref/angular_velocity` | `geometry_msgs/msg/Vector3`: heading or yaw-rate command, selected by controller; see angular-unit limitations above. |
| Publish | `path_following/gamma`, `path_following/debug` | `std_msgs/msg/Float32` progress and `farol2_path_following/msg/PFDebug` diagnostics. |
| Publish | `current/x`, `current/y` | `std_msgs/msg/Float32`: Marcelo's north/east current observer, m/s. |

Services under `path_following/` are `Start`, `Stop`, `Set<Controller>`
(`std_srvs/srv/Trigger`), `UpdateGains` (`farol2_path_following/srv/UpdateGainsPF`)
and `ResetVT` (`farol2_path_following/srv/ResetVT`). Selection requires a stopped
controller. See [interfaces](docs/path_following.md) for all service/client names,
QoS and debug units, and [implementation](docs/implementation.md) for extension notes.
