# farol2_planning

## Introduction

`farol2_planning` describes paths, supplies their geometry and speed to path
following, and manages held vertical targets. It contains three nodes: `paths`
for path evaluation, `console_parser` for legacy mission strings, and
`vertical_manager` for depth, altitude and surfacing.

## Functional description

The path server stores geometric sections separately from speed profiles. This
lets the same shape be followed at a chosen vehicle speed or path-parameter rate.
It evaluates position, derivatives, tangent, curvature and speed at gamma, the
path parameter. Gamma is not generally distance.

![Path section families](docs/img/paths_diagram.png)

Line and arc sections can be appended into a composite path. Circles and Bernoulli
lemniscates are standalone periodic shapes. Polynomial/sinusoidal sections exist
in the library but have no spawning service. Sections are added in order; speed
profiles are assigned in order after geometry exists. Without a speed profile,
the desired speed is zero.

The default mode evaluates incoming gamma. Closest-point mode instead computes
gamma from navigation position each timer tick. Path data is published only when
geometry and an evaluation point are available. Reset deletes geometry and speeds,
clears gamma and restores incoming-gamma mode. No path is restored after restart.
See [path behavior](docs/paths.md) for composition and coordinate details.

The mission parser accepts an existing version-3 text format, saves the received
text and requests path/speed/start services. It preserves the `addons/` interface;
it is not a general mission validator. Its east/north coordinates differ from the
path server's north/east convention. See [mission parsing](docs/missions.md).

The vertical manager selects an inner-loop vertical mode and continuously holds
a depth or bottom-clearance reference. A successful service reply means accepted,
not arrived. Surfacing releases vertical control near zero depth. It operates
independently of path following and leaves horizontal selections unchanged.
See [vertical behavior](docs/vertical_manager.md), including mode overrides,
feedback loss and surface completion.

## Configuration

Use [config/planning.yaml](config/planning.yaml) as the complete reference for
`farol2_bringup/config/<vehicle>/default/planning.yaml`. It has separate `paths`,
`console_parser` and `vertical_manager` blocks. Planning currently loads only the vehicle default file; selected profile
overrides are not applied.
The package template is not loaded automatically. The vertical manager additionally
loads [its installed defaults](config/vertical_manager.yaml) before vehicle values.

| Node / parameters | Meaning |
| --- | --- |
| `paths.node_frequency`, `paths.frame_id` | Required evaluation frequency in Hz and output frame label. Frame labels do not transform coordinates. |
| `console_parser.node_frequency` | Required vertical-reference timer rate, Hz; template uses 5. |
| `console_parser.path_folder` | Required directory for received mission archives; must already exist and be writable. |
| `console_parser.vehicle_id` | Integer ID used to select vehicle-specific mission sections/formations. Match the launch ID; a YAML value overrides the passed value. |
| `console_parser.console_new` | Required legacy flag controlling mission-origin handling; see mission notes. |
| `vertical_manager.node_frequency` | Reference/status rate in wall-clock Hz, default 10. |
| `vertical_manager.service_timeout`, `.status_timeout`, `.nav_timeout` | Positive monotonic seconds for inner-loop replies/confirmation and status/navigation age; defaults 2. |
| `vertical_manager.target_tolerance` | Positive arrival tolerance, default 0.1 m. |

Settings are read at startup. Paths, speeds, evaluation mode and vertical targets
change through services. Path/parser timers follow ROS time; the vertical manager
uses a wall timer and monotonic timeout checks, even with simulation time paused.

## ROS interfaces

Names are relative to `/<vehicle>/`. Topic QoS is reliable, depth 1; vertical
status and its inner-loop status subscription are also transient-local.

| Node | Inputs / outputs |
| --- | --- |
| Paths | Reads `path_following/gamma` (`std_msgs/msg/Float32`) and `nav/filter/state` (`farol2_interfaces/msg/NavigationState`); publishes `path_following/path_data` ([PathData](docs/PathData.md)). |
| Mission parser | Reads `addons/Mission_String` (`std_msgs/msg/String`), navigation and `mission_status` (`std_msgs/msg/Int8`); publishes mission reports, waypoint and timed vertical references. See [all endpoints](docs/missions.md). |
| Vertical manager | Reads navigation and `inner_loop/status`; publishes `inner_loop/ref/depth` and `/altitude` (`std_msgs/msg/Float32`) and `planning/vertical_status` (`farol2_planning/msg/VerticalManagerStatus`). |

Path services are `ResetPath`, `SetMode`, `SetConstVdRabbit`, `SetConstVdVehicle`,
`SpawnLinePath`, `SpawnArc2DPath`, `SpawnCircle2DPath` and `SpawnBernoulliPath`,
using the matching `farol2_planning/srv/` types listed in [the path reference](docs/paths.md).
Under `planning/`, `dive_to_depth`, `dive_to_altitude` and `surface` manage vertical
targets. See [vertical interfaces](docs/vertical_manager.md#services) and
[extension notes](docs/implementation.md).
