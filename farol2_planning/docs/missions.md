# Legacy mission-string parser

See the [README](../README.md). `console_parser` runs under `/<vehicle>/planning`
and preserves the vehicle-relative `addons/` topics below.

## Format and execution

`addons/Mission_String` is `std_msgs/msg/String`. The parser expects format version
3 on the first useful line and an east/north reference origin on the second.
It recognizes `POINT`, `LINE`, `ARC`, `DEPTH`, `ALT`, `FORMATION` and `BIAS` records.
Vehicle IDs select assigned sections; formation offsets are along-path and left
of path. Mission coordinates are east/north, swapped for north/east path services.

This is a legacy parser with limited validation and assumptions about record
order and prior sections. It does not robustly reject arbitrary malformed text;
use known-compatible mission files. In particular line/arc progress construction
expects an earlier section. Direct path services provide a simpler interface for
programmatically constructing geometry and speeds.

After parsing it asynchronously resets/spawns paths, appends vehicle speeds and
requests path-following Start. Responses are not assembled into a transactional
load result. It also archives the received text as a timestamped file in
`path_folder`; directory creation and write success are not managed for the user.

`console_new=true` changes legacy origin handling by zeroing the execution origin;
it does not change all report construction. Match it to the producing mission
format. `vehicle_id` must match the vehicle receiving the mission. `POINT` handling
uses the parser's own arrival check and publishes a waypoint reference report.

Timed DEPTH/ALT records publish directly to the inner-loop reference topics.
They do not negotiate vertical mode or use the vertical manager. Avoid running
them against a held vertical-manager target: both would publish competing values.
Use [vertical-manager services](vertical_manager.md) for held targets and mode
selection. Idle or another mission-status transition can abort parser execution.

## Topics and clients

Inputs are `addons/Mission_String`, `nav/filter/state` and `mission_status`.
Outputs are:

| Topic | Type |
| --- | --- |
| `addons/path_section` | `farol2_interfaces/msg/Section` |
| `addons/formation`, `addons/biased_formation` | `farol2_interfaces/msg/Formation` |
| `addons/full_mission` | `farol2_interfaces/msg/MultiSection` |
| `addons/WPRef` | `geometry_msgs/msg/PointStamped` |
| `inner_loop/ref/depth`, `inner_loop/ref/altitude` | `std_msgs/msg/Float32` |

The waypoint report is not a call to the current waypoint service. External
consumers must explicitly handle it. Mission reports are legacy summaries and
omit some execution fields; see [shared message details](../../farol2_interfaces/docs/message-reference.md#mission-parser-reports).

Clients call `ResetPath`, `SpawnArc2DPath`, `SpawnLinePath`, `SetConstVdVehicle`,
`path_following/Start` and `path_following/Stop`. Stopping path following also
resets planning geometry; do not treat it as a pause command.
