# Paths and speed profiles

See the [README](../README.md) for the node overview. Path service endpoints are
vehicle-relative, directly under `/<vehicle>/`.

## Coordinates, composition and progress

Path coordinates use x=northing, y=easting in metres. Lines add `ref_point` to
start/end coordinates. Arc/circle/Bernoulli centres use the same horizontal
reference. The third coordinate is geometric; it does not command depth.
The current closest-point vehicle position uses navigation altimeter as z, so
horizontal paths and separate vertical control are the intended integration.

A line's local gamma is [0,1]. An arc uses angle divided by pi, so its span is
arc angle/pi, not always 1. Composite gamma concatenates each section's actual
span. Composition does not check endpoint/tangent continuity; construct compatible
joins. Circle/Bernoulli sections are noncomposable and use periodic equations
with effectively unbounded progress. Their completion must be managed externally.

The first section determines simple/composite behavior. Noncomposable shapes
cannot be mixed with other sections. Geometry and speed profiles are independent
ordered lists; each speed append needs an unmatched geometry section. If fewer
speed profiles exist, later/out-of-range evaluation uses the last available
profile's `default_speed`. An empty speed list yields zero progress rate.

`SetConstVdRabbit` uses gamma/s directly. `SetConstVdVehicle` uses m/s and divides
by derivative norm to obtain gamma/s. Thus `vehicle_speed = vd * derivative_norm`.
`d_vd` is the derivative with respect to gamma, zero for current constant profiles.
Avoid zero path derivatives: the vehicle-speed implementation has a fallback for
its main conversion but its default-speed conversion is not guarded.

In incoming-gamma mode, no message is published until gamma has arrived. In
closest-point mode, gamma is recomputed from retained navigation position; there
is no age/finiteness gate on navigation. Position/path coordinates must match.
Reset empties the path and restores incoming-gamma mode. The `reset_path` request
boolean is currently ignored: any ResetPath request clears the path.

## Services

| Endpoint | Type / details |
| --- | --- |
| `ResetPath` | [ResetPath](ResetPath.md): clear geometry, speed and mode. |
| `SetMode` | [SetMode](SetMode.md): select incoming gamma or closest point. |
| `SetConstVdRabbit`, `SetConstVdVehicle` | [SetConstSpeed](SetConstSpeed.md): append a progress-rate or vehicle-speed profile. |
| `SpawnLinePath` | [SpawnLine](SpawnLine.md): append a 3D line. |
| `SpawnArc2DPath` | [SpawnArc2D](SpawnArc2D.md): append a horizontal arc at z. |
| `SpawnCircle2DPath` | [SpawnCircle2D](SpawnCircle2D.md): add a standalone circle. |
| `SpawnBernoulliPath` | [SpawnBernoulli](SpawnBernoulli.md): add a standalone lemniscate. |

All service types have prefix `farol2_planning/srv/`; replies contain `success`.
Configure geometry, add speeds, select the progress mode and then start the
path-following controller. Calls are not a transactional mission load. Check each
response; geometry input validation is limited. Neither service success nor a
frame label confirms that coordinates are in the intended reference.

## Published data

`path_following/path_data` uses [PathData](PathData.md), stamped in ROS time and
labelled by `frame_id`. It contains no motion command; path following consumes
its geometry and speeds. This node does not move a vehicle by itself.
