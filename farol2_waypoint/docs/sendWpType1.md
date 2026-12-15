# Send a waypoint

All three vehicle-relative endpoints use
[`farol2_waypoint/srv/SendWpType1`](../srv/SendWpType1.srv):
`waypoint/send_wp_standard`, `waypoint/send_wp_loose`,
`waypoint/send_wp_heading`. See [the README](../README.md).

Request x/y are UTM northing/easting in metres, not local offsets or east/north.
The heading service additionally uses yaw in degrees clockwise from north;
standard and loose ignore yaw. The response has `success` and `message`.
A normal accepted target sets success true and starts/replaces waypoint control;
it does not mean arrival or verify fresh feedback/inner-loop compatibility.

Special pairs are reserved for all three services:

| x=y | Meaning |
| --- | --- |
| −1 | Capture the currently retained navigation position as target. |
| −3 | Project current position along heading by body surge times `delta_t`; used by path-following completion to settle ahead. |
| −2 | Stop, publish mission status 0 and cancel the timer. |

The stop branch leaves `success` false and adds `Stop signal sent` to the message,
even though the stop action was performed. Sentinel values refer to both fields
being exactly equal; other coordinates are treated literally. Target values are
not generally validated for finiteness. Reaching the arrival radius leaves mission
status 4 and keeps publishing hold references. See [controller behavior](waypoint.md).
