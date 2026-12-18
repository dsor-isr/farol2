# SpawnLinePath

Vehicle-relative endpoint: `SpawnLinePath`. Type:
[`farol2_planning/srv/SpawnLine`](../srv/SpawnLine.srv).

Append a line between three-element start_point/end_point offsets from ref_point (metres, north/east coordinates). Coincident endpoints are rejected.

The reply contains `success`. See [path behavior](paths.md) for composition,
speed coverage and evaluation modes.
