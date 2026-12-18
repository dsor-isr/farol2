# SpawnArc2DPath

Vehicle-relative endpoint: `SpawnArc2DPath`. Type:
[`farol2_planning/srv/SpawnArc2D`](../srv/SpawnArc2D.srv).

Append an arc using north/east start_point, end_point and center_point plus common z. direction is -1 clockwise, +1 counterclockwise in the north/east plane. Supply consistent radius geometry.

The reply contains `success`. See [path behavior](paths.md) for composition,
speed coverage and evaluation modes.
