# SpawnCircle2DPath

Vehicle-relative endpoint: `SpawnCircle2DPath`. Type:
[`farol2_planning/srv/SpawnCircle2D`](../srv/SpawnCircle2D.srv).

Add a standalone periodic circle of positive radius at center_x/center_y and z, in metres. Cannot be combined with other sections.

The reply contains `success`. See [path behavior](paths.md) for composition,
speed coverage and evaluation modes.
