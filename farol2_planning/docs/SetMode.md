# SetMode

Vehicle-relative endpoint: `SetMode`. Type:
[`farol2_planning/srv/SetMode`](../srv/SetMode.srv).

Set closest_point_mode=true for closest-point evaluation, false for incoming gamma. Does not itself create geometry or a speed profile.

The reply contains `success`. See [path behavior](paths.md) for composition,
speed coverage and evaluation modes.
