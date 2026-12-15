# ResetPath

Vehicle-relative endpoint: `ResetPath`. Type:
[`farol2_planning/srv/ResetPath`](../srv/ResetPath.srv).

Clears all geometry and speed profiles, gamma and closest-point mode. The request boolean is currently ignored; any request resets the path.

The reply contains `success`. See [path behavior](paths.md) for composition,
speed coverage and evaluation modes.
