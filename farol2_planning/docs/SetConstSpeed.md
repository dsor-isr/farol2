# SetConstVdRabbit / SetConstVdVehicle

Vehicle-relative endpoint: `SetConstVdRabbit / SetConstVdVehicle`. Type:
[`farol2_planning/srv/SetConstSpeed`](../srv/SetConstSpeed.srv).

Append speed and default_speed for the next unassigned geometric section. Rabbit values use gamma/s; vehicle values use m/s. Geometry must exist first; speed count cannot exceed section count.

The reply contains `success`. See [path behavior](paths.md) for composition,
speed coverage and evaluation modes.
