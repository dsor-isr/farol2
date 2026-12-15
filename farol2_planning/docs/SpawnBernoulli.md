# SpawnBernoulliPath

Vehicle-relative endpoint: `SpawnBernoulliPath`. Type:
[`farol2_planning/srv/SpawnBernoulli`](../srv/SpawnBernoulli.srv).

Add a standalone periodic Bernoulli lemniscate of positive radius scale at center_x/center_y and z, in metres. Cannot be combined with other sections.

The reply contains `success`. See [path behavior](paths.md) for composition,
speed coverage and evaluation modes.
