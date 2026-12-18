# Update controller gains

`/<vehicle>/path_following/UpdateGains` uses
[`farol2_path_following/srv/UpdateGainsPF`](../srv/UpdateGainsPF.srv). It can run
while stopped or active. Request `gains` is an ordered double vector;
response `success` reflects the selected controller's setter.

| Controller | Required vector order |
| --- | --- |
| Breivik | Updates rejected; use its named parameter before reconstruction. |
| Fossen | `[lookahead]` |
| Pramod | `[kp, ki]` or `[kp, ki, es]`; initialize `es` with the three-element form before use. |
| Ravi | `[e_turn, min_corridor, xi, w0_min, epsilon_current]` |
| ILOS | `[delta, ki]` |
| Lapierre / Samson | `[k1, k2, k3, theta, k_delta]` |
| Aguiar / Marcelo | `[delta, kx, ky, kz, k_pos, k_currents]` |
| Romulo | `[ke00, ke01, ke10, ke11, kz]` |
| RelativeHeading | `[kx, ky, kz, yaw_offset]` |

Marcelo's `rd/d` and RelativeHeading's `p_sat` are not updated by this service.
Most setters validate length only; ensure finite values and valid ranges from
[the controller reference](controllers.md). Gain changes do not generally reset
integrators/observers. They do not update ROS parameters or files; reconstructing
a controller reloads its YAML/parameter values. Named YAML keys may be reordered
freely—the positional requirement applies only to this service vector.
