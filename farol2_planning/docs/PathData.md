# PathData

[`farol2_planning/msg/PathData`](../msg/PathData.msg) is published on
`/<vehicle>/path_following/path_data`. See [path evaluation](paths.md).

| Field | Meaning |
| --- | --- |
| `header` | Evaluation/publication time and configured frame label. |
| `gamma` | Parameter at which the path was evaluated. |
| `pd`, `d_pd`, `dd_pd` | Position (m), first and second derivatives with respect to gamma. |
| `curvature`, `tangent`, `derivative_norm` | Horizontal curvature (1/m), tangent angle (rad) and norm of first derivative (m/gamma). |
| `vd`, `d_vd` | Desired gamma rate (gamma/s) and its derivative with respect to gamma. |
| `vehicle_speed` | `vd * derivative_norm`, m/s. |
| `gamma_min`, `gamma_max` | Path progress bounds. Periodic standalone shapes need external completion logic. |

This message describes geometry and nominal progress. It does not include CPF
correction or directly command thrust, heading or vertical mode.
