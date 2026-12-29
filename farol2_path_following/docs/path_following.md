# Path-following ROS interfaces

See the [README](../README.md) for behavior and configuration.
Names below are relative to `/<vehicle>/`.

## Topics and units

Inputs are `nav/filter/state` (`farol2_interfaces/msg/NavigationState`),
`path_following/path_data` (`farol2_planning/msg/PathData`), `path_following/vc`
(`std_msgs/msg/Float32`), `inner_loop/status`
(`farol2_inner_loop/msg/InnerLoopStatus`), `mission_status`
(`std_msgs/msg/Int8`) and `pause_status` (`std_msgs/msg/Bool`). Inner-loop status uses reliable, transient-local depth 1;
other data topics use reliable depth 1.

Navigation northing/easting and path coordinates must share a reference. Ground
velocity is read in body axes; attitude/body rates are converted from degrees to
radians internally. The node copies altimeter into its internal third position
component; this does not make the controllers full 3D guidance.

Controller references use `geometry_msgs/msg/Vector3` on
`inner_loop/ref/velocity`, `inner_loop/ref/attitude` or
`inner_loop/ref/angular_velocity`. Surge/sway are m/s; angular interfaces expect
degrees/degrees/s. Unused components are NaN. See
[controller limitations](controllers.md) for the legacy angular conversion errors.

`path_following/gamma` is `std_msgs/msg/Float32`. It is published by all controllers
except Fossen/Samson. `path_following/debug` is
[`farol2_path_following/msg/PFDebug`](../msg/PFDebug.msg): cross/along errors in
metres, `yaw` and `psi` in radians, and `gamma` in path units. Its header is
currently left unset. `debug_values` is controller-specific: ILOS publishes
`[integral, ki*integral, integral_derivative]`; Ravi publishes
`[guidance_argument, integral, corridor, current_feedforward, kp, ki]`.
Marcelo additionally publishes north/east current estimates (m/s) as Float32 on
`current/x` and `current/y`.

While `pause_status` is `true`, ILOS, Pramod and Ravi hold their cross-track
integral. Path following itself goes on, and the virtual target of the other
controllers keeps moving. A vehicle is not paused until a driver says so. If the
first message is `false`, it had been paused without saying so, and the integral
starts again from zero.

`mission_status` is also published, latched: Start sends 6; Stop sends 0 if active. Any
received value other than 6 stops an active controller. There are no navigation
or path-data age checks after first receipt while running. CPF correction is
cleared on nonfinite input, receipt-time expiry or a backward ROS-clock jump.

## Services

| Name under `path_following/` | Type | Behavior |
| --- | --- | --- |
| [Start](StartPF.md) | `std_srvs/srv/Trigger` | Negotiate inner-loop mode, start timer and seed path progress. |
| [Stop](StopPF.md) | `std_srvs/srv/Trigger` | Request idle and path reset. |
| [UpdateGains](UpdateGainsPF.md) | `farol2_path_following/srv/UpdateGainsPF` | Update the current controller's ordered gains. |
| [ResetVT](ResetVT.md) | `farol2_path_following/srv/ResetVT` | Set virtual gamma when supported. |
| [SetBreivik, SetFossen, SetPramod, SetRavi, SetIlos, SetLapierre, SetSamson, SetAguiar, SetMarcelo, SetRomulo, SetRelativeHeading](SetPF.md) | `std_srvs/srv/Trigger` | Select a new controller while stopped. |

Start failures are explained in logs; its Trigger `message` is normally empty.
Selection/gain/reset responses report `success`; acceptance does not prove that
all numeric values or controller/vehicle combinations are valid.

## Service clients

| Vehicle-relative endpoint | Type | Use |
| --- | --- | --- |
| `inner_loop/set_modes` | `farol2_inner_loop/srv/SetModes` | Start's horizontal-mode request. |
| `SetMode` | `farol2_planning/srv/SetMode` | Closest-point controllers request `closest_point_mode=true` asynchronously. |
| `ResetPath` | `farol2_planning/srv/ResetPath` | Clear planning path on stop. |
| `waypoint/send_wp_standard` | `farol2_waypoint/srv/SendWpType1` | Completion sends x=y=−3, requesting hold at a projected stopping point. |
| `nav/filter/reset_dead_reckoning` | `std_srvs/srv/Trigger` | Legacy completion hook; current navigation exposes no such server. |

Completion requests are asynchronous. Reaching gamma_max does not itself cancel
the path-following timer; the mission-status transition from the receiving system
stops it. Requests can repeat while the controller still reports completion.

## Original interface diagram

![Original path-following interfaces](img/path_following_diagram.png)

This retained diagram uses earlier topic names and a broader reference legend.
Use the tables above for current endpoints and supported horizontal outputs.
