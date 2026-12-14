# Cooperative mission operation

See the [README](../README.md) for configuration and interface summaries, and
[CPF theory](cpf-theory.md) for the control law and gain selection. All commands
below assume the vehicle stacks are already running. Set the shell's
`ROS_DOMAIN_ID` to their domain before using ROS CLI tools.

## Preparing the fleet

Use the [system guide](../../docs/system-bringup.md) for stack startup. Include
CPF on each vehicle with bringup's `cpf=true` and a shared `cpf_fleet` name.
Vehicle model names can differ; vehicle namespaces must be unique in the ROS
domain and numeric IDs must be unique within the fleet.

Each vehicle needs `farol2_bringup/config/<vehicle>/default/cpf.yaml`. A selected
profile optionally overrides that file; omitted profile fields retain their
defaults. Bringup applies vehicle ID and clock selection after these files.
Its `cpf_fleet` argument determines `/cpf/<fleet>/gamma`; `fleet_name` is the
corresponding argument in CPF's own launcher.

The topology uses IDs directly as matrix indices. `A[i,j]=1` means participant i
uses j; directed links are allowed. A shared three-vehicle matrix can serve IDs
0, 1, and 2, regardless of the vehicles' model names. Larger IDs need a larger
matrix. There is no separate ID-to-row mapping. A disconnected topology cannot
coordinate its separate components.

## Starting a cooperative mission

1. Stop any previous path-following missions **before** replacing their paths;
   stopping PF resets its path. Allow pending stop/reset operations to finish
   before loading new sections.
2. Load corresponding paths for all vehicles, set nominal speeds, and initialize
   gamma if needed. Typical interfaces are `SpawnLinePath`, `SetConstVdVehicle`,
   and `path_following/ResetVT`.
3. Call `/<vehicle>/cooperative/Start` on each participant. CPF waits for fresh
   local path data and exchanges progress as it becomes available.
4. Call `/<vehicle>/path_following/Start` on each participant and check the
   responses. Path following tracks the path; CPF adjusts its speed correction.

For example, after loading a path for `myellow0`:

```sh
ros2 service call /myellow0/cooperative/Start std_srvs/srv/Trigger '{}'
ros2 service call /myellow0/path_following/Start std_srvs/srv/Trigger '{}'
```

Starting PF before CPF also works: the vehicle follows at nominal speed until
cooperation is enabled. CPF never loads paths or starts PF itself. See the
[simulation example](simulation-example.md) for a prepared three-vehicle mission.

## Stopping and restarting

```sh
ros2 service call /myellow0/cooperative/Stop std_srvs/srv/Trigger '{}'
```

CPF Stop withdraws this participant, clears its correction, and leaves PF running
at nominal speed. To leave the path-following mission, call
`/<vehicle>/path_following/Stop`; its mission-status change also stops CPF. Any
received `mission_status` other than `6` disables cooperation. Status `6` alone
does not enable it, and restarting PF requires another CPF Start call.

Start and Stop use `std_srvs/srv/Trigger`, returning `success` and `message`.
Repeated Start while already enabled succeeds without restarting coordination;
starting from disabled discards previous samples. Repeated Stop succeeds.

## Data loss and timing

| Condition | Behaviour |
| --- | --- |
| No fresh local path data | Zero correction. A previously advertised participant announces itself inactive and clears its coordination history. Fresh local data lets it rejoin while CPF remains enabled. |
| Stale or inactive neighbor | Excluded from the correction. CPF continues with other usable neighbors; it does not wait for the full fleet. |
| No usable neighbors | Zero correction; ordinary path following continues. |
| Invalid gamma/speed or unknown sender ID | Sample ignored. A previously accepted sample can remain usable until it expires. |
| Simulation paused | Control, communication triggers, and timeout checks pause with ROS time. |
| ROS clock jumps backward | Stored prediction/communication history and correction are cleared; enabled cooperation can resume with new samples. |

Freshness and peer prediction use local receipt time. Sender timestamps are for
inspection; network delay is not compensated. On recovery or a new connection,
peers receive progress at the next event or periodic refresh, not as a retained
sample.

Path following separately expires missing correction messages through its own
`vc_timeout` (default 1.0 ROS seconds), clears the correction when PF stops, and
rejects nonfinite corrections. This also handles a CPF process that disappears
without sending Stop.

## Fleet message and inspection

Each [CpfGamma](../msg/CpfGamma.msg) message describes one sender:

| Field | Meaning |
| --- | --- |
| `header.stamp` | Publication time on the sender's ROS clock. |
| `vehicle_id` | Sender identity and topology index. |
| `gamma` | Local path progress. |
| `vd` | Nominal gamma speed, before the CPF correction. |
| `active` | Participation state; false withdraws the sender from coordination. |

The shared `/cpf/<fleet>/gamma` topic uses reliable, volatile QoS with depth 10.
Local `PathData`, mission status, and correction topics use reliable, volatile
QoS with depth 1. Inspect a fleet and local correction in separate terminals:

```sh
ros2 topic echo /cpf/survey/gamma
ros2 topic echo /myellow0/path_following/vc
```

Correction is in gamma/s, not m/s. Compare it with the path's derivative and
nominal speed when assessing its physical effect.

## Changing topology

`/<vehicle>/cooperative/ChangeTopology` accepts
[farol2_cpf/srv/ChangeTopology](../srv/ChangeTopology.srv). Supply the whole binary
row-major matrix with zero diagonal. Responses contain `success` and `message`.
Invalid matrices or changes to network size are rejected.

```sh
ros2 service call /myellow0/cooperative/ChangeTopology \
  farol2_cpf/srv/ChangeTopology \
  '{adjacency_matrix: [0, 1, 0, 1, 0, 1, 0, 1, 0]}'
```

The change preserves cached samples, so newly selected neighbors can contribute
immediately if their data remains fresh. It updates only the addressed
participant; update the others separately for a fleet-wide change. Setting the
`adjacency_matrix` ROS parameter has the same effect.

## Runtime tuning

The four `gains.event_triggered.*` parameters and `adjacency_matrix` can change
while CPF is enabled or stopped. Gains must be finite, nonnegative doubles;
topology updates must retain the existing matrix size. Other settings require
startup configuration.

```sh
ros2 param set /myellow0/cooperative/cpf gains.event_triggered.k_epsilon 0.02
ros2 param get /myellow0/cooperative/cpf gains.event_triggered.k_epsilon
```

To accept or reject a group of changes together, use the standard
`rcl_interfaces/srv/SetParametersAtomically` service. Parameter type `3` is double:

```sh
ros2 service call /myellow0/cooperative/cpf/set_parameters_atomically \
  rcl_interfaces/srv/SetParametersAtomically \
  '{parameters: [
    {name: gains.event_triggered.k_epsilon, value: {type: 3, double_value: 0.02}},
    {name: gains.event_triggered.c0, value: {type: 3, double_value: 0.001}},
    {name: gains.event_triggered.c1, value: {type: 3, double_value: 0.01}},
    {name: gains.event_triggered.alpha, value: {type: 3, double_value: 1.0}}
  ]}'
```

`result.successful` and `result.reason` report acceptance or rejection. Accepted
changes preserve path progress, neighbor samples, and broadcast history, and take
effect on the next control tick without a ramp. Changing threshold gains does not
restart the threshold's decay clock. An atomic request combining topology and
gains is also accepted or rejected as a whole.

Runtime tuning applies only to the addressed node and does not save YAML. Write
the desired settings to the vehicle/profile file for the next startup. Select
values using the [gain-selection procedure](cpf-theory.md#gain-selection), since
the same gamma/s correction can mean very different speeds on different paths.
