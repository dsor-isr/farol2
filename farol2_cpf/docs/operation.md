# Cooperative mission operation

See the [README](../README.md) for configuration and interface summaries, and
[CPF theory](cpf-theory.md) for the control law and gain selection. All commands
below assume the vehicle stacks are already running. Set the shell's
`ROS_DOMAIN_ID` to their domain before using ROS CLI tools.

## Assigning a fleet

Every vehicle runs CPF (see the [running guide](../../docs/running.md)), in no
fleet and stopped. A mission assigns the fleet:
[Polar](https://github.com/dsor-isr/polar) does it when it uploads a fleet
mission. Without Polar, call SetFleet on every member with the same request:

```sh
ros2 service call /myellow0/cpf/SetFleet farol2_cpf/srv/SetFleet \
  '{fleet: survey, members: [myellow0, myellow1, myellow2]}'
```

| Field | Meaning |
| --- | --- |
| `fleet` | Fleet name, which names the topic `/cpf/<fleet>/gamma`: a letter, then letters, digits or `_`. Empty leaves the current fleet. |
| `members` | The fleet's vehicles in topology order, this one included; at least two. A vehicle's place in this list is its CPF index, not its vehicle ID. |
| `adjacency_matrix` | Row-major binary N×N matrix over `members`, zero diagonal. `A[i,j]=1` means member i uses member j; directed links are allowed. Empty means every member uses every other. |

The response reports `success` and `message`, such as `in fleet survey as member
1 of 3`. A disconnected topology cannot coordinate its separate components.
Each vehicle publishes its fleet on `/<vehicle>/cpf/fleet`, latched, so read it
with matching QoS:

```sh
ros2 topic echo --qos-reliability reliable --qos-durability transient_local /myellow0/cpf/fleet
```

A vehicle keeps its fleet after a mission. Another SetFleet with other members or
another name moves it; this is refused while CPF runs, so stop it first. A vehicle
dropped from a fleet keeps its old membership until it is sent an empty fleet; the
remaining members ignore its progress.

## Starting a cooperative mission

1. Stop any previous path-following missions **before** replacing their paths;
   stopping PF resets its path. Allow pending stop/reset operations to finish
   before loading new sections.
2. Load corresponding paths for all vehicles, set nominal speeds, and initialize
   gamma if needed. Typical interfaces are `SpawnLinePath`, `SetConstVdVehicle`,
   and `path_following/ResetVT`.
3. [Assign the fleet](#assigning-a-fleet) if it changed.
4. Call `/<vehicle>/cpf/Start` on each participant. CPF waits for fresh
   local path data and exchanges progress as it becomes available.
5. Call `/<vehicle>/path_following/Start` on each participant and check the
   responses. Path following tracks the path; CPF adjusts its speed correction.

For example, after loading a path for `myellow0`:

```sh
ros2 service call /myellow0/cpf/Start std_srvs/srv/Trigger '{}'
ros2 service call /myellow0/path_following/Start std_srvs/srv/Trigger '{}'
```

Starting PF before CPF also works: the vehicle follows at nominal speed until
cooperation is enabled. CPF never loads paths or starts PF itself. See the
[simulation example](simulation-example.md) for a prepared three-vehicle mission.

## Stopping and restarting

```sh
ros2 service call /myellow0/cpf/Stop std_srvs/srv/Trigger '{}'
```

CPF Stop withdraws this participant, clears its correction, and leaves PF running
at nominal speed; the vehicle stays in its fleet. To leave the path-following mission, call
`/<vehicle>/path_following/Stop`; its mission-status change also stops CPF. Any
received `mission_status` other than `6` disables cooperation. Status `6` alone
does not enable it, and restarting PF requires another CPF Start call.

Start and Stop use `std_srvs/srv/Trigger`, returning `success` and `message`.
Start fails in no fleet. Repeated Start while already enabled succeeds without restarting coordination;
starting from disabled discards previous samples. Repeated Stop succeeds.

## Data loss and timing

| Condition | Behaviour |
| --- | --- |
| No fresh local path data | Zero correction. A previously advertised participant announces itself inactive and clears its coordination history. Fresh local data lets it rejoin while CPF remains enabled. |
| Stale or inactive neighbor | Excluded from the correction. CPF continues with other usable neighbors; it does not wait for the full fleet. |
| No usable neighbors | Zero correction; ordinary path following continues. |
| Invalid gamma/speed, or a sender that is not a member | Sample ignored. A previously accepted sample can remain usable until it expires. |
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
| `vehicle` | Sender's vehicle name, such as `myellow0`, matched against the receiver's members. |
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

SetFleet with the same fleet name and members changes only the topology, which
is allowed while CPF runs:

```sh
ros2 service call /myellow0/cpf/SetFleet farol2_cpf/srv/SetFleet \
  '{fleet: survey, members: [myellow0, myellow1, myellow2],
    adjacency_matrix: [0, 1, 0, 1, 0, 1, 0, 1, 0]}'
```

The change preserves cached samples, so newly selected neighbors can contribute
immediately if their data remains fresh. It updates only the addressed
participant; send it to every member for a fleet-wide change.

## Runtime tuning

The four `gains.event_triggered.*` parameters can change while CPF is enabled or
stopped. Gains must be finite, nonnegative doubles. Other settings require
startup configuration.

```sh
ros2 param set /myellow0/cpf gains.event_triggered.k_epsilon 0.02
ros2 param get /myellow0/cpf gains.event_triggered.k_epsilon
```

To accept or reject a group of changes together, use the standard
`rcl_interfaces/srv/SetParametersAtomically` service. Parameter type `3` is double:

```sh
ros2 service call /myellow0/cpf/set_parameters_atomically \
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
restart the threshold's decay clock.

Runtime tuning applies only to the addressed node and does not save YAML. Write
the desired settings to the vehicle/profile file for the next startup. Select
values using the [gain-selection procedure](cpf-theory.md#gain-selection), since
the same gamma/s correction can mean very different speeds on different paths.
