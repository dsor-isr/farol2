# farol2_cpf

## Introduction

`cpf_node` synchronizes progress along the paths of cooperating vehicles. Each
vehicle runs its own [path follower](../../farol2_path_following/docs/README.md)
and exchanges its path parameter, gamma, with the other members of its fleet.
CPF computes a local speed correction that makes vehicles ahead of their
neighbors slow down and vehicles behind them speed up.

[Planning](../../farol2_planning/docs/README.md) supplies the path and nominal
speed. The path follower applies the CPF correction and sends motion references
to the [inner loop](../../farol2_inner_loop/docs/README.md). CPF does not load
paths, start path following, or command actuators directly.

## What it does

### Progress synchronization

The node receives local `PathData` and stores each peer's last advertised gamma
and nominal gamma speed. Between messages it predicts peer progress at constant
nominal speed. The synchronization error is the local gamma minus the mean
predicted gamma of its usable neighbors. A bounded correction, `vc`, is published
to the local path follower.

**Equal gamma must represent corresponding progress on the vehicles' paths.**
CPF synchronizes a path parameter, not distance in metres or inter-vehicle
separation. For example, parallel lines with matching parameterizations can
produce a formation when their gamma values agree. Path geometry and parameter
scaling must be chosen by the mission planner.

The correction has units of **gamma/s**. Its effect on vehicle speed depends on
the path derivative and the selected PF controller. See
[CPF theory and gain tuning](cpf-theory.md) for the control law, prediction,
event trigger and gain selection.

### Fleet communication and topology

All participants publish and subscribe to `/cpf/<fleet>/gamma`. The message's
`vehicle_id` identifies its sender; each node ignores its own messages. ROS2 DDS
distributes these samples directly, without a separate CPF communication server.
Participants must have ROS2 discovery and matching QoS in the same ROS domain.

The fleet name selects a communication group. For example, `/cpf/survey/gamma`
and `/cpf/inspection/gamma` are independent groups even in the same ROS domain.
Vehicle model names do not restrict membership: `myellow0`, `myellow1` and
`myellow2` can cooperate using the same vehicle configuration and different IDs.
Fleet names partition CPF traffic; vehicle namespaces still need to be unique
within a ROS domain.

The adjacency matrix selects which received samples affect each controller.
`A[i,j] = 1` means vehicle **i uses vehicle j**. Rows and columns correspond
directly to `vehicle_id`, starting at zero. The matrix must be square, at least
2x2, binary and have a zero diagonal. Directed links are supported. IDs must be
unique within a fleet and lie within the matrix dimensions.

Gamma is advertised on the first usable local sample, when prediction error
exceeds the event threshold, when nominal gamma speed changes, and at least once
per `max_broadcast_interval` while local data remains fresh. Control and trigger
checks run at `node_frequency`; gamma publication is not tied to every tick.

### Data validity and transitions

The node starts with coordination disabled and publishes zero correction. The
[`Start` service](#start) enables it; fresh local path data and at least one usable
neighbor are needed for a nonzero correction. CPF uses whichever configured
neighbors have fresh data. It does not wait for all fleet members before running.

Local and peer gamma/speed values must be finite. Unknown peer IDs are ignored.
Freshness is measured from local receipt time. A peer marked inactive or older
than `peer_timeout` is excluded. Without usable neighbors the correction is zero.
Loss of local data clears the correction; a previously advertised participant
announces itself inactive and resets its prediction/broadcast state. Fresh local
data allows it to participate again while CPF remains enabled.

[`Stop`](#stop) disables coordination, clears prediction state, announces
withdrawal and publishes zero correction. A `mission_status` other than the PF
code `6` also stops CPF. The next mission requires another Start call.

Control, trigger and freshness timing use the node's ROS clock. Simulation pause
therefore pauses these checks. A backward clock jump clears prediction/broadcast
state and the correction. Sender timestamps are available for inspection;
prediction uses receipt time and does not compensate for network delay.

The path follower separately expires missing correction messages using its
`vc_timeout` (default 1.0 ROS seconds), clears the correction when PF stops, and
rejects nonfinite corrections. This also covers a CPF process that disappears
without sending Stop.

### Starting a cooperative mission

1. Launch the vehicle stacks with a common ROS domain and fleet name. CPF nodes
   are present but coordination is disabled. For Isaac Sim, use
   `start_farol2.launch.py use_sim_time:=true`; Isaac supplies `/clock` and vehicle
   measurements. Farol2's vehicle simulator is not part of that workflow.
2. Stop any previous PF mission **before** replacing its paths: PF stop resets
   its path. Load corresponding paths for all vehicles, set nominal speeds, and
   initialize gamma if needed. Typical services are `SpawnLinePath`,
   `SetConstVdVehicle` and `path_following/ResetVT`.
3. Call `/<vehicle>/cooperative/Start` on every participant. CPF waits for fresh
   path information and exchanges gamma as it becomes available.
4. Call `/<vehicle>/path_following/Start` on every participant and check for
   successful responses. PF advances along the paths; CPF adjusts the speed
   correction. Starting PF before CPF also works, with ordinary PF until
   coordination is enabled.

Stopping only CPF leaves PF running at its nominal speed. Stop PF to leave the
path-following mission; its mission-status change also stops CPF.

For a complete example using the Farol2 simulator, see
[three-Medusa simulation](simulation-example.md).

## Configuration

Vehicle settings live in
[`farol2_bringup/config/<vehicle>/default/cpf.yaml`](../../farol2_bringup/config).
This file is required. The supplied launch loads it first, followed by an
optional `cpf.yaml` in the selected `config_to_use` folder when that differs from
`default`. The selected profile overrides only the settings it supplies.
The package's [`config/cpf.yaml`](../config/cpf.yaml) is a reference template and
is never loaded by the launch file.

To launch one CPF node separately from the other vehicle subsystems:

```sh
ros2 launch farol2_cpf farol2_cpf.launch.py \
  vehicle_name:=myellow vehicle_id:=0 config_to_use:=default \
  use_sim_time:=true fleet_name:=survey
```

`vehicle_name` selects the vehicle configuration; `vehicle_name` plus `vehicle_id`
forms the namespace. This example starts `/myellow0/cooperative/cpf` and uses
`/cpf/survey/gamma`. Identity and clock are applied after the YAML files, so
launch-provided `vehicle_id` and `use_sim_time` take precedence. Use
`use_sim_time:=false` for a wall-clock deployment.

Normal vehicle bringup already launches CPF by default. Its corresponding
arguments are `cpf:=true` and **`cpf_fleet:=survey`**. Pass `cpf:=false` to omit the
node. The standalone package launcher calls the fleet argument `fleet_name`.
For a vehicle without a CPF configuration, supply its `cpf.yaml` or launch
bringup with `cpf:=false`.

A complete configuration for three participants with IDs 0, 1 and 2 is:

```yaml
/**/cpf:
  ros__parameters:
    node_frequency: 10.0
    adjacency_matrix: [0, 1, 1,
                       1, 0, 1,
                       1, 1, 0]
    gains:
      event_triggered:
        k_epsilon: 0.01
        c0: 0.001
        c1: 0.01
        alpha: 1.0
    local_timeout: 1.0
    peer_timeout: 3.0
    max_broadcast_interval: 1.0
```

`/**/cpf` matches the node named `cpf` under each vehicle namespace. The matrix is
flattened row by row. All three Yellow vehicles can load this same file, with
their launch IDs selecting different rows. IDs outside 0–2 require a larger
matrix; there is no separate CPF identity or automatic ID-to-row mapping.

### Vehicle and node parameters

| Parameter | Meaning / default when omitted |
| --- | --- |
| `vehicle_id` | Nonnegative vehicle identity and topology row/column. Launch supplies it; executable default 0. |
| `adjacency_matrix` | Row-major binary NxN matrix. Default fully connected 3x3 with zero diagonal. Runtime changes must preserve N. |
| `node_frequency` | Control and event-check frequency in Hz, in (0, 1000]; default 10.0. |
| `local_timeout` | Maximum local path-data age in ROS seconds; default 1.0. |
| `peer_timeout` | Maximum peer-data age in ROS seconds; default 3.0. |
| `max_broadcast_interval` | Maximum silence with fresh local data, in ROS seconds; default 1.0. |
| `use_sim_time` | Use `/clock` for control, trigger and freshness timing; launch default false. |

Timeouts and the maximum broadcast interval must be finite and positive.
`peer_timeout` must exceed `max_broadcast_interval + 1/node_frequency` to allow a
regular refresh plus one event-check period. These timing settings and identity
are startup settings. Topology can change through its service or ROS parameter.

### Event-triggered gains

Nested YAML keys become parameters named `gains.event_triggered.<gain>`.

| Gain | Meaning / default |
| --- | --- |
| `k_epsilon` | Maximum correction magnitude in gamma/s; default 0.01. |
| `c0` | Steady prediction-error threshold in gamma units; default 0.001. |
| `c1` | Initial extra prediction-error threshold in gamma units; default 0.01. |
| `alpha` | Threshold decay rate in 1/s; default 1.0. |

All four gains must be finite, nonnegative doubles; zero is accepted. They can
change while CPF is running or stopped through the standard ROS2
[parameter services](#runtime-gain-tuning). Accepted changes preserve gamma,
neighbor data and broadcast history. They are applied without a ramp, and the
threshold's decay clock is not restarted.

The example values must be interpreted using the mission's path scaling. For a
100 m line parameterized from 0 to 1, a correction of 0.01 gamma/s corresponds to
1 m/s before PF limits. See the [gain-selection procedure](cpf-theory.md#gain-selection)
before applying those values to a different mission.

## Interfaces

Names below are those exposed by the supplied launch. `<vehicle>` is the vehicle
name plus ID, such as `myellow0`; `<fleet>` is the selected fleet name. When
running the executable directly, its local names are the remapping sources in
[the launch file](../launch/farol2_cpf.launch.py).

### Subscribed topics

| Topic | ROS message type | Meaning |
| --- | --- | --- |
| `/<vehicle>/path_following/path_data` | `farol2_planning/msg/PathData` | Local `gamma` and nominal `vd`, supplied by planning. |
| `/cpf/<fleet>/gamma` | `farol2_cpf/msg/CpfGamma` | Peer progress, nominal speed and participation state. |
| `/<vehicle>/mission_status` | `std_msgs/msg/Int8` | Any value other than PF code `6` disables CPF. Code `6` alone does not enable it. |

Local path data and mission status use reliable, volatile QoS with depth 1.
Fleet samples use reliable, volatile QoS with depth 10. A newly connected peer
gets fresh samples on the next event or periodic refresh; old samples are not
retained for late subscribers.

### Published topics

| Topic | ROS message type | Meaning |
| --- | --- | --- |
| `/<vehicle>/path_following/vc` | `std_msgs/msg/Float32` | Local gamma-speed correction, published every control tick, including zero when disabled or without usable data. |
| `/cpf/<fleet>/gamma` | `farol2_cpf/msg/CpfGamma` | This vehicle's event-triggered progress updates and inactive announcements. |

The correction uses reliable, volatile QoS with depth 1; fleet publication uses
the same QoS as fleet subscription. Each
[`CpfGamma`](../msg/CpfGamma.msg) describes one sender:

| Field | Meaning |
| --- | --- |
| `header.stamp` | Publication time on the sender's node clock. |
| `vehicle_id` | Sender identity and topology index. |
| `gamma` | Last received local path parameter. |
| `vd` | Nominal gamma speed, without the CPF correction. |
| `active` | True for participation; false withdraws the sender from peer coordination. |

For example, inspect the fleet and one vehicle's correction in separate terminals:

```sh
ros2 topic echo /cpf/survey/gamma
ros2 topic echo /myellow0/path_following/vc
```

### Services

#### `Start`

`/<vehicle>/cooperative/Start` — `std_srvs/srv/Trigger`.

Enables coordination and waits for fresh local path data. Calling Start while
already enabled succeeds without resetting state. Starting from disabled clears
old samples and broadcast history. Success means CPF is enabled; it does not
mean that PF is running or all neighbors are available.

```sh
ros2 service call /myellow0/cooperative/Start std_srvs/srv/Trigger '{}'
```

Call it on each participant, then start PF using its own service:

```sh
ros2 service call /myellow0/path_following/Start std_srvs/srv/Trigger '{}'
```

#### `Stop`

`/<vehicle>/cooperative/Stop` — `std_srvs/srv/Trigger`.

Disables coordination, resets samples and broadcast history, announces inactive
state and publishes zero correction. Repeated Stop calls succeed. This does not
stop PF or discard its path. Both Start and Stop return `success` and `message`.

```sh
ros2 service call /myellow0/cooperative/Stop std_srvs/srv/Trigger '{}'
```

#### `ChangeTopology`

`/<vehicle>/cooperative/ChangeTopology` —
[`farol2_cpf/srv/ChangeTopology`](../srv/ChangeTopology.srv).

The request's `adjacency_matrix` replaces the complete row-major matrix. The
response returns `success` and `message`. Invalid matrices and changes in network
size are rejected. A valid change preserves stored samples, so newly selected
neighbors can be used if their cached data is still fresh.

```sh
ros2 service call /myellow0/cooperative/ChangeTopology \
  farol2_cpf/srv/ChangeTopology \
  '{adjacency_matrix: [0, 1, 0, 1, 0, 1, 0, 1, 0]}'
```

This updates only the addressed node. Update other participants as needed for a
fleet-wide topology change. Setting the `adjacency_matrix` ROS parameter uses
the same validation and updates the same controller state.

#### Runtime gain tuning

The node's standard ROS2 parameter services change the four gains. For a single
gain, use:

```sh
ros2 param set /myellow0/cooperative/cpf gains.event_triggered.k_epsilon 0.02
ros2 param get /myellow0/cooperative/cpf gains.event_triggered.k_epsilon
```

To accept or reject a group of changes together, call
`/<vehicle>/cooperative/cpf/set_parameters_atomically` —
`rcl_interfaces/srv/SetParametersAtomically`. Parameter type `3` is a double:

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

The response's `result.successful` and `result.reason` report acceptance or
rejection. The entire atomic request is validated before controller changes,
including requests combining gains and topology. Accepted changes affect the
next control tick. Runtime tuning applies only to the addressed node and does
not write configuration files; save desired values to the vehicle/profile YAML
for the next launch. Run all ROS CLI commands in the vehicle's ROS domain.
