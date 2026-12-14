# farol2_cpf

## Introduction

`farol2_cpf` coordinates vehicles following corresponding paths. It adjusts each
vehicle's path-following speed so that participants ahead slow down and those
behind catch up, while each vehicle follows its own path.

## Functional description

Cooperation synchronizes the path parameter **gamma**. Equal gamma must represent
matching progress across the mission's paths; it does not guarantee a particular
distance between vehicles or collision avoidance. CPF supplies a correction in
**gamma/s** to path following, which combines it with the nominal speed from
planning. Its effect in m/s depends on the path scaling.

Participants must share a ROS domain and fleet name, with unique vehicle IDs.
The configured topology selects which neighbors influence each vehicle. Progress
updates are sent when needed, with periodic refreshes between events.

CPF starts disabled. Its Start service enables cooperation; local path data and
at least one fresh neighbor are needed for a correction. Missing local data or
usable neighbors gives zero correction. Stopping CPF leaves path following at
nominal speed. Stopping path following also stops CPF; a new mission needs another
CPF Start call. See [mission operation](docs/operation.md) and
[theory and gain selection](docs/cpf-theory.md).

## Configuration

Use [config/cpf.yaml](config/cpf.yaml) to create the vehicle's
`farol2_bringup/config/<vehicle>/default/cpf.yaml`. Bringup requires that vehicle
file, then applies an optional selected-profile `cpf.yaml`. The package template
is not loaded automatically. Vehicle ID and clock choice come from bringup and
take precedence over YAML.

Bringup includes CPF by default; `cpf=false` omits it and `cpf_fleet` selects the
communication group. See [system startup](../docs/system-bringup.md) for whole-stack
setup and the [three-Medusa example](docs/simulation-example.md) for a mission.

| Parameter | Meaning / default |
| --- | --- |
| `vehicle_id` | Bringup-provided identity and zero-based topology row/column; default 0. Must identify a row and be unique within the fleet. |
| `adjacency_matrix` | Row-major binary N×N matrix, N ≥ 2, with zero diagonal. `A[i,j]=1` means i uses j. Default: fully connected three-vehicle topology. |
| `node_frequency` | Coordination/event checks in Hz, finite and in (0, 1000]; default 10.0. |
| `local_timeout` | Maximum local path-data age in ROS seconds; default 1.0. |
| `peer_timeout` | Maximum neighbor-data age in ROS seconds; default 3.0. |
| `max_broadcast_interval` | Periodic progress refresh interval while local data is fresh, in ROS seconds; default 1.0. |
| `use_sim_time` | Use the shared simulation clock; bringup-provided, default false. |
| `gains.event_triggered.k_epsilon` | Maximum correction magnitude in gamma/s; default 0.01. |
| `gains.event_triggered.c0` | Long-term progress-prediction error threshold in gamma; default 0.001. |
| `gains.event_triggered.c1` | Extra initial error threshold in gamma; default 0.01. |
| `gains.event_triggered.alpha` | Decay rate of the initial threshold, in 1/s; default 1.0. |

Timeouts and refresh interval must be finite and positive, with
`peer_timeout > max_broadcast_interval + 1/node_frequency`. Gains must be finite,
nonnegative doubles. Topology and gains can change while running; topology size
must stay the same. Other settings are startup-only. See
[runtime tuning](docs/operation.md#runtime-tuning) for commands and persistence.

## ROS interfaces

`<vehicle>` is the name plus ID, such as `myellow0`; `<fleet>` is the selected
fleet name.

| Direction | Topic | Type | Meaning |
| --- | --- | --- | --- |
| Subscribe | `/<vehicle>/path_following/path_data` | `farol2_planning/msg/PathData` | Local progress and nominal gamma speed. |
| Publish/subscribe | `/cpf/<fleet>/gamma` | `farol2_cpf/msg/CpfGamma` | Fleet progress, nominal speed, and participation state. |
| Subscribe | `/<vehicle>/mission_status` | `std_msgs/msg/Int8` | Any value other than path-following code `6` stops CPF. |
| Publish | `/<vehicle>/path_following/vc` | `std_msgs/msg/Float32` | Gamma-speed correction each control tick, including zero when disabled or without usable data. |

| Service under `/<vehicle>/cooperative/` | Type | Meaning |
| --- | --- | --- |
| `Start` | `std_srvs/srv/Trigger` | Enable cooperation; success does not mean path following or all peers are ready. |
| `Stop` | `std_srvs/srv/Trigger` | Withdraw from cooperation and clear the correction. |
| `ChangeTopology` | `farol2_cpf/srv/ChangeTopology` | Replace this participant's topology without changing its size. |

All topics use reliable, volatile QoS: depth 1 locally and depth 10 on the fleet
topic. See [operation and interface details](docs/operation.md) for message fields,
service examples, and behaviour on data loss.
