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

Every vehicle runs CPF, in no fleet until a mission assigns one with SetFleet:
the fleet's name, its members and their topology.
[Polar](https://github.com/dsor-isr/polar) does this with each fleet mission.
Members exchange progress on `/cpf/<fleet>/gamma` in the same ROS domain; the
topology selects which neighbors influence each vehicle. Progress updates are
sent when needed, with periodic refreshes between events.

CPF starts stopped. Its Start service enables cooperation once the vehicle is in
a fleet; local path data and at least one fresh neighbor are needed for a
correction. Missing local data or usable neighbors gives zero correction.
Stopping CPF leaves path following at nominal speed and the vehicle in its fleet.
Stopping path following also stops CPF; a new mission needs another CPF Start
call. The fleet cannot change while CPF runs. See
[mission operation](docs/operation.md) and
[theory and gain selection](docs/cpf-theory.md).

## Configuration

Use [config/cpf.yaml](config/cpf.yaml) to create the vehicle's
`farol2_bringup/config/<vehicle>/default/cpf.yaml`; every supplied vehicle has
one. Bringup requires that vehicle file, then applies an optional
selected-profile `cpf.yaml`. The package template is not loaded automatically.
The clock choice comes from bringup and takes precedence over YAML.

Bringup always starts CPF. Fleets and topologies are not configuration: SetFleet
sets them at runtime. See the [running guide](../docs/running.md) for whole-stack
setup and the [three-Medusa example](docs/simulation-example.md) for a mission.

| Parameter | Meaning / default |
| --- | --- |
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
nonnegative doubles and can change while running; other settings are
startup-only. See [runtime tuning](docs/operation.md#runtime-tuning) for commands
and persistence.

## ROS interfaces

`<vehicle>` is the name plus ID, such as `myellow0`; `<fleet>` is the fleet that
SetFleet assigned.

| Direction | Topic | Type | Meaning |
| --- | --- | --- | --- |
| Subscribe | `/<vehicle>/path_following/path_data` | `farol2_planning/msg/PathData` | Local progress and nominal gamma speed. |
| Publish/subscribe | `/cpf/<fleet>/gamma` | `farol2_cpf/msg/CpfGamma` | Fleet progress, nominal speed, and participation state. |
| Publish | `/<vehicle>/cpf/fleet` | `farol2_cpf/msg/CpfFleet` | The vehicle's fleet, members and topology; an empty fleet when in none. |
| Subscribe | `/<vehicle>/mission_status` | `std_msgs/msg/Int8` | Any value other than path-following code `6` stops CPF. |
| Publish | `/<vehicle>/path_following/vc` | `std_msgs/msg/Float32` | Gamma-speed correction each control tick, including zero when disabled or without usable data. |

| Service under `/<vehicle>/cpf/` | Type | Meaning |
| --- | --- | --- |
| `SetFleet` | `farol2_cpf/srv/SetFleet` | Join, change or leave a fleet: its name, members and topology. Refused while CPF runs, except a new topology for the same fleet and members. |
| `Start` | `std_srvs/srv/Trigger` | Enable cooperation; refused in no fleet. Success does not mean path following or all peers are ready. |
| `Stop` | `std_srvs/srv/Trigger` | Withdraw from cooperation and clear the correction; the vehicle stays in its fleet. |

All topics use reliable QoS. The fleet state is transient local (depth 1), so
late subscribers such as Polar get the current one; the others are volatile, with
depth 1 locally and depth 10 on the gamma topic. See
[operation and interface details](docs/operation.md) for message fields, service
examples, and behaviour on data loss.
