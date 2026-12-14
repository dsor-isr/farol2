# farol2_bringup

## Introduction

`farol2_bringup` assembles the FAROL2 vehicle stack and holds its vehicle-specific
configurations. It assigns a common vehicle identity and clock choice to the
subsystems while each package keeps its own algorithms and ROS interfaces.

## Functional description

The core stack starts the robot description/TF publisher, navigation, allocation,
inner loops, waypoint control, path following, and planning. Planning includes the
path node, mission parser, and vertical manager. Cooperative path following (CPF)
is optional and starts with coordination disabled.

| Entry point | Role |
| --- | --- |
| `start_farol2.launch.py` | Core stack; expects measurements from drivers or an external simulator. |
| `start_vehicle_sim.launch.py` | Adds FAROL2's vehicle simulator to the core stack, using an existing clock. |
| `start_vehicle_real.launch.py` | Core stack with simulation time disabled. The driver include is currently commented out; drivers must run separately. |
| `start_simple_world.launch.py` | Starts one shared simulation clock, without vehicles. |
| `start_three_medusas_cpf.launch.py` | Adds `mred0`, `myellow1`, and `mblack2` to an existing world, with CPF enabled. |

Simulation separates the world clock from vehicle startup so several vehicles
can join the same timeline. Each simulated vehicle requires exactly one advancing
`/clock` publisher before its stack starts. Independent worlds use different ROS
domains. The world currently runs only the clock; each vehicle simulator reads
the shared environment file itself.

Vehicle namespaces concatenate name and ID, such as `/myellow1`. Simulated and
real vehicle entry points can discover an unused ID when none is supplied;
explicit IDs give repeatable fleet identities. Details are in
[configuration and launch reference](docs/configuration.md).

Whole-stack startup and recording instructions are in the repository's
[system bringup guide](../docs/system-bringup.md).

## Configuration

Bringup has no persistent node or ROS parameters of its own. Its settings are
launch arguments and parameter files for the nodes it starts; there is no
`bringup.yaml` template.

Vehicle settings live in [config/&lt;vehicle&gt;/&lt;profile&gt;/](config/), with a
YAML file per subsystem. Use each owning package's template to create those
files. Shared simulation clock and environment settings are in
[config/simple_world.yaml](config/simple_world.yaml).

| Argument | Meaning / default |
| --- | --- |
| `vehicle_name` | Configuration directory and Xacro model; default `magicelectric` for single-vehicle entry points. |
| `vehicle_id` | Numeric namespace suffix. Sim/real entry points discover an ID when empty; the core entry point defaults to `0`. |
| `config_to_use` | Vehicle profile folder; default `default`. Overrides currently apply only to inner loops, path following, simulation, and CPF. |
| `cpf` | Include CPF; default true. Requires a vehicle `cpf.yaml`, currently supplied only for the Medusas. |
| `cpf_fleet` | CPF communication group; default `medusas`. Does not select a ROS domain. |
| `use_sim_time` | Core-stack clock choice; default false. Sim/real wrappers select true/false respectively. |
| `ros_domain_id` | Simulation domain, integer 0–232; default `0`, overriding the shell's `ROS_DOMAIN_ID`. Real/core entry points inherit the shell domain. |
| `world_config` | Shared simulation YAML; defaults to `config/simple_world.yaml`. Use the same file for the world and joining vehicles. |
| `clock_timeout` | Maximum simulation startup wait for an advancing clock; default 5 wall seconds, finite and positive. |

Arguments belong to the relevant entry points, not every file in `launch/`.
See the [reference](docs/configuration.md) for their availability, override order,
world parameters, and recording settings. Navigation, allocation, waypoint, and
planning currently load only their vehicle defaults, regardless of profile.

## ROS interfaces

Bringup exposes no persistent topics, services, or actions itself. The launched
nodes exchange vehicle-scoped measurements, navigation states, guidance
references, and actuator commands through their package interfaces.

The world clock publishes `/clock` (`rosgraph_msgs/msg/Clock`, reliable,
transient-local, depth 1). TF uses `/tf` and `/tf_static`
(`tf2_msgs/msg/TFMessage`), with vehicle-prefixed frame names. CPF progress is
shared on `/cpf/<fleet>/gamma`; its start/stop services remain vehicle-scoped.
Temporary discovery nodes inspect the ROS graph and `/clock` during startup.
There is no bringup process-manager service.
