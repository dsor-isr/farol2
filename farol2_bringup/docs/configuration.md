# Bringup configuration and launch reference

See the [package README](../README.md) for the stack overview and the
[system guide](../../docs/system-bringup.md) for startup workflows.

## Vehicle identity

`vehicle_name` selects both `config/<vehicle_name>/` in this package and
`urdf/<vehicle_name>.xacro` in `farol2_description`. Supplied vehicle configurations
are `bluerov`, `delfim`, `magicelectric`, `mblack`, `mred`, and `myellow`.

Name plus ID forms the ROS namespace and TF frame prefix. For example,
`vehicle_name=myellow`, `vehicle_id=1` gives `/myellow1` and frames such as
`myellow1/base_link`. A CPF participant's numeric ID also indexes its adjacency
matrix; IDs must be unique within its fleet and fit the configured matrix.

When `vehicle_id` is empty, the sim/real wrappers query the selected ROS domain
for 0.25 wall seconds and choose the first unused nonnegative numeric suffix.
The pool covers namespaces from all vehicle names, not just the requested model.
Discovery errors fall back to `0`; concurrent launches do not reserve IDs. Use
explicit IDs for configured fleets. The three-Medusa launcher fixes IDs to
`mred0`, `myellow1`, and `mblack2`.

## Launch arguments by entry point

The meanings and common defaults are in the [README](../README.md#configuration).

| Launch file | Accepted arguments |
| --- | --- |
| `start_farol2.launch.py` | `vehicle_name`, `vehicle_id`, `config_to_use`, `use_sim_time`, `cpf`, `cpf_fleet` |
| `start_vehicle_sim.launch.py` | `vehicle_name`, `vehicle_id`, `config_to_use`, `cpf`, `cpf_fleet`, `ros_domain_id`, `world_config`, `clock_timeout` |
| `start_vehicle_real.launch.py` | `vehicle_name`, `vehicle_id`, `config_to_use`, `cpf`, `cpf_fleet` |
| `start_simple_world.launch.py` | `ros_domain_id`, `world_config` |
| `start_three_medusas_cpf.launch.py` | `config_to_use`, `cpf_fleet`, `ros_domain_id`, `world_config`, `clock_timeout`; CPF is always included. |

The core stack includes navigation, allocation, inner loops, waypoint, path
following, planning, and the description publisher. CPF has an explicit
top-level inclusion argument; there is no uniform enable switch for every
subsystem. Included package launchers can have additional arguments, but their
declarations, inheritance, and forwarding differ.

The core entry point has no clock-readiness check. Simulated vehicle startup
checks for one live, advancing clock; a retained sample or a paused clock is not
enough. The simulator performs its own readiness check as well. A world rejects
an already occupied clock domain, and its clock node also checks for duplicate
publishers after startup. These are clock checks, not a readiness barrier for
every navigation, controller, driver, or actuator process.

## Vehicle files and profile overrides

Node YAML keys must match the launched node names, not the package or executable
names. Wildcard namespace selectors allow the same vehicle settings to serve
several IDs. Later parameter sources override earlier matching values.

| File in `config/<vehicle>/default/` | Target node(s) | Current profile handling |
| --- | --- | --- |
| `nav.yaml` | `navigation_filter` | Default only. |
| `allocation.yaml` | `actuator_allocation` | Default only; the core stack does not forward `config_to_use` to allocation. |
| `inner_loop.yaml` | `inner_loop` | Default, then selected profile file. |
| `waypoint.yaml` | `waypoint` | Default only. |
| `path_following.yaml` | `path_following` | Default, then selected profile file. |
| `planning.yaml` | `paths`, `console_parser`, optionally `vertical_manager` | Default only; the vertical manager's package defaults are loaded first. |
| `sim.yaml` | `vehicle_sim` | Default, selected profile, shared world YAML, then `use_sim_time=true`. |
| `cpf.yaml` | `cpf` | Required default, optional selected profile, then launch-provided ID and clock choice. |

Inner-loop, path-following, and simulation launchers add the selected file path
without CPF's explicit existence check. Provide the intended files rather than
assuming one profile switch applies to the whole stack. With `default`, those
launchers load the same default file twice. No alternate profiles are currently
supplied in this repository.

Most package launchers pass identity/clock values before vehicle YAML, so a
matching YAML value can override them. CPF applies identity and clock after YAML;
simulation applies `use_sim_time=true` last. Avoid copying launch-supplied clock
and frame-prefix overrides into vehicle files unintentionally. The supplied
`planning.yaml` files also set the mission parser's own `vehicle_id` to `3`;
this overrides that node's parameter, not its ROS namespace or CPF identity.

CPF defaults exist for `mred`, `myellow`, and `mblack`. Other supplied vehicles
need a CPF configuration or `cpf=false`. Starting CPF's process does not start
cooperation: its Start service and path-following mission are separate operations.

## Shared world file

[config/simple_world.yaml](../config/simple_world.yaml) contains two node blocks:
the world clock and wildcard-matched vehicle simulators. A world currently has no
environment-server node. Each simulator reads its own copy of this file; keep
`world_config` consistent across all participants.

For `/world/sim_clock`:

| Parameter | Supplied value | Meaning |
| --- | --- | --- |
| `node_frequency` | `100` | Positive integer clock ticks per simulated second. Each tick advances time by roughly `1/frequency` seconds. |
| `speedup` | `1.0` | Positive, finite simulated seconds per wall second. The wall publication rate is frequency × speedup, subject to timer scheduling. |
| `use_sim_time` | false | The clock is driven by wall time; the world launcher forces false after YAML. |

For each `vehicle_sim`, parameters have the `environment.` prefix:

| Parameter suffix | Supplied value | Meaning |
| --- | --- | --- |
| `fluid_density` | `1028.0` | Positive fluid density, kg/m³. |
| `gravity` | `9.8` | Positive gravitational acceleration, m/s². |
| `origin.latitude`, `origin.longitude` | `38.690323`, `-9.211736` | Geographic origin in degrees; latitude −90 to 90, longitude −180 to 180. |
| `origin.altitude` | `0.0` | Geographic altitude in metres at local NED z=0. |
| `water_surface_z` | `0.0` | Surface coordinate in local NED metres, positive down. |
| `current.speed` | `0.0` | Nonnegative horizontal current speed, m/s. |
| `current.angle` | `0.0` | Degrees clockwise from north, toward the flow direction; 90° flows east. |

Vehicle initial positions are local NED coordinates relative to this origin.
Physics and sensor settings remain in each vehicle's `sim.yaml`. These file
settings are read at node startup; editing YAML does not update running nodes.

## Bag recording

`bag_record.launch.py` is a separate utility; the vehicle launchers do not include
it. It records **all visible topics in its ROS domain**, not only the named
vehicle's topics. It inherits the shell's `ROS_DOMAIN_ID`.

| Argument / environment | Default | Effect |
| --- | --- | --- |
| `vehicle_name`, `vehicle_id` | `vehicle`, `0` | Used only to form the default output prefix. |
| `prefix` | Name plus ID | Output directory basename; a timestamp is appended. |
| `compression` | false | True enables file-level zstd compression. |
| `ROSDATA_DIR` | Unset | Recorder working directory when set; otherwise the launch process's current directory. |
| `config_package_path_share`, `config_package_path_real` | Empty | Declared but unused; do not select configuration files. |

The recorder does not create `ROSDATA_DIR`; the chosen directory must exist.
