# Starting a FAROL2 system

These are whole-stack workflows. For package responsibilities and configuration
details, see [farol2_bringup](../farol2_bringup/README.md).

Build the workspace as described in the [main README](../README.md), then source
its `install/setup.bash` in every terminal. Commands below use ROS domain 41 and
explicit vehicle IDs. ROS CLI tools, drivers, and external simulators must use
the same domain as the stack they join.

## FAROL2 simulation

Start the shared world clock in one terminal:

```sh
ros2 launch farol2_bringup start_simple_world.launch.py ros_domain_id:=41
```

Once it is running, start a vehicle stack in another terminal:

```sh
ros2 launch farol2_bringup start_vehicle_sim.launch.py \
  vehicle_name:=magicelectric vehicle_id:=0 ros_domain_id:=41 cpf:=false
```

This starts the vehicle simulator, TF, navigation, controllers, allocation, and
planning. CPF is omitted because MagicElectric currently has no vehicle CPF YAML.
Startup requires one advancing `/clock` within `clock_timeout` wall seconds
(default 5). A paused or missing world clock prevents vehicle startup.

To join more vehicles, start additional vehicle stacks with distinct IDs in the
same domain. For an independent world, use a different `ros_domain_id` on both
its world launcher and every joining vehicle. Simulation launchers default to
domain 0 when the argument is omitted, even if the shell selects another domain.

Both launchers default to the shared
[simple_world.yaml](../farol2_bringup/config/simple_world.yaml). If using a custom
file, pass the same absolute `world_config` path to the world and its vehicles.
It supplies environmental settings as well as clock configuration.

### Three-Medusa fleet

Start the shared world clock above, then use the fleet launcher instead of the
single-vehicle command:

```sh
ros2 launch farol2_bringup start_three_medusas_cpf.launch.py ros_domain_id:=41
```

This joins the existing world with `mred0`, `myellow1`, and `mblack2`, simulation
time, and fleet name `medusas`. CPF is present but coordination remains disabled.
Continue with the [Medusa CPF example](../farol2_cpf/docs/simulation-example.md)
to load paths and start cooperation.

## External simulator

When an external simulator supplies `/clock` and vehicle measurements, use the
core stack without FAROL2's vehicle simulator:

```sh
ROS_DOMAIN_ID=41 ros2 launch farol2_bringup start_farol2.launch.py \
  vehicle_name:=myellow vehicle_id:=0 use_sim_time:=true cpf:=false
```

The external integration must publish measurements under `/myellow0/measurement/`
and consume the corresponding actuator commands. This entry point does not
check clock readiness; arrange that in the external system. See each package's
interfaces for message types and conventions.

For cooperation in this or another fleet, enable `cpf=true` and use the same
`cpf_fleet` value on every participant. Each vehicle needs a CPF configuration,
and its ID must fit the configured topology. Follow the
[CPF mission workflow](../farol2_cpf/docs/operation.md#starting-a-cooperative-mission)
after bringing up the stacks.

## Real vehicle

Start the deployment's sensor and actuator drivers separately, then start the
core stack using wall time:

```sh
ROS_DOMAIN_ID=41 ros2 launch farol2_bringup start_vehicle_real.launch.py \
  vehicle_name:=magicelectric vehicle_id:=0 cpf:=false
```

The supplied real-vehicle file is a deployment template. Its driver include is
commented out, so this command alone does not provide hardware measurements or
an actuator driver. It does not need a simulation world or `/clock`.

## Inspecting and recording a running system

Run inspection tools in the selected domain:

```sh
ROS_DOMAIN_ID=41 ros2 node list
ROS_DOMAIN_ID=41 ros2 topic echo /magicelectric0/nav/filter/state
```

To record a running system from an existing output directory:

```sh
ROSDATA_DIR=/absolute/path/to/recordings ROS_DOMAIN_ID=41 \
  ros2 launch farol2_bringup bag_record.launch.py \
  vehicle_name:=magicelectric vehicle_id:=0
```

Replace the output path with a directory that exists. Recording includes all
visible topics in domain 41; the vehicle name only changes the output prefix.
Pass `compression:=true` for file-level zstd compression.

Launching the stack does not load a path or start a mission. Mission setup and
controller commands belong to the planning, waypoint, path-following, and CPF
interfaces.
