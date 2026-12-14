# Three-Medusa cooperative simulation

This example uses Farol2's [vehicle simulator](../../farol2_sim/docs/README.md)
with `mred0`, `myellow1` and `mblack2`. It loads corresponding parallel
paths and starts each vehicle's PF and CPF controllers. For package behavior,
configuration and interfaces, see the [CPF README](../README.md).

## Prepare the system

Build and source the workspace, then start the shared world and three-Medusa
fleet as described in the [system guide](../../docs/system-bringup.md#three-medusa-fleet).
Use ROS domain 41 and the default fleet name `medusas`. The vehicle stacks should
be running with simulation time and CPF present but coordination disabled.

## Load and start the mission

From another terminal with the workspace sourced:

```sh
ROS_DOMAIN_ID=41 ros2 run farol2_cpf three_medusas_demo
```

The demo requires `use_sim_time=true` on all three path followers. It waits for
navigation, stops any previous PF/CPF mission, then loads parallel 100 m paths
with 10 m lateral spacing relative to the first vehicle's navigation origin.
It sets nominal speed to 0.7 m/s, initializes gamma to zero, enables CPF on all
participants, and starts their path followers. It exits after those requests;
the vehicle nodes keep running the mission.

The default simulation configurations place the vehicles at the same origin;
they move onto their respective paths. To start them at different positions,
set `initial_state.position` in each vehicle's simulation configuration.

## Observe and stop

Inspect peer progress and the local correction in separate terminals:

```sh
ROS_DOMAIN_ID=41 ros2 topic echo /cpf/medusas/gamma
ROS_DOMAIN_ID=41 ros2 topic echo /mred0/path_following/vc
```

Gamma samples identify their senders through `vehicle_id`; the local correction
can be positive or negative. It is zero without fresh local data or usable
neighbors. See [gain selection](cpf-theory.md#gain-selection) when changing path
length, speed or controller gains.

To stop the fleet's PF missions, which also stops CPF:

```sh
for vehicle in mred0 myellow1 mblack2; do
  ROS_DOMAIN_ID=41 ros2 service call "/${vehicle}/path_following/Stop" std_srvs/srv/Trigger '{}'
done
```

To disable only cooperation on one vehicle and keep its PF running:

```sh
ROS_DOMAIN_ID=41 ros2 service call /mred0/cooperative/Stop std_srvs/srv/Trigger '{}'
```

## Other vehicle sets and simulators

The fleet launcher and demo script use the fixed names `mred0`, `myellow1`, and
`mblack2`. For other fleets, use the [external-simulator or vehicle-stack workflow](../../docs/system-bringup.md)
with CPF enabled and matching fleet names. For example, three Yellow vehicles
can use IDs 0, 1, and 2 with corresponding paths. Load the mission through the
planning/PF interfaces and follow the
[cooperative mission workflow](operation.md#starting-a-cooperative-mission).
