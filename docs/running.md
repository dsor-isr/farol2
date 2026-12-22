# Running FAROL 2

A **scenario** describes a simulation: a world and the vehicles in it.
`farol up` runs a scenario in the built-in simulator or in Isaac Sim, with one
FAROL 2 stack per vehicle. For another simulator or a real vehicle,
[launch the stack by hand](#without-a-scenario).

Each vehicle stack runs in a namespace made of its name and ID, such as
`/myellow0`. Everything that talks to it must use the same ROS domain
(`ROS_DOMAIN_ID`). So that people on one network do not see each other's
simulations, farol sets `ROS_DOMAIN_ID` in every terminal to a number from 1
to 100 picked from your user name and machine; `farol ws status` shows it. To
choose your own, set `ROS_DOMAIN_ID` in `~/.bashrc`, above the `install.sh`
lines. With [Docker](installation.md#docker), run `ros2` commands through
`farol env run --`, for example `farol env run -- ros2 node list`; `farol up`
does this by itself.

## Scenarios

```bash
farol up three_medusas_cpf            # three Medusas in the built-in simulator
farol up expo_3medusa                 # three Medusas in Isaac Sim
farol up expo_3medusa --sim builtin   # the same scenario in the built-in simulator
```

`farol up` first checks that no other simulation runs in your ROS domain (it
refuses to start if one does; `--force` starts anyway), then opens a tmux session
with a window for the simulator, one per vehicle and a shell. Each vehicle stack starts once
the simulator publishes `/clock`. Control the session with `farol status`,
`farol attach`, `farol logs`, `farol restart myellow0` and `farol down`; see the
[session commands](../farol2_cli/docs/commands.md#sessions).

`farol up` and `farol restart` never compile. After a code change:

```bash
farol build nav
farol restart myellow0
```

The scenarios in [farol2_bringup/scenarios](../farol2_bringup/scenarios/):

| Scenario | World | Simulator | Vehicles |
| --- | --- | --- | --- |
| `calm_myellow` | `sample.contained_calm` | Isaac Sim | `myellow0` |
| `calm_bluerov` | `sample.contained_calm` | Isaac Sim | `bluerov0` |
| `expo_3medusa` | `lisbon.expo` | Isaac Sim | `myellow0`, `myellow1`, `myellow2` |
| `three_medusas_cpf` | `lisbon.belem` | built-in | `mred0`, `myellow1`, `mblack2` in CPF fleet `medusas`; see the [CPF example](../farol2_cpf/docs/simulation-example.md) |

### Writing a scenario

`farol up` takes a scenario name or the path of any `.yaml` file:

```yaml
world: lisbon.expo                 # the same world in both simulators (see below)
simulator: isaac                   # isaac or builtin; farol up --sim overrides it
isaac:                             # optional, Isaac Sim only
  waves: false
builtin:                           # optional, built-in simulator only
  current: {speed: 0.2, angle: 90} # m/s, flowing toward degrees from north (default none)
  speedup: 1                       # simulated seconds per wall second (default 1)
vehicles:
  - name: myellow                  # a vehicle in farol2_bringup/config/
    id: 0                          # optional: its position in this list by default
    position: [0, 0, 0]            # start, NED metres from the world's zero (default 0)
    yaw: 90                        # degrees from north (default 0)
    config: default                # optional configuration profile
    cpf: medusas                   # optional CPF fleet; the profile needs a cpf.yaml
```

A world fixes where its zero is on Earth, and vehicle positions are relative to
it. A world that both simulators have uses the same origin in both:

| World | Built-in | Isaac Sim |
| --- | --- | --- |
| `lisbon.expo` | yes | yes |
| `lisbon.belem` | yes | no |
| `sample.contained_calm`, `sample.contained_wavy` | no | yes |

Built-in worlds are in [farol2_sim/worlds](../farol2_sim/worlds/); Isaac Sim's
are Farol-Isaac's `dsor.worlds.*` extensions.

## Choosing a simulator

The scenario's `simulator` is the default; `--sim builtin` or `--sim isaac`
overrides it.

| | Built-in | Isaac Sim |
| --- | --- | --- |
| Needs | Nothing beyond FAROL 2 | An NVIDIA RTX GPU and [Farol-Isaac](installation.md#isaac-sim) |
| Starts in | Seconds | About a minute |
| Simulates | Each vehicle's model and sensors from its `sim.yaml`, and a uniform current; no terrain, waves or collisions | 3D worlds with waves, buoyancy and collisions; water-aware sensors and an underwater camera |

Isaac Sim opens its window by default; `--headless` runs it without one and
`--livestream` streams it instead (see the
[`farol up` options](../farol2_cli/docs/commands.md#sessions)).

## Without a scenario

### Built-in simulator

Start the world, then each vehicle in its own terminal:

```sh
ros2 launch farol2_bringup start_world.launch.py world:=lisbon.belem ros_domain_id:=41
```

```sh
ros2 launch farol2_bringup start_vehicle_sim.launch.py world:=lisbon.belem \
  vehicle_name:=magicelectric vehicle_id:=0 ros_domain_id:=41 cpf:=false
```

A vehicle starts only if `/clock` advances within `clock_timeout` (default 5 s).
Add vehicles with distinct IDs in the same domain and world. These launchers use
`ros_domain_id` (default 0), not your shell's domain: give a separate world a
different `ros_domain_id` on the world and its vehicles.

### Another simulator

When another simulator provides `/clock` and the measurements, start the stack
without FAROL 2's vehicle simulator:

```sh
ROS_DOMAIN_ID=41 ros2 launch farol2_bringup start_farol2.launch.py \
  vehicle_name:=myellow vehicle_id:=0 use_sim_time:=true cpf:=false
```

The simulator publishes measurements under `/myellow0/sensor/` and consumes the
actuator commands. This launcher does not wait for `/clock`. For cooperation, set
`cpf:=true` and the same `cpf_fleet` on every vehicle (each needs a CPF
configuration), then follow the
[CPF mission workflow](../farol2_cpf/docs/operation.md#starting-a-cooperative-mission).

### Real vehicle

Start the sensor and actuator drivers separately, then the stack, on wall time:

```sh
ROS_DOMAIN_ID=41 ros2 launch farol2_bringup start_vehicle_real.launch.py \
  vehicle_name:=magicelectric vehicle_id:=0 cpf:=false
```

This launcher is a deployment template: its driver include is commented out.

## Inspecting and recording

```sh
ROS_DOMAIN_ID=41 ros2 topic echo /magicelectric0/nav/filter/state
```

To record every topic in the domain into a new folder in `ROSDATA_DIR` (set in
`~/.bashrc`, see [Installation](installation.md)); add `compression:=true` for zstd):

```sh
ROS_DOMAIN_ID=41 ros2 launch farol2_bringup bag_record.launch.py vehicle_name:=magicelectric vehicle_id:=0
```

Starting a stack does not load a path or start a mission: that is done through
the planning, waypoint, path-following and CPF interfaces.
