# Cooperative path following

`farol2_cpf` ports the Farol event-triggered CPF controller to ROS2. Vehicles
exchange progress directly over DDS; no Wi-Fi server/client or acoustic transport
is involved. Every vehicle keeps its own path follower and receives a correction
in **gamma/s**, not m/s. Paths must have corresponding parameterizations.

## First simulation: three Medusas

Build and source from your workspace root:

```bash
colcon build --symlink-install --packages-up-to farol2_cpf farol2_bringup farol2_path_following
source install/setup.bash
```

Start the world in one terminal:

```bash
ros2 launch farol2_bringup start_simple_world.launch.py ros_domain_id:=41
```

Join it with `mred0`, `myellow1`, and `mblack2` in another terminal:

```bash
ros2 launch farol2_bringup start_three_medusas_cpf.launch.py ros_domain_id:=41
```

Then load three parallel 100 m paths, spaced 10 m apart, and start PF and CPF:

```bash
ROS_DOMAIN_ID=41 ros2 run farol2_cpf three_medusas_demo
```

The demo requires `use_sim_time=true` on all three path followers. It uses their
navigation origin for UTM coordinates, selects a nominal speed of 0.7 m/s, and
leaves the missions running. The simulator defaults place the vehicles at the
same origin; they move onto their respective paths. For separated initial poses,
edit each vehicle's `initial_state.position` in its simulation configuration.

Observe cooperation:

```bash
ROS_DOMAIN_ID=41 ros2 topic echo /cpf/medusas/gamma
ROS_DOMAIN_ID=41 ros2 topic echo /mred0/path_following/vc
```

Stop a vehicle's PF with the following command; CPF also stops when PF exits:

```bash
ROS_DOMAIN_ID=41 ros2 service call /mred0/path_following/Stop std_srvs/srv/Trigger '{}'
```

Repeat for `myellow1` and `mblack2` to stop the full fleet. Stopping only CPF
returns that vehicle to ordinary PF at its nominal speed:

```bash
ROS_DOMAIN_ID=41 ros2 service call /mred0/cooperative/Stop std_srvs/srv/Trigger '{}'
```

## Launch and configuration

Individual bringup launches CPF by default through `start_vehicle_sim.launch.py`,
`start_vehicle_real.launch.py`, and `start_farol2.launch.py`. Pass `cpf:=false` to
omit the node, or `cpf_fleet:=<name>` to select a different fleet (default
`medusas`). Nodes start disabled; call each vehicle's
`cooperative/Start` service to enable coordination. Start is idempotent and waits
for fresh path data. CPF never starts PF itself. A non-PF `mission_status` stops
CPF, so enable CPF again when beginning the next mission.

The package launch accepts `vehicle_name`, `vehicle_id`, `config_to_use`,
`use_sim_time`, and `fleet_name`. Parameters load in this order:

1. Required `farol2_bringup/config/<vehicle>/default/cpf.yaml`.
2. Optional selected profile's `cpf.yaml` (when `config_to_use` differs from `default`).
3. Launch identity and clock (these take precedence).

Package `config/cpf.yaml` is a reference template only and is never loaded.
Launching CPF without the vehicle's default file produces an error showing the
missing path. The three Medusa vehicle files contain the full configuration.

`vehicle_id` is the single fleet identity and identifies a topology row/column.
The default 3x3 matrix uses IDs 0, 1, 2. Larger IDs require a correspondingly
larger matrix; there is no separate CPF ID. IDs must be unique within a fleet,
including across different vehicle names. All participants need DDS discovery
in the same ROS domain; separate `fleet_name` values isolate cooperative groups.

| Parameter | Default | Meaning |
| --- | --- | --- |
| `node_frequency` | 10.0 | Controller and event-check frequency, Hz |
| `adjacency_matrix` | Fully connected 3x3 | Row-major binary matrix, zero diagonal; A[i,j]=1 means i uses j |
| `gains.event_triggered.k_epsilon` | 0.01 | Maximum magnitude of gamma speed correction |
| `gains.event_triggered.c0` | 0.001 | Steady broadcast error threshold |
| `gains.event_triggered.c1` | 0.01 | Initial extra threshold |
| `gains.event_triggered.alpha` | 1.0 | Threshold decay rate |
| `local_timeout` | 1.0 | Local path-data expiry, ROS seconds |
| `peer_timeout` | 3.0 | Peer-data expiry, ROS seconds |
| `max_broadcast_interval` | 1.0 | Maximum silence with fresh local data, ROS seconds |

The peer timeout must exceed the maximum broadcast interval plus one timer
period. Configure gains for path parameter units: for a 100 m line, a correction
of 0.01 gamma/s corresponds to 1 m/s before PF saturation. These defaults are
simulation starting values, not gains validated on hardware.

## Mission workflow

1. Launch the simulator and vehicle stacks in the same ROS domain and CPF fleet.
   For Isaac Sim, use `start_farol2.launch.py use_sim_time:=true` for each vehicle;
   Isaac provides `/clock` and measurements. CPF nodes launch but remain disabled.
2. Stop any previous PF mission before loading new paths: PF stop resets its path.
3. Load corresponding paths for all vehicles, set nominal speeds, and initialize
   gamma if needed. Typical services are `SpawnLinePath`, `SetConstVdVehicle`, and
   `path_following/ResetVT`. CPF synchronizes gamma, so matching progress must have
   the same meaning on the paths.
4. Call each vehicle's `cooperative/Start` service to enable CPF. It waits for fresh
   path data and produces zero correction until usable neighbor data arrives.
5. Call each vehicle's `path_following/Start` service. PF starts progressing along
   the path; CPF exchanges gamma and adjusts the local speed correction.

Starting PF before CPF also works, but there is an interval of ordinary PF before
coordination is enabled. CPF uses whichever configured neighbors currently have
fresh data; it does not wait for all fleet members before operating.

`cooperative/Stop` leaves PF running at its nominal speed. `path_following/Stop`
also stops CPF through mission status; enable CPF again for the next mission.

## Interfaces and behavior

- `/<vehicle>/path_following/path_data`: local `farol2_planning/msg/PathData`.
- `/<vehicle>/path_following/vc`: `std_msgs/msg/Float32` correction.
- `/cpf/<fleet>/gamma`: `farol2_cpf/msg/CpfGamma`, reliable and volatile.
- `/<vehicle>/cooperative/{Start,Stop}`: `std_srvs/srv/Trigger`.
- `/<vehicle>/cooperative/ChangeTopology`: `farol2_cpf/srv/ChangeTopology`.

Each sample contains `vehicle_id`, `gamma`, nominal `vd`, and an `active` flag.
An inactive sample withdraws a stopped/stale participant immediately. Otherwise,
expired peers are excluded, with zero correction when no usable peers remain.
Prediction uses local receipt time, matching ROS1 behavior; sender stamps are
diagnostic and network delay is not compensated. All control timing follows the
node clock, including simulation pause; backward clock jumps reset predictors.

The control law retains the original neighbor-average error and tanh bound.
Broadcasts occur on first local data, threshold crossings, speed changes, and
the maximum interval. Speed changes use the last *broadcast* speed in the local
prediction. These additions support late joiners and recovery from lost data.

Change a topology at runtime with the service or the `adjacency_matrix` ROS
parameter; both validate and update the same state. Network size cannot change.
The four event-triggered gains are also writable at runtime, as described below.
Other controller parameters are startup-only.

```bash
ROS_DOMAIN_ID=41 ros2 service call /mred0/cooperative/ChangeTopology \
  farol2_cpf/srv/ChangeTopology \
  '{adjacency_matrix: [0, 1, 0, 1, 0, 1, 0, 1, 0]}'
```

Stop publishes a zero correction. PF also expires missing CPF corrections after
its `vc_timeout` (default 1.0 ROS seconds), rejects nonfinite corrections, and
clears the correction when PF stops. This handles CPF process failure too.

## Tuning gains during a mission

`gains.event_triggered.k_epsilon`, `c0`, `c1`, and `alpha` can change while CPF is
running or stopped. Each value must be a finite, nonnegative double; zero is
allowed. For example, change the synchronization gain of `myellow0`:

```bash
ros2 param set /myellow0/cooperative/cpf gains.event_triggered.k_epsilon 0.02
ros2 param get /myellow0/cooperative/cpf gains.event_triggered.k_epsilon
```

Use the simulator's ROS domain for these commands, just as for other ROS CLI
operations. To update several gains together, use the node's standard atomic
parameter service. Parameter type `3` means a double:

```bash
ros2 service call /myellow0/cooperative/cpf/set_parameters_atomically \
  rcl_interfaces/srv/SetParametersAtomically \
  '{parameters: [
    {name: gains.event_triggered.k_epsilon, value: {type: 3, double_value: 0.02}},
    {name: gains.event_triggered.c0, value: {type: 3, double_value: 0.001}},
    {name: gains.event_triggered.c1, value: {type: 3, double_value: 0.01}},
    {name: gains.event_triggered.alpha, value: {type: 3, double_value: 1.0}}
  ]}'
```

The whole atomic request is accepted or rejected before any controller changes,
including requests combining gains and topology. Accepted changes affect the
next control tick without restarting PF/CPF, clearing vehicle samples, or
resetting gamma, topology, or broadcast history. Threshold decay retains its
original first-broadcast time. Changing `k_epsilon` changes the correction bound
immediately; gain changes are not ramped.

Updates apply only to the addressed node. Repeat on other participants to tune
the fleet. YAML files supply startup values and are not rewritten; persist the
desired values in the vehicle/profile YAML for the next launch.

## Verification

```bash
colcon test --packages-select farol2_cpf farol2_path_following --ctest-args \
  -R 'test_cpf_control|test_test_cpf_launch.py|test_test_start_modes_launch.py'
colcon test-result --verbose
```

The algorithm tests cover the original control law, directed topologies,
prediction, event triggering, expiry, invalid data, live gain updates without
state resets, and three-vehicle convergence.
The DDS launch test exercises three identities, late joining, simulated-time
coordination, live single/atomic parameter updates, rejected mixed updates,
topology changes, stop/restart, local-data loss, and clock rewind.
The path-following launch test verifies correction application and expiry.

The controller is based on the original Farol implementation by Marcelo
Jacinto, Joao Quintas, Joao Cruz, and Hung Tuan (2021).
