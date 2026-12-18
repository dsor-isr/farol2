# farol2_sim

## Introduction

`farol2_sim` simulates marine vehicle motion, actuators and sensor measurements
for the FAROL2 stack. `vehicle_sim` consumes allocation commands and publishes
measurements for navigation, ground truth and vehicle pose. `sim_clock` provides
a shared simulation clock. The model has no collisions, terrain or visualization.

## Functional description

Each physics step applies thruster/rudder dynamics, sums their body wrench,
advances water-relative vehicle motion, then generates sensor samples. NED
current is added once in kinematics to obtain motion over ground. Body axes are
forward/right/down. The model supports six degrees of freedom or selected
water-relative body components; fewer actuators do not automatically constrain
vehicle motion.

Thrusters use signed polynomial curves or a propeller law, with RPM limits,
deadzone, delay and motor response. An optional rudder uses local flow to compute
lift and drag. Sensor models account for mounting offsets and rotations. All
sensors sample at the physics rate; independent rates and latency are not modeled.
The altimeter is a synthetic 2–4 m sine wave, not seabed clearance from a terrain
model. See [physical models and sensors](docs/model.md).

Physics waits until TF supplies every thruster and mounted sensor transform.
Geometry is then cached. Each timer callback advances a fixed `1/node_frequency`
step in ROS time. Shared clock speedup changes wall-clock pace; one clock publisher
serves a world/domain. Invalid physics stops simulation. Commands are retained
without a command-age watchdog; allocation is responsible for expiring requests.
See [integration and configuration](docs/configuration.md).

## Configuration

The complete commented [config/sim.yaml](config/sim.yaml) is a fictional vehicle
reference. Copy it into `farol2_bringup/config/<vehicle>/<profile>/sim.yaml` and
replace its model, geometry and sensor settings. The package template is not
loaded automatically. Loading order is vehicle default, selected profile, then
the launch arguments (world origin, current, start pose) and `use_sim_time=true`.

[worlds/](worlds/) holds the simulation worlds, one file each with the world
frame's geographic origin. They mirror Isaac Sim's worlds: `lisbon.expo` has the
origin of `dsor.worlds.lisbon.expo`.

| Group | Meaning |
| --- | --- |
| `node_frequency`, `initial_state.*` | Integer physics rate (1–1,000,000 Hz), initial NED position, body velocity, orientation and body rates. Initial angles/rates use radians. The launch arguments `initial_position` and `initial_yaw` (degrees) override the start pose. |
| `vehicle.mass`, inertia/added-mass/damping tensors | Physical mass, inertia and hydrodynamic resistance. Damping uses positive resistance coefficients. |
| `vehicle.active_dofs`, `vehicle.restoring.*` | Active body components and buoyancy/near-surface approximation. |
| `vehicle.actuators.*` | Ordered thruster TF frames, force law, RPM limits, deadzone, delay, pole and optional fixed RPM. |
| `vehicle.rudder.*` | Enable flag, explicit geometry, angle/rate command mode, limits and flow coefficients. |
| `sensor_list`, `sensor.*` | Enabled sensors, TF mounts, measurement choices and per-channel bias/noise. |
| `environment.*` | Density, gravity, origin, surface level and prescribed horizontal current. |
| Clock `node_frequency`, `speedup` | Clock ticks per simulated second and simulated/wall speed ratio; defaults 100 and 1. |

Settings are startup-only. The template and [configuration reference](docs/configuration.md)
explain units, matrix shapes, conditional parameters and model limits.
Whole-stack startup is centralized in the [running guide](../docs/running.md).

## ROS interfaces

Vehicle-relative names below have prefix `/<vehicle>/`.

| Direction | Name | Type / meaning |
| --- | --- | --- |
| Subscribe | `allocation/rpm_command` | `farol2_interfaces/msg/ThrusterRPM`: one finite RPM per configured thruster. |
| Subscribe | `allocation/control_surface_angle` | `farol2_interfaces/msg/ControlSurfaceAngle`: one rudder angle, degrees, in angle mode. |
| Subscribe | `sim/rudder_cmd` | `std_msgs/msg/Float32`: normalized signed rudder motion request in rate mode. |
| Publish | `sensor/gnss`, `/imu`, `/altimeter` | `sensor_msgs/msg/NavSatFix`, `Imu`, `Range`, when enabled. |
| Publish | `sensor/ned_utm`, `/velocity_over_ground`, `/velocity_through_water` | `geometry_msgs/msg/Vector3Stamped`: position encoding or mounted velocity. |
| Publish | `sensor/depth`, `/thruster_rpm`, `/control_surface_angle` | Shared FAROL2 measurement types; see [interface details](docs/configuration.md#interfaces-and-measurement-limits). |
| Publish | `sim/position`, `/body_velocity`, `/orientation`, `/orientation_rate`, `/body_acceleration`, `/angular_acceleration` | `geometry_msgs/msg/Vector3`: ground truth; angular pose/rate use degrees/degrees/s, angular acceleration rad/s². |
| Publish | `joint_states`, global `/tf` | `sensor_msgs/msg/JointState` rudder angle in radians; world-to-body transform. |
| Clock publish | Global `/clock` | `rosgraph_msgs/msg/Clock`: reliable transient-local depth 1. |

Vehicle data topics use reliable depth 1. Standard TF topics supply static mounts.
Ground-truth body velocity is through water; position is local NED metres. There
are no custom services. See [measurement conventions](docs/configuration.md#interfaces-and-measurement-limits).
