# Vehicle frames and mounting geometry

See the [README](../README.md) for model selection and ROS interfaces.

## Coordinates and units

`base_link` is the vehicle body origin. FAROL2 uses a right-handed body frame:
X forward, Y starboard, Z down. The simulator's world coordinates are
North–East–Down; a model only defines the relative body/mounting frames, not the
vehicle's world position or attitude.

Each mounting joint's `origin.xyz` is the child origin expressed in parent axes,
in metres. `origin.rpy` gives roll, pitch, and yaw in radians relative to that
parent. Zero rotation aligns the axes. For example, the supplied vertical
thrusters use pitch −π/2, making their local positive X point along body positive
Z. Allocation and simulation both interpret positive thrust along local X.

A sensor frame must describe the axes and origin of the published measurement.
Drivers and external simulators should name that frame in `header.frame_id`.
Do not label unconverted FLU data as an FRD-aligned measurement; either convert
the data or provide the mounting transform for its actual axes, consistently with
the receiving package's conventions.

## Supplied models

Names below are link names before the vehicle prefix. The model files contain
the actual mounting positions and rotations.

| Model | Fixed thrusters | Sensor links | Movable joint |
| --- | --- | --- | --- |
| [bluerov](../urdf/bluerov.xacro) | 8: four horizontal and four vertical | `dvl_link`, `gnss_link`, `imu_link`, `depth_link`, `altimeter_link` | None |
| [delfim](../urdf/delfim.xacro) | 2: port and starboard | `gnss_link`, `imu_link`, `altimeter_link` | None |
| [magicelectric](../urdf/magicelectric.xacro) | 2: left/port and right/starboard | `gnss_link`, `imu_link`, `odometer_link` | `base_to_rudder_middle` |
| [mblack](../urdf/mblack.xacro) | 2: port and starboard | `gnss_link`, `imu_link`, `depth_link`, `altimeter_link` | None |
| [mred](../urdf/mred.xacro) | 4: two horizontal and two vertical | `gnss_link`, `imu_link`, `depth_link`, `altimeter_link` | None |
| [myellow](../urdf/myellow.xacro) | 6: four horizontal and two vertical | `dvl_link`, `gnss_link`, `imu_link`, `depth_link`, `altimeter_link` | None |

These models provide frames rather than hull meshes, collision shapes, or
inertial properties. A listed sensor frame does not start a sensor driver or
enable a simulated measurement. Those choices belong to the deployment and
vehicle configuration.

MagicElectric's odometer mount is currently an unsurveyed, body-aligned
placeholder at the body origin. Replace it with measured geometry when available.
Its single rudder joint represents the real vehicle's mechanically coupled pair
of rudders.

## Namespaces and joint states

Vehicle bringup names the description publisher
`/<vehicle_name><vehicle_id>/robot_state_publisher` and supplies
`frame_prefix=<vehicle_name><vehicle_id>/`. For `myellow0`, TF uses
`myellow0/base_link`, `myellow0/dvl_link`, and the corresponding thruster links.
The model's link names remain unprefixed in the description text.

For movable joints, publish `sensor_msgs/msg/JointState` on the vehicle's
`joint_states` topic. `name` contains the original joint name, not a prefixed
frame name; `position` is in radians. MagicElectric's simulator supplies
`base_to_rudder_middle`. Without joint-position updates, the description publisher
does not provide an updated rudder transform. Fixed mounts do not require these
messages.

`robot_description` is the expanded model, and `frame_prefix` determines its TF
frame names. Both are supplied by bringup alongside `use_sim_time`. The description
launcher's default `vehicle_name=vehicle` is a placeholder with no supplied model;
normal vehicle bringup selects an actual vehicle. No model-specific Xacro launch
arguments or profile-dependent mount overrides are currently passed.

## Agreement with vehicle configuration

Keep the following settings consistent when configuring a vehicle:

- `allocation.thrusters.base_frame` and `.frames` must identify links in the model.
  The frame-list order is the RPM command order; XML joint order does not select
  actuator channels. Match it to `vehicle.actuators.frames` in `sim.yaml` and the
  real driver's channel order. See [allocation](../../farol2_allocation/README.md).
- Sensor frame names in `sim.yaml` and incoming measurement headers must have
  fixed mounting transforms to the body. The simulator applies its vehicle prefix
  to configured local frame names. Navigation consumes the frame IDs supplied
  in messages; use the complete TF names there.
- Simulator rudder physics uses `vehicle.rudder.position_body` and
  `.orientation_body` from `sim.yaml`; it does not obtain those values from the
  moving TF joint. Its `vehicle.rudder.joint` must match the joint-state name.
  MagicElectric's zero-angle rudder TF has a π yaw offset, while its physics
  model uses body-aligned flow axes. Check the axis convention before copying
  orientations between these settings.
- Rudder limits belong to allocation and simulation configuration. The
  description's continuous joint does not impose the mechanical stops.
  Allocation angles use degrees; simulator model and joint-state angles use
  radians.

After changing mounts, rebuild and restart the relevant vehicle stack so every
consumer uses the updated geometry. Allocation waits for its thruster transforms;
the simulator waits for configured thruster and mounted-sensor transforms.
Navigation currently warns and uses an identity transform when a lookup is
missing; that fallback does not verify the real sensor mounting.
