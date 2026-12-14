# farol2_description

## Introduction

`farol2_description` defines where sensors, thrusters, and rudders are mounted on
each vehicle. It provides the coordinate frames used by navigation, allocation,
and simulation to interpret measurements and actuator geometry.

## Functional description

Models are supplied for `bluerov`, `delfim`, `magicelectric`, `mblack`, `mred`, and
`myellow`. Each describes mounts relative to `base_link`, using body axes
**forward, starboard, down**. Positions are in metres and mounting rotations in
radians. A thruster's local positive X axis is its positive thrust direction.

Vehicle bringup publishes these mounts as TF transforms. Fixed mounts remain
constant; MagicElectric's rudder transform follows its reported joint position.

Navigation uses sensor mounts to account for orientation and position offsets.
Allocation uses thruster directions and moment arms to distribute forces.
Simulation uses the same fixed mounts for thrusters and sensors. See the
[frame reference](docs/frames.md) for model coverage and configuration agreements.

## Configuration

Select the model through vehicle bringup; see the
[system guide](../docs/system-bringup.md) for startup. Mounting geometry lives in
[urdf/&lt;vehicle&gt;.xacro](urdf/). Algorithm settings, actuator limits, and physical
simulation parameters remain in the vehicle's `farol2_bringup` configuration.

| Setting | Meaning |
| --- | --- |
| `vehicle_name` | Selects the model file with the same name; supplied by vehicle bringup. |
| `vehicle_id` | Namespace suffix; default `0`. Name plus ID also prefixes TF frames, such as `myellow0/base_link`. |
| `use_sim_time` | Use the shared simulation clock; default false. Vehicle bringup selects the appropriate clock. |

To change a mounting pose, update the vehicle's model. `config_to_use` does not
select different geometry. Match configured thruster/sensor frame names to the
model and keep thruster ordering consistent between allocation and simulation.
After geometry changes, rebuild the workspace and restart the vehicle stack.
There is no separate description YAML; the model defines the mounts.

## ROS interfaces

`<vehicle>` is the name plus ID. These interfaces are provided by the vehicle's
`robot_state_publisher`:

| Direction | Topic | Type | Meaning |
| --- | --- | --- | --- |
| Publish | `/tf_static` | `tf2_msgs/msg/TFMessage` | Fixed mounting transforms. |
| Publish | `/tf` | `tf2_msgs/msg/TFMessage` | Movable-joint transforms after joint-state updates. |
| Subscribe | `/<vehicle>/joint_states` | `sensor_msgs/msg/JointState` | Movable joint positions in radians. MagicElectric uses `base_to_rudder_middle`. |
| Publish | `/<vehicle>/robot_description` | `std_msgs/msg/String` | Expanded vehicle model. |

The model is also available as the `robot_description` parameter on
`/<vehicle>/robot_state_publisher`. Use prefixed TF frame names in measurement
headers; joint-state names retain the unprefixed joint names from the model.
