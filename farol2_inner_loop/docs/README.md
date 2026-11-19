# farol2_inner_loop

Inner-loop control for surge, sway, heave, depth, altitude, yaw, pitch, roll and
angular rates. The package contains a ROS-independent PID library and reference
generator, the `inner_loop_node` ROS adapter, and a separate `open_loop` RPM node.

Controllers are owned by channel name. A channel descriptor binds each PID to
its navigation state, reference, optional measured rate and output axis.
Execution, debug publication and the tuning service share those descriptors.

Vehicle parameters live in
`farol2_bringup/config/<vehicle>/<configuration>/inner_loop.yaml`.
Only enabled controllers receive reference subscriptions and run. The launch
file loads vehicle defaults followed by the selected configuration overrides.

```sh
colcon build --packages-select farol2_inner_loop farol2_bringup
source install/setup.bash
ros2 launch farol2_inner_loop farol2_inner_loop.launch.py vehicle_name:=mblack vehicle_id:=0
```

For simulation, pass `use_sim_time:=true` and start the simulator and its clock,
navigation, vehicle description and allocation through the normal bringup.
The inner-loop launch alone does not start these dependencies.

See [controller configuration, mblack feedback fix, tests and remaining improvements](pid.md).
