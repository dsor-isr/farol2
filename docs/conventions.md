# Conventions

Namespaces normally use vehicle name plus ID, such as `/myellow0/`. Navigation
uses NED and body forward/right/down axes. Distances are metres; ROS control
attitude/rate interfaces use degrees/degrees/s, while model/TF calculations
usually use radians. Each interface reference states its units and exceptions.
NaN marks unused motion-reference components; zero is an active setpoint.

`mission_status` coordinates idle (0), waypoint (4), path following (6) and actuator
[pre-checks](../farol2_allocation/README.md#pre-check) (9). A ground station uses 10 to send its own
inner-loop references: any other non-zero value runs the inner loop and allocation normally.
It is latched (transient local, depth 1): a vehicle starts idle, and a tool
that connects later receives the current value.
`pause_status` says who has the motors: while it is `true`, controllers hold their
integral and the mission goes on. Vehicles count as not paused until a driver
publishes it.
State publication does not universally imply fresh underlying measurements;
read the navigation and controller timeout rules. Path-following controller
compatibility and legacy limits are listed in its
[controller reference](../farol2_path_following/docs/controllers.md).

Vehicle settings and the order they load in are described in the
[bringup configuration](../farol2_bringup/docs/configuration.md).
