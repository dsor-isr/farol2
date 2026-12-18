# Extending path following

See the [consumer README](../README.md), [controllers](controllers.md) and
[interfaces](path_following.md) for current behavior. The original class/service
illustrations are retained below; some show older signatures and names.

## Controller contract

Each controller inherits `PathFollowing`, receives shared vehicle/path state and
implements `callPFController(dt)`, `publish_private`, `start`, `stop`, `reset` and
`setPFGains`. `stop()` reports completion; it does not cancel the ROS timer.
`resetVirtualTarget` is optional and its base implementation succeeds without
changing anything. Base `publish()` also publishes PFDebug.

![Controller class contract](img/path_following_class.png)

Controllers receive their required publishers and planning-mode client in their
constructor. This allows different outputs and progress modes without making every
controller publish every reference. Virtual-target controllers seed gamma;
closest-point controllers request planning mode through their client.

![Original Aguiar class example](img/aguiar_pf.png)

## Node integration

Add the algorithm source to CMake, create its construction method, register its
selection in `switchController`, and add a Trigger service plus launch remapping.
Declare/read all required gain settings and add them to the template. Publish
complete Vector3 references with NaN for unused axes, converting radians to the
inner-loop degree convention exactly once.

![Original selection services](img/path_services.png)

Selection while running is rejected. Reconstruction clears publishers and old
controller state; failure leaves no selected controller. UpdateGains must document
its exact positional vector and validation. Keep constructor and runtime setter
semantics consistent, including initialization of all gains.

![Original Breivik construction example](img/service_example.png)

The diagrams illustrate the original extension pattern; use current ROS 2 source
for signatures, publisher types and remappings. Test startup negotiation,
controller construction, reference units, reset behavior and end-of-path handoff.
