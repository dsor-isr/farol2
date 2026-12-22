# farol2_interfaces

## Introduction

`farol2_interfaces` defines shared ROS messages and services for vehicle state,
sensor measurements, actuator commands and mission data. These types let
navigation, controllers, allocation, simulators and drivers exchange data using
the same units and conventions.

## Functional description

The main data flow is sensor measurements into navigation, vehicle state into
guidance and control, then actuator commands into the simulator or drivers.
`ThrusterRPM` and `ControlSurfaceAngle` serve both commands and measured feedback;
the topic identifies which meaning applies.

Body vectors use forward/right/down axes. Navigation velocities are expressed in
body axes; estimated current is expressed in north/east/down (NED). Angles and
body rates use degrees and degrees/s. Positions and distances use metres, except
latitude/longitude in degrees. Actuator arrays follow the configured actuator
order; they do not carry actuator names.

`NavigationState` combines fields with different frames and update histories.
Its timestamp does not guarantee that every field is a fresh measurement.
Consumers must check the fields they need: unavailable navigation values can be
NaN, while a newly constructed ROS message contains zero-valued numbers.

These are shared types. Interfaces specific to a subsystem stay with their owner:
PID tuning/status in [inner loop](../farol2_inner_loop/README.md), path services
and path data in [planning](../farol2_planning/), and cooperative progress in
[CPF](../farol2_cpf/README.md).

## Configuration

This package has no ROS parameters or configuration template. The packages
publishing or consuming these types configure topic names, frames, actuator order,
timing and measurement handling through their vehicle configuration in
`farol2_bringup`.

## ROS interfaces

This package defines types; it does not advertise topics or services itself.
All names below have the prefix `farol2_interfaces/msg/`, except the service.
Links lead to the exact field definitions.

| Type | Purpose |
| --- | --- |
| [NavigationState](msg/NavigationState.msg) | Vehicle position, motion, attitude, current and actuator feedback. |
| [Attitude](msg/Attitude.msg) | Roll, pitch and yaw in degrees. |
| [GCS](msg/GCS.msg) | Geographic latitude/longitude in degrees. |
| [UTM](msg/UTM.msg) | Northing/easting in metres, zone and hemisphere. |
| [LocalDatum](msg/LocalDatum.msg) | Altitude in metres and the name of its local datum. |
| [Depth](msg/Depth.msg) | Stamped depth and uncertainty at a sensor. |
| [Dvl](msg/Dvl.msg), [DvlBeam](msg/DvlBeam.msg) | Bottom-relative sensor velocity, covariance, beam ranges/velocities and validity. |
| [ThrusterRPM](msg/ThrusterRPM.msg) | Stamped RPM vector, used for commands and feedback. |
| [ControlSurfaceAngle](msg/ControlSurfaceAngle.msg) | Stamped surface-angle vector in degrees. |
| [Section](msg/Section.msg), [MultiSection](msg/MultiSection.msg) | Mission-parser section and full-mission reports. |
| [Formation](msg/Formation.msg) | Vehicle IDs, path-relative offsets and section progress/lengths. |
| [Thruster](msg/Thruster.msg) | Driver-oriented IDs and control values; no current in-repository publisher or subscriber. |
| [ManageProcess](srv/ManageProcess.srv) | `farol2_interfaces/srv/ManageProcess`: process action/name request and status/message response; no current in-repository server. |

The [message reference](docs/message-reference.md) explains fields, current topic
usage and limitations, including [DVL conventions](docs/message-reference.md#dvl-and-dvlbeam) for sensor origin,
covariance, beam signs and invalid samples. Navigation consumes the standard
`geometry_msgs/msg/Vector3Stamped` velocity topic, rather than `Dvl` directly.
