# FAROL 2

FAROL 2 is the ROS 2 guidance, navigation and control stack for DSOR-ISR marine
vehicles. It supports underwater and surface vehicles, with shared controllers,
vehicle-specific configuration and a built-in motion/sensor simulator.

This repository targets ROS 2 Jazzy on Ubuntu 24.04. It succeeds the
[ROS 1 FAROL stack](https://github.com/dsor-isr/farol). Supplied configurations cover
`bluerov`, `delfim`, `magicelectric`, `mblack`, `mred` and `myellow`; supported
control axes and sensors differ by vehicle.

## How the stack fits together

```mermaid
flowchart LR
    IO["Sensors / vehicle simulator"] --> NAV[Navigation]
    NAV --> PF["Path following / waypoint"]
    PLAN["Planning: geometry + speed"] --> PF
    CPF["Cooperative progress"] --> PF
    PF --> IL["Inner-loop control"]
    V["Planning: vertical manager"] --> IL
    IL --> AL["Actuator allocation"]
    AL --> ACT["Actuators / vehicle simulator"]
    ACT --> IO
```

Navigation publishes body motion and position. Guidance generates velocity,
heading or body-rate references; the inner loop turns those into force/torque
requests. Allocation uses vehicle geometry and actuator models to generate RPM
and rudder commands. Description supplies the mount/frame tree, bringup connects
the stack, and CPF optionally synchronizes progress between vehicles.

## Build and run

Install the [ROS 2 Jazzy development environment](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html),
colcon and rosdep. GeographicLib and Xacro are also required; rosdep resolves the
package dependencies. With rosdep initialized and the required GitHub access:

```bash
mkdir -p ~/farol2_ws/src
cd ~/farol2_ws/src
git clone --recurse-submodules git@github.com:dsor-isr/farol2.git
cd ~/farol2_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro jazzy -r -y
colcon build --symlink-install
source install/setup.bash
```

Source the workspace in each terminal. Follow the [system bringup guide](docs/system-bringup.md)
for a simulated vehicle/fleet, external simulator or real-vehicle deployment.
Simulation uses one shared world clock per ROS domain. Real sensor/actuator
drivers are integrated separately; the current real launcher leaves driver
startup to the deployment.

The optional [farol CLI](farol2_cli/README.md) provides workspace, launch, bag and
other commands. Its [shell setup](farol2_cli/docs/shell-integration.md) replaces the
old repository-wide bashrc recipe.

## Packages

| Package | Responsibility |
| --- | --- |
| [farol2_allocation](farol2_allocation/README.md) | Body wrench to thruster RPM and optional rudder command. |
| [farol2_bringup](farol2_bringup/README.md) | Vehicle/fleet composition, namespaces, clocks and configuration loading. |
| [farol2_cli](farol2_cli/README.md) | The `farol` command and optional shell integration. |
| [farol2_cpf](farol2_cpf/README.md) | Event-triggered cooperative path-progress synchronization. |
| [farol2_description](farol2_description/README.md) | Vehicle Xacro models and sensor/actuator frames. |
| [farol2_inner_loop](farol2_inner_loop/README.md) | Scalar PID motion control, mode selection and direct-RPM mode. |
| [farol2_interfaces](farol2_interfaces/README.md) | Shared state, sensor, actuator and mission message types. |
| [farol2_nav](farol2_nav/README.md) | Measurement mapping, water-motion prediction and navigation filters. |
| [farol2_path_following](farol2_path_following/README.md) | Path convergence, controller selection and progress/reference generation. |
| [farol2_planning](farol2_planning/README.md) | Path geometry/speeds, mission parsing and held vertical targets. |
| [farol2_sim](farol2_sim/README.md) | Marine dynamics, actuators, sensors and shared simulation clock. |
| [farol2_utils](farol2_utils/README.md) | Shared C++ math, filters, validation, parameter and TF helpers. |
| [farol2_waypoint](farol2_waypoint/README.md) | Horizontal waypoint approaches and position/heading control. |

The vendored `3rd_party/nmea_msgs` submodule supplies upstream NMEA message types.
Its documentation and license remain upstream-owned.

## Configuration and conventions

Vehicle settings live in `farol2_bringup/config/<vehicle>/<profile>/`; package
`config/<short_name>.yaml` files are reference templates, not automatic runtime
defaults. Inner loop, path following, simulation and CPF load profile overrides;
nav, planning, allocation and waypoint currently load only `default`. Description
uses Xacro/launch settings; CLI and utilities have their own configuration APIs.
See [bringup configuration](farol2_bringup/docs/configuration.md).

Namespaces normally use vehicle name plus ID, such as `/myellow0/`. Navigation
uses NED and body forward/right/down axes. Distances are metres; ROS control
attitude/rate interfaces use degrees/degrees/s, while model/TF calculations
usually use radians. Each interface reference states its units and exceptions.
NaN marks unused motion-reference components; zero is an active setpoint.

`mission_status` coordinates idle (0), waypoint (4) and path following (6).
State publication does not universally imply fresh underlying measurements;
read the navigation and controller timeout rules. Path-following controller
compatibility and legacy limits are listed in its [controller reference](farol2_path_following/docs/controllers.md).

## Documentation and contributions

Start with a package README, then follow its links for theory, parameter meaning
and detailed interfaces. Keep whole-stack startup in the system guide.
[Contribution notes](docs/contributing.md) describe the Git workflow, documentation
layout and validation. The [documentation site](https://dsor-isr.github.io/farol2/)
publishes the Markdown maintained here.

FAROL 2 is available under the [MIT license](LICENSE).
