<div align="center">

<img src="docs/assets/farol-logo.svg" alt="FAROL lighthouse logo" width="140">

# FAROL 2

**Guidance, navigation and control for DSOR-ISR marine vehicles, on ROS 2.**

[![Documentation](https://img.shields.io/badge/docs-dsor--isr.github.io%2Ffarol2-3f51b5)](https://dsor-isr.github.io/farol2/)
[![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314e)](https://docs.ros.org/en/jazzy/)
[![Ubuntu 24.04](https://img.shields.io/badge/Ubuntu-24.04-e95420?logo=ubuntu&logoColor=white)](https://releases.ubuntu.com/24.04/)
[![License: MIT](https://img.shields.io/badge/license-MIT-green)](LICENSE)

**[Documentation](https://dsor-isr.github.io/farol2/)** ·
[Get started](https://dsor-isr.github.io/farol2/get-started/) ·
[Installation](docs/installation.md) ·
[Running](docs/running.md) ·
[Contributing](docs/contributing.md)

</div>

FAROL 2 navigates and controls the underwater and surface vehicles of
[DSOR-ISR](https://isr.tecnico.ulisboa.pt/projects_cat/dsor/), the Dynamical Systems and Ocean
Robotics group of the Institute for Systems and Robotics. One set of controllers
runs on every vehicle, each with its own configuration. It succeeds the ROS 1
[FAROL](https://github.com/dsor-isr/farol) stack.

## Highlights

- **Navigation**: filters that fuse sensor measurements and vehicle models into one navigation state.
- **Path following**: several controllers to converge to and progress along a path.
- **Cooperative path following**: vehicles on corresponding paths adjust their speeds to stay together.
- **Waypoints**: approaches for surge/heading vehicles and position-plus-heading control for fully actuated ones.
- **Control and allocation**: per-axis PID inner loops, and thruster RPM and rudder commands from vehicle geometry.
- **Simulation**: scenarios that run in the built-in simulator or Isaac Sim with one command; other simulators can provide the clock and sensors instead.
- **`farol` command**: build, navigate and operate the workspace from the shell.

**Vehicles:** the Medusa AUVs (`mred`, `myellow`, `mblack`), the BlueROV2 (`bluerov`),
the DELFIM catamaran (`delfim`) and MagicElectric (`magicelectric`).

## Quick start

New to FAROL 2? [Your first simulation](https://dsor-isr.github.io/farol2/get-started/) takes you from
nothing to three Medusas in Isaac Sim, steered from your browser, all in Docker.

Otherwise, choose how to run FAROL 2:

| | |
| --- | --- |
| **Native** | Ubuntu 24.04 with ROS 2 Jazzy: [install natively](docs/installation.md#native). |
| **Docker** | Any Linux, without installing ROS: [install with Docker](docs/installation.md#docker). |
| **Apptainer** | Shared machines without root access (planned): [Apptainer](docs/installation.md#apptainer). |

Then run a [scenario](docs/running.md#scenarios): one command starts the
simulator and every vehicle's stack, each in its own terminal window. The same
scenario runs in the built-in simulator or in Isaac Sim through
[Farol-Isaac](https://github.com/dsor-isr/Farol-Isaac):

```bash
farol up three_medusas_cpf   # three Medusas in the built-in simulator
farol up expo_3medusa        # three Medusas in Isaac Sim
```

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

[How the stack fits together](docs/architecture.md) shows how they connect.
The `3rd_party/nmea_msgs` submodule supplies the upstream NMEA message types.

## Documentation

The full documentation is at **[dsor-isr.github.io/farol2](https://dsor-isr.github.io/farol2/)**:
installation, running a system, the theory behind the algorithms, and each package's
configuration and ROS interfaces. It is built from the Markdown in this repository.

## Contributing

See the [contribution notes](docs/contributing.md) for the Git workflow,
documentation layout and validation.

## License

FAROL 2 is available under the [MIT license](LICENSE).
