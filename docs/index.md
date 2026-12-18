---
hide:
  - navigation
---

# FAROL 2

**FAROL 2** is the guidance, navigation and control (GNC) stack used by
[DSOR-ISR](https://isr.tecnico.ulisboa.pt/projects_cat/dsor/) — the Dynamical Systems and Ocean
Robotics group of the Institute for Systems and Robotics — on its marine vehicles.
It is built on **ROS 2 Jazzy** and is the successor of the ROS 1
[FAROL](https://github.com/dsor-isr/farol) stack.

<div class="grid cards" markdown>

-   :material-rocket-launch: **Get started**

    ---

    From nothing to three Medusas in Isaac Sim, steered from Polar, in Docker.

    [:octicons-arrow-right-24: Your first simulation](get-started.md)

-   :material-download: **Install**

    ---

    Install natively or with Docker, and build the workspace.

    [:octicons-arrow-right-24: Installation](installation.md)

-   :material-play-circle: **Run a system**

    ---

    Run scenarios in the built-in simulator or Isaac Sim, a real vehicle, and record data.

    [:octicons-arrow-right-24: Running FAROL 2](running.md)

-   :material-sigma: **Understand the algorithms**

    ---

    PID design, cooperative path following, navigation filters and allocation.

    [:octicons-arrow-right-24: PID theory](../farol2_inner_loop/docs/pid-theory.md)

-   :material-console: **Use the CLI**

    ---

    The `farol` command-line tool for everyday operation.

    [:octicons-arrow-right-24: CLI reference](../farol2_cli/docs/commands.md)

</div>

## Supported vehicles

Vehicle models and configurations are provided for the Medusa AUVs (`mred`,
`myellow`, `mblack`), the BlueROV2 (`bluerov`), the DELFIM catamaran (`delfim`) and
MagicElectric (`magicelectric`). See
[vehicle frames](../farol2_description/docs/frames.md) and the
[bringup configuration](../farol2_bringup/docs/configuration.md).

## Stack overview

The stack is split into ROS 2 packages, each responsible for one part of the GNC
loop; [how the stack fits together](architecture.md) shows how they connect.

| Area | Packages |
| --- | --- |
| Guidance and control | [inner loops](../farol2_inner_loop/) · [allocation](../farol2_allocation/) · [path following](../farol2_path_following/) · [cooperative path following](../farol2_cpf/) |
| Navigation | [navigation filter](../farol2_nav/) |
| Planning and missions | [paths and vertical manager](../farol2_planning/) · [waypoint](../farol2_waypoint/) |
| Vehicles and simulation | [bringup](../farol2_bringup/) · [description](../farol2_description/) · [simulator](../farol2_sim/) |
| Infrastructure | [interfaces](../farol2_interfaces/) · [utilities](../farol2_utils/docs/farol_utils.md) · [CLI](../farol2_cli/) |

## Contributing to these docs

Every page except this one is the Markdown that lives next to the code: each
package's `README.md` and `docs/` folder, and the repository's top-level `docs/`.
Edit those files (or use the :material-file-edit-outline: button at the top of
any page) and the site updates when the change reaches `dev`. Write ordinary
relative links; the site build converts them as needed.
