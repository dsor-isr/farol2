---
hide:
  - navigation
---

# FAROL 2

**FAROL 2** is the guidance, navigation and control (GNC) stack used by
[DSOR-ISR](https://dsor.isr.tecnico.ulisboa.pt/) — the Dynamical Systems and Ocean
Robotics group of the Institute for Systems and Robotics — on its marine vehicles.
It is built on **ROS 2 Jazzy** and is the successor of the ROS 1
[FAROL](https://github.com/dsor-isr/farol) stack.

<div class="grid cards" markdown>

-   :material-rocket-launch: **Get started**

    ---

    Install the dependencies, build the workspace and set up the shell helpers.

    [:octicons-arrow-right-24: Installation](installation.md)

-   :material-play-circle: **Run a system**

    ---

    Launch a simulated vehicle or fleet, connect a real vehicle and record data.

    [:octicons-arrow-right-24: System bringup](guides/system-bringup.md)

-   :material-sigma: **Understand the algorithms**

    ---

    PID design, cooperative path following, navigation filters and allocation.

    [:octicons-arrow-right-24: PID theory](packages/farol2_inner_loop/docs/pid-theory.md)

-   :material-console: **Use the CLI**

    ---

    The `farol` command-line tool for everyday operation.

    [:octicons-arrow-right-24: CLI reference](packages/farol2_cli/docs/commands.md)

</div>

## Supported vehicles

Vehicle models and configurations are provided for the Medusa AUVs (`mred`,
`myellow`, `mblack`), the BlueROV2 (`bluerov`), the DELFIM catamaran (`delfim`) and
MagicElectric (`magicelectric`). See
[vehicle frames](packages/farol2_description/docs/frames.md) and the
[bringup configuration](packages/farol2_bringup/docs/configuration.md).

## Stack overview

The stack is split into ROS 2 packages, each responsible for one part of the GNC
loop. The diagram shows the main flow of information between them.

```mermaid
flowchart LR
    S["Sensors / simulator<br/>(farol2_sim)"] --> N["Navigation<br/>farol2_nav"]
    N --> G
    P["Planning<br/>farol2_planning"] --> G
    subgraph G["Guidance"]
        direction TB
        PF["Path following<br/>farol2_path_following"]
        CPF["Cooperative PF<br/>farol2_cpf"]
        WP["Waypoint<br/>farol2_waypoint"]
        CPF -.-> PF
    end
    G --> IL["Inner loops<br/>farol2_inner_loop"]
    IL --> A["Allocation<br/>farol2_allocation"]
    A --> T["Thrusters / rudder"]
```

| Area | Packages |
| --- | --- |
| Guidance and control | [inner loops](packages/farol2_inner_loop/README.md) · [allocation](packages/farol2_allocation/README.md) · [path following](packages/farol2_path_following/docs/README.md) · [cooperative path following](packages/farol2_cpf/README.md) |
| Navigation | [navigation filter](packages/farol2_nav/README.md) |
| Planning and missions | [paths and vertical manager](packages/farol2_planning/docs/README.md) · [waypoint](packages/farol2_waypoint/docs/README.md) |
| Vehicles and simulation | [bringup](packages/farol2_bringup/README.md) · [description](packages/farol2_description/README.md) · [simulator](packages/farol2_sim/docs/README.md) |
| Infrastructure | [interfaces](packages/farol2_interfaces/README.md) · [utilities](packages/farol2_utils/docs/farol_utils.md) · [CLI](packages/farol2_cli/README.md) |

## Contributing to these docs

Every page except this one is the Markdown that lives next to the code: each
package's `README.md` and `docs/` folder, and the repository's top-level `docs/`.
Edit those files (or use the :material-file-edit-outline: button at the top of
any page) and the site updates when the change reaches `main`. Write ordinary
relative links; the site build converts them as needed.
