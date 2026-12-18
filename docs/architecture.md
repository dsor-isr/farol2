# How the stack fits together

```mermaid
flowchart LR
    S["Sensors / simulator<br/>farol2_sim"] --> N["Navigation<br/>farol2_nav"]
    N --> G
    P["Planning: paths and speeds<br/>farol2_planning"] --> G
    subgraph G["Guidance"]
        direction TB
        PF["Path following<br/>farol2_path_following"]
        CPF["Cooperative PF<br/>farol2_cpf"]
        WP["Waypoint<br/>farol2_waypoint"]
        CPF -.-> PF
    end
    G --> IL["Inner loops<br/>farol2_inner_loop"]
    V["Planning: vertical manager<br/>farol2_planning"] --> IL
    IL --> A["Allocation<br/>farol2_allocation"]
    A --> T["Thrusters / rudder / simulator"]
    T --> S
```

[Navigation](../farol2_nav/README.md) publishes body motion and position.
Guidance ([path following](../farol2_path_following/README.md) and
[waypoint](../farol2_waypoint/README.md)) generates velocity, heading or body-rate
references, and [CPF](../farol2_cpf/README.md) optionally synchronizes progress
between vehicles. The [inner loops](../farol2_inner_loop/README.md) turn
references into force/torque requests, and
[allocation](../farol2_allocation/README.md) turns those into RPM and rudder
commands using the vehicle's geometry and actuator models.
[Planning](../farol2_planning/README.md) supplies path geometry, speeds and held
vertical targets. [Description](../farol2_description/README.md) supplies the
mount/frame tree, and [bringup](../farol2_bringup/README.md) connects the stack.

Frames, units and namespaces are described in [conventions](conventions.md).
