# Path-library implementation

See [paths](paths.md) for consumer behavior and [the README](../README.md) for
configuration. The original diagrams below illustrate the library design;
current signatures and ROS types are in source.

## Sections

Each `PathSection` supplies `eq_pd`, `eq_d_pd` and `eq_dd_pd`, plus bounds and
whether it may be composed. Tangent/curvature and iterative closest-point
calculation have shared defaults; sections can override them for closed forms.

![Section families](img/paths_diagram.png)
![Section contract](img/paths_section.png)
![Line specialization](img/line_section.png)

Lines/arcs compose; periodic circle/Bernoulli shapes stand alone. Polynomial5 and
Sinusoid2D are library classes without ROS spawn endpoints. New sections must
return mutually consistent derivatives and avoid singular tangents.

## Paths and speeds

`Path` owns section and speed objects. Section bounds are concatenated for
composable geometry, and global gamma is mapped into a local section parameter.
Geometry is appended before its speed profile. Constant rabbit speed uses gamma/s;
constant vehicle speed divides m/s by tangent norm. Default speed applies beyond
available speed-profile coverage.

![Path ownership](img/path.png)
![Original Path API](img/Path_code.png)

## ROS adapter

The path node evaluates geometry at each timer tick, either from received gamma
or closest-point search. A spawn service constructs a section and attempts to add
it; speed services similarly append profiles. Add a new service definition,
callback, launch mapping, documentation and tests when exposing a new shape.

![Original service layout](img/path_services.png)
![Original service example](img/service_example.png)

The [vertical manager](vertical_manager.md) and [mission parser](missions.md) are
separate nodes. They do not change the path-library API. Preserve their independent
clock and lifecycle semantics when integrating them.
