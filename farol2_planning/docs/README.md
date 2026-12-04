# paths package
This package implements the equations of paths parameterized by a path parameter (gamma). By default we provide several path sections, from arcs to bernoulli lemnicaste. It also provides a vertical manager for held depth, altitude and surface commands. A detailed explanation is offered here:

* [Implementation](implementation.md)

## Nodes
* [paths](paths.md)
* `console_parser`: parses mission strings and requests paths and path following.
  Runs under `/<vehicle>/planning`, with parameters in each vehicle's
  `planning.yaml`. Its existing `/<vehicle>/addons/` topics are preserved.
* [vertical_manager](vertical_manager.md)

## Messages
* [PathData.msg](PathData.md)

## Services
* [ResetPath.srv](ResetPath.md)
* [SetConstSpeed.srv](SetConstSpeed.md)
* [SetMode.srv](SetMode.md)
* [SpawnArc2D.srv](SpawnArc2D.md)
* [SpawnBernoulli.srv](SpawnBernoulli.md)
* [SpawnCircle2D.srv](SpawnCircle2D.md)
* [SpawnLine.srv](SpawnLine.md)

## Dependencies
* `farol2_inner_loop` for vertical mode selection and controller status.
