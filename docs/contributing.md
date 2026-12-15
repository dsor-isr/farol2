# Contributing to FAROL 2

Keep changes scoped to the package or integration behavior they affect. Explain
new parameters, interface units, frame conventions and runtime limits alongside
the code. Test behavior at the owning package and relevant integration boundary.

## Git workflow

| Branch | Purpose |
| --- | --- |
| `main` | Code validated on real vehicles. |
| `dev` | Latest integrated development code. |
| `feature/*`, `fix/*`, `experiment/*` | Short-lived branches created from `dev`. |

Do not commit directly to `main`. Merge feature and fix branches into `dev`,
and merge `dev` into `main` only after field validation. Delete short-lived
branches after merging and tag important stable versions.

## Package documentation

Each package has one root README with Introduction, Functional description,
Configuration and ROS interfaces, in that order. Write concise consumer-focused
text: purpose, behavior, meaningful configuration and interfaces. Keep equations,
detailed tuning, extensive interface notes and implementation details in linked
Markdown under `docs/`. Preserve useful figures and repair their links.

Packages owning ROS parameters provide a complete commented
`config/<short_name>.yaml` reference, including optional/conditional groups. Mark
vehicle-specific model values and explain units, ranges, defaults and live versus
startup changes. Vehicle runtime values belong in `farol2_bringup`; document the
actual loading order and profile support. Libraries, CLI tools and Xacro packages
should explain their real configuration API rather than adding empty YAML files.

Do not duplicate YAML examples in package READMEs. Do not put standalone package
startup recipes in them or their supporting pages; whole-stack startup belongs
in [the system guide](system-bringup.md). Topic/service usage examples may help
explain an interface. Use plain language and avoid implementation trivia in the
main overview.

## Validation

Check Markdown links/images/anchors, README structure and parameter/template
coverage against source and launch wiring. Parse YAML with ROS tools, check
reference-template startup when practical, and verify documentation/configuration
installation. Run focused existing tests when behavior descriptions or integration
make them relevant. Documentation must distinguish current behavior from historical
plans; changing runtime behavior belongs in a separately explained code change.

The site reads repository/package Markdown through `docs/_tools/gen_docs.py`;
write ordinary relative source links. For local preview/build, install the pinned
[documentation dependencies](requirements.txt) into a Python environment, then
run `mkdocs serve` or `mkdocs build --strict`. Keep generated site files out of
the source tree. Historical refactor checklists remain supporting development
history, not consumer documentation.
