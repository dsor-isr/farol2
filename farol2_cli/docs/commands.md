# FAROL command reference

See the [README](../README.md) for configuration and
[shell integration](shell-integration.md) for installation. Top-level and group
help are available without ROS setup:

```sh
farol help
farol bag help
farol drivers help
```

## Workspace and build commands

Workspace lookup prefers a valid `COLCON_ROOT`, even when the current directory
is elsewhere. Otherwise it walks upward to a directory with `src/` and package
manifests. Source-dependent helpers require this layout; installed-package lookup
instead uses the sourced ROS environment.

| Command | Behaviour |
| --- | --- |
| `farol ws root` | Print the selected workspace root. |
| `farol ws status` | Report whether `src`, `build`, `install`, and `log` exist. |
| `farol build` | Build the workspace with symlink installation and exported compile commands. |
| `farol build nav path_following` | Build selected packages, resolving each name as given or with `farol2_` prepended. Uses `--packages-select`, so dependencies are not automatically added. |
| `farol build this` | Select the current package under `src/farol2` or `src/farol2_drivers`; reject ignored packages. The CLI directory itself is not a ROS package. |
| `farol clean` | Remove the workspace's top-level `build`, `install`, and `log` directories after confirmation. `-y`/`--yes` skips the prompt. |
| `farol source` | Source `install/setup.bash` with the Bash wrapper; otherwise print the source command. |

`farol ws build` and `farol ws clean` are aliases for `build` and `clean`.
Build options are:

| Option | Meaning |
| --- | --- |
| `-j N`, `-jN`, `--cores N` | Positive parallel package-worker count, passed to colcon. |
| `-p`, `--packages` | Explicit package list; positional package names also work. |
| `--release` | Add `CMAKE_BUILD_TYPE=Release`. |
| `-- ...` | Pass the remaining arguments directly to colcon. |

The default worker count is `nproc - 2` above four CPUs, `nproc - 1` for two to
four CPUs, and one otherwise. These are colcon package workers, not a limit on
every compiler process.

```sh
farol build nav -j4 --release
farol build path_following -- --event-handlers console_direct+
```

## Navigation and package paths

| Command | Result |
| --- | --- |
| `farol cd` | FAROL2 source directory. |
| `farol cd root` | Workspace root. |
| `farol cd planning` | Package/folder lookup, also trying the `farol2_` prefix. |
| `farol pkg src farol2_nav` | Source directory found through colcon; requires the exact package name. |
| `farol pkg share farol2_nav` | Installed share directory found through `ros2 pkg prefix`. |
| `farol pkg cd-src farol2_nav` | Print a quoted `cd` command; does not execute it. |

The shell wrapper turns only `farol cd` into a directory change. Without it, use
the printed path explicitly, for example `cd "$(farol cd planning)"`.

## Driver profiles

Profiles are defined in [config/drivers.bash](../config/drivers.bash). The command
scans package manifests under `src/farol2_drivers`; the selection persists through
ignore files and `.farol_drivers_profile` in that repository.

| Command | Effect |
| --- | --- |
| `farol drivers profiles` | List `all` and the configured named profiles. |
| `farol drivers status` | Report root-ignore state, recorded profile, and package visibility. |
| `farol drivers disable` | Create a managed root `COLCON_IGNORE`, hiding the whole driver tree. |
| `farol drivers enable` | Remove only a managed root ignore; package-level selections remain. |
| `farol drivers set magicelectric` | Enable the named profile's packages and add managed ignores to other packages, preserving unmanaged ignores. |
| `farol drivers set all` | Remove every driver-tree `COLCON_IGNORE` outside `legacy/`, including unmanaged ones, and clear the recorded profile. |

`set all` preserves the legacy subtree. Named profiles do not remove unmanaged
ignore files, so an explicitly ignored package can remain hidden even when it
belongs to the selected profile. These commands do not rebuild or start drivers;
run a build separately if needed.

## Bags

`farol bag info`, `farol bag play`, and `farol bag topics` delegate to `ros2 bag`.
`topics` extracts a sorted list from `ros2 bag info`; `play` forwards arguments
after the bag path.

Cropping generates a conversion configuration and calls `ros2 bag convert`.
Offsets are seconds relative to the bag's start, with `t2 > t1`. Select explicit
topics, quoted shell-style patterns, or all topics:

```sh
farol bag info survey_bag
farol bag topics survey_bag
farol bag play survey_bag --rate 2
farol bag crop -a survey_bag 10 20
farol bag crop -o excerpt survey_bag 10 20 '/magicelectric0/measurement/*'
```

Crop options **must precede the input bag path**:

| Option | Meaning |
| --- | --- |
| `-a`, `--all` | Include all topics, services, and actions in the conversion configuration. |
| `-o`, `--output` | Output URI; defaults to `<input>_crop_<t1>_<t2>`. |
| `--storage` | Storage plugin ID, default `mcap`. The helper uses this ID for both input and output in the conversion command. |

For SQLite input, choose `--storage sqlite3`. The helper does not expose separate
input/output storage IDs. Topic and start-time discovery depend on the text
format returned by `ros2 bag info`.

## Serial bridge

```sh
farol bridge serial /dev/ttyACM0 --link /tmp/mcu --baud 115200
```

The device must exist and be accessible. The command runs `socat` in the
foreground, connecting it to a raw pseudo-terminal with echo disabled. Defaults
are `/tmp/mcu` for the PTY link and `115200` for baud rate. The positional form
`farol bridge serial <device> <link> <baud>` and alias `farol serial bridge` are
also accepted. The bridge itself is not a ROS node.

## Process cleanup

`farol kill ros` finds visible process command lines matching fixed ROS patterns,
prints the selected processes, then sends SIGINT, SIGTERM, and SIGKILL as needed,
with two-second waits before escalation. It asks for no confirmation and is not
restricted to the current workspace, ROS domain, or processes launched by FAROL.
Signalling still depends on the invoking user's permissions.

Command lines matching PlotJuggler, `rqt`, Foxglove bridge, or `bag_record` are
excluded. This does not protect every possible recording command. The helper also
attempts to stop the ROS 2 daemon.
