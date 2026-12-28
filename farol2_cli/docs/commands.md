# FAROL command reference

See the [README](../README.md) for configuration and
[shell integration](shell-integration.md) for installation. Top-level and group
help are available without ROS setup:

```sh
farol help
farol bag help
farol drivers help
farol env help
farol up --help
```

## Workspace and build commands

Workspace lookup prefers a valid `COLCON_ROOT`, even when the current directory
is elsewhere; the shell integration sets it to the workspace chosen with
[`farol ws use`](#workspaces). Otherwise it walks upward to a directory with
`src/` and package manifests. Source-dependent helpers require this layout; installed-package lookup
instead uses the sourced ROS environment.

| Command | Behaviour |
| --- | --- |
| `farol build` | Build the workspace with symlink installation and exported compile commands, in the [`FAROL_ENV` environment](#container-environment). |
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

## Workspaces

`farol ws use` chooses the workspace every terminal works in, one at a time. It
needs the [shell integration](shell-integration.md).

| Command | Behaviour |
| --- | --- |
| `farol ws use NAME` | Choose `~/dsor/NAME` (`$FAROL_WS_HOME/NAME`); a path also works. Remembered in `~/.config/farol/workspace`. |
| `farol ws list` | List the workspaces in `~/dsor`; `*` marks the chosen one, `(not built)` those without `install/`. |
| `farol ws status` | Report the chosen workspace, the ROS domain, and whether `src`, `build`, `install`, and `log` exist. |
| `farol ws root` | Print the workspace root in use. |

Switching a terminal to a workspace:

- sets `COLCON_ROOT` and `colcon_cd`'s root;
- removes the previous workspace from the ROS search paths and sources the new
  `install/setup.bash`, unless it is not built yet or `FAROL_ENV=docker`;
- uses that workspace's own `farol` and completion. A workspace without a farol2
  checkout uses the one `install.sh` was run from.

Other open terminals switch at their next prompt. A running `farol up` session
keeps the previous workspace's build until restarted; `ws use` warns about it.

## Container environment

`FAROL_ENV` chooses where `farol build`, `farol env` and the vehicle stacks of
`farol up` run:

| `FAROL_ENV` | Runs |
| --- | --- |
| `native` (default) | On the host, with its ROS 2 installation. |
| `docker` | In a throwaway container from the `farol2-env:jazzy` image (`FAROL_ENV_IMAGE`). |

| Command | Behaviour |
| --- | --- |
| `farol env build [ARGS...]` | Build the image from [docker/Dockerfile](../../docker/Dockerfile); `ARGS` go to `docker build`. |
| `farol env shell` | Open a shell with the workspace sourced, in the current directory if it is inside the workspace. In a container the prompt starts with `(farol2-env)`. |
| `farol env run [--name NAME] -- COMMAND...` | Run `COMMAND` from the workspace root with the workspace sourced; `--name` names the container. |

The image holds ROS 2 and the dependencies declared in each `package.xml`, never
the source code: rebuild it only after a dependency changes. A container:

- runs as your user, with the workspace mounted at its own path, so `build/`,
  `install/`, and `log/` land in the workspace as with a native build;
- shares the host's network and IPC, so ROS traffic reaches the host and other
  containers;
- gets `ROS_DOMAIN_ID`, `ROS_AUTOMATIC_DISCOVERY_RANGE`, `RMW_IMPLEMENTATION` and
  `RCUTILS_COLORIZED_OUTPUT` from the host, and `ROSDATA_DIR` mounted at its own
  path, so bags recorded in it land on the host;
- keeps its home directory and the ccache compiler cache in `<workspace>/.farol/`;
- is removed when its command ends.

## Sessions

`farol up` starts a scenario as a tmux session: a window for the simulator
(`isaac` for Isaac Sim, `world` for the built-in simulator), one per vehicle, and
a `shell`. See [Running FAROL 2](../../docs/running.md#writing-a-scenario) for
scenario files.

```sh
farol up expo_3medusa --headless
farol status
farol restart myellow1
farol down
```

| Command | Behaviour |
| --- | --- |
| `farol up SCENARIO` | Start the session and open it. `SCENARIO` is a name from `farol2_bringup/scenarios/` in the workspace in use, or a `.yaml` path. |
| `farol up --real VEHICLE` | On a [real vehicle](#real-vehicles): start its drivers, its stack and a bag. |
| `farol status` | Show the session's ROS domain, and each window as `running`, or `exited` with its exit status. |
| `farol attach [WINDOW]` | Open the session, at `WINDOW` if given. Ctrl-b n / p switch windows; Ctrl-b d leaves it running. |
| `farol logs [WINDOW] [-f] [-n LINES]` | Show the last 200 (or `LINES`) lines of a window's output; `-f` follows it. Without `WINDOW`, list the logs. |
| `farol stop WINDOW...` | Ctrl-C the window's process. The window stays open with its last output. |
| `farol start WINDOW...` | Run a stopped window's command again. |
| `farol restart WINDOW...` | `stop`, then `start`. |
| `farol down` | Stop every window, vehicles before Isaac Sim, and end the session. |
| `farol polar [--port PORT]` | Start [Polar](https://github.com/dsor-isr/polar), the ground control station, and the rosbridge it reaches ROS through, in the foreground; Ctrl-C stops both. Polar serves on `--port` (1 to 65535, but not rosbridge's 9090), by default on `POLAR_PORT` from Polar's `gcs.local` or the environment, else 5180. rosbridge runs like the vehicles: in the `FAROL_ENV` environment and farol's ROS domain. Whichever of the two already runs is used instead. |

| `up` option | Meaning |
| --- | --- |
| `--sim isaac\|builtin` | Run in this simulator instead of the scenario's own. |
| `--polar` | Also run rosbridge (port 9090) and [Polar](https://github.com/dsor-isr/polar), in `rosbridge` and `polar` windows; a rosbridge or Polar that already runs is used instead. |
| `--headless` | No Isaac Sim window. |
| `--livestream` | Stream Isaac Sim instead of opening a window; see Farol-Isaac's [streaming guide](https://github.com/dsor-isr/Farol-Isaac/blob/main/docs/Usage/02-Headless-And-Streaming.md). |
| `--dev` | Run Farol-Isaac's checked-out `modules/` instead of those in its image. |
| `--name NAME` | Session name; default the scenario's name. |
| `--no-attach` | Start without opening the session. |
| `--force` | Start even if another simulation runs in the ROS domain. |

`--headless`, `--livestream` and `--dev` apply to Isaac Sim only.

- `up` needs a built workspace, and `FAROL_ISAAC_ROOT` for Isaac Sim; it never
  compiles. The built-in simulator and the vehicle stacks run in the `FAROL_ENV`
  environment. Everything runs in one ROS domain: `ROS_DOMAIN_ID`, or else the
  one farol picks for your user and machine (1 to 100; the shell integration
  sets the same in every terminal). Each vehicle starts once `/clock` runs.
- Before it starts anything, `up` listens on the domain for up to 2 s and refuses
  to start if nodes use `/clock` (another simulation) or already run in the
  scenario's vehicle namespaces. `--force` skips this check. In a container, each window's process
  is named `farol-<session>-<window>`.
- Polar is found in `FAROL_POLAR_ROOT`, by default `~/dsor/polar`. It runs in
  Docker on the host, on port 5180 or `POLAR_PORT` from its `gcs.local`, and
  reaches ROS through rosbridge on port 9090.
- `stop` sends Ctrl-C (and Ctrl-D, which closes a shell), waits
  `FAROL_STOP_TIMEOUT` seconds (default 15), then sends SIGTERM and SIGKILL.
- The other commands act on the only running session; with several, choose one
  with `--session NAME` or `FAROL_SESSION`.
- `<workspace>/.farol/sessions/<name>/` holds the `isaac.json` generated from the
  scenario and each window's log. Logs survive restarts and `down`; the next `up`
  moves them to `logs.prev/`. `logs --session NAME` reads an ended session's logs.

### Real vehicles

Run on the vehicle's own computer:

```sh
farol up --real magicelectric
```

The session `magicelectric0` has the windows `drivers`
(`<vehicle>_drivers.launch.py` from `farol2_drivers_bringup`), `stack`
(`start_farol2.launch.py`), `bags` (every topic, in `ROSDATA_DIR`, by default
`~/dsor/ROSData`) and `shell`. It keeps running when the SSH connection drops;
`farol attach` opens it again.

| Option | Meaning |
| --- | --- |
| `--id N` | Vehicle ID; default 0. |
| `--config NAME` | Folder in `farol2_bringup/config/<vehicle>/`; default `default`. |
| `--name`, `--no-attach`, `--force` | As above. |

- It needs the drivers built (`farol drivers set <vehicle>`, then `farol build`)
  and `FAROL_ENV=native`: a container has no access to the vehicle's devices.
- The vehicle and the ground station must use the same ROS domain, so `up --real`
  refuses the one farol picks per machine. Set one in `~/.bashrc` on the vehicle,
  above the `install.sh` lines. 101 never clashes with a simulation's.
- `down` stops the stack, waits 11 s (`FAROL_THROTTLE_SECONDS`) while the thruster
  driver brings the throttle to zero, then stops the drivers and last the bags.
  `stop drivers` and `restart drivers` wait the same way, and refuse while the
  stack runs. Ctrl-C in the `drivers` window has no such protection.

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
farol bag crop -o excerpt survey_bag 10 20 '/magicelectric0/sensor/*'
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
