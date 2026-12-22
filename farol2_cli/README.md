# farol2_cli

## Introduction

`farol` provides shell commands for building and navigating a FAROL2 workspace,
switching between workspaces, running natively or in a container, starting Isaac
Sim scenarios, selecting driver packages, and working with bags and serial devices.

## Functional description

Build and navigation commands accept short package names such as `nav` for
`farol2_nav`. Driver profiles select which driver packages are available to build;
selecting a profile does not build or start them.

`farol ws use` chooses the workspace every terminal works in. `FAROL_ENV` chooses
where commands run: on the host or in a container. `farol up` starts a scenario
as a tmux session, one window per process.

Enable [shell integration](docs/shell-integration.md) to let `farol cd` change
directory and `farol source` load the workspace environment. Without it, they
print the corresponding path or command. Tab completion helps select commands
and package names; packages hidden by `COLCON_IGNORE` are omitted.

## Configuration

See [shell setup](docs/shell-integration.md) for installation and completion.

| Setting | Meaning |
| --- | --- |
| `COLCON_ROOT` | Preferred workspace root; the shell integration sets it to the workspace chosen with `farol ws use`. Otherwise, the workspace is inferred from your current directory. |
| `FAROL_WS_HOME` | Where `farol ws use NAME` and `farol ws list` look for workspaces; default `~/dsor`. |
| `FAROL_ENV` | Where commands run: `native` (default) or `docker`. |
| `FAROL_ENV_IMAGE` | Container image for `FAROL_ENV=docker`; default `farol2-env:jazzy`. |
| `FAROL_ISAAC_ROOT` | The Farol-Isaac checkout, needed by `farol up`. |
| `FAROL_POLAR_ROOT` | The Polar checkout, for `farol polar` and `farol up --polar`; default `~/dsor/polar`. |
| `FAROL_SESSION` | The session that `status`, `restart` and the other session commands act on when several run. |
| `FAROL_STOP_TIMEOUT` | Seconds `farol stop` waits after Ctrl-C before SIGTERM; default 15. |
| `ROS_DOMAIN_ID` | The ROS domain of everything farol runs. When unset, farol picks one from 1 to 100 for your user and machine, and the shell integration sets it in every terminal. |
| `ROSDATA_DIR` | Where `bag_record.launch.py` saves bags; mounted into containers at the same path. |
| `PATH` | Include `~/.local/bin`, where `install.sh` puts `farol`. |
| `FAROL_DISABLE_PROFILE` | Set to `1` before sourcing the Bash integration to skip `profile.d/*.bash`. Other values leave snippets enabled. |
| ROS environment | ROS commands use your sourced environment, including the selected ROS domain. In a container, `ROS_DOMAIN_ID`, `ROS_AUTOMATIC_DISCOVERY_RANGE`, `RMW_IMPLEMENTATION` and `RCUTILS_COLORIZED_OUTPUT` are passed in. |

Driver profiles currently include `magicelectric`, `bluerov`, and `all`. They
apply to `src/farol2_drivers`, independently of vehicle settings in
`farol2_bringup`. See [driver-profile details](docs/commands.md#driver-profiles).

## ROS interfaces

Use the following commands; the CLI exposes no direct topics or services.

| Command group | Purpose |
| --- | --- |
| `build`, `clean`, `source` | Build, remove generated workspace directories, or source setup. |
| `ws` | Choose the workspace every terminal uses, list workspaces, or inspect workspace paths. |
| `env` | Build the container image, or open a shell or run a command in the `FAROL_ENV` environment. |
| `up`, `status`, `attach`, `logs`, `stop`, `start`, `restart`, `down` | Start a scenario (Isaac Sim and each vehicle's stack) and control its windows. |
| `polar` | Start Polar, the ground control station, and its rosbridge. |
| `cd`, `pkg` | Find source/installed paths and navigate with shell integration. |
| `drivers` | List or change driver-package visibility to colcon. |
| `bag` | Inspect, play, list topics, or crop a ROS 2 bag. |
| `bridge serial` | Connect a serial device to a pseudo-terminal using `socat`. |
| `kill ros` | Stop processes matching the script's ROS command-line patterns. This is not scoped to a workspace or ROS domain. |

See the [command reference](docs/commands.md) for options, examples, and effects.
