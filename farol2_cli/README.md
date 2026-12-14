# farol2_cli

## Introduction

`farol` provides shell commands for building and navigating a FAROL2 workspace,
selecting driver packages, and working with bags and serial devices.

## Functional description

Build and navigation commands accept short package names such as `nav` for
`farol2_nav`. Driver profiles select which driver packages are available to build;
selecting a profile does not build or start them.

Enable [shell integration](docs/shell-integration.md) to let `farol cd` change
directory and `farol source` load the workspace environment. Without it, they
print the corresponding path or command. Tab completion helps select commands
and package names; packages hidden by `COLCON_IGNORE` are omitted.

## Configuration

See [shell setup](docs/shell-integration.md) for installation and completion.

| Setting | Meaning |
| --- | --- |
| `COLCON_ROOT` | Preferred workspace root. Otherwise, the workspace is inferred from your current directory. |
| `PATH` | Include the checkout's `bin/` or the installation directory, normally `~/.local/bin`. |
| `FAROL_DISABLE_PROFILE` | Set to `1` before sourcing the Bash integration to skip `profile.d/*.bash`. Other values leave snippets enabled. |
| ROS environment | ROS commands use your sourced environment, including the selected ROS domain. |

Driver profiles currently include `magicelectric`, `bluerov`, and `all`. They
apply to `src/farol2_drivers`, independently of vehicle settings in
`farol2_bringup`. See [driver-profile details](docs/commands.md#driver-profiles).

## ROS interfaces

Use the following commands; the CLI exposes no direct topics or services.

| Command group | Purpose |
| --- | --- |
| `build`, `clean`, `source`, `ws` | Build, remove generated workspace directories, source setup, or inspect workspace paths. |
| `cd`, `pkg` | Find source/installed paths and navigate with shell integration. |
| `drivers` | List or change driver-package visibility to colcon. |
| `bag` | Inspect, play, list topics, or crop a ROS 2 bag. |
| `bridge serial` | Connect a serial device to a pseudo-terminal using `socat`. |
| `kill ros` | Stop processes matching the script's ROS command-line patterns. This is not scoped to a workspace or ROS domain. |

See the [command reference](docs/commands.md) for options, examples, and effects.
