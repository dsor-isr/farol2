# Installation and shell integration

The CLI runs from its checkout; it does not need colcon installation. Runtime
dependencies depend on the selected command: workspace operations need colcon
(or Docker with `FAROL_ENV=docker`), ROS commands need a sourced ROS environment,
`farol up` needs tmux, and serial bridging needs `socat`.

## Installation

From the `farol2_cli` directory:

```sh
./install.sh
```

The installer puts these in place:

| Installed path | What it is |
| --- | --- |
| `~/.local/bin/farol` | Copy of `shell/farol-launcher`: runs the `farol` of the workspace chosen with `farol ws use`. |
| `~/.local/share/farol/farol.bash` | Copy of `shell/farol.bash`, the shell integration. |
| `~/.local/share/farol/default-cli` | Path of this checkout's `bin/farol`, used when the chosen workspace has no farol2 checkout. |
| `~/.local/share/bash-completion/completions/farol` | Link to `completion/farol.bash`. |

The first two are copies so that they serve every workspace; run `install.sh`
again, from any checkout, to update them. By default the installer adds
`~/.local/bin` to `PATH` and sources the integration from `~/.bashrc`, avoiding
duplicate identical lines. `--no-modify-shell-rc` skips `~/.bashrc`;
`--modify-shell-rc` explicitly requests the default behaviour.

## Bash setup

The integration starts each terminal on the workspace chosen with
[`farol ws use`](commands.md#workspaces), loads that workspace's completion, and
follows a workspace chosen in another terminal at the next prompt. It sets
`ROS_DOMAIN_ID`, when not already set, to the domain farol picks for your user and
machine, so the terminal sees what farol starts. Its `farol`
shell function handles `ws use`, `cd`, and `source` in the current shell and
passes other commands to the workspace's `farol`. Sourcing the repository file
directly also loads `profile.d/*.bash` snippets:

```sh
export PATH="/absolute/path/to/farol2/farol2_cli/bin:$PATH"
source /absolute/path/to/farol2/farol2_cli/shell/farol.bash
```

Replace the checkout path with the actual location. This setup also works without
running the installer. To skip profile snippets, set `FAROL_DISABLE_PROFILE=1`
before sourcing. The supplied Git-branch snippet changes the prompt and invokes
Git when the prompt is drawn. See [profile snippets](../profile.d/README.md).

Completion lists commands statically and discovers the rest: package directories
for `cd` and build targets (respecting `COLCON_IGNORE` and stripping a leading
`farol2_`), scenario names and `.yaml` files for `up`, workspaces in `~/dsor` for
`ws use`, and the running session's windows for `attach`, `logs`, `stop`,
`start`, and `restart`. The driver-profile suggestions are hardcoded;
`bluerov` is currently accepted by the command but absent from completion.

A [Zsh completion definition](../completion/farol.zsh) is supplied, but the
installer and current-shell wrapper are Bash-specific. Zsh completion does not
provide the Bash wrapper's directory changes or workspace sourcing.

## Uninstallation

```sh
./uninstall.sh
```

This removes the installed files. It leaves the checkout, `.bashrc`, and the
chosen workspace (`~/.config/farol/workspace`) unchanged; remove the integration
source line from `.bashrc` when it is no longer wanted, since its target is then
absent.
