# Installation and shell integration

The CLI runs from its checkout; it does not need colcon installation. Runtime
dependencies depend on the selected command: workspace operations need colcon,
ROS commands need a sourced ROS environment, and serial bridging needs `socat`.

## Installation

From the `farol2_cli` directory:

```sh
./install.sh
```

The installer creates these links back into the checkout:

| Installed path | Source |
| --- | --- |
| `~/.local/bin/farol` | `bin/farol` |
| `~/.local/share/bash-completion/completions/farol` | `completion/farol.bash` |
| `~/.local/share/farol/farol.bash` | `shell/farol.bash` |

By default it adds `~/.local/bin` to `PATH` and sources the integration link from
`~/.bashrc`, avoiding duplicate identical lines. `--no-modify-shell-rc` creates
only the links. `--modify-shell-rc` explicitly requests the default behaviour.
The checkout must remain available because the installed files are symlinks.

## Bash setup

The shell function handles `cd` and `source` in the current shell; other commands
are passed to the executable on `PATH`. Sourcing the repository file directly
also loads Bash completion and `profile.d/*.bash` snippets:

```sh
export PATH="/absolute/path/to/farol2/farol2_cli/bin:$PATH"
source /absolute/path/to/farol2/farol2_cli/shell/farol.bash
```

Replace the checkout path with the actual location. This setup also works without
running the installer. To skip profile snippets, set `FAROL_DISABLE_PROFILE=1`
before sourcing. The supplied Git-branch snippet changes the prompt and invokes
Git when the prompt is drawn. See [profile snippets](../profile.d/README.md).

The current integration script locates completion and snippets relative to the
path used to source it; it does not resolve its own symlink. When sourced through
the installed integration link, `cd`/`source` work, but those adjacent checkout
files are not found at the installed location. Source the repository path above
to load them together. Bash may separately autoload the installed standard
completion file; it can also be sourced explicitly:

```sh
source /absolute/path/to/farol2/farol2_cli/completion/farol.bash
```

Command completion is static except for Bash package-directory discovery used
by `cd` and build targets. Discovery respects `COLCON_IGNORE` and strips a leading
`farol2_` from directory names. The driver-profile suggestions are hardcoded;
`bluerov` is currently accepted by the command but absent from completion.

A [Zsh completion definition](../completion/farol.zsh) is supplied, but the
installer and current-shell wrapper are Bash-specific. Zsh completion does not
provide the Bash wrapper's directory changes or workspace sourcing.

## Uninstallation

```sh
./uninstall.sh
```

This removes the three installed paths. It leaves the checkout and `.bashrc`
unchanged; remove the integration source line from `.bashrc` when it is no longer
wanted, since its installed target is then absent.
