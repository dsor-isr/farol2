# CLI implementation and extension

The CLI uses a small Bash dispatcher and separate executable backends. Top-level
help and completion need neither ROS discovery nor Python imports. Backends load
only the tools required for their operation. This replaces the earlier Python
CLI; this repository no longer contains the old `farol2_scripts` helpers.

## Files and responsibilities

| Path | Responsibility |
| --- | --- |
| [bin/farol](../bin/farol) | Parse command/group names, show help, and `exec` the selected backend. Resolves executable symlinks back to the checkout. |
| [libexec/farol-common](../libexec/farol-common) | Workspace lookup, colcon discovery, default worker count, and ignore-path checks. |
| [shell/farol.bash](../shell/farol.bash) | Current-shell `cd`/`source`, completion, and optional snippets. |
| [completion/](../completion/) | Fixed command suggestions and Bash package-directory discovery. |
| [config/drivers.bash](../config/drivers.bash) | Named driver package lists, sourced by the driver backend. |
| [profile.d/](../profile.d/) | Optional always-sourced shell customizations; keep slow operations out of startup. |

## Command map

Workspace lookup first accepts a valid `COLCON_ROOT`, then walks upward from the
current directory. Its root check looks for `package.xml` under `src/*/` or
`src/*/*/`. Bash completion discovers directories using shell globbing; source
package lookup falls back to colcon. Command and driver-profile completion lists
are maintained separately from the dispatcher and profile configuration.

Package discovery and bag conversion place temporary files under `TMPDIR`,
falling back to `/tmp`.

| Command | Backend in `libexec/` |
| --- | --- |
| `build`, `ws build` | `farol-build` |
| `clean`, `ws clean` | `farol-clean` |
| `source` | `farol-source` |
| `cd` | `farol-cd` |
| `pkg src`, `pkg share`, `pkg cd-src` | `farol-pkg-src`, `farol-pkg-share`, `farol-pkg-cd-src` |
| `bag crop`, `bag info`, `bag play`, `bag topics` | `farol-bag-crop`, `farol-bag-info`, `farol-bag-play`, `farol-bag-topics` |
| `bridge serial`, `serial bridge` | `farol-bridge-serial` |
| `drivers` | `farol-drivers` |
| `kill ros` | `farol-kill-ros` |
| `ws status`, `ws root` | `farol-ws-status`, `farol-ws-root` |

## Adding a command or profile

Add an executable backend under `libexec/`, then register it in `bin/farol` and
update help, both completion files, and the command reference. A backend file
alone is not discovered automatically. Put shell-state changes in the wrapper,
not an external process.

For a driver profile, add its name to `FAROL_DRIVER_PROFILES` and its package
array to `config/drivers.bash`. Update completion suggestions separately: they
are not generated from this file.

Useful read-only checks include top-level/group help, invalid-command handling,
workspace path lookup, and completion in a disposable workspace. Installer,
driver-selection, clean, bridge, playback, and process-cleanup commands change
files or run processes; help/dispatch checks should not execute those actions.
