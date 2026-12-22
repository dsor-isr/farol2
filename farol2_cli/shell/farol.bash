# Shell integration for farol, sourced from ~/.bashrc. install.sh copies it to
# ~/.local/share/farol/farol.bash, so it works with every workspace's farol.
#
# - Keeps every terminal on the workspace chosen with 'farol ws use' (saved in
#   ~/.config/farol/workspace): COLCON_ROOT, its install/setup.bash, and that
#   workspace's own farol and completion. Open terminals follow a change at
#   their next prompt.
# - Lets 'farol cd' and 'farol source' act on this shell.
# - Sets ROS_DOMAIN_ID, when not set already, to the domain farol picks for
#   this user and machine, so this terminal sees what farol starts.
#
# With no workspace chosen it changes nothing: farol finds the workspace from
# COLCON_ROOT or the current folder, as before.

_farol_ws_file="${XDG_CONFIG_HOME:-$HOME/.config}/farol/workspace"

# Sets REPLY to the ROS domain for user@host $1 (default: this one), from 1 to
# 100. The same as farol_default_domain in libexec/farol-common.
_farol_default_domain() {
    local key="${1:-${USER:-$(id -un)}@${HOSTNAME:-$(uname -n)}}" hash=0 code i
    for ((i = 0; i < ${#key}; i++)); do
        printf -v code '%d' "'${key:i:1}"
        hash=$(((hash * 31 + code) % 1000003))
    done
    REPLY=$((hash % 100 + 1))
}
if [[ -z "${ROS_DOMAIN_ID:-}" ]]; then
    _farol_default_domain
    export ROS_DOMAIN_ID="$REPLY"
fi

# The farol to use when the chosen workspace has none: the checkout this file
# belongs to (sourced from it, or linked to it), else the one install.sh
# recorded next to the copy.
_farol_default_cli=""
_farol_shell_dir="$(cd -- "$(dirname -- "$(readlink -f -- "${BASH_SOURCE[0]}")")" && pwd)"
if [[ -x "$_farol_shell_dir/../bin/farol" ]]; then
    _farol_default_cli="$(cd -- "$_farol_shell_dir/../bin" && pwd)/farol"
elif [[ -r "$_farol_shell_dir/default-cli" ]]; then
    IFS= read -r _farol_default_cli <"$_farol_shell_dir/default-cli"
fi

_farol_ws_home() {
    REPLY="${FAROL_WS_HOME:-$HOME/dsor}"
    REPLY="${REPLY%/}"
}

_farol_ws_is_workspace() {
    [[ -d "$1/src" ]] || return 1
    compgen -G "$1/src/*/package.xml" >/dev/null || compgen -G "$1/src/*/*/package.xml" >/dev/null
}

# Sets REPLY to workspace $1's own farol; without one, to the default farol
# (and returns 1).
_farol_ws_cli() {
    local candidate
    for candidate in "$1/src/farol2/farol2_cli/bin/farol" \
        "$1"/src/*/farol2_cli/bin/farol "$1"/src/*/*/farol2_cli/bin/farol; do
        if [[ -x "$candidate" ]]; then
            REPLY="$candidate"
            return 0
        fi
    done
    REPLY="$_farol_default_cli"
    return 1
}

# Removes workspace $1's install/ from the search paths its setup.bash
# extended, so the next workspace is not stacked on top of it.
_farol_ws_forget() {
    local prefix="$1/install" variable entry kept
    local -a entries
    for variable in AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH \
        LD_LIBRARY_PATH PYTHONPATH PKG_CONFIG_PATH PATH; do
        [[ -n "${!variable-}" ]] || continue
        IFS=: read -ra entries <<<"${!variable}"
        kept=""
        for entry in "${entries[@]}"; do
            [[ "$entry" == "$prefix" || "$entry" == "$prefix"/* ]] && continue
            kept+="${kept:+:}$entry"
        done
        if [[ -n "$kept" ]]; then
            printf -v "$variable" '%s' "$kept"
        else
            unset "$variable"
        fi
    done
}

_farol_load_completion() {
    [[ -z "${_FAROL_STUB-}" ]] || return 0
    local completion="${_FAROL_CLI%/bin/farol}/completion/farol.bash"
    if [[ "$completion" != "${_farol_completion_file-}" ]]; then
        unset -f _farol_complete
        if [[ -n "$_FAROL_CLI" && -f "$completion" ]]; then
            # shellcheck source=/dev/null
            source "$completion"
        fi
        _farol_completion_file="$completion"
    fi
    complete -F _farol_ws_complete farol
}

# Puts this shell on workspace $1. $2 says why, for the message: "use" (farol
# ws use, here) or "follow" (chosen in another terminal); empty is quiet.
_farol_ws_activate() {
    local ws="$1" how="${2-}" previous="${_FAROL_WS_ACTIVE:-${COLCON_ROOT-}}"
    _FAROL_WS_ACTIVE="$ws"
    if ! _farol_ws_is_workspace "$ws"; then
        printf 'farol: the chosen workspace %s is gone; choose another with: farol ws use NAME\n' "$ws" >&2
        _farol_load_completion
        return 1
    fi
    if [[ -n "$previous" && "$previous" != "$ws" ]]; then
        _farol_ws_forget "$previous"
    fi
    export COLCON_ROOT="$ws"
    # colcon_cd (from the colcon_cd package) goes to packages of this root.
    if [[ -n "${_colcon_cd_root+set}" ]] || declare -F colcon_cd >/dev/null; then
        _colcon_cd_root="$ws"
    fi

    # In docker mode the build is used through the container, not the host.
    # A workspace already sourced (by ~/.bashrc) is not sourced twice, except
    # by 'ws use', which also picks up newly built packages.
    if [[ -f "$ws/install/setup.bash" && "${FAROL_ENV:-native}" != docker ]] &&
        [[ "$how" == use || ":${AMENT_PREFIX_PATH-}:" != *":$ws/install/"* ]]; then
        # shellcheck source=/dev/null
        source "$ws/install/setup.bash"
    fi

    local own_cli=true
    _farol_ws_cli "$ws" || own_cli=false
    _FAROL_CLI="$REPLY"
    _farol_load_completion

    [[ -n "$how" ]] || return 0
    local name="${ws##*/}"
    if [[ "$how" == use ]]; then
        printf 'farol: using workspace %s (%s) in every terminal\n' "$name" "$ws"
    else
        printf 'farol: this terminal now uses workspace %s, chosen in another terminal\n' "$name"
    fi
    [[ -f "$ws/install/setup.bash" ]] ||
        printf 'farol: %s is not built yet; build it with: farol build\n' "$name"
    if [[ "$own_cli" == false ]]; then
        if [[ -n "$_FAROL_CLI" ]]; then
            printf 'farol: %s has no farol2 checkout; farol commands come from %s\n' "$name" "${_FAROL_CLI%/farol2_cli/bin/farol}"
        else
            printf 'farol: %s has no farol2 checkout, and no other farol is installed\n' "$name"
        fi
    fi
}

# Runs before each prompt: follows a workspace chosen in another terminal.
# Reads one small file with builtins only, so the prompt does not slow down.
_farol_ws_prompt() {
    local status=$? ws=""
    if [[ -r "$_farol_ws_file" ]]; then
        IFS= read -r ws <"$_farol_ws_file"
    fi
    if [[ -n "$ws" && "$ws" != "${_FAROL_WS_ACTIVE-}" ]]; then
        _farol_ws_activate "$ws" follow
    fi
    return "$status"
}

# Names of the workspaces in the workspace folder.
_farol_ws_names() {
    local home dir names=()
    _farol_ws_home
    home="$REPLY"
    for dir in "$home"/*/; do
        dir="${dir%/}"
        _farol_ws_is_workspace "$dir" && names+=("${dir##*/}")
    done
    printf '%s\n' "${names[@]}"
}

_farol_ws_list() {
    local home selected="" dir name in_home=false
    _farol_ws_home
    home="$REPLY"
    if [[ -r "$_farol_ws_file" ]]; then
        IFS= read -r selected <"$_farol_ws_file"
    fi
    printf 'Workspaces in %s (choose one with: farol ws use NAME):\n' "$home"
    local found=false
    for name in $(_farol_ws_names); do
        dir="$home/$name"
        found=true
        [[ "$dir" == "$selected" ]] && in_home=true
        printf '%s %s%s\n' "$([[ "$dir" == "$selected" ]] && echo '*' || echo ' ')" "$name" \
            "$([[ -f "$dir/install/setup.bash" ]] || echo '  (not built)')"
    done
    [[ "$found" == true ]] || printf '  none\n'
    if [[ -n "$selected" && "$in_home" == false ]]; then
        printf '* %s\n' "$selected"
    fi
}

# Warns about farol sessions still running from another workspace: their
# windows keep using it until restarted.
_farol_ws_warn_sessions() {
    command -v tmux >/dev/null || return 0
    local tmux_cmd=(tmux) session root
    [[ -z "${FAROL_TMUX_SOCKET-}" ]] || tmux_cmd=(tmux -L "$FAROL_TMUX_SOCKET")
    while IFS= read -r session; do
        [[ "$session" == farol-* ]] || continue
        root="$("${tmux_cmd[@]}" show-environment -t "=$session" COLCON_ROOT 2>/dev/null)"
        root="${root#COLCON_ROOT=}"
        if [[ -n "$root" && "$root" != "$1" ]]; then
            printf 'farol: session %s still runs from workspace %s (farol down, then farol up, to move it)\n' \
                "${session#farol-}" "${root##*/}" >&2
        fi
    done < <("${tmux_cmd[@]}" list-sessions -F '#{session_name}' 2>/dev/null)
}

_farol_ws_use() {
    if (($# != 1)); then
        printf 'usage: farol ws use NAME|PATH\n' >&2
        _farol_ws_list >&2
        return 2
    fi
    local arg="${1%/}" ws home
    if [[ "$arg" == */* || "$arg" == . || "$arg" == .. || -z "$arg" ]]; then
        ws="$(cd -- "${arg:-/}" 2>/dev/null && pwd)" || ws="$arg"
    else
        _farol_ws_home
        ws="$REPLY/$arg"
    fi
    if ! _farol_ws_is_workspace "$ws"; then
        printf 'farol: %s is not a colcon workspace (no src/*/package.xml)\n' "$ws" >&2
        printf "farol: see 'farol ws list'\n" >&2
        return 1
    fi
    mkdir -p -- "${_farol_ws_file%/*}" && printf '%s\n' "$ws" >"$_farol_ws_file" || return 1
    if [[ -z "${_FAROL_STUB-}" ]]; then
        _farol_ws_activate "$ws" use
    else
        printf 'farol: chose workspace %s (%s); terminals switch at their next prompt\n' "${ws##*/}" "$ws"
    fi
    _farol_ws_warn_sessions "$ws"
}

# Completion: that of the active farol, plus 'ws use'/'ws list' for a farol
# from before they existed.
_farol_ws_complete() {
    COMPREPLY=()
    if declare -F _farol_complete >/dev/null; then
        _farol_complete "$@"
    fi
    [[ "${COMP_WORDS[1]-}" == ws ]] || return 0
    local cur="${COMP_WORDS[COMP_CWORD]}" word
    if ((COMP_CWORD == 2)); then
        for word in use list; do
            [[ "$word" == "$cur"* && " ${COMPREPLY[*]} " != *" $word "* ]] && COMPREPLY+=("$word")
        done
    elif ((COMP_CWORD == 3)) && [[ "${COMP_WORDS[2]}" == use ]] && ((${#COMPREPLY[@]} == 0)); then
        COMPREPLY=($(compgen -W "$(_farol_ws_names)" -- "$cur"))
    fi
}

farol() {
    case "${1-} ${2-}" in
        "ws use") shift 2; _farol_ws_use "$@"; return ;;
        "ws list") shift 2; _farol_ws_list "$@"; return ;;
    esac
    if [[ -z "${_FAROL_CLI-}" ]]; then
        printf 'farol: no farol found; choose a workspace that has farol2 with: farol ws use NAME\n' >&2
        return 1
    fi
    if [[ -n "${_FAROL_STUB-}" ]]; then
        exec "$_FAROL_CLI" "$@"
    fi

    case "${1-}" in
        cd)
            shift
            local destination
            destination="$("$_FAROL_CLI" cd "$@")" || return
            builtin cd -- "$destination"
            ;;
        source)
            shift
            local source_command
            source_command="$("$_FAROL_CLI" source "$@")" || return
            eval "$source_command"
            ;;
        *)
            "$_FAROL_CLI" "$@"
            ;;
    esac
}

# Profile snippets, only when sourced from a checkout (as before).
if [[ -z "${_FAROL_STUB-}" && "${FAROL_DISABLE_PROFILE:-0}" != "1" ]]; then
    for _farol_profile in "$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"/../profile.d/*.bash; do
        [[ -f "$_farol_profile" ]] || continue
        # shellcheck source=/dev/null
        source "$_farol_profile"
    done
    unset _farol_profile
fi

# Start on the chosen workspace.
_FAROL_CLI="$_farol_default_cli"
_farol_chosen=""
if [[ -r "$_farol_ws_file" ]]; then
    IFS= read -r _farol_chosen <"$_farol_ws_file"
fi
if [[ -n "$_farol_chosen" && -n "${_FAROL_STUB-}" ]]; then
    # The farol command run from a script: the chosen workspace's farol,
    # acting on that workspace unless the caller named another.
    if _farol_ws_is_workspace "$_farol_chosen"; then
        _farol_ws_cli "$_farol_chosen"
        _FAROL_CLI="$REPLY"
        export COLCON_ROOT="${COLCON_ROOT:-$_farol_chosen}"
    fi
elif [[ -n "$_farol_chosen" ]]; then
    _farol_ws_activate "$_farol_chosen"
else
    _farol_load_completion
fi
unset _farol_chosen

if [[ -z "${_FAROL_STUB-}" && $- == *i* ]]; then
    case ";${PROMPT_COMMAND-};" in
        *";_farol_ws_prompt;"*) ;;
        *) PROMPT_COMMAND="_farol_ws_prompt${PROMPT_COMMAND:+;$PROMPT_COMMAND}" ;;
    esac
fi
