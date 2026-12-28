_farol_completion_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

_farol_completion_is_workspace_root() {
    local root="$1"
    [[ -d "$root/src" ]] || return 1
    compgen -G "$root/src/*/package.xml" >/dev/null && return 0
    compgen -G "$root/src/*/*/package.xml" >/dev/null && return 0
    return 1
}

_farol_completion_workspace_root() {
    if [[ -n "${COLCON_ROOT:-}" ]] && _farol_completion_is_workspace_root "$COLCON_ROOT"; then
        printf '%s\n' "$COLCON_ROOT"
        return 0
    fi

    local current
    current="$PWD"
    while [[ "$current" != "/" ]]; do
        if _farol_completion_is_workspace_root "$current"; then
            printf '%s\n' "$current"
            return 0
        fi
        if [[ "${current##*/}" == "src" ]] && _farol_completion_is_workspace_root "${current%/*}"; then
            printf '%s\n' "${current%/*}"
            return 0
        fi
        current="${current%/*}"
        [[ -n "$current" ]] || current="/"
    done
    return 1
}

_farol_completion_path_is_ignored() {
    local path="$1"
    local stop="$2"
    local current

    current="$(cd -- "$path" 2>/dev/null && pwd)" || return 1
    stop="$(cd -- "$stop" 2>/dev/null && pwd)" || return 1

    while [[ "$current" != "/" ]]; do
        [[ -e "$current/COLCON_IGNORE" ]] && return 0
        [[ "$current" == "$stop" ]] && break
        current="${current%/*}"
        [[ -n "$current" ]] || current="/"
    done

    return 1
}

_farol_complete_cd_targets() {
    local root package_xml package_dir package_name words
    root="$(_farol_completion_workspace_root)" || return 0

    words="root"
    local old_nullglob old_globstar
    old_nullglob="$(shopt -p nullglob)"
    old_globstar="$(shopt -p globstar)"
    shopt -s nullglob globstar
    for package_xml in "$root"/src/**/package.xml; do
        package_dir="${package_xml%/package.xml}"
        _farol_completion_path_is_ignored "$package_dir" "$root/src" && continue
        package_name="${package_dir##*/}"
        package_name="${package_name#farol2_}"
        words+=" $package_name"
    done
    eval "$old_nullglob"
    eval "$old_globstar"

    COMPREPLY=( $(compgen -W "$words" -- "$cur") )
}

# Session names and window names come straight from tmux (one quick call).
_farol_complete_tmux() {
    if [[ -n "${FAROL_TMUX_SOCKET:-}" ]]; then
        tmux -L "$FAROL_TMUX_SOCKET" "$@" 2>/dev/null
    else
        tmux "$@" 2>/dev/null
    fi
}

_farol_complete_sessions() {
    _farol_complete_tmux list-sessions -F '#{session_name}' | sed -n 's/^farol-//p'
}

# Windows of the session named by --session/FAROL_SESSION, else of every
# farol session.
_farol_complete_windows() {
    local i session="${FAROL_SESSION:-}"
    for ((i = 2; i < ${#COMP_WORDS[@]} - 1; i++)); do
        if [[ "${COMP_WORDS[i]}" == "--session" || "${COMP_WORDS[i]}" == "-s" ]]; then
            session="${COMP_WORDS[i + 1]}"
        fi
    done
    session="${session#farol-}"
    _farol_complete_tmux list-panes -a -F '#{session_name} #{window_name}' |
        awk -v s="farol-$session" '$1 ~ /^farol-/ && (s == "farol-" || $1 == s) {print $2}' | sort -u
}

_farol_complete() {
    local cur prev words cword
    COMPREPLY=()
    cur="${COMP_WORDS[COMP_CWORD]}"
    prev="${COMP_WORDS[COMP_CWORD-1]}"

    if (( COMP_CWORD == 1 )); then
        COMPREPLY=( $(compgen -W "build clean source cd pkg bag bridge serial up status attach logs stop start restart down polar env drivers kill ws help" -- "$cur") )
        return 0
    fi

    case "${COMP_WORDS[1]}" in
        bag)
            if (( COMP_CWORD == 2 )); then
                COMPREPLY=( $(compgen -W "crop info play topics help" -- "$cur") )
            fi
            ;;
        bridge)
            if (( COMP_CWORD == 2 )); then
                COMPREPLY=( $(compgen -W "serial help" -- "$cur") )
            elif [[ "${COMP_WORDS[2]}" == "serial" ]]; then
                case "$prev" in
                    --link|--baud) COMPREPLY=() ;;
                    *) COMPREPLY=( $(compgen -W "--link --baud --help" -- "$cur") ) ;;
                esac
            fi
            ;;
        drivers)
            if (( COMP_CWORD == 2 )); then
                COMPREPLY=( $(compgen -W "disable enable set status profiles help" -- "$cur") )
            elif [[ "${COMP_WORDS[2]}" == "set" && $COMP_CWORD -eq 3 ]]; then
                COMPREPLY=( $(compgen -W "all magicelectric" -- "$cur") )
            fi
            ;;
        serial)
            if (( COMP_CWORD == 2 )); then
                COMPREPLY=( $(compgen -W "bridge help" -- "$cur") )
            fi
            ;;
        env)
            if (( COMP_CWORD == 2 )); then
                COMPREPLY=( $(compgen -W "build shell run help" -- "$cur") )
            fi
            ;;
        polar)
            if [[ "$prev" == "--port" ]]; then
                COMPREPLY=()
            elif [[ "$cur" == -* ]]; then
                COMPREPLY=( $(compgen -W "--port --help" -- "$cur") )
            fi
            ;;
        up)
            if [[ "$prev" == "--name" ]]; then
                COMPREPLY=()
            elif [[ "$prev" == "--sim" ]]; then
                COMPREPLY=( $(compgen -W "isaac builtin" -- "$cur") )
            elif [[ "$cur" == -* ]]; then
                COMPREPLY=( $(compgen -W "--sim --polar --headless --livestream --dev --real --id --config --force --name --no-attach --help" -- "$cur") )
            elif [[ "$cur" == */* ]]; then
                # A scenario given by path: folders and .yaml files.
                compopt -o filenames 2>/dev/null
                COMPREPLY=( $(compgen -d -- "$cur") $(compgen -f -X '!*.yaml' -- "$cur") $(compgen -f -X '!*.yml' -- "$cur") )
            else
                # The scenarios of the workspace in use, as farol up finds them.
                local root bringup scenario scenarios=""
                root="$(_farol_completion_workspace_root)" || return 0
                for bringup in "$root"/src/*/farol2_bringup "$root"/src/farol2_bringup; do
                    [[ -f "$bringup/package.xml" ]] && break
                done
                for scenario in "$bringup"/scenarios/*.yaml; do
                    [[ -f "$scenario" ]] || continue
                    scenario="${scenario##*/}"
                    scenarios+=" ${scenario%.yaml}"
                done
                COMPREPLY=( $(compgen -W "$scenarios" -- "$cur") )
            fi
            ;;
        attach|logs|stop|start|restart)
            if [[ "$prev" == "--session" || "$prev" == "-s" ]]; then
                COMPREPLY=( $(compgen -W "$(_farol_complete_sessions)" -- "$cur") )
            elif [[ "$cur" == -* ]]; then
                COMPREPLY=( $(compgen -W "--session" -- "$cur") )
                [[ "${COMP_WORDS[1]}" == "logs" ]] && COMPREPLY+=( $(compgen -W "-f -n" -- "$cur") )
            else
                COMPREPLY=( $(compgen -W "$(_farol_complete_windows)" -- "$cur") )
            fi
            ;;
        status|down)
            if [[ "$prev" == "--session" || "$prev" == "-s" ]]; then
                COMPREPLY=( $(compgen -W "$(_farol_complete_sessions)" -- "$cur") )
            else
                COMPREPLY=( $(compgen -W "--session" -- "$cur") )
            fi
            ;;
        kill)
            if (( COMP_CWORD == 2 )); then
                COMPREPLY=( $(compgen -W "ros help" -- "$cur") )
            fi
            ;;
        cd)
            if (( COMP_CWORD == 2 )); then
                _farol_complete_cd_targets
            fi
            ;;
        pkg)
            if (( COMP_CWORD == 2 )); then
                COMPREPLY=( $(compgen -W "src share cd-src help" -- "$cur") )
            fi
            ;;
        ws)
            if (( COMP_CWORD == 2 )); then
                COMPREPLY=( $(compgen -W "use list status root build clean help" -- "$cur") )
            elif (( COMP_CWORD == 3 )) && [[ "${COMP_WORDS[2]}" == "use" ]]; then
                # Workspaces in FAROL_WS_HOME (default ~/dsor).
                local home="${FAROL_WS_HOME:-$HOME/dsor}" dir names=""
                for dir in "${home%/}"/*/; do
                    _farol_completion_is_workspace_root "${dir%/}" && { dir="${dir%/}"; names+=" ${dir##*/}"; }
                done
                COMPREPLY=( $(compgen -W "$names" -- "$cur") )
            fi
            ;;
        build)
            case "$prev" in
                -p|--packages|-j|--cores) COMPREPLY=() ;;
                *)
                    if [[ "$cur" == -* ]]; then
                        COMPREPLY=( $(compgen -W "-p --packages -j --cores --release --help" -- "$cur") )
                    else
                        _farol_complete_cd_targets
                        COMPREPLY=( $(compgen -W "this ${COMPREPLY[*]}" -- "$cur") )
                    fi
                    ;;
            esac
            ;;
        clean)
            COMPREPLY=( $(compgen -W "-y --yes --help" -- "$cur") )
            ;;
    esac
}

complete -F _farol_complete farol
