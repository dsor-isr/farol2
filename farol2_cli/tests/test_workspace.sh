#!/usr/bin/env bash
# Tests for choosing the workspace every terminal uses: farol ws use, farol ws
# list, the shell integration (shell/farol.bash), the installed farol
# command (shell/farol-launcher) and install.sh / uninstall.sh.
#
# Runs in a throwaway HOME with fake workspaces: your own ~/.config, ~/.local
# and ~/.bashrc are not read or touched. Needs bash only.
#
# Run: farol2_cli/tests/test_workspace.sh
set -uo pipefail

CLI_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
INTEGRATION="$CLI_DIR/shell/farol.bash"

tmp="$(mktemp -d)"
trap 'tmux -L "farol-wstest-$$" kill-server 2>/dev/null; rm -rf -- "${tmp:?}"' EXIT
export HOME="$tmp/home"
export FAROL_TMUX_SOCKET="farol-wstest-$$"
unset XDG_CONFIG_HOME FAROL_WS_HOME COLCON_ROOT AMENT_PREFIX_PATH CMAKE_PREFIX_PATH \
    COLCON_PREFIX_PATH LD_LIBRARY_PATH PYTHONPATH PKG_CONFIG_PATH FAROL_ENV _colcon_cd_root TMUX \
    ROS_DOMAIN_ID
choice="$HOME/.config/farol/workspace"
dsor="$HOME/dsor"

# Fake workspaces in ~/dsor:
#   alpha  farol2 checkout, built      beta   farol2 checkout, not built
#   gamma  no farol2, built            notws  a folder that is not a workspace
# A built workspace's install/setup.bash adds its install/pkg to the search
# paths, as colcon's does, and counts how often it was sourced.
make_workspace() {
    mkdir -p "$dsor/$1/src/pkg"
    printf '<package><name>pkg</name></package>\n' >"$dsor/$1/src/pkg/package.xml"
}
add_farol2() {
    mkdir -p "$dsor/$1/src/farol2"
    ln -s "$CLI_DIR" "$dsor/$1/src/farol2/farol2_cli"
}
build() {
    mkdir -p "$dsor/$1/install/pkg/bin"
    cat >"$dsor/$1/install/setup.bash" <<EOF
export AMENT_PREFIX_PATH="$dsor/$1/install/pkg\${AMENT_PREFIX_PATH:+:\$AMENT_PREFIX_PATH}"
export LD_LIBRARY_PATH="$dsor/$1/install/pkg/lib\${LD_LIBRARY_PATH:+:\$LD_LIBRARY_PATH}"
export PATH="$dsor/$1/install/pkg/bin:\$PATH"
export SOURCED_$1=\$((\${SOURCED_$1:-0} + 1))
EOF
}
make_workspace alpha; add_farol2 alpha; build alpha
make_workspace beta; add_farol2 beta
make_workspace gamma; build gamma
mkdir -p "$dsor/notws"
alpha_cli="$dsor/alpha/src/farol2/farol2_cli/bin/farol"
beta_cli="$dsor/beta/src/farol2/farol2_cli/bin/farol"

passed=0 failed=0
check() {
    local description="$1"
    shift
    if "$@"; then
        passed=$((passed + 1))
        printf 'ok    %s\n' "$description"
    else
        failed=$((failed + 1))
        printf 'FAIL  %s\n' "$description"
    fi
}
contains() { grep -q -- "$2" <<<"$1"; }
# A new interactive terminal (without ~/.bashrc): runs SETUP, sources the
# integration, then runs SCRIPT. Output of both, minus bash's job-control notes.
terminal() {
    local setup="$1" script="$2"
    bash --norc --noprofile -i -c "$setup
source '$INTEGRATION'
$script" 2>&1 | grep -v -e 'no job control' -e 'cannot set terminal process group'
}
choose() { mkdir -p "${choice%/*}"; printf '%s\n' "$1" >"$choice"; }

echo "== nothing chosen"
out="$(terminal '' 'echo "cli=$_FAROL_CLI root=${COLCON_ROOT-unset}"')"
check "without a choice nothing changes, and farol is this checkout's" [ "$out" = "cli=$CLI_DIR/bin/farol root=unset" ]
out="$(terminal '' 'source "$0" 2>/dev/null; source '"'$INTEGRATION'"'; echo "$PROMPT_COMMAND"')"
check "the prompt check is installed once" [ "$(grep -o _farol_ws_prompt <<<"$out" | wc -l)" = 1 ]

echo "== ROS domain"
same=true
for key in ravi@sunfish alice@lab-5090 bob@lab-5090 'x@y' 'a.long_user-name@some.host.example'; do
    a="$(source "$CLI_DIR/libexec/farol-common"; farol_default_domain "$key"; echo "$REPLY")"
    b="$(terminal '' "_farol_default_domain '$key'; echo \"\$REPLY\"")"
    [[ "$a" == "$b" && "$a" -ge 1 && "$a" -le 100 ]] || same=false
done
check "the integration and farol pick the same domain, from 1 to 100" [ "$same" = true ]
expected="$(source "$CLI_DIR/libexec/farol-common"; farol_default_domain "alice@$(uname -n)"; echo "$REPLY")"
check "a terminal gets the domain picked for its user and machine" [ "$(terminal 'USER=alice' 'echo "$ROS_DOMAIN_ID"')" = "$expected" ]
check "but keeps a ROS_DOMAIN_ID set before it" [ "$(terminal 'export ROS_DOMAIN_ID=12' 'echo "$ROS_DOMAIN_ID"')" = 12 ]

echo "== ws list"
out="$(terminal '' 'farol ws list')"
check "lists the workspaces in ~/dsor" eval 'contains "$out" "  alpha$" && contains "$out" "  gamma$"'
check "marks the unbuilt ones" contains "$out" "  beta  (not built)"
check "skips folders that are not workspaces" eval '! contains "$out" notws'

echo "== ws use, in this terminal"
out="$(terminal '' 'farol ws use alpha; echo "root=$COLCON_ROOT cli=$_FAROL_CLI sourced=${SOURCED_alpha-0}"')"
check "says which workspace is in use" contains "$out" "using workspace alpha ($dsor/alpha) in every terminal"
check "sets COLCON_ROOT, sources install/ and uses its farol" contains "$out" "root=$dsor/alpha cli=$alpha_cli sourced=1"
check "saves the choice for every terminal" [ "$(cat "$choice")" = "$dsor/alpha" ]
check "ws list marks it" contains "$(terminal '' 'farol ws list')" "^\* alpha"

out="$(terminal '' 'farol ws use beta; echo "root=$COLCON_ROOT cli=$_FAROL_CLI"; echo "ament=${AMENT_PREFIX_PATH-} ld=${LD_LIBRARY_PATH-}"; echo "path=$PATH"')"
check "switching moves COLCON_ROOT and farol" contains "$out" "root=$dsor/beta cli=$beta_cli"
check "and removes the old workspace from the search paths" eval '! contains "$out" "$dsor/alpha/install"'
check "an unbuilt workspace is pointed out" contains "$out" "beta is not built yet; build it with: farol build"

out="$(terminal '' 'farol ws use gamma; echo "cli=$_FAROL_CLI sourced=${SOURCED_gamma-0}"')"
check "a workspace without farol2 keeps this checkout's farol" contains "$out" "cli=$CLI_DIR/bin/farol sourced=1"
check "and says so" contains "$out" "gamma has no farol2 checkout; farol commands come from ${CLI_DIR%/farol2_cli}$"

out="$(terminal '' 'farol ws use nosuch; echo "status=$?"')"
check "an unknown workspace is refused" eval 'contains "$out" "$dsor/nosuch is not a colcon workspace" && contains "$out" "status=1"'
check "a folder that is not a workspace is refused" contains "$(terminal '' 'farol ws use notws')" "notws is not a colcon workspace"
check "and the choice is unchanged" [ "$(cat "$choice")" = "$dsor/gamma" ]
check "a path works" contains "$(terminal '' "farol ws use '$dsor/alpha/'; echo \"root=\$COLCON_ROOT\"")" "root=$dsor/alpha$"
check "so does ." contains "$(terminal "cd '$dsor/beta'" 'farol ws use .; echo "root=$COLCON_ROOT"')" "root=$dsor/beta$"
check "ws use without a name shows the list" contains "$(terminal '' 'farol ws use')" "usage: farol ws use NAME|PATH"

echo "== new terminals"
choose "$dsor/alpha"
out="$(terminal '' 'echo "root=$COLCON_ROOT cli=$_FAROL_CLI sourced=${SOURCED_alpha-0}"')"
check "a new terminal starts on the chosen workspace" [ "$out" = "root=$dsor/alpha cli=$alpha_cli sourced=1" ]
out="$(terminal "export COLCON_ROOT='$dsor/gamma'; source '$dsor/gamma/install/setup.bash'" \
    'echo "root=$COLCON_ROOT"; echo "ament=$AMENT_PREFIX_PATH"')"
check "it replaces a workspace ~/.bashrc sourced first" eval 'contains "$out" "root=$dsor/alpha$" && contains "$out" "ament=$dsor/alpha/install/pkg$"'
out="$(terminal "export COLCON_ROOT='$dsor/alpha'; source '$dsor/alpha/install/setup.bash'" 'echo "sourced=$SOURCED_alpha"')"
check "the same workspace is not sourced twice" [ "$out" = "sourced=1" ]
out="$(terminal 'export FAROL_ENV=docker' 'echo "root=$COLCON_ROOT sourced=${SOURCED_alpha-0}"')"
check "in docker mode install/ is not sourced on the host" [ "$out" = "root=$dsor/alpha sourced=0" ]
check "farol cd still changes this shell's folder" [ "$(terminal '' 'farol cd root >/dev/null; pwd')" = "$dsor/alpha" ]
choose "$dsor/gone"
check "a chosen workspace that is gone is reported" contains "$(terminal '' 'true')" "the chosen workspace $dsor/gone is gone"

echo "== open terminals follow at their next prompt"
choose "$dsor/alpha"
out="$(terminal '' 'printf "%s\n" "'"$dsor/beta"'" >"'"$choice"'"; false; _farol_ws_prompt; echo "status=$?"; echo "root=$COLCON_ROOT cli=$_FAROL_CLI"; _farol_ws_prompt')"
check "the next prompt switches this terminal" contains "$out" "root=$dsor/beta cli=$beta_cli"
check "and says why" contains "$out" "this terminal now uses workspace beta, chosen in another terminal"
check "the previous command's exit status is kept" contains "$out" "status=1"
check "it switches once, not at every prompt" [ "$(grep -c 'now uses workspace' <<<"$out")" = 1 ]
out="$(terminal '' 'TIMEFORMAT=%R; time (for i in {1..1000}; do _farol_ws_prompt; done)' | tail -1)"
check "the prompt check is fast: ${out}s for 1000 prompts" eval '[ "$(awk -v t="$out" "BEGIN {print (t < 0.5)}")" = 1 ]'

echo "== running sessions"
command -v tmux >/dev/null && tmux -L "$FAROL_TMUX_SOCKET" new-session -d -s farol-demo -e "COLCON_ROOT=$dsor/alpha" 'sleep 100'
out="$(terminal '' 'farol ws use beta 2>&1')"
check "a session still running from the old workspace is pointed out" contains "$out" "session demo still runs from workspace alpha"
out="$(terminal '' 'farol ws use alpha 2>&1')"
check "but not one already on the new workspace" eval '! contains "$out" "session demo"'

echo "== completion"
out="$(terminal '' 'COMP_WORDS=(farol ws ""); COMP_CWORD=2; _farol_ws_complete; echo "${COMPREPLY[*]}"')"
check "ws completes use and list" eval 'contains "$out" "use" && contains "$out" "list"'
out="$(terminal '' 'COMP_WORDS=(farol ws use ""); COMP_CWORD=3; _farol_ws_complete; echo "${COMPREPLY[*]}"')"
check "ws use completes workspace names" [ "$out" = "alpha beta gamma" ]
out="$(terminal '' 'COMP_WORDS=(farol en); COMP_CWORD=1; _farol_ws_complete; echo "${COMPREPLY[*]}"')"
check "other completion comes from the workspace's farol" [ "$out" = "env" ]

echo "== installed farol command"
mkdir -p "$HOME/.local/bin" "$tmp/old"
printf 'keep me\n' >"$tmp/old/farol"
ln -s "$tmp/old/farol" "$HOME/.local/bin/farol"
out="$("$CLI_DIR/install.sh" --no-modify-shell-rc 2>&1)"
check "install replaces the old symlink with a file" eval '[ -f "$HOME/.local/bin/farol" ] && [ ! -L "$HOME/.local/bin/farol" ]'
check "without writing through it" [ "$(cat "$tmp/old/farol")" = "keep me" ]
check "the integration is a copy, with the default farol recorded" eval '[ ! -L "$HOME/.local/share/farol/farol.bash" ] && [ "$(cat "$HOME/.local/share/farol/default-cli")" = "$CLI_DIR/bin/farol" ]'
choose "$dsor/alpha"
launcher="$HOME/.local/bin/farol"
check "it runs the chosen workspace's farol, on that workspace" [ "$(env -u COLCON_ROOT "$launcher" ws root)" = "$dsor/alpha" ]
check "a COLCON_ROOT given by the caller wins" [ "$(COLCON_ROOT="$dsor/beta" "$launcher" ws root)" = "$dsor/beta" ]
out="$("$launcher" ws use gamma)"
check "ws use from a script chooses for the terminals" eval 'contains "$out" "terminals switch at their next prompt" && [ "$(cat "$choice")" = "$dsor/gamma" ]'
check "with a workspace without farol2, it runs the default farol" contains "$(env -u COLCON_ROOT "$launcher" help)" "farol - fast FAROL helper CLI"
out="$("$CLI_DIR/bin/farol" ws use beta)"
check "bin/farol ws use (run directly) also chooses" [ "$(cat "$choice")" = "$dsor/beta" ]
check "ws status shows the choice" contains "$(COLCON_ROOT="$dsor/beta" "$CLI_DIR/bin/farol" ws status)" "chosen:    $dsor/beta"
"$CLI_DIR/uninstall.sh" >/dev/null
check "uninstall removes it" eval '[ ! -e "$HOME/.local/bin/farol" ] && [ ! -e "$HOME/.local/share/farol" ]'

printf '\n%d passed, %d failed\n' "$passed" "$failed"
((failed == 0))
