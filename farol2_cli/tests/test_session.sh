#!/usr/bin/env bash
# Tests for the session commands: farol up, status, stop, start, restart,
# logs, down, and their completion.
#
# Needs tmux and python3 with PyYAML only, not Isaac, ROS or Docker: a fake
# Isaac launcher and a fake ros2 stand in for the real ones, on a private tmux
# server (your own tmux sessions are not touched), in a throwaway workspace
# that is removed afterwards.
#
# Run: farol2_cli/tests/test_session.sh
set -uo pipefail

CLI_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
FAROL="$CLI_DIR/bin/farol"
command -v tmux >/dev/null || { echo "SKIP: tmux is not installed"; exit 0; }

tmp="$(mktemp -d)"
export FAROL_TMUX_SOCKET="farol-test-$$"
export COLCON_ROOT="$tmp/ws"
export FAROL_STOP_TIMEOUT=2
export XDG_CONFIG_HOME="$tmp/config"
unset FAROL_SESSION TMUX FAROL_ISAAC_ROOT FAROL_ENV ROS_DOMAIN_ID
cleanup() {
    tmux -L "$FAROL_TMUX_SOCKET" kill-server 2>/dev/null
    rm -rf -- "${tmp:?}"
}
trap cleanup EXIT

mkdir -p "$COLCON_ROOT/src/dummy"
printf '<package><name>dummy</name></package>\n' >"$COLCON_ROOT/src/dummy/package.xml"
# The workspace's own farol2_bringup: its scenarios and vehicle configurations
# are the ones up uses, not those of the checkout this CLI comes from.
bringup="$COLCON_ROOT/src/farol2/farol2_bringup"
mkdir -p "$bringup/config/myellow/default" "$bringup/config/nosim/default" "$bringup/scenarios"
printf '<package><name>farol2_bringup</name></package>\n' >"$bringup/package.xml"
: >"$bringup/config/myellow/default/sim.yaml"
printf 'world: test.world\nsimulator: isaac\nvehicles: [{name: myellow, positon: [0, 0, 0]}]\n' >"$bringup/scenarios/ws_typo.yaml"
# Its farol2_sim, with the built-in worlds test.world and pool.only.
mkdir -p "$COLCON_ROOT/src/farol2/farol2_sim/worlds"
printf '<package><name>farol2_sim</name></package>\n' >"$COLCON_ROOT/src/farol2/farol2_sim/package.xml"
: >"$COLCON_ROOT/src/farol2/farol2_sim/worlds/test.world.yaml"
: >"$COLCON_ROOT/src/farol2/farol2_sim/worlds/pool.only.yaml"
sessions="$COLCON_ROOT/.farol/sessions"
logs="$sessions/demo/logs"

# A fake Farol-Isaac checkout whose launcher prints its arguments and waits,
# and a fake ros2: the clock is always there, and each vehicle's "stack"
# behaves differently: myellow0 runs, myellow1 ignores Ctrl-C, myellow2
# crashes with status 3.
mkdir -p "$tmp/isaac/tools" "$tmp/isaac/modules/isaac-worlds/source/exts/dsor.worlds.test.world" "$tmp/bin"
cat >"$tmp/isaac/tools/farol_docker.sh" <<'FAKE'
#!/bin/bash
echo "fake-isaac $*"
exec sleep 1000
FAKE
cat >"$tmp/bin/ros2" <<'FAKE'
#!/bin/bash
[ "$1 $2" = "topic echo" ] && exit 0
[ "$1 $2" = "pkg prefix" ] && exit 0
echo "fake-ros2 $* domain=${ROS_DOMAIN_ID:-unset} root=${COLCON_ROOT:-unset}"
case "$*" in
    *vehicle_id:=1*) trap '' INT; echo hello-stubborn ;;
    *vehicle_id:=2*) echo hello-crash; exit 3 ;;
    *rosbridge_server*) trap 'echo fake-rosbridge-stopped; exit 0' TERM; echo hello-ok; while :; do sleep 0.2; done ;;
    *) echo hello-ok ;;
esac
exec sleep 1000
FAKE
# A fake domain check: answers as $tmp/domain-state says (free, busy or
# broken) and logs its arguments. Every other python3 call is the real one.
real_python3="$(command -v python3)"
cat >"$tmp/bin/python3" <<FAKE
#!/bin/bash
if [ "\${1-}" = -c ] && [[ "\${2-}" == *farol-domain-check* ]]; then
    shift 2
    echo "\$*" >>"$tmp/domain-check.log"
    case "\$(cat "$tmp/domain-state" 2>/dev/null)" in
        busy) echo "a simulation is running in it (nodes use /clock)"; exit 3 ;;
        broken) echo "rclpy not found (is ROS 2 sourced?)"; exit 2 ;;
    esac
    exit 0
fi
exec "$real_python3" "\$@"
FAKE
chmod +x "$tmp/isaac/tools/farol_docker.sh" "$tmp/bin/ros2" "$tmp/bin/python3"
export PATH="$tmp/bin:$PATH" FAROL_ENV=native ROS_DOMAIN_ID=77

cat >"$tmp/demo.yaml" <<'EOF'
simulator: isaac
world: test.world
vehicles:
  - {name: myellow, position: [0, 0, 0]}
  - {name: myellow, position: [0, 3, 0]}
  - {name: myellow, position: [0, -3, 0]}
EOF
cat >"$tmp/solo.yaml" <<'EOF'
simulator: isaac
world: test.world
vehicles:
  - {name: myellow, id: 5}
EOF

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
# Retry a check for up to 5 s: windows start asynchronously.
eventually() {
    local i
    for ((i = 0; i < 25; i++)); do
        "$@" && return 0
        sleep 0.2
    done
    return 1
}
state() { [[ "$("$FAROL" status "${@:3}" | awk -v w="$1" '$1 == w {print $2}')" == "$2" ]]; }
contains() { grep -q -- "$2" <<<"$1"; }
log_count() { grep -c -- "$2" "$logs/$1.log" 2>/dev/null || true; }
# Counted on every retry of `eventually`, not once before it.
log_count_is() { [[ "$(log_count "$1" "$2")" == "$3" ]]; }
log_has() { grep -q -- "$2" "$logs/$1.log" 2>/dev/null; }
on_screen() { tmux -L "$FAROL_TMUX_SOCKET" capture-pane -p -t "=farol-demo:=$1" | grep -q -- "$2"; }
session_running() { tmux -L "$FAROL_TMUX_SOCKET" has-session -t "=farol-$1" 2>/dev/null; }
type_in() { tmux -L "$FAROL_TMUX_SOCKET" send-keys -t "=farol-$1" "$2" Enter; }
gone() { eventually eval "! session_running $1" || eventually eval "! session_running $1" || eventually eval "! session_running $1"; }
up() { "$FAROL" up "$@" --no-attach 2>&1; }

echo "== refused before anything starts"
check "an unbuilt workspace is refused" contains "$(up "$tmp/demo.yaml")" "not built in $COLCON_ROOT yet; build it first with: farol build"
# A built workspace, as far as up can tell.
mkdir -p "$COLCON_ROOT/install/farol2_bringup"
: >"$COLCON_ROOT/install/setup.bash"
check "the built-in simulator needs no FAROL_ISAAC_ROOT, but its world installed" contains "$(up "$tmp/demo.yaml" --sim builtin)" "world test.world is not installed yet; build it with: farol build sim"
mkdir -p "$COLCON_ROOT/install/farol2_sim/share/farol2_sim/worlds"
: >"$COLCON_ROOT/install/farol2_sim/share/farol2_sim/worlds/test.world.yaml"
check "a scenario needs FAROL_ISAAC_ROOT" contains "$(up "$tmp/demo.yaml")" "set FAROL_ISAAC_ROOT"
export FAROL_ISAAC_ROOT="$tmp/isaac"
printf 'world: test.world\nsimulator: isaac\nvehicles: [{name: myellow, positon: [0, 0, 0]}]\n' >"$tmp/typo.yaml"
check "a scenario typo is reported with the file name" contains "$(up "$tmp/typo.yaml")" "typo.yaml: vehicles\[0\]: unknown key 'positon'"
printf 'x echo 1\n' >"$tmp/list.txt"
check "a file that is not a .yaml scenario is refused" contains "$(up "$tmp/list.txt")" "is not a scenario"
check "an unknown scenario is refused" contains "$(up nosuch)" "no scenario 'nosuch'; scenarios: ws_typo"
check "a scenario name is read from the workspace's farol2_bringup" contains "$(up ws_typo)" "ws_typo.yaml: vehicles\[0\]: unknown key 'positon'"
mkdir -p "$tmp/bare/src/x"
printf '<package><name>x</name></package>\n' >"$tmp/bare/src/x/package.xml"
check "a workspace without farol2_bringup is refused" contains "$(COLCON_ROOT="$tmp/bare" up "$tmp/demo.yaml")" "no farol2_bringup package in $tmp/bare/src"
check "and no session was left behind" eval '[ -z "$(tmux -L "$FAROL_TMUX_SOCKET" ls 2>/dev/null)" ]'

check "--sim must name a simulator" contains "$(up "$tmp/demo.yaml" --sim gazebo)" "--sim must be one of: isaac, builtin"
check "Isaac options are refused for the built-in simulator" contains "$(up "$tmp/demo.yaml" --sim builtin --headless)" "apply to Isaac Sim only"
printf 'world: test.world\nsimulator: builtin\nvehicles: [{name: nosim}]\n' >"$tmp/nosim.yaml"
check "the built-in simulator needs the vehicle's sim.yaml" contains "$(up "$tmp/nosim.yaml")" "nosim/default/sim.yaml"
printf 'world: pool.only\nsimulator: builtin\nvehicles: [{name: myellow}]\n' >"$tmp/builtin_only.yaml"
check "Isaac Sim refuses a world its checkout does not have" contains "$(up "$tmp/builtin_only.yaml" --sim isaac)" "Isaac Sim has no world 'pool.only' (dsor.worlds.pool.only); worlds: test.world"
printf 'world: atlantis\nsimulator: builtin\nvehicles: [{name: myellow}]\n' >"$tmp/atlantis.yaml"
check "the built-in simulator refuses a world it does not have" contains "$(up "$tmp/atlantis.yaml")" "built-in simulator has no world 'atlantis' (farol2_sim/worlds/atlantis.yaml); worlds: pool.only, test.world"
check "and nothing was left behind" eval '[ -z "$(tmux -L "$FAROL_TMUX_SOCKET" ls 2>/dev/null)" ]'

echo "== up"
out="$(up "$tmp/demo.yaml" --headless --dev)"
check "up opens isaac, one window per vehicle, and a shell" contains "$out" "Started session demo in ROS domain 77: isaac myellow0 myellow1 myellow2 shell"
check "the generated JSON names Isaac's world" eval 'grep -q "\"world\": \"dsor.worlds.test.world\"" "$sessions/demo/isaac.json"'
check "isaac gets --dev, --headless and the generated JSON" eventually log_has isaac "fake-isaac --dev launch --headless $sessions/demo/isaac.json"
check "the generated JSON has the three vehicles in ENU" eval '[ "$(python3 -c "import json,sys; print([v[\"position\"] for v in json.load(open(sys.argv[1]))[\"vehicles\"]])" "$sessions/demo/isaac.json")" = "[[0.0, 0.0, 0.0], [3.0, 0.0, 0.0], [-3.0, 0.0, 0.0]]" ]'
check "each vehicle waits for /clock" eventually log_has myellow0 "Waiting for /clock"
check "then launches its farol2 stack" eventually log_has myellow0 "fake-ros2 launch farol2_bringup start_farol2.launch.py vehicle_name:=myellow vehicle_id:=0 config_to_use:=default use_sim_time:=true"
check "without CPF launch arguments: Polar assigns fleets" eval '! grep -q "cpf" "$logs/myellow0.log"'
check "windows get the caller's ROS domain and the workspace" eventually log_has myellow0 "domain=77 root=$COLCON_ROOT"
check "myellow0 is running" eventually state myellow0 running
check "the crashed vehicle shows as exited" eventually state myellow2 exited
check "status gives its exit status" eventually eval 'contains "$("$FAROL" status)" "myellow2 .*exited (status 3)"'
check "a crashed window keeps its output on screen" on_screen myellow2 hello-crash
check "output is saved to the window's log" eventually log_count_is myellow0 hello-ok 1
check "up again only reports the running session" contains "$(up "$tmp/demo.yaml")" "already running"

echo "== ROS domain"
check "up first checks the domain for the scenario's vehicle namespaces" eval 'grep -qx -- "--domain 77 --namespace /myellow0 --namespace /myellow1 --namespace /myellow2" "$tmp/domain-check.log"'
check "status shows the session's domain" contains "$("$FAROL" status)" "Session demo, ROS domain 77"
echo busy >"$tmp/domain-state"
out="$(up "$tmp/solo.yaml" --name busy)"
check "a domain in use is refused, with the reason" eval 'contains "$out" "ROS domain 77 is already in use:" && contains "$out" "  a simulation is running in it"'
check "and the next domain is suggested" contains "$out" "ROS_DOMAIN_ID=78 farol up $tmp/solo.yaml"
check "and no session was started" eval '! session_running busy'
calls="$(wc -l <"$tmp/domain-check.log")"
out="$(up "$tmp/solo.yaml" --name forced --force)"
check "--force starts anyway, without checking" eval 'session_running forced && [ "$(wc -l <"$tmp/domain-check.log")" = "$calls" ]'
"$FAROL" down --session forced >/dev/null
echo broken >"$tmp/domain-state"
out="$(up "$tmp/solo.yaml" --name unchecked)"
check "a check that cannot run warns and starts anyway" eval 'contains "$out" "could not check ROS domain 77 (rclpy not found (is ROS 2 sourced?)); starting anyway" && session_running unchecked'
"$FAROL" down --session unchecked >/dev/null
rm -f "$tmp/domain-state"
expected="$(source "$CLI_DIR/libexec/farol-common"; farol_default_domain "alice@$(uname -n)"; echo "$REPLY")"
out="$(unset ROS_DOMAIN_ID; USER=alice up "$tmp/solo.yaml" --name picked)"
check "without ROS_DOMAIN_ID, up uses the domain picked for the user and machine" contains "$out" "in ROS domain $expected:"
check "and its windows run in it" eventually eval 'grep -q "domain=$expected " "$sessions/picked/logs/myellow5.log"'
"$FAROL" down --session picked >/dev/null
check "ws status names the picked domain" contains "$(unset ROS_DOMAIN_ID; USER=alice "$FAROL" ws status)" "domain:    $expected (picked for alice@"
check "or the one ROS_DOMAIN_ID sets" contains "$("$FAROL" ws status)" "domain:    77 (from ROS_DOMAIN_ID)"

echo "== stop / start / restart"
out="$("$FAROL" stop myellow0 2>&1)"
check "stop reports the window stopped" contains "$out" "myellow0: stopped"
check "stopped window shows as exited" state myellow0 exited
check "log records how it ended" eventually log_count_is myellow0 'exited with status 130' 1
check "stop on a stopped window says so" contains "$("$FAROL" stop myellow0 2>&1)" "already stopped"
"$FAROL" start myellow0 >/dev/null
check "start runs it again" eventually state myellow0 running
check "the log keeps both runs" eventually log_count_is myellow0 hello-ok 2
check "start on a running window says so" contains "$("$FAROL" start myellow0 2>&1)" "already running"
"$FAROL" restart myellow0 >/dev/null
check "restart runs it a third time" eventually log_count_is myellow0 hello-ok 3
check "restarted window is running" eventually state myellow0 running
check "the other windows were not restarted" eval '[ "$(log_count isaac fake-isaac)" = 1 ] && state isaac running'
"$FAROL" restart myellow2 >/dev/null
check "restart a crashed window" eventually log_count_is myellow2 hello-crash 2
out="$("$FAROL" stop myellow1 2>&1)"
check "a window ignoring Ctrl-C gets SIGTERM" contains "$out" "sending SIGTERM"
check "and then stops" state myellow1 exited
check "a killed window shows as killed" contains "$("$FAROL" status)" "myellow1 .*exited (killed)"
check "an unknown window is refused" contains "$("$FAROL" stop nosuch 2>&1)" "no window 'nosuch'"

echo "== two sessions"
up "$tmp/solo.yaml" >/dev/null
check "without --session, commands ask which one" contains "$("$FAROL" status 2>&1)" "several sessions are running"
check "--session picks one" eventually state myellow5 running --session solo
check "FAROL_SESSION picks one" contains "$(FAROL_SESSION=demo "$FAROL" status 2>&1)" "Session demo"
up "$tmp/solo.yaml" --name solo2 >/dev/null
check "--name runs a scenario under another session name" session_running solo2
"$FAROL" down --session solo2 >/dev/null

echo "== Polar"
# A fake Polar checkout whose launcher prints its port and runs until Ctrl-C,
# on a port of its own, so a real Polar on 5180 does not matter.
polar_port=45183
mkdir -p "$tmp/polar"
printf 'POLAR_PORT="%s"  # test port\n' "$polar_port" >"$tmp/polar/gcs.local"
cat >"$tmp/polar/start_gcs.sh" <<'FAKE'
#!/bin/bash
echo "fake-polar port=${POLAR_PORT:-unset}"
trap 'echo fake-polar-stopped; exit 0' INT TERM
while :; do sleep 0.2; done
FAKE
chmod +x "$tmp/polar/start_gcs.sh"
# The same Polar without gcs.local, and one whose gcs.local takes rosbridge's port.
mkdir -p "$tmp/polar2" "$tmp/badpolar"
cp "$tmp/polar/start_gcs.sh" "$tmp/polar2/"
cp "$tmp/polar/start_gcs.sh" "$tmp/badpolar/"
printf 'POLAR_PORT=9090\n' >"$tmp/badpolar/gcs.local"
for bad in abc 0 65536 05180; do
    check "farol polar refuses --port $bad" contains "$("$FAROL" polar --port "$bad" 2>&1)" "--port must be a port number from 1 to 65535, not '$bad'"
done
check "and rosbridge's port" contains "$("$FAROL" polar --port 9090 2>&1)" "--port cannot be 9090: rosbridge uses that port"
check "--port needs a port" contains "$("$FAROL" polar --port 2>&1)" "--port needs a port number"
check "farol polar refuses unknown options" contains "$("$FAROL" polar --bogus 2>&1)" "unknown option for polar: --bogus"
check "a POLAR_PORT that is not a port is refused" contains "$(POLAR_PORT=abc FAROL_POLAR_ROOT="$tmp/polar2" "$FAROL" polar 2>&1)" "POLAR_PORT must be a port number from 1 to 65535, not 'abc'"
check "so is gcs.local's, by farol polar" contains "$(FAROL_POLAR_ROOT="$tmp/badpolar" "$FAROL" polar 2>&1)" "POLAR_PORT in $tmp/badpolar/gcs.local cannot be 9090"
check "and by up --polar" contains "$(FAROL_POLAR_ROOT="$tmp/badpolar" up "$tmp/solo.yaml" --name badport --polar)" "POLAR_PORT in $tmp/badpolar/gcs.local cannot be 9090"
check "before starting anything" eval '! session_running badport'
missing="$(FAROL_POLAR_ROOT="$tmp/nopolar" "$FAROL" polar 2>&1)"
check "farol polar without Polar says how to get it" contains "$missing" "git clone git@github.com:dsor-isr/polar.git $tmp/nopolar"
check "so does up --polar, before starting anything" contains "$(FAROL_POLAR_ROOT="$tmp/nopolar" up "$tmp/solo.yaml" --name withpolar --polar)" "Polar is not in $tmp/nopolar"
check "and no session is left behind" eval '! session_running withpolar'
export FAROL_POLAR_ROOT="$tmp/polar"
# farol polar until Ctrl-C. Its output goes to a file, not a pipe, so a
# rosbridge left running cannot hold the test up.
polar_until_ctrl_c() { timeout -s INT 3 "$FAROL" polar "$@" >"$tmp/polar.out" 2>&1; cat "$tmp/polar.out"; }
port_open() { (exec 3<>"/dev/tcp/127.0.0.1/$1") 2>/dev/null; }
# Stands in for a Polar or a rosbridge that already runs: listens on PORTs.
listen() {
    python3 -c 'import socket, sys, time
socks = []
for port in sys.argv[1:]:
    s = socket.socket(); s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind(("127.0.0.1", int(port))); s.listen(); socks.append(s)
time.sleep(60)' "$@" &
    listener=$!
    local port
    for port; do eventually port_open "$port"; done
}
stop_listening() { kill "$listener" 2>/dev/null; wait "$listener" 2>/dev/null; }
out="$(polar_until_ctrl_c)"
check "farol polar runs Polar's launcher, on gcs.local's port" contains "$out" "fake-polar port=$polar_port"
check "and rosbridge, in farol's environment and domain" contains "$out" "fake-ros2 launch rosbridge_server rosbridge_websocket_launch.xml domain=77"
check "Ctrl-C stops Polar, then rosbridge" eval 'contains "$out" fake-polar-stopped && contains "$out" fake-rosbridge-stopped'
check "--port that gcs.local would override is refused" contains "$("$FAROL" polar --port 45190 2>&1)" "gcs.local sets POLAR_PORT=$polar_port, which overrides --port 45190"
out="$(FAROL_POLAR_ROOT="$tmp/polar2" polar_until_ctrl_c --port 45190)"
check "--port serves Polar on that port" eval 'contains "$out" "fake-polar port=45190" && contains "$out" "http://localhost:45190"'
out="$(up "$tmp/solo.yaml" --name withpolar --polar)"
check "up --polar adds rosbridge and polar windows" contains "$out" "Started session withpolar in ROS domain 77: isaac myellow5 rosbridge polar shell"
check "the rosbridge window runs rosbridge's websocket launch" eventually eval 'grep -q "fake-ros2 launch rosbridge_server rosbridge_websocket_launch.xml" "$sessions/withpolar/logs/rosbridge.log"'
check "the polar window runs Polar on its configured port" eventually eval 'grep -q "fake-polar port=$polar_port" "$sessions/withpolar/logs/polar.log"'
check "and shows where to open it" eventually eval 'grep -q "Polar: http://localhost:$polar_port" "$sessions/withpolar/logs/polar.log"'
"$FAROL" down --session withpolar >/dev/null
check "down stops Polar with Ctrl-C" grep -q "fake-polar-stopped" "$sessions/withpolar/logs/polar.log"

listen "$polar_port" 9090
check "with Polar and rosbridge running, farol polar only says where" contains "$("$FAROL" polar 2>&1)" "Polar is already running: http://localhost:$polar_port"
out="$(up "$tmp/solo.yaml" --name withpolar --polar)"
check "up --polar uses a running Polar" contains "$out" "Polar is already running (http://localhost:$polar_port): the session uses it."
check "and a running rosbridge" contains "$out" "rosbridge is already running on port 9090: the session uses it."
check "so it adds neither window" contains "$out" "Started session withpolar in ROS domain 77: isaac myellow5 shell"
"$FAROL" down --session withpolar >/dev/null
stop_listening

listen "$polar_port"
out="$(polar_until_ctrl_c)"
check "with Polar running, farol polar starts only rosbridge" eval 'contains "$out" "Starting rosbridge for it" && contains "$out" "fake-ros2 launch rosbridge_server" && ! contains "$out" fake-polar'
out="$(up "$tmp/solo.yaml" --name withpolar --polar)"
check "and up --polar adds only a rosbridge window" contains "$out" "Started session withpolar in ROS domain 77: isaac myellow5 rosbridge shell"
"$FAROL" down --session withpolar >/dev/null
stop_listening

listen 9090
out="$(polar_until_ctrl_c)"
check "with rosbridge running, farol polar starts only Polar" eval 'contains "$out" "rosbridge is already running on port 9090: Polar uses it." && contains "$out" "fake-polar port=$polar_port" && ! contains "$out" fake-ros2'
out="$(up "$tmp/solo.yaml" --name withpolar --polar)"
check "and up --polar adds only a polar window" contains "$out" "Started session withpolar in ROS domain 77: isaac myellow5 polar shell"
"$FAROL" down --session withpolar >/dev/null
stop_listening
check "--rosbridge is gone: --polar replaces it" contains "$(up "$tmp/solo.yaml" --name gone --rosbridge)" "unknown option for up: --rosbridge"
unset FAROL_POLAR_ROOT

echo "== completion"
# shellcheck source=../completion/farol.bash
source "$CLI_DIR/completion/farol.bash"
complete_words() { COMP_WORDS=("$@"); COMP_CWORD=$((${#COMP_WORDS[@]} - 1)); _farol_complete; printf '%s ' "${COMPREPLY[@]}"; }
check "window names complete from every session" [ "$(complete_words farol stop "")" = "isaac myellow0 myellow1 myellow2 myellow5 shell " ]
check "polar is a command" contains "$(complete_words farol pol)" "polar"
check "--polar is an up option" contains "$(complete_words farol up --po)" "--polar"
check "--port is a polar option" contains "$(complete_words farol polar --)" "--port"
check "--session narrows window completion" [ "$(complete_words farol stop --session demo "")" = "isaac myellow0 myellow1 myellow2 shell " ]
check "up completes the workspace's scenario names, not the CLI checkout's" [ "$(complete_words farol up "")" = "ws_typo " ]
out="$(complete_words farol up "$tmp/")"
check "up completes .yaml files and folders by path" eval 'contains "$out" "$tmp/demo.yaml" && contains "$out" "$tmp/isaac "'
check "but not other files" eval '! contains "$out" list.txt'
check "--sim completes the simulators" [ "$(complete_words farol up demo --sim "")" = "isaac builtin " ]

echo "== shell window"
start_time=$SECONDS
out="$("$FAROL" stop shell --session demo 2>&1)"
check "the shell window closes on stop (Ctrl-D)" [ $((SECONDS - start_time)) -le 4 ]
check "without needing SIGTERM" eval '! contains "$out" SIGTERM'

echo "== down"
out="$("$FAROL" down --session demo 2>&1)"
check "down stops every window" contains "$out" "myellow0: stopped"
check "down ends the session" contains "$out" "Session demo ended"
check "the session is gone" eval '! session_running demo'
check "the other session still runs" session_running solo
check "logs of an ended session are still readable" contains "$("$FAROL" logs myellow0 --session demo 2>&1)" hello-ok
"$FAROL" down >/dev/null
up "$tmp/demo.yaml" >/dev/null
check "a new run keeps the previous logs in logs.prev" [ -f "$logs.prev/myellow0.log" ]
check "the session folder holds only isaac.json, logs and status" [ "$(cd "$sessions/demo" && echo *)" = "isaac.json logs logs.prev status" ]
"$FAROL" down >/dev/null

up "$tmp/demo.yaml" >/dev/null
type_in demo:=shell "$FAROL down"
check "down also works when typed in the session's own shell" gone demo

echo "== real vehicle"
real() { FAROL_THROTTLE_SECONDS=2 "$FAROL" up --real "$@" --no-attach 2>&1; }
export ROSDATA_DIR="$tmp/bags"
mkdir -p "$COLCON_ROOT"/src/farol2/farol2_bringup/config/magicelectric/default
check "--real needs a vehicle" contains "$(real)" "usage: farol up --real VEHICLE"
check "with a farol2 configuration" contains "$(real nosuch)" "no configuration nosuch/default"
check "and built drivers" contains "$(real magicelectric)" "farol drivers set magicelectric && farol build"
drivers_share="$COLCON_ROOT/install/farol2_drivers_bringup/share/farol2_drivers_bringup"
mkdir -p "$drivers_share/launch"
check "with a launch file for the vehicle" contains "$(real magicelectric)" "no magicelectric_drivers.launch.py"
touch "$drivers_share/launch/magicelectric_drivers.launch.py"
check "it refuses containers" contains "$(FAROL_ENV=docker real magicelectric)" "needs FAROL_ENV=native"
check "simulator options" contains "$(real magicelectric --sim builtin)" "takes no simulator or Polar options"
check "and the domain farol picks for one machine" contains "$(unset ROS_DOMAIN_ID; real magicelectric)" "export ROS_DOMAIN_ID=101"
check "--id is refused for a scenario" contains "$(up "$tmp/solo.yaml" --id 2)" "need --real"
check "and nothing was started" eval '! session_running magicelectric0'
echo busy >"$tmp/domain-state"
out="$(real magicelectric)"
check "a domain in use is refused, without suggesting another one" eval 'contains "$out" "already in use" && contains "$out" "Stop it first" && ! contains "$out" "ROS_DOMAIN_ID="'
echo free >"$tmp/domain-state"
out="$(real magicelectric --id 3)"
logs="$sessions/magicelectric3/logs"
check "up --real opens drivers, stack, bags and a shell" contains "$out" "Started session magicelectric3 in ROS domain 77: drivers stack bags shell"
check "it says where the bags go" eval 'contains "$out" "Bags: $tmp/bags (" && [ -d "$tmp/bags" ]'
check "the drivers window runs the vehicle's drivers" eventually log_has drivers "fake-ros2 launch farol2_drivers_bringup magicelectric_drivers.launch.py vehicle_name:=magicelectric vehicle_id:=3"
check "the stack window runs farol2 on the system clock" eventually log_has stack "fake-ros2 launch farol2_bringup start_farol2.launch.py vehicle_name:=magicelectric vehicle_id:=3 config_to_use:=default use_sim_time:=false"
check "the bags window records" eventually log_has bags "fake-ros2 launch farol2_bringup bag_record.launch.py vehicle_name:=magicelectric vehicle_id:=3"
export FAROL_THROTTLE_SECONDS=2
check "the drivers do not stop while the stack runs" contains "$("$FAROL" stop drivers 2>&1)" "stop it before the drivers, with: farol stop stack"
check "nor restart" eval '! "$FAROL" restart drivers >/dev/null 2>&1 && state drivers running'
"$FAROL" restart stack >/dev/null
check "the stack restarts alone" eventually log_count_is stack hello-ok 2
out="$("$FAROL" down 2>&1)"
check "down stops the stack, waits for zero throttle, then stops the drivers and the bags" eval '[ "$(grep -oE "^(stack|drivers|bags): stopped|^Waiting" <<<"$out" | tr "\n" " ")" = "stack: stopped Waiting drivers: stopped bags: stopped " ]'
real magicelectric >/dev/null
eventually state drivers running
type_in magicelectric0:=shell "FAROL_THROTTLE_SECONDS=2 $FAROL down"
check "down also works when typed in the session's own shell" gone magicelectric0
check "and stops the drivers and the bags properly" eval '! grep -L "exited" "$sessions"/magicelectric0/logs/{stack,drivers,bags}.log | grep -q .'
unset FAROL_THROTTLE_SECONDS ROSDATA_DIR

echo "== built-in simulator"
cat >"$tmp/pool.yaml" <<'EOF'
simulator: isaac
world: test.world
builtin: {current: {speed: 0.3, angle: 45}, speedup: 2}
vehicles:
  - {name: myellow, id: 4, position: [1, -2, 0.5], yaw: 90}
EOF
out="$(up "$tmp/pool.yaml" --sim builtin)"
logs="$sessions/pool/logs"
check "--sim builtin opens world, one window per vehicle, and a shell" contains "$out" "Started session pool in ROS domain 77: world myellow4 shell"
check "the world starts by name, in the caller's domain, at the scenario's speedup" eventually log_has world "fake-ros2 launch farol2_bringup start_world.launch.py ros_domain_id:=77 world:=test.world speedup:=2.0"
check "a vehicle joins that world with the scenario's current and its pose" eventually log_has myellow4 "fake-ros2 launch farol2_bringup start_vehicle_sim.launch.py vehicle_name:=myellow vehicle_id:=4 config_to_use:=default ros_domain_id:=77 world:=test.world current_speed:=0.3 current_angle:=45.0 initial_position:=\[1.0,-2.0,0.5\] initial_yaw:=90.0"
check "no isaac.json is written" [ ! -e "$sessions/pool/isaac.json" ]
out="$("$FAROL" down --session pool 2>&1)"
check "down stops the vehicles before the world" eval '[ "$(grep -o "myellow4: stopped\|world: stopped" <<<"$out" | tr "\n" " ")" = "myellow4: stopped world: stopped " ]'

printf '\n%d passed, %d failed\n' "$passed" "$failed"
((failed == 0))
