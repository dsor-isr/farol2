#compdef farol

_farol() {
  local -a commands bag_sub bridge_sub env_sub drivers_sub kill_sub pkg_sub ws_sub driver_profiles
  commands=(
    'build:build the workspace or selected package'
    'clean:remove workspace build/install/log'
    'source:print workspace source command'
    'cd:print workspace/package path'
    'pkg:package path helpers'
    'bag:ROS 2 bag helpers'
    'bridge:bridge helpers'
    'serial:serial compatibility group'
    'up:start a scenario: Isaac and every vehicle stack'
    'status:show session windows'
    'attach:open the session'
    'logs:show a window output'
    'stop:stop a window'
    'start:start a stopped window'
    'restart:restart a window'
    'down:stop every window and end the session'
    'polar:start Polar, the ground control station'
    'env:container environment'
    'drivers:driver package profiles'
    'kill:process cleanup'
    'ws:workspace helpers'
    'help:show help'
  )
  bag_sub=('crop:crop bag' 'info:bag info' 'play:play bag' 'topics:list topics' 'help:show help')
  bridge_sub=('serial:serial bridge' 'help:show help')
  env_sub=('build:build the farol2-env image' 'shell:shell in the environment' 'run:run a command in the environment' 'help:show help')
  drivers_sub=('disable:disable all drivers' 'enable:enable all drivers' 'set:set active driver profile' 'status:show driver state' 'profiles:list profiles' 'help:show help')
  driver_profiles=('all:enable all driver packages' 'magicelectric:Magic Electric driver packages')
  kill_sub=('ros:kill ROS 2 processes' 'help:show help')
  pkg_sub=('src:source path' 'share:share path' 'cd-src:cd command' 'help:show help')
  ws_sub=('use:switch every terminal to a workspace' 'list:list workspaces' 'status:workspace status' 'root:workspace root' 'build:build workspace' 'clean:clean workspace' 'help:show help')

  if (( CURRENT == 2 )); then
    _describe 'command' commands
    return
  fi

  case "$words[2]" in
    bag) _describe 'bag command' bag_sub ;;
    bridge) _describe 'bridge command' bridge_sub ;;
    env) _describe 'env command' env_sub ;;
    polar)
      [[ "$words[CURRENT-1]" == --port ]] && return
      compadd -- --port --help
      ;;
    up)
      if [[ "$words[CURRENT-1]" == --sim ]]; then
        compadd isaac builtin
        return
      fi
      if [[ "$PREFIX" == -* ]]; then
        compadd -- --sim --polar --headless --livestream --dev --real --id --config --force --name --no-attach --help
        return
      fi
      # The scenarios of the workspace in use, as farol up finds them.
      local -a scenarios found bringups
      local root="" dir="$PWD"
      if [[ -n "$COLCON_ROOT" && -d "$COLCON_ROOT/src" ]]; then
        root="$COLCON_ROOT"
      else
        while [[ "$dir" != / ]]; do
          found=($dir/src/*/package.xml(N) $dir/src/*/*/package.xml(N))
          if (( $#found )); then root="$dir"; break; fi
          dir="${dir:h}"
        done
      fi
      if [[ -n "$root" ]]; then
        bringups=($root/src/*/farol2_bringup/package.xml(N:h) $root/src/farol2_bringup/package.xml(N:h))
        (( $#bringups )) && scenarios=($bringups[1]/scenarios/*.yaml(N:t:r))
      fi
      _alternative 'scenarios:scenario:compadd -a scenarios' 'files:scenario file:_files -g "*.y(a|)ml(-.)"'
      ;;
    attach|logs|stop|start|restart)
      local -a windows
      local tmux_cmd=(tmux)
      [[ -n "$FAROL_TMUX_SOCKET" ]] && tmux_cmd=(tmux -L "$FAROL_TMUX_SOCKET")
      windows=(${(f)"$("${tmux_cmd[@]}" list-panes -a -F '#{session_name} #{window_name}' 2>/dev/null | awk '$1 ~ /^farol-/ {print $2}' | sort -u)"})
      _describe 'window' windows
      ;;
    drivers)
      if (( CURRENT == 3 )); then
        _describe 'drivers command' drivers_sub
      elif [[ "$words[3]" == "set" && CURRENT == 4 ]]; then
        _describe 'driver profile' driver_profiles
      fi
      ;;
    kill) _describe 'kill command' kill_sub ;;
    pkg) _describe 'pkg command' pkg_sub ;;
    ws)
      if (( CURRENT == 3 )); then
        _describe 'workspace command' ws_sub
      elif [[ "$words[3]" == "use" && CURRENT == 4 ]]; then
        local -a workspaces
        local home="${FAROL_WS_HOME:-$HOME/dsor}"
        workspaces=(${home%/}/*/src/*/package.xml(N:h:h:h:t) ${home%/}/*/src/*/*/package.xml(N:h:h:h:h:t))
        workspaces=(${(u)workspaces})
        compadd -a workspaces
      fi
      ;;
  esac
}

_farol "$@"
