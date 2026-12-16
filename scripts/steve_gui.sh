#!/usr/bin/env bash
# Start the Steve web GUI (steve_wbc web_gui) on macOS or Ubuntu, from any terminal, with no setup sourced
# beforehand:
#
#   ./scripts/steve_gui.sh [web_gui options]        e.g. ./scripts/steve_gui.sh --port 8081
#
#   macOS:  the pixi environment (RoboStack ROS 2 + scripts/mac_dds_env.sh + the install_mac overlay);
#           build it first with `pixi run build-mac`
#   Ubuntu: /opt/ros/$ROS_DISTRO (default humble) + the workspace's install/setup.bash; build it first
#           with `colcon build`
#
# Then it opens http://localhost:<port> in the browser once the GUI answers. If a GUI is already running
# on that port it only opens the page. Options for web_gui are passed through (see
# `ros2 run steve_wbc web_gui --help`): --host, --port, --camera_topic, --dds_setup, ...
#
# Options (env): NO_BROWSER=1 (don't open the browser), ROS_DISTRO=humble (Ubuntu)

set -uo pipefail

case "${1:-}" in
  -h|--help) awk 'NR > 1 && !/^#/ { exit } NR > 1 { sub(/^# ?/, ""); print }' "${BASH_SOURCE[0]}"; exit 0 ;;
esac

WS=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
die() { echo -e "\033[31m$*\033[0m" >&2; exit 1; }

# the port web_gui will listen on (its --port, default 8080)
port=8080
args=("$@")
for ((i = 0; i < ${#args[@]}; i++)); do
  case "${args[i]}" in
    --port) port=${args[i + 1]:-8080} ;;
    --port=*) port=${args[i]#--port=} ;;
  esac
done
url="http://localhost:$port"

open_url() {
  [ "${NO_BROWSER:-0}" = 1 ] && return
  if command -v open >/dev/null && [ "$(uname -s)" = Darwin ]; then open "$1"
  elif command -v xdg-open >/dev/null; then xdg-open "$1" >/dev/null 2>&1
  else echo "Open $1 in a browser."; fi
}
port_up() { (exec 3<>"/dev/tcp/127.0.0.1/$port") 2>/dev/null; }

if port_up; then
  echo "Something already answers on $url (a running web_gui?): opening it."
  open_url "$url"
  exit 0
fi

case "$(uname -s)" in
  Darwin)
    command -v pixi >/dev/null || die "pixi not found: install it (https://pixi.sh), then run scripts/mac_pixi_setup.sh"
    [ -f "$WS/install_mac/setup.bash" ] || die "no Mac build in $WS/install_mac: run \`pixi run build-mac\` first"
    # the pixi environment in this shell: ROS 2, the DDS setup and the install_mac overlay ([activation] in pixi.toml)
    hook=$(cd "$WS" && pixi shell-hook --manifest-path "$WS/pixi.toml" --shell bash --no-completions) || die "pixi shell-hook failed"
    set +u; eval "$hook"; set -u
    # the overlay's message libraries; pixi drops DYLD_* (SIP), so mac_overlay.sh keeps them in STEVE_MAC_LIBS
    export DYLD_LIBRARY_PATH="${STEVE_MAC_LIBS:-}${DYLD_LIBRARY_PATH:+:$DYLD_LIBRARY_PATH}"
    ;;
  Linux)
    distro=${ROS_DISTRO:-humble}
    [ -f "/opt/ros/$distro/setup.bash" ] || die "/opt/ros/$distro/setup.bash not found (set ROS_DISTRO=...)"
    [ -f "$WS/install/setup.bash" ] || die "no build in $WS/install: run \`colcon build\` in $WS first"
    set +u; . "/opt/ros/$distro/setup.bash"; . "$WS/install/setup.bash"; set -u
    ;;
  *) die "unsupported system $(uname -s): macOS or Ubuntu only" ;;
esac

command -v ros2 >/dev/null || die "ros2 not found after sourcing the environment"
ros2 pkg prefix steve_wbc >/dev/null 2>&1 || die "steve_wbc is not built in this workspace"

# open the page as soon as the GUI answers (up to 30 s), in the background
if [ "${NO_BROWSER:-0}" != 1 ]; then
  ( for _ in $(seq 60); do port_up && { open_url "$url"; exit 0; }; sleep 0.5; done ) &
fi

echo "Starting the Steve web GUI ($(uname -s)): $url   Ctrl+C to stop."
exec ros2 run steve_wbc web_gui "$@"
