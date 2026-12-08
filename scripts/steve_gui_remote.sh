#!/usr/bin/env bash
# Show the Steve web GUI on another computer (e.g. a laptop on the university network) through an
# SSH tunnel FROM this PC. Run it on the PC that runs web_gui (the one with the robot cable):
#
#   ./scripts/steve_gui_remote.sh user@host [remote port]      (remote port default 8080)
#
# then open http://localhost:<remote port> on that other computer. It works when that computer
# cannot reach this PC (the robot PC sits on 10.7.4.x behind the lab router) as long as this PC can
# reach it over SSH: the other computer needs an SSH server (sudo apt install openssh-server).
# web_gui can stay on its default --host 127.0.0.1, so only that computer sees the GUI, not the
# whole network. It stays in the foreground and prints nothing while the tunnel is up; Ctrl+C
# closes it. If the link drops (Wi-Fi), it reconnects by itself.
#
# Options (env): GUI_PORT=8080 (web_gui's --port on this PC), RETRY=5 (s between reconnects, 0 = no)

set -uo pipefail

case "${1:-}" in
  ""|-h|--help) awk 'NR > 1 && !/^#/ { exit } NR > 1 { sub(/^# ?/, ""); print }' "${BASH_SOURCE[0]}"
                [ -n "${1:-}" ]; exit $? ;;
esac
target=$1
remote_port=${2:-8080}
gui_port=${GUI_PORT:-8080}
retry=${RETRY:-5}

if ! (exec 3<>"/dev/tcp/127.0.0.1/$gui_port") 2>/dev/null; then
  echo -e "\033[33mweb_gui is not running on localhost:$gui_port yet: start it (ros2 run steve_wbc web_gui);" \
          "the tunnel works as soon as it is up\033[0m"
fi

trap 'echo; exit 130' INT TERM  # Ctrl+C: ssh exits 255 too, which must not count as a drop
echo "Tunnel: $target localhost:$remote_port -> this PC localhost:$gui_port"
echo "Open http://localhost:$remote_port on $target's computer. Ctrl+C to stop."
while true; do
  # ExitOnForwardFailure: quit (not hang silently) when the remote port is taken;
  # ServerAlive*: notice a dead link within ~30 s and reconnect
  ssh -N -o ExitOnForwardFailure=yes -o ServerAliveInterval=10 -o ServerAliveCountMax=3 \
      -R "$remote_port:localhost:$gui_port" "$target"
  rc=$?
  if [ "$rc" -eq 255 ] && [ "$retry" != 0 ]; then
    echo -e "\033[33m[$(date +%T)] tunnel down (ssh exit $rc), retrying in ${retry} s." \
            "Remote port $remote_port in use? Try: $0 $target $((remote_port + 1))\033[0m"
    sleep "$retry"
    continue
  fi
  exit "$rc"
done
