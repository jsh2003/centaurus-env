#!/usr/bin/env bash
# Start/stop the xfce4 desktop on TigerVNC display :1.
#
# The server listens on 127.0.0.1 only (-localhost yes). It is never
# exposed publicly; connect through an SSH tunnel from the client:
#
#   ssh -N -L 5901:localhost:5901 eps@<server-ip>
#   # then point a VNC client at localhost:5901
#   # password: ~/.vnc/passwd.txt on the server
#
# Prerequisite: ./setup.sh vnc
set -euo pipefail

DISPLAY_NUM=1
GEOMETRY=1920x1080

case "${1:-}" in
  start)
    tigervncserver ":$DISPLAY_NUM" \
      -localhost yes \
      -geometry "$GEOMETRY" \
      -depth 24 \
      -xstartup "$HOME/.vnc/xstartup"
    # Show what is listening, to confirm the bind address.
    ss -ltn "sport = :$((5900 + DISPLAY_NUM))"
    ;;
  stop)
    tigervncserver -kill ":$DISPLAY_NUM"
    ;;
  status)
    tigervncserver -list
    ss -ltn "sport = :$((5900 + DISPLAY_NUM))"
    ;;
  *)
    echo "usage: $0 start|stop|status" >&2
    exit 2
    ;;
esac
