#!/usr/bin/env bash
# Send commands to the running rover from a SECOND ssh window (no logs in the way).
#   ./cmd.sh move 0.3      one command
#   ./cmd.sh               type commands one by one (Ctrl+C to leave; the rover keeps running)
send() { python3 -c 'import socket,sys; socket.socket(socket.AF_INET,socket.SOCK_DGRAM).sendto(sys.argv[1].encode(),("127.0.0.1",5021))' "$*"; echo "sent: $*"; }
if [ $# -gt 0 ]; then send "$@"; exit 0; fi
echo "rover command> (move 1, turn 90, calib, stop, home, explore 5, savemap, quit)  Ctrl+C to leave"
while read -e -r -p "rover> " line; do [ -n "$line" ] && send "$line"; done
