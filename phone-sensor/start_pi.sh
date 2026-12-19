#!/bin/bash
# MINUSZERO on the Raspberry Pi. One command:
#   ./start_pi.sh              everything on, preflight, then you type commands (calib, move 1, explore, home, stop, quit)
#   ./start_pi.sh explore      preflight, then explores by itself, saves the map, comes home
#   ./start_pi.sh explore 5    same with a 5-minute limit
#   ./start_pi.sh view         cameras + sensors + maps only: the motors never move
#   ./start_pi.sh sim          simulator only (no hardware needed): tests the Pi
# Live page (phone / laptop):  http://<pi-name>.local:8080
# It runs inside tmux, so it keeps going if SSH drops:
#   tmux attach -t rover       get back to it          Ctrl+B then D     leave it running
cd "$(dirname "$0")"
if [ -z "$TMUX" ] && [ -z "$NO_TMUX" ] && command -v tmux >/dev/null; then
  if tmux has-session -t rover 2>/dev/null; then
    echo "The rover is already running. See it with:  tmux attach -t rover"; exit 1
  fi
  exec tmux new-session -s rover "NO_TMUX=1 ./start_pi.sh $*; echo; read -p 'finished. Press Enter to close. '"
fi
source ~/rover-env/bin/activate
source ./rover.conf
export PYTHONUNBUFFERED=1                 # logs appear live
MODE=${1:-run}
VIEW=/dev/shm/minuszero
mkdir -p "$VIEW" && rm -f "$VIEW"/*.jpg "$VIEW"/status.json
ROOT=${PI_REC_ROOT:-./recordings}
mkdir -p "$ROOT" 2>/dev/null || { echo "Cannot write to $ROOT. Is the SSD mounted? (see PI_SETUP.md)"; exit 1; }
REC="$ROOT/$(date +%Y%m%d_%H%M%S)"
mkdir -p "$REC"
TOF_HEIGHT=$(python3 -c "print(round($CAM_HEIGHT - $TOF_DOWN, 3))")
BRAIN=(--no-window --log-every 2 --preflight --rec-dir "$REC" --view-jpg "$VIEW/lidar.jpg" --status-json "$VIEW/status.json"
       --tof-height "$TOF_HEIGHT" --tof-tilt "$TOF_TILT" --tof-col-sign "$TOF_COL_SIGN"
       --side-back "$SIDE_BACK" --side-half "$SIDE_HALF" --back-off "$BACK_OFF"
       --speed "$SPEED" --turn-speed "$TURN_SPEED" --min-speed "$MIN_SPEED" --explore-min "$EXPLORE_MIN")
BRAIN+=(--side-min "${SIDE_MIN:-0}" --use-side "${USE_SIDE:-1}")                    # ignore side/back readings closer than this (rover's own body)
if [ -n "${MOTOR_PORT:-}" ]; then BRAIN+=(--motor-port "$MOTOR_PORT"); fi   # e.g. /dev/ttyAMA0 when the motor ESP is on the Pi's GPIO wires

cleanup() {
  echo; echo "stopping... (finishing the camera video, can take a minute)"
  kill $(jobs -p) 2>/dev/null
  wait
  echo "saved in $REC"
}
trap cleanup EXIT

python3 tools/webview.py --view-dir "$VIEW" --rec-root "$ROOT" --port "$WEB_PORT" > "$REC/webview.log" 2>&1 &
echo "================================================================"
echo " live page:  http://$(hostname).local:$WEB_PORT   or   http://$(hostname -I | awk '{print $1}'):$WEB_PORT"
echo " recording:  $REC"
echo "================================================================"

if [ "$MODE" = "sim" ]; then
  python3 brain/sim_rover.py --world explore --seconds 100000 --tof-height "$TOF_HEIGHT" > "$REC/sim.log" 2>&1 &
  sleep 1
  python3 brain/rover_brain.py --sim "${BRAIN[@]}" --script "explore ${2:-5}"
  exit
fi

python3 tools/blackbox.py --dir "$REC" > "$REC/blackbox.log" 2>&1 &
python3 pi/phone_link.py --link usb > "$REC/phone_link.log" 2>&1 &
sleep 8
python3 depth/depth_node.py --no-window --model "depth/models/$DEPTH_MODEL" --size "$DEPTH_SIZE" --threads "$DEPTH_THREADS" \
  --cam-height "$CAM_HEIGHT" --tof-down "$TOF_DOWN" --tof-tilt "$TOF_TILT" --tof-col-sign "$TOF_COL_SIGN" \
  --fwd-img 127.0.0.1:5018 --view-hz 1 --view-jpg "$VIEW/depth.jpg" > "$REC/depth_node.log" 2>&1 &
python3 tof/tof_bridge.py --quiet > "$REC/tof_bridge.log" 2>&1 &     # finds the sensor ESP32
sleep 6                                                               # let it take its USB port first
python3 mac/phone_viewer.py --mode rover --view-hz 0.3 --view-jpg "$VIEW/phone.jpg" > "$REC/phone_viewer.log" 2>&1 &

EXTRA=()
case "$MODE" in
  run)     ;;
  view)    EXTRA=(--no-motor) ;;
  explore) EXTRA=(--script "explore ${2:-$EXPLORE_MIN}") ;;
  *)       EXTRA=(--script "$*") ;;
esac
python3 brain/rover_brain.py "${BRAIN[@]}" "${EXTRA[@]}"                # finds the motor ESP32
