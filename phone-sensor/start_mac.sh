#!/bin/bash
# DRIVING + black box recording. Ctrl+C stops everything (motors stop, camera.mp4 is made).
#   ./start_mac.sh             then type: calib (once), move 1, turn 90, explore, home, savemap, stop, quit
#   ./start_mac.sh explore     starts exploring straight away
# Settings: rover.conf     Recording: recordings/<date_time>/
cd "$(dirname "$0")"
source ~/rover-env/bin/activate
source ./rover.conf
TOF_HEIGHT=$(python3 -c "print(round($CAM_HEIGHT - $TOF_DOWN, 3))")
REC="recordings/$(date +%Y%m%d_%H%M%S)"
mkdir -p "$REC"
echo "recording into $REC"
trap 'kill 0' EXIT
python3 tools/blackbox.py --dir "$REC" > "$REC/blackbox.log" 2>&1 &
python3 pi/phone_link.py --link wifi &
sleep 6
python3 depth/depth_node.py --cam-height "$CAM_HEIGHT" --tof-down "$TOF_DOWN" --tof-tilt "$TOF_TILT" \
  --tof-col-sign "$TOF_COL_SIGN" --fwd-img 127.0.0.1:5018 > "$REC/depth_node.log" 2>&1 &
python3 tof/tof_bridge.py --quiet > "$REC/tof_bridge.log" 2>&1 &    # finds the sensor ESP32
sleep 8                                                              # let it grab its USB port first
python3 mac/phone_viewer.py > "$REC/phone_viewer.log" 2>&1 &
SCRIPT=()
[ -n "$1" ] && SCRIPT=(--script "$*")
python3 brain/rover_brain.py --log-every 2 --rec-dir "$REC" \
  --tof-height "$TOF_HEIGHT" --tof-tilt "$TOF_TILT" --tof-col-sign "$TOF_COL_SIGN" \
  --side-back "$SIDE_BACK" --side-half "$SIDE_HALF" --back-off "$BACK_OFF" \
  --speed "$SPEED" --turn-speed "$TURN_SPEED" --min-speed "$MIN_SPEED" --explore-min "$EXPLORE_MIN" \
  "${SCRIPT[@]}"                                                     # finds the motor ESP32
