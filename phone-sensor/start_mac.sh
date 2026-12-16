#!/bin/bash
# Starts everything on the Mac. Ctrl+C stops it all.
#   ./start_mac.sh            phone held in hand
#   ./start_mac.sh 0.25       phone fixed on the rover, camera 25 cm above the floor
# Type rover commands in THIS terminal: move 1, turn 90, home, calib, stop, quit
cd "$(dirname "$0")"
source ~/rover-env/bin/activate
H=${1:-0}
trap 'kill 0' EXIT
python3 pi/phone_link.py --link wifi &
sleep 6
if [ "$H" != "0" ]; then
  python3 depth/depth_node.py --cam-height "$H" --tof-down 0.20 > /tmp/depth_node.log 2>&1 &
else
  python3 depth/depth_node.py > /tmp/depth_node.log 2>&1 &
fi
python3 tof/tof_bridge.py > /tmp/tof_bridge.log 2>&1 &     # finds the sensor ESP32 (T, lines)
sleep 8                                                    # let it grab its USB port first
python3 mac/phone_viewer.py > /tmp/phone_viewer.log 2>&1 &
python3 brain/rover_brain.py                               # finds the motor ESP32 (S, lines)
