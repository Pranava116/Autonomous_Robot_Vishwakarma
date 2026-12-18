#!/bin/bash
# One-time setup on the Raspberry Pi (Raspberry Pi OS 64-bit). Safe to run again.
#   cd ~/phone-sensor && bash pi/install.sh
set -e
cd "$(dirname "$0")/.."
echo "== system packages"
sudo apt-get update
sudo apt-get install -y python3-venv python3-pip git tmux adb android-sdk-platform-tools-common avahi-daemon
echo "== python environment (~/rover-env)"
python3 -m venv ~/rover-env
source ~/rover-env/bin/activate
pip install --upgrade pip
pip install numpy opencv-python-headless onnxruntime pyserial matplotlib
echo "== permissions (USB serial for the ESP32s, adb for the phone)"
sudo usermod -aG dialout,plugdev "$USER"
echo "== depth models"
python3 depth/download_models.py --pi
chmod +x start_pi.sh start_mac.sh view_all.sh 2>/dev/null || true
source ./rover.conf
mkdir -p "${PI_REC_ROOT:-./recordings}" 2>/dev/null || echo "NOTE: cannot create ${PI_REC_ROOT} yet (mount the SSD, see PI_SETUP.md)"
echo
echo "Done. Now:"
echo "  1. log out and back in (or reboot) so the USB permissions apply"
echo "  2. python3 tools/depth_bench.py      (picks the depth setting for this Pi, put it in rover.conf)"
echo "  3. ./start_pi.sh sim                 (simulator test)"
