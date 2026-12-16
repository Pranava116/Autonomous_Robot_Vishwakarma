# Pi setup for the phone sensor (do this when the Pi arrives)

## Once
1. Raspberry Pi OS (64-bit). Username `pi` (or edit `User=` and the path in `phone-link.service`).
2. Copy this folder to the Pi:  `scp -r phone-sensor pi@<pi-ip>:~/`
3. On the Pi:
   ```
   sudo apt update && sudo apt install -y adb python3-matplotlib python3-numpy
   ```
4. Phone: Settings > Security > Screen lock = **None** (the Pi cannot type a PIN).
5. Plug phone into the Pi (good data cable). On the phone tap **Allow USB debugging**, tick **Always allow from this computer**.
6. Test by hand:
   ```
   python3 ~/phone-sensor/pi/phone_link.py --link usb
   ```
   You should see: phone found, turning on USB tethering, phone IP (usb): 192.168.x.x, sending START, STREAMING.
   If tethering never comes up, turn it on once by hand: phone Settings > Hotspot & tethering > USB tethering.
7. Check data in a second terminal: `python3 ~/phone-sensor/mac/phone_viewer.py --mode rover`
8. Make it automatic:
   ```
   sudo cp ~/phone-sensor/pi/phone-link.service /etc/systemd/system/
   sudo systemctl daemon-reload && sudo systemctl enable --now phone-link
   ```

## After that: plug and play
Main switch ON > Pi boots > service finds phone > tethering > app opens > streaming. No touching the phone.

## Pause / resume from other Pi programs (HC-12 commands, the brain)
```
echo stop  | nc -u -w0 127.0.0.1 5007
echo start | nc -u -w0 127.0.0.1 5007
```

## Fallback if USB tethering does not work on this phone
Phone hotspot ON, Pi joins it, then run with `--link wifi` (edit the service line too).
The phone still charges from the Pi over USB and adb still controls it.

## Depth model on the Pi (v4)
```
sudo apt install -y python3-opencv
pip install onnxruntime --break-system-packages
cd ~/phone-sensor/depth && python3 download_models.py --pi
python3 depth_node.py --model models/depth_anything_v2_small_int8.onnx --no-window --mode rover
```
It prints fps every 2 s. Under ~1 fps with everything running: try `--size 252`, or the MiDaS model,
or move the model onto the phone (plan B), or add a Hailo AI HAT (plan C).

## Bird's-eye brain on the Pi (v5)
```
python3 ~/phone-sensor/brain/local_map.py --no-window
```
Prints each new decision. The motor bridge will read them from UDP 5010.
