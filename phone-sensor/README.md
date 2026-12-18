# MINUSZERO phone sensor v6 (laser ToF sensors fix the depth scale)

New: 3 VL53L0X lasers on an ESP32 (`esp32/tof3/tof3.ino`) -> `tof/tof_bridge.py` -> depth_node.
Each frame the lasers' true distances correct the depth model (`laser fix x0.88` = model was 12% too far).
If ARCore has no dots, the lasers set the scale alone. Window shows `CENTER x (model alone y)`.
Beam directions are set in depth_node: `--tof-yaw -20,0,20 --tof-pitch 0,0,0`.
Needs: `pip install pyserial`. start_mac.sh starts the bridge when the ESP32 is plugged in.

# v5 (bird's-eye map + which way to go)


New: `brain/local_map.py` stacks every depth scan into a top-down map around the rover (white = free,
black = obstacle, grey = unknown) and decides STRAIGHT / GO LEFT x / GO RIGHT x / TURN AROUND / STOP.
The decision is also sent as text to UDP 5010 for the motor bridge (next step).

Run everything at once (Ctrl+C stops all):
```
cd ~/Downloads/phone-sensor && ./start_mac.sh          # phone in hand
cd ~/Downloads/phone-sensor && ./start_mac.sh 0.25     # phone fixed at 25 cm (rover-like)
```
Windows: map (viewer), MINUSZERO depth, MINUSZERO bird's-eye.

# v4 (dense depth from the camera)


What v4 adds: the phone also sends ~4 camera frames a second (UDP 5008). `depth/depth_node.py`
runs a depth AI model (Depth Anything V2 Small) on them and turns the output into metres using
ARCore's own 3D points. Result: blank walls show up on the map (teal dots), which ARCore alone misses.
Runs on the Mac now, on the Pi later (same script).

## v4 setup on the Mac (15 min)
1. App code (focus is already AUTO in this version):
   ```
   cp ~/Downloads/phone-sensor/android/MainActivity.kt ~/AndroidStudioProjects/PhoneSensor/app/src/main/java/com/example/phonesensor/MainActivity.kt
   ```
   Android Studio: Run.
2. Python packages + model (about 100 MB download):
   ```
   source ~/rover-env/bin/activate
   pip install onnxruntime opencv-python numpy matplotlib
   cd ~/Downloads/phone-sensor/depth && python3 download_models.py
   ```
3. Three terminals (each one starts with `source ~/rover-env/bin/activate`):
   ```
   cd ~/Downloads/phone-sensor/mac   && python3 phone_viewer.py            # map
   cd ~/Downloads/phone-sensor/pi    && python3 phone_link.py --link wifi  # starts the phone
   cd ~/Downloads/phone-sensor/depth && python3 depth_node.py              # depth window
   ```
4. Blank wall test: stand 2.00 m (tape measure) from a plain wall, phone upright, green cross on the
   wall. Move the phone a little so ARCore has points on nearby things. Read `CENTER x.xx m`.
   Repeat at 1 m and 3 m. Note `fit err` and `fps`.

Depth window: left = camera (yellow dots = ARCore points used for scale), right = depth (bright = near).
`NO SCALE` = not enough ARCore points in view: include some textured objects in the frame.
Faster, lower quality: `python3 download_models.py --midas` then `python3 depth_node.py --model models/midas_small.onnx`.

# v3 (plug and play)


## v3 upgrade on the Mac (10 min)
1. Copy the app code and manifest into the project:
   ```
   cp ~/Downloads/phone-sensor/android/MainActivity.kt ~/AndroidStudioProjects/PhoneSensor/app/src/main/java/com/example/phonesensor/MainActivity.kt
   cp ~/Downloads/phone-sensor/android/AndroidManifest.xml ~/AndroidStudioProjects/PhoneSensor/app/src/main/AndroidManifest.xml
   ```
   (home_marker.png is already in the project from v2. Marker width is set to 0.19 m for your print.)
2. Android Studio: Run.
3. Test remote control (phone on USB to the Mac, same Wi-Fi):
   ```
   source ~/rover-env/bin/activate
   cd ~/Downloads/phone-sensor/mac && python3 phone_viewer.py           # terminal 1
   cd ~/Downloads/phone-sensor/pi  && python3 phone_link.py --link wifi # terminal 2
   ```
   The app opens and starts streaming by itself. Ctrl+C in terminal 2 stops it.
   Close the app on the phone while it runs: phone_link opens it again within a few seconds.

Pi setup for later: `pi/PI_SETUP.md`.

# Earlier versions


## v2 upgrade from v1 (10 min)
1. Copy the new app code and the marker image into the project:
   ```
   cp ~/Downloads/phone-sensor/android/MainActivity.kt ~/AndroidStudioProjects/PhoneSensor/app/src/main/java/com/example/phonesensor/MainActivity.kt
   cp ~/Downloads/phone-sensor/marker/home_marker.png ~/AndroidStudioProjects/PhoneSensor/app/src/main/res/drawable/home_marker.png
   ```
2. Android Studio: Run (green triangle). No Gradle or manifest changes.
3. Print `marker/home_marker_PRINT_A4.pdf` at **100% / Actual size**. Measure the 10 cm line. If it is not 10.0 cm, the marker is the wrong size and distances will be off.
4. Tape it flat on a wall at chest height. That spot is home.

Screen colours: grey = not streaming, green = tracking, red = lost (slow down), blue = marker in view.

v2 test:
1. Mac: `python3 phone_viewer.py`
2. Stand 1 m from the marker, phone facing it. Tap START. Screen flashes blue: home is set (purple square on the map).
3. Walk a slow loop. Keep the screen green. If it goes red, stop and turn back slowly until green.
4. Come back and point the phone at the marker from about 1 m. Screen goes blue, the title shows `marker fixes N (last X m)`.
5. `last X m` = how much error had built up before the marker fixed it. Write it down with `tracking %` and `jumps`.


The phone becomes the rover's position sensor and sparse 3D scanner:
- **Position + heading** from ARCore, in metres, about 30 times a second
- **3D feature points** (x, y, z, confidence) about 5 times a second
- Sent over Wi-Fi (UDP port 5005) to the Mac now, to the Pi later. Same packets, no change.

```
android/MainActivity.kt      -> phone app code
android/activity_main.xml    -> phone app screen
mac/phone_viewer.py          -> live top-down map on the Mac
mac/fake_phone.py            -> fake phone, to test the viewer without the app
```

## A. Check the Mac viewer first (2 min)
```
source ~/rover-env/bin/activate
pip install matplotlib numpy
cd phone-sensor/mac
python3 phone_viewer.py          # Terminal 1, leave it open
python3 fake_phone.py            # Terminal 2
```
A rectangle path with walls of grey dots should draw itself. Close the window when done.

## B. Build the phone app in Android Studio (20 min)
1. **New Project → Empty Views Activity** (not "Empty Activity"). Settings:
   - Name: `PhoneSensor`
   - Package name: `com.minuszero.phonesensor`
   - Language: **Kotlin**, Minimum SDK: **API 24**, Build configuration language: **Kotlin DSL**
   - Finish, wait for "Gradle sync finished" at the bottom.
2. Open `app/build.gradle.kts`. Inside `dependencies { ... }` add:
   ```
   implementation("com.google.ar:core:1.45.0")
   ```
   Click **Sync Now**. (If it complains about the version, use the newest `com.google.ar:core` version it suggests.)
3. Open `app/src/main/AndroidManifest.xml`:
   - Above `<application`, add:
     ```xml
     <uses-permission android:name="android.permission.CAMERA" />
     <uses-permission android:name="android.permission.INTERNET" />
     <uses-feature android:name="android.hardware.camera.ar" android:required="true" />
     <uses-feature android:glEsVersion="0x00020000" android:required="true" />
     ```
   - Inside `<application ...>` (before `<activity`), add:
     ```xml
     <meta-data android:name="com.google.ar.core" android:value="required" />
     ```
   - In the `<activity android:name=".MainActivity"` tag, add:
     ```xml
     android:screenOrientation="portrait"
     android:configChanges="orientation|screenSize"
     ```
4. Replace **all** of `app/src/main/java/com/minuszero/phonesensor/MainActivity.kt` with `android/MainActivity.kt`.
5. Replace **all** of `app/src/main/res/layout/activity_main.xml` with `android/activity_main.xml`.
6. Phone plugged in (USB debugging on). Top toolbar device list → pick the **OPPO**. Click **Run ▶**.
7. On the phone: allow **Camera**. If asked to install/update ARCore, accept.

## C. First real test: walk a loop
1. Phone and Mac on the **same Wi-Fi** (or Mac joined to the phone's hotspot).
2. Mac: `python3 phone_viewer.py`. If macOS asks "accept incoming network connections" → **Allow**. Note the IP it prints.
3. Phone app: type that IP → **START**.
4. Move the phone slowly, pointed at a textured area, until the status says **TRACKING**.
5. Mark a start spot on the floor with tape. Walk a loop around the room or corridor holding the phone steady, camera forward, and return to the tape facing the same way.
6. Read the title: **travelled** and **distance from start**. Distance from start = drift error for that loop.
7. Do 3 loops. Also walk a measured straight 5 m line (tape measure) and compare with "travelled" to check scale.
8. Close the window: `phone_map.png` and `phone_map_path.csv` are saved. Keep them for the PPT.

## Status messages on the phone
| Message | Meaning | Fix |
|---|---|---|
| TRACKING | good | |
| PAUSED (INSUFFICIENT_FEATURES) | blank wall / floor | point at textured things |
| PAUSED (INSUFFICIENT_LIGHT) | too dark | more light |
| PAUSED (EXCESSIVE_MOTION) | moving too fast | slow down, turn gently |
| Camera not available | another app has the camera | close it |
| poses sent stays 0 | not streaming | press START, check the IP |

Viewer title stays "waiting for phone": wrong IP, different Wi-Fi, or macOS firewall blocking Python.

## Notes
- Viewer options: `--mode rover` when the phone is mounted low on the rover (changes which point heights count as walls), `--min-hits 3` to show fewer, surer points.
- The screen is black on purpose: the app skips drawing the camera image to save power and heat.
- Feature points appear only on textured surfaces. Blank walls give none; that is what the sweeping ToF sensor is for.

## v7: autonomous driving (move 1 m)

Two ESP32s, both on USB to the Mac:
- Motor ESP32  -> upload esp32/motor_auto/motor_auto.ino (BTS7960 pins unchanged; STOP line in on P27)
- Sensor ESP32 -> upload esp32/tof6/tof6.ino (6 lasers; STOP line out on P23)
- Wires between them: sensor P23 -> motor P27, sensor GND -> motor GND
- No sensor ESP32 yet? set USE_STOP_LINE = false in motor_auto.ino
- Cliff sensor pointing at the floor? set CLIFF_ON = true in tof6.ino

Run: ./start_mac.sh 0.25   (0.25 = camera height above the floor in m)
Then type in that terminal: calib (once), move 1, turn 90, move -0.3, goto x z, home, explore, stop, quit
Space in the brain window = stop. Logs: /tmp/depth_node.log /tmp/tof_bridge.log /tmp/phone_viewer.log

Test without the rover:  python3 brain/sim_rover.py --box   and   python3 brain/rover_brain.py --sim
Tuning flags: --speed 35 --turn-speed 40 --min-speed 25 --max-speed 60 --stop-dist 0.25 --inflate 0.22

## v8: phone + front 8x8 + left/right/back, full exploration

Sensor ESP32 -> upload esp32/sensors4/sensors4.ino
  FRONT 8x8: SDA 18, SCL 19, 3V3, GND      LEFT: SDA 22, SCL 23      RIGHT: SDA 25, SCL 26      BACK: SDA 32, SCL 33
  Small sensors: VIN -> ESP VIN (5V), GND -> common GND.   STOP wire: sensor GPIO 27 -> motor P27 (+ GND)
Check the sensors alone: python3 tof/heatmap_view.py   (r / c keys flip the heat map; put the result in rover.conf)

Measure your rover and fill in rover.conf (camera height, 8x8 below camera, sensor offsets).

Run: ./start_mac.sh            then type: calib (once), move 1, turn 90, explore, home, savemap, stop, quit
     ./start_mac.sh explore    explores straight away, saves the map in maps/, drives home

What's new
- The 8x8's 64 true distances scale the phone depth map (under 1 % error in tests, vs about 5-15 % from ARCore dots).
- The 8x8 also goes straight into the bird's-eye map, and its bottom rows watch for holes in the floor.
- Left/right keep the rover off walls; back stops reversing before it hits something.
- explore = frontier exploration: drives to the nearest edge of unknown space, repeats until nothing is left,
  saves the map (maps/explore_*.png), drives home.
- Status line every 2 s in the terminal (works headless on the Pi).
Simulator: python3 brain/sim_rover.py --world explore   +   python3 brain/rover_brain.py --sim --script "explore 8"

## v9: LiDAR-style map + black box
./view_all.sh   view only (motors never move): camera + depth, phone map, LiDAR-style map. + / - zoom the map.
./start_mac.sh  driving. Both record into recordings/<date_time>/:
  camera.mp4 (made when you stop), camera.mjpeg (raw, plays in VLC), frames.csv,
  log.csv (position, heading, every sensor, motor commands, 10x per second), zones.csv (8x8), map_*.png
Nothing is ever deleted. Recording pauses when the disk has under 2 GB free.
Make the video again later: python3 tools/blackbox.py --convert recordings/<folder>

## v10: Raspberry Pi, one command
See PI_SETUP.md. On the Pi:  bash pi/install.sh   (once), then
  ./start_pi.sh sim | view | explore [min] | (nothing = type commands)
Live page http://rover.local:8080 (3 views, STOP / HOME / SAVE MAP, recordings). Preflight checks everything
before anything moves. Black box to the SSD (PI_REC_ROOT in rover.conf). tools/depth_bench.py picks the depth setting.
