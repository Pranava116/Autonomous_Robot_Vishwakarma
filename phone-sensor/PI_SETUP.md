# MINUSZERO rover on the Raspberry Pi

Goal: SSH into the Pi, type ONE command, the rover explores by itself, maps the place, records
everything (black box), and comes back. You watch it live on your phone or laptop.

    ./start_pi.sh explore

Works on a Pi 4 / Pi 5 with 4 GB.

---------------------------------------------------------------------------------------------
## 1. SD card (once)
1. Raspberry Pi Imager -> **Raspberry Pi OS (64-bit)** (Lite is fine, no desktop needed).
2. Click the gear / "Edit settings" before writing:
   - hostname: `rover`
   - username: `pi`, a password you remember
   - Wi-Fi: the same Wi-Fi your laptop uses
   - Services: **enable SSH** (password)
3. Put the card in the Pi, power it, wait ~1 minute.

From the Mac:

    ssh pi@rover.local

(If `rover.local` doesn't work: find the Pi's IP in your router / hotspot list and use `ssh pi@<ip>`.)

## 2. The code (once, then `git pull` for updates)

    sudo apt-get update && sudo apt-get install -y git
    git clone https://github.com/<you>/<your-repo>.git
    cd <your-repo>/phone-sensor          # or wherever the phone-sensor folder sits in your repo

Private repo? GitHub asks for a username + a **personal access token** (not your password):
GitHub -> Settings -> Developer settings -> Personal access tokens -> generate one with "repo".

Later updates (after you push from the Mac):

    cd ~/<your-repo> && git pull

## 3. Install (once, ~10 minutes)

    bash pi/install.sh
    sudo reboot

This installs Python packages, adb (for the phone), tmux, the depth models, and gives your user
access to the USB serial ports.

## 4. SSD for the black box (once)
Plug the SSD into a **blue USB 3 port**. Then:

    lsblk -f

Find the SSD (e.g. `sda1`, size matches your SSD). **If it already has files you want, don't format it.**
To format it (ERASES it) as ext4:

    sudo mkfs.ext4 -L rover-ssd /dev/sda1

Mount it at boot:

    sudo mkdir -p /mnt/ssd
    echo 'LABEL=rover-ssd /mnt/ssd ext4 defaults,nofail 0 2' | sudo tee -a /etc/fstab
    sudo mount -a
    sudo mkdir -p /mnt/ssd/recordings && sudo chown -R pi:pi /mnt/ssd

In `rover.conf` set:

    PI_REC_ROOT=/mnt/ssd/recordings

Nothing is ever deleted automatically. Recording pauses (and says so) below 2 GB free.

## 5. Phone (once)
1. Phone: Settings -> About phone -> tap "Build number" 7 times -> Developer options ->
   **USB debugging ON**.
2. Plug the phone into the Pi. On the phone tap **"Allow"** (tick "Always allow from this computer").
3. Check on the Pi: `adb devices` must show the phone as `device`.

The phone talks to the Pi over **USB tethering** on that same cable (`phone_link.py` turns it on).
If it never comes up: phone Settings -> Hotspot & tethering -> **USB tethering ON**.
Your SSH over Wi-Fi keeps working.

## 6. Pick the depth setting for this Pi (once)

    source ~/rover-env/bin/activate
    python3 tools/depth_bench.py

It prints frames per second for each model and size, and the line to put in `rover.conf`
(`DEPTH_MODEL=...`, `DEPTH_SIZE=...`). About 2 fps is enough: the 8x8 gives the true distances.
If the CPU goes above ~75 C, add a heatsink / fan.

## 7. Wiring on the rover

| Device | Goes to |
|---|---|
| Sensor ESP32 | Pi USB |
| Motor ESP32 | Pi USB |
| Phone | Pi USB (data + charging) |
| STOP wire | sensor ESP32 **GPIO 27** -> motor ESP32 **P27**, plus **GND to GND** |
| Pi power | its own 5 V supply (Pi 5: the 27 W one) |
| Motors | bench supply (wired) |

Measure the rover and fill in `rover.conf` (camera height, 8x8 below the camera, sensor positions).

## 8. Test in this order

**a) Simulator (no hardware, nothing moves):**

    ./start_pi.sh sim

Open the live page (address printed at the top) on your phone. You should see the map build up,
"map complete", and the simulated rover driving home. Ctrl+C to stop.

**b) Real hardware, VIEW ONLY (motors never move):**

    ./start_pi.sh view

The preflight table must turn all `[OK ]`. Walk the rover around by hand; check the 3 views on the page.
If the preflight shows `[!! ] 8x8 height`, fix CAM_HEIGHT / TOF_DOWN in rover.conf (otherwise the
floor looks like an obstacle and the rover won't drive).

**c) Wheels OFF the ground:**

    ./start_pi.sh

then type `move 0.3`. Wheels should spin forward and stop. Type `quit`.

**d) On the floor, 1.5 m clear ahead:**

    ./start_pi.sh

type `calib` (learns which way the motors turn, once), then `move 1` with a tape measure.

**e) Autonomous:**

    ./start_pi.sh explore            (or: ./start_pi.sh explore 5   for 5 minutes)

## 9. While it runs
- Live page: `http://rover.local:8080` -> 3 views, status, **STOP**, **HOME**, **SAVE MAP**, recordings.
- It runs inside **tmux**: if SSH drops, the rover keeps going.
  - get back to it: `tmux attach -t rover`
  - leave it running and close SSH: **Ctrl+B**, then **D**
- Stop: **STOP** on the page, or `stop` / Ctrl+C in the terminal. If anything crashes, the motor ESP32
  stops the motors by itself within 0.4 s, and the STOP wire stops them if something is close in front.

## 10. Getting the recordings to the Mac
Each run is one folder: `camera.mp4`, `log.csv` (position, heading, every sensor, motor commands,
10 x per second), `zones.csv` (8x8), `map_*.png`, `explore_*.png`, plus the logs of every program.

- From the live page: click the files to download them.
- Or from the Mac:

      scp -r pi@rover.local:/mnt/ssd/recordings/<folder> ~/Downloads/

## 11. Start at boot (later, optional)
`pi/rover.service` starts it in VIEW mode at boot (instructions inside the file). Not enabled by default.

## Problems
| You see | Do |
|---|---|
| `phone position: no data from the phone` | `adb devices` shows it? Phone unlocked once, app installed, USB tethering on |
| `front 8x8 / sensors: no data` | sensor ESP32 plugged in? `ls /dev/ttyUSB*`; look at `<recording>/tof_bridge.log` |
| `motor ESP32: not found on USB` | plugged in? both ESP32s show in `ls /dev/ttyUSB*`? |
| `STOP wire: says STOP` | something within 15 cm in front, or the GPIO 27 / GND wire is loose |
| `depth from camera: no depth scans` | `<recording>/depth_node.log`; model downloaded? |
| live page doesn't open | use the IP printed at the top instead of rover.local |
| `Permission denied` on /dev/ttyUSB0 | you didn't reboot after install.sh |
