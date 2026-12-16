#!/usr/bin/env python3
"""
phone_link.py : makes the phone plug and play for the rover.

Runs on the Pi (or the Mac for testing). Nobody touches the phone:
  1. waits for the phone on USB (adb)
  2. keeps its screen on while powered, wakes it
  3. sets up the network link
       --link usb  : USB tethering over the same cable (Pi only; macOS has no driver for it)
       --link wifi : phone and computer on the same Wi-Fi / phone hotspot
  4. opens the PhoneSensor app
  5. sends START to the app (UDP 5006); the app streams back to this computer on UDP 5005
  6. watchdog: PING every second; no reply or no new poses -> START again -> relaunch the app
  7. Ctrl+C / service stop -> sends STOP

Other programs on the Pi (HC-12 handler, the brain) can pause/resume the phone by sending
"start" or "stop" as UDP text to 127.0.0.1:5007.

The data itself (port 5005) is left free for the map / ROS node / phone_viewer.py.

Examples:
  python3 phone_link.py --link wifi          # Mac test, phone on USB for adb + same Wi-Fi
  python3 phone_link.py --link usb           # on the Pi, one USB cable
"""
import argparse
import re
import signal
import socket
import subprocess
import sys
import time

PKG = "com.example.phonesensor"
ACT = PKG + "/.MainActivity"
CMD_PORT = 5006
DATA_PORT = 5005
CTRL_PORT = 5007


def log(*a):
    print(time.strftime("%H:%M:%S"), *a, flush=True)


def adb(*args, timeout=10):
    try:
        r = subprocess.run(["adb", *args], capture_output=True, text=True, timeout=timeout)
        return r.returncode, (r.stdout + r.stderr).strip()
    except FileNotFoundError:
        log("adb not found. Pi: sudo apt install adb   Mac: brew install --cask android-platform-tools")
        sys.exit(1)
    except subprocess.TimeoutExpired:
        return 1, "timeout"


def wait_for_phone():
    """Block until exactly one authorised phone is on adb."""
    warned = False
    while True:
        _, out = adb("devices")
        lines = [l.split() for l in out.splitlines()[1:] if l.strip()]
        ok = [l[0] for l in lines if len(l) > 1 and l[1] == "device"]
        if ok:
            log("phone found:", ok[0])
            return ok[0]
        if any(len(l) > 1 and l[1] == "unauthorized" for l in lines) and not warned:
            log("phone says unauthorized: on the phone tap 'Allow USB debugging', tick 'Always allow'")
            warned = True
        time.sleep(2)


def prepare_phone():
    adb("shell", "svc", "power", "stayon", "usb")        # screen stays on while USB powered
    adb("shell", "input", "keyevent", "KEYCODE_WAKEUP")
    adb("shell", "wm", "dismiss-keyguard")                # works when the phone has no screen lock


def phone_ips():
    """{interface: ip} from the phone."""
    _, out = adb("shell", "ip", "-4", "-o", "addr")
    ips = {}
    for m in re.finditer(r"^\d+:\s+(\S+)\s+inet\s+([\d.]+)/", out, re.M):
        if not m.group(2).startswith("127."):
            ips[m.group(1)] = m.group(2)
    return ips


def link_ip(mode):
    """Phone IP to talk to, for the chosen link. Turns tethering on if needed."""
    for attempt in range(20):
        ips = phone_ips()
        if mode == "wifi":
            ip = ips.get("wlan0") or next((v for k, v in ips.items() if k.startswith(("wlan", "ap", "swlan"))), None)
        else:
            ip = next((v for k, v in ips.items() if k.startswith(("rndis", "usb", "ncm"))), None)
            if not ip and attempt in (0, 8):
                log("turning on USB tethering")
                adb("shell", "svc", "usb", "setFunctions", "rndis")
        if ip:
            return ip
        if attempt == 5 and mode == "usb":
            log("tethering not up yet. If it never comes: phone Settings > Hotspot & tethering > USB tethering ON")
        time.sleep(2)
    return None


def launch_app():
    adb("shell", "am", "start", "-n", ACT)


def restart_app():
    log("restarting the app")
    adb("shell", "am", "force-stop", PKG)
    time.sleep(1)
    launch_app()
    time.sleep(4)


class Link:
    def __init__(self, phone_ip):
        self.phone_ip = phone_ip
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.settimeout(0.8)
        self.want_stream = True

    def send(self, text):
        self.sock.sendto(text.encode(), (self.phone_ip, CMD_PORT))
        try:
            data, _ = self.sock.recvfrom(256)
            p = data.decode().split()
            if p and p[0] == "PONG" and len(p) >= 5:
                return dict(streaming=p[1] == "1", state=p[2], poses=int(p[3]), fixes=int(p[4]))
        except (socket.timeout, ValueError, UnicodeDecodeError):
            pass
        return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--link", choices=["usb", "wifi"], default="usb")
    ap.add_argument("--phone-ip", help="skip detection and use this phone IP")
    ap.add_argument("--no-adb", action="store_true", help="phone not on USB: only send commands (wifi)")
    args = ap.parse_args()

    if not args.no_adb:
        wait_for_phone()
        prepare_phone()
    ip = args.phone_ip or (None if args.no_adb else link_ip(args.link))
    if not ip:
        log("could not find the phone's IP for", args.link, "link. Use --phone-ip")
        sys.exit(1)
    log(f"phone IP ({args.link}):", ip)
    if not args.no_adb:
        launch_app()
        time.sleep(4)

    link = Link(ip)
    ctrl = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    ctrl.bind(("127.0.0.1", CTRL_PORT))
    ctrl.setblocking(False)

    def stop(*_):
        log("stopping phone stream")
        link.send("STOP")
        sys.exit(0)
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)

    last_poses, stale, misses = -1, 0, 0
    while True:
        try:                                              # pause / resume from other Pi programs
            msg = ctrl.recv(64).decode().strip().lower()
            if msg in ("start", "stop"):
                link.want_stream = msg == "start"
                log("control:", msg)
        except BlockingIOError:
            pass

        st = link.send("PING")
        if st is None:
            misses += 1
            if misses in (3, 6):
                log("no reply from app, relaunching")
                if not args.no_adb:
                    launch_app()
            if misses >= 10 and not args.no_adb:
                restart_app()
                misses = 0
            time.sleep(1)
            continue
        misses = 0

        if link.want_stream and not st["streaming"]:
            log("sending START")
            link.send("START")
        elif not link.want_stream and st["streaming"]:
            link.send("STOP")

        if st["streaming"]:
            stale = stale + 1 if st["poses"] == last_poses else 0
            if stale >= 5 and not args.no_adb:
                log("poses not moving (camera stuck?)")
                restart_app()
                stale = 0
        last_poses = st["poses"]
        print(f"\r  {'STREAMING' if st['streaming'] else 'idle':9s} {st['state']:8s} "
              f"poses {st['poses']:7d}  marker fixes {st['fixes']}   ", end="", flush=True)
        time.sleep(1)


if __name__ == "__main__":
    main()
