#!/usr/bin/env python3
"""
tof_bridge.py : ESP32 laser sensors (USB serial) -> depth_node.py (UDP 5011) + rover_brain.py (UDP 5012).
Mac now, Pi later. With 2 ESP32s plugged in, it finds the sensor one by itself (the one sending T, lines).

  python3 tof_bridge.py                  # finds the ESP32 port by itself
  python3 tof_bridge.py --port /dev/cu.usbserial-0001

Shows the live readings. Close the Arduino Serial Monitor / screen first (the port can only be open once).
"""
import argparse
import glob
import socket
import struct
import sys
import time

try:
    import serial
except ImportError:
    print("pip install pyserial")
    sys.exit(1)


PATTERNS = ("/dev/cu.usbserial*", "/dev/cu.SLAB*", "/dev/cu.wchusbserial*", "/dev/ttyUSB*", "/dev/ttyACM*")


def all_ports():
    out = []
    for pat in PATTERNS:
        out += sorted(glob.glob(pat))
    return out


def find_port(baud, tag="T,", seconds=3.0):
    """The ESP32 whose lines start with `tag` (opening a port resets the ESP32, so wait for it to boot)."""
    for p in all_ports():
        try:
            with serial.Serial(p, baud, timeout=0.3, exclusive=True) as ser:
                t0 = time.time()
                while time.time() - t0 < seconds:
                    if ser.readline().decode(errors="ignore").startswith(tag):
                        return p
        except (serial.SerialException, OSError):
            continue          # busy (the other program has it) or gone
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--out", default="127.0.0.1:5011,127.0.0.1:5012", help="comma-separated host:port list")
    a = ap.parse_args()
    outs = [(h, int(p)) for h, p in (x.split(":") for x in a.out.split(","))]
    out = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    while True:
        port = a.port or find_port(a.baud)
        if not port:
            print("waiting for the sensor ESP32 on USB ...", flush=True)
            time.sleep(2)
            continue
        try:
            ser = serial.Serial(port, a.baud, timeout=1, exclusive=True)
            print("reading", port, flush=True)
            n, t0 = 0, time.time()
            while True:
                line = ser.readline().decode(errors="ignore").strip()
                if line.startswith("#"):
                    print(line, flush=True)
                    continue
                if not line.startswith("T,"):
                    continue
                parts = line.split(",")[2:]
                try:
                    mm = [int(x) for x in parts]
                except ValueError:
                    continue
                safe = None
                if len(mm) == 7:                       # tof6 with STOP line: last value = safe flag
                    safe, mm = mm[6], mm[:6]
                m = [x / 1000.0 if x > 0 else (0.0 if x == 0 else -1.0) for x in mm]
                vals = m + ([float(safe)] if safe is not None else [])
                pkt = b"T" + struct.pack(f"<{len(vals)}f", *vals)
                for o in outs:
                    out.sendto(pkt, o)
                n += 1
                if time.time() - t0 > 0.25:
                    shown = "   ".join(f"{i + 1}: " + ("--   " if v <= 0 else f"{v:.2f} m") for i, v in enumerate(m))
                    if safe is not None:
                        shown += "   SAFE" if safe else "   STOP-LINE"
                    print(f"\r{shown}   ({n / (time.time() - t0):.0f}/s)   ", end="", flush=True)
                    n, t0 = 0, time.time()
        except serial.SerialException as e:
            print("\nserial problem:", e, "(is the Serial Monitor / screen still open?)", flush=True)
            time.sleep(2)


if __name__ == "__main__":
    main()
