#!/usr/bin/env python3
"""
tof_bridge.py : sensor ESP32 (USB serial) -> depth_node.py (UDP 5011) + rover_brain.py (UDP 5012).
Mac now, Pi later. With 2 ESP32s plugged in, it finds the sensor one by itself.

ESP32 lines (sensors4.ino):
  T,<ms>,<left>,<right>,<back>,<safe>   mm      ->  UDP  b"T" + 4 float32  (metres; 0 = nothing, -1 = error; safe 1/0)
  Z,<ms>,<64 values>                    mm      ->  UDP  b"Z" + 64 float32 (metres; -1 = no reading)
Old tof6 lines (6 lasers + safe) are still passed through as before.

  python3 tof_bridge.py                  # finds the ESP32 port by itself
  python3 tof_bridge.py --port /dev/cu.usbserial-0001
Close the Arduino Serial Monitor first (the port can only be open once).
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


def find_port(baud, seconds=4.0):
    """The ESP32 that prints T, / Z, lines (opening a port resets the ESP32, so wait for it to boot)."""
    for p in all_ports():
        try:
            with serial.Serial(p, baud, timeout=0.3, exclusive=True) as ser:
                t0 = time.time()
                while time.time() - t0 < seconds:
                    if ser.readline().decode(errors="ignore").startswith(("T,", "Z,", "# MINUSZERO sensors")):
                        return p
        except (serial.SerialException, OSError):
            continue          # busy (the other program has it) or gone
    return None


def mm_to_m(x):
    return x / 1000.0 if x > 0 else (0.0 if x == 0 else -1.0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--out", default="127.0.0.1:5011,127.0.0.1:5012", help="comma-separated host:port list")
    ap.add_argument("--quiet", action="store_true", help="no live readout (for running as a service)")
    a = ap.parse_args()
    outs = [(h, int(p)) for h, p in (x.split(":") for x in a.out.split(","))]
    out = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def send(pkt):
        for o in outs:
            out.sendto(pkt, o)

    while True:
        port = a.port or find_port(a.baud)
        if not port:
            print("waiting for the sensor ESP32 on USB ...", flush=True)
            time.sleep(2)
            continue
        try:
            ser = serial.Serial(port, a.baud, timeout=1, exclusive=True)
            print("reading", port, flush=True)
            side, safe, zmin, nz = None, None, None, 0
            n_t = n_z = 0
            t0 = time.time()
            while True:
                line = ser.readline().decode(errors="ignore").strip()
                if line.startswith("#"):
                    print(line, flush=True)
                    continue
                if line.startswith("Z,"):
                    p = line.split(",")[2:]
                    if len(p) != 64:
                        continue
                    try:
                        z = [mm_to_m(int(v)) for v in p]
                    except ValueError:
                        continue
                    send(b"Z" + struct.pack("<64f", *z))
                    good = [v for v in z if v > 0]
                    zmin, nz = (min(good) if good else None), len(good)
                    n_z += 1
                elif line.startswith("T,"):
                    try:
                        mm = [int(v) for v in line.split(",")[2:]]
                    except ValueError:
                        continue
                    if len(mm) == 4:                               # sensors4: left, right, back, safe
                        side, safe = [mm_to_m(v) for v in mm[:3]], mm[3]
                        send(b"T" + struct.pack("<4f", *side, float(safe)))
                    elif len(mm) in (6, 7):                        # old tof6
                        s = mm[6] if len(mm) == 7 else None
                        m = [mm_to_m(v) for v in mm[:6]]
                        vals = m + ([float(s)] if s is not None else [])
                        send(b"T" + struct.pack(f"<{len(vals)}f", *vals))
                    else:
                        continue
                    n_t += 1
                if not a.quiet and time.time() - t0 > 0.3:
                    f = lambda v: "--  " if v is None or v < 0 else ("far " if v == 0 else f"{v:.2f}")
                    s = f"front 8x8: {nz:2d}/64 ok, closest {f(zmin)} m"
                    if side:
                        s += f"   left {f(side[0])}  right {f(side[1])}  back {f(side[2])}"
                    if safe is not None:
                        s += "   SAFE" if safe else "   STOP-LINE"
                    dt = time.time() - t0
                    print(f"\r{s}   ({n_z / dt:.0f} 8x8/s, {n_t / dt:.0f} T/s)   ", end="", flush=True)
                    n_t = n_z = 0
                    t0 = time.time()
        except serial.SerialException as e:
            print("\nserial problem:", e, "(is the Serial Monitor / screen still open?)", flush=True)
            time.sleep(2)


if __name__ == "__main__":
    main()
