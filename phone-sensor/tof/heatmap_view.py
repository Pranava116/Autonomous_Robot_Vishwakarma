#!/usr/bin/env python3
"""
heatmap_view.py : live view of all 4 sensors from the sensor ESP32 (sensors4.ino).

  Left   : front 8x8 heat map (red = close, blue = far, grey = no reading), numbers in cm
  Right  : top view of the rover with the left / right / back distances

  python3 tof/heatmap_view.py                 # finds the ESP32 by itself
  python3 tof/heatmap_view.py --port /dev/cu.usbserial-0001

Keys:  r = flip rows   c = flip columns   (use these if the heat map is upside down / mirrored)
       q = quit
Close the Arduino Serial Monitor first (only one program can use the port).
"""
import argparse
import glob
import socket
import struct
import sys
import time

import cv2
import numpy as np

try:
    import serial
except ImportError:
    print("pip install pyserial")
    sys.exit(1)

PATTERNS = ("/dev/cu.usbserial*", "/dev/cu.SLAB*", "/dev/cu.wchusbserial*", "/dev/ttyUSB*", "/dev/ttyACM*")
MAX_MM = 4000       # colour scale for the 8x8
SIDE_MAX_MM = 1200  # colour scale for the small sensors


def find_port(baud):
    for pat in PATTERNS:
        for p in sorted(glob.glob(pat)):
            try:
                with serial.Serial(p, baud, timeout=0.3, exclusive=True) as ser:
                    t0 = time.time()
                    while time.time() - t0 < 4:
                        l = ser.readline().decode(errors="ignore")
                        if l.startswith(("T,", "Z,", "# MINUSZERO sensors4")):
                            return p
            except (serial.SerialException, OSError):
                continue
    return None


def colour(mm, max_mm):
    """near = red, far = blue, no reading = grey (BGR)."""
    if mm is None or mm < 0:
        return (90, 90, 90)
    if mm == 0:
        return (130, 60, 0)                       # nothing in range = deep blue
    v = 255 - int(np.clip(mm / max_mm, 0, 1) * 255)
    return tuple(int(x) for x in cv2.applyColorMap(np.uint8([[v]]), cv2.COLORMAP_JET)[0, 0])


def label(mm):
    if mm is None or mm < 0:
        return "--"
    if mm == 0:
        return "far"
    return f"{mm / 10:.0f}"


def draw(z, side, safe, flip_r, flip_c, rate, port):
    W, H = 1000, 620
    img = np.full((H, W, 3), 25, np.uint8)
    # ---- 8x8 heat map
    cs = 52
    x0, y0 = 30, 70
    cv2.putText(img, "FRONT 8x8  (cm)", (x0, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (230, 230, 230), 2)
    g = np.array(z, dtype=float).reshape(8, 8) if z is not None else np.full((8, 8), -1.0)
    if flip_r:
        g = g[::-1]
    if flip_c:
        g = g[:, ::-1]
    for r in range(8):
        for c in range(8):
            v = int(g[r, c])
            p1 = (x0 + c * cs, y0 + r * cs)
            p2 = (p1[0] + cs - 2, p1[1] + cs - 2)
            cv2.rectangle(img, p1, p2, colour(v, MAX_MM), -1)
            t = label(v)
            (tw, th), _ = cv2.getTextSize(t, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)
            cv2.putText(img, t, (p1[0] + (cs - tw) // 2, p1[1] + (cs + th) // 2),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    valid = g[g > 0]
    info = f"closest {valid.min() / 10:.0f} cm" if valid.size else "closest --"
    cv2.putText(img, info, (x0, y0 + 8 * cs + 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (230, 230, 230), 2)
    cv2.putText(img, f"r/c = flip rows/cols  (now rows {'flipped' if flip_r else 'normal'}, cols {'flipped' if flip_c else 'normal'})",
                (x0, y0 + 8 * cs + 58), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (160, 160, 160), 1)
    # colour scale
    for i in range(200):
        cv2.line(img, (x0 + i * 2, H - 20), (x0 + i * 2, H - 8), colour(int(i / 200 * MAX_MM) + 1, MAX_MM), 2)
    cv2.putText(img, "near", (x0, H - 26), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (200, 200, 200), 1)
    cv2.putText(img, "4 m", (x0 + 380, H - 26), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (200, 200, 200), 1)

    # ---- rover top view
    cx, cy = 760, 290
    rw, rh = 120, 170
    cv2.putText(img, "ROVER (top view)", (cx - 105, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (230, 230, 230), 2)
    cv2.rectangle(img, (cx - rw // 2, cy - rh // 2), (cx + rw // 2, cy + rh // 2), (120, 120, 120), 2)
    cv2.putText(img, "front", (cx - 24, cy - rh // 2 + 22), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)
    # front wedge coloured by the 8x8 closest value
    fmin = int(valid.min()) if valid.size else -1
    pts = np.array([[cx, cy - rh // 2], [cx - 70, cy - rh // 2 - 110], [cx + 70, cy - rh // 2 - 110]], np.int32)
    cv2.fillPoly(img, [pts], colour(fmin, MAX_MM))
    cv2.putText(img, label(fmin), (cx - 18, cy - rh // 2 - 40), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)

    def bar(p1, p2, mm, text_at):
        cv2.rectangle(img, p1, p2, colour(mm, SIDE_MAX_MM), -1)
        cv2.putText(img, label(mm) + ("" if mm is None or mm <= 0 else " cm"), text_at,
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)

    L, R, B = side
    bar((cx - rw // 2 - 110, cy - 25), (cx - rw // 2 - 10, cy + 25), L, (cx - rw // 2 - 108, cy + 50))
    cv2.putText(img, "LEFT", (cx - rw // 2 - 90, cy - 32), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)
    bar((cx + rw // 2 + 10, cy - 25), (cx + rw // 2 + 110, cy + 25), R, (cx + rw // 2 + 14, cy + 50))
    cv2.putText(img, "RIGHT", (cx + rw // 2 + 35, cy - 32), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)
    bar((cx - 40, cy + rh // 2 + 10), (cx + 40, cy + rh // 2 + 80), B, (cx + 48, cy + rh // 2 + 50))
    cv2.putText(img, "BACK", (cx - 20, cy + rh // 2 + 100), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)

    s_txt, s_col = ("SAFE", (60, 200, 60)) if safe == 1 else (("STOP", (40, 40, 230)) if safe == 0 else ("--", (150, 150, 150)))
    cv2.putText(img, s_txt, (cx - 40, H - 60), cv2.FONT_HERSHEY_SIMPLEX, 1.1, s_col, 3)
    cv2.putText(img, f"{port}  {rate:.0f} frames/s", (cx - 140, H - 20), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (160, 160, 160), 1)
    return img


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--udp", type=int, help="read from tof_bridge.py on this UDP port instead of USB")
    a = ap.parse_args()
    if a.udp:
        return run_udp(a.udp)
    port = a.port or find_port(a.baud)
    if not port:
        print("No sensor ESP32 found. Is sensors4.ino uploaded and the Serial Monitor closed?")
        sys.exit(1)
    ser = serial.Serial(port, a.baud, timeout=0.05, exclusive=True)
    print("reading", port)
    z, side, safe = None, (None, None, None), None
    flip_r = flip_c = False
    frames, t0, rate = 0, time.time(), 0.0
    while True:
        for _ in range(50):
            line = ser.readline().decode(errors="ignore").strip()
            if not line:
                break
            if line.startswith("#"):
                print(line)
            elif line.startswith("T,"):
                p = line.split(",")
                if len(p) >= 6:
                    try:
                        side = tuple(int(x) for x in p[2:5])
                        safe = int(p[5])
                    except ValueError:
                        pass
            elif line.startswith("Z,"):
                p = line.split(",")[2:]
                if len(p) == 64:
                    try:
                        z = [int(x) for x in p]
                        frames += 1
                    except ValueError:
                        pass
        if time.time() - t0 > 1:
            rate, frames, t0 = frames / (time.time() - t0), 0, time.time()
        cv2.imshow("MINUSZERO sensors", draw(z, side, safe, flip_r, flip_c, rate, port))
        k = cv2.waitKey(15) & 0xFF
        if k == ord("q"):
            break
        if k == ord("r"):
            flip_r = not flip_r
        if k == ord("c"):
            flip_c = not flip_c


def run_udp(port):
    """Same window, data from tof_bridge.py (metres) so the USB port stays with the bridge."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", port))
    sock.settimeout(0.02)
    mm = lambda v: int(v * 1000) if v > 0 else (0 if v == 0 else -1)
    z, side, safe = None, (None, None, None), None
    flip_r = flip_c = False
    frames, t0, rate = 0, time.time(), 0.0
    while True:
        try:
            while True:
                d, _ = sock.recvfrom(1024)
                if d[:1] == b"Z" and len(d) >= 257:
                    z = [mm(v) for v in struct.unpack_from("<64f", d, 1)]
                    frames += 1
                elif d[:1] == b"T" and len(d) == 17:
                    v = struct.unpack_from("<4f", d, 1)
                    side, safe = tuple(mm(x) for x in v[:3]), int(v[3])
        except socket.timeout:
            pass
        if time.time() - t0 > 1:
            rate, frames, t0 = frames / (time.time() - t0), 0, time.time()
        cv2.imshow("MINUSZERO sensors", draw(z, side, safe, flip_r, flip_c, rate, f"UDP {port}"))
        k = cv2.waitKey(15) & 0xFF
        if k == ord("q"):
            break
        if k == ord("r"):
            flip_r = not flip_r
        if k == ord("c"):
            flip_c = not flip_c


if __name__ == "__main__":
    main()
