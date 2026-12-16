"""Pretends to be the phone: walks a 4 m x 2 m corridor loop and sends the same packets.
Use it to check the viewer works before the real app:
  python3 phone_viewer.py          (window 1)
  python3 fake_phone.py            (window 2)
"""
import argparse
import math
import random
import socket
import struct
import time


def quat_yaw(yaw):
    # rotation about +Y (up); yaw 0 = looking along -Z
    return 0.0, math.sin(yaw / 2), 0.0, math.cos(yaw / 2)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ip", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=5005)
    ap.add_argument("--seconds", type=float, default=20)
    a = ap.parse_args()
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    # rectangle path: forward 4 m, left 2 m, back 4 m, right 2 m
    corners = [(0, 0), (0, -4), (-2, -4), (-2, 0), (0, 0)]
    walls = []
    for x in [x * 0.05 for x in range(-60, 21)]:
        for z in [z * 0.05 for z in range(-100, 21)]:
            if abs(x - 0.8) < 0.03 or abs(x + 2.8) < 0.03 or abs(z - 0.8) < 0.03 or abs(z + 4.8) < 0.03:
                walls.append((x, z))
    ts0 = int(time.time() * 1e9)
    s.sendto(b"R" + struct.pack("<q", ts0), (a.ip, a.port))          # new run
    s.sendto(b"M" + struct.pack("<q3f", ts0, 0.0, 0.0, 0.5), (a.ip, a.port))   # marker seen at start
    t0 = time.time()
    seg_t = a.seconds / 4
    fixed = False
    while (el := time.time() - t0) < a.seconds:
        i = min(int(el / seg_t), 3)
        f = (el - i * seg_t) / seg_t
        (x0, z0), (x1, z1) = corners[i], corners[i + 1]
        x, z = x0 + (x1 - x0) * f, z0 + (z1 - z0) * f
        drift = 0.0 if fixed else 0.05 * el          # fake drift grows until the marker fixes it
        x += drift
        if el > a.seconds * 0.95 and not fixed:
            fixed = True
            s.sendto(b"M" + struct.pack("<q3f", int(time.time() * 1e9), drift, 0.0, 0.5), (a.ip, a.port))
        lost = 0.45 * a.seconds < el < 0.5 * a.seconds  # fake tracking loss
        yaw = math.atan2(-(x1 - x0), -(z1 - z0))
        qx, qy, qz, qw = quat_yaw(yaw)
        ts = int(time.time() * 1e9)
        s.sendto(b"P" + struct.pack("<qbb7f", ts, 1 if lost else 0, 3 if lost else 0, x, 0.0, z, qx, qy, qz, qw), (a.ip, a.port))
        if int(el * 30) % 6 == 0 and not lost:
            pts = random.sample(walls, 200)
            body = b"".join(struct.pack("<4f", px + random.gauss(0, 0.02), random.uniform(-0.5, 0.5),
                                        pz + random.gauss(0, 0.02), 0.8) for px, pz in pts)
            s.sendto(b"C" + struct.pack("<qi", ts, len(pts)) + body, (a.ip, a.port))
        time.sleep(1 / 30)
    print("fake phone done")


if __name__ == "__main__":
    main()
