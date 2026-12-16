#!/usr/bin/env python3
"""
sim_rover.py : a fake rover for testing rover_brain.py without hardware.

It pretends to be the phone (position), depth_node (scans) and the laser sensors, and obeys
"V <left%> <right%>" motor commands like the motor ESP32.

  python3 sim_rover.py --box          # room with a box 0.6 m ahead
  python3 rover_brain.py --sim        # in another terminal
"""
import argparse
import math
import socket
import struct
import threading
import time

import numpy as np


def walls(args):
    w = [((-2.0, 1.0), (2.0, 1.0)), ((2.0, 1.0), (2.0, -4.0)), ((2.0, -4.0), (-2.0, -4.0)), ((-2.0, -4.0), (-2.0, 1.0))]
    if args.box:   # 0.5 m wide box, 0.6 m ahead, slightly right of centre
        bx, bz, s = 0.05, -0.85, 0.25
        w += [((bx - s, bz + s), (bx + s, bz + s)), ((bx + s, bz + s), (bx + s, bz - s)),
              ((bx + s, bz - s), (bx - s, bz - s)), ((bx - s, bz - s), (bx - s, bz + s))]
    return w


def cast(W, x, z, ang, maxr=4.0):
    dx, dz = math.sin(ang), -math.cos(ang)
    best = None
    for (ax, az), (bx, bz) in W:
        ex, ez = bx - ax, bz - az
        den = dx * ez - dz * ex
        if abs(den) < 1e-9:
            continue
        t = ((ax - x) * ez - (az - z) * ex) / den
        u = ((ax - x) * dz - (az - z) * dx) / den
        if t > 0 and 0 <= u <= 1 and (best is None or t < best):
            best = t
    return best if best is not None and best < maxr else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--box", action="store_true")
    ap.add_argument("--invert-b", action="store_true", help="pretend the right motors are wired backwards")
    ap.add_argument("--vmax", type=float, default=0.8, help="m/s at 100%")
    ap.add_argument("--deadband", type=float, default=15, help="% below which wheels don't turn")
    ap.add_argument("--slip", type=float, default=0.9, help="real speed / ideal speed")
    ap.add_argument("--seconds", type=float, default=60)
    args = ap.parse_args()
    W = walls(args)
    state = dict(x=0.0, z=0.0, yaw=0.0, a=0.0, b=0.0, t_cmd=0.0)
    lock = threading.Lock()

    def rx():
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.bind(("127.0.0.1", 5020))
        while True:
            d = s.recv(256).decode(errors="ignore").split()
            if d and d[0] == "V" and len(d) == 3:
                with lock:
                    state["a"], state["b"], state["t_cmd"] = float(d[1]), float(d[2]), time.time()
            elif d and d[0] in ("STOP", "ESTOP"):
                with lock:
                    state["a"] = state["b"] = 0.0
    threading.Thread(target=rx, daemon=True).start()
    out = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rng = np.random.default_rng(0)
    t_end = time.time() + args.seconds
    last, last_scan, last_las = time.time(), 0.0, 0.0
    while time.time() < t_end:
        now = time.time()
        dt, last = now - last, now
        with lock:
            a, b = state["a"], state["b"]
            if now - state["t_cmd"] > 0.4:                       # motor ESP32 watchdog
                a = b = 0.0
        if args.invert_b:
            b = -b
        sp = lambda p: 0.0 if abs(p) < args.deadband else p / 100 * args.vmax * args.slip
        vl, vr = sp(a), sp(b)
        v, w = (vl + vr) / 2, (vl - vr) / 0.30                    # left faster -> turn right
        x, z, yaw = state["x"], state["z"], state["yaw"]
        nx, nz = x + v * math.sin(yaw) * dt, z - v * math.cos(yaw) * dt
        hit = cast(W, x, z, yaw if v >= 0 else yaw + math.pi, 1.0)
        if hit is None or hit > 0.12 + abs(v) * dt:                # walls stop the rover
            state["x"], state["z"] = nx, nz
        state["yaw"] = (yaw + w * dt + math.pi) % (2 * math.pi) - math.pi
        x, z, yaw = state["x"], state["z"], state["yaw"]
        q = (0.0, math.sin(-yaw / 2), 0.0, math.cos(-yaw / 2))   # phone pose quaternion
        out.sendto(b"P" + struct.pack("<qbb7f", int(now * 1e9), 0, 0, x, 0.0, z, *q), ("127.0.0.1", 5015))
        if now - last_scan > 0.2:                                  # depth scan, +-25 deg like the phone
            last_scan = now
            br = []
            for bdeg in np.arange(-39, 40, 2.0):
                if abs(bdeg) > 25:
                    br.append((bdeg, -1.0))
                    continue
                r = cast(W, x, z, yaw + math.radians(bdeg))
                br.append((bdeg, 99.0 if r is None else r * (1 + rng.normal(0, 0.04))))
            arr = np.array(br, "<f4")
            out.sendto(b"S" + struct.pack("<q3fi", int(now * 1e9), x, z, yaw, len(arr)) + arr.tobytes(),
                       ("127.0.0.1", 5009))
        if now - last_las > 0.04:                                  # 3 front lasers + side + cliff
            last_las = now
            las = []
            for bdeg in (-20, 0, 20):
                r = cast(W, x, z, yaw + math.radians(bdeg), 1.2)
                las.append(0.0 if r is None else r)
            for bdeg in (-90, 90):
                r = cast(W, x, z, yaw + math.radians(bdeg), 1.2)
                las.append(0.0 if r is None else r)
            las.append(0.08)                                       # cliff: floor 8 cm away
            safe = 0 if any(0.03 < r < 0.15 for r in las[:3]) else 1
            out.sendto(b"T" + struct.pack("<7f", *las, float(safe)), ("127.0.0.1", 5012))
        time.sleep(0.02)
    print(f"sim end: x={state['x']:.3f} z={state['z']:.3f} yaw={math.degrees(state['yaw']):.1f}")


if __name__ == "__main__":
    main()
