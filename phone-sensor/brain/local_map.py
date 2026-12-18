#!/usr/bin/env python3
"""
local_map.py : bird's-eye obstacle map + "which way to go". First piece of the rover's driving brain.

Input : 'S' scans from depth_node.py (UDP 5009): rover position, heading, and for each bearing the
        nearest obstacle at rover height (or "clear" / "not seen").
Map   : top-down grid, 5 cm cells, built over time from every scan using ARCore's position.
          each ray marks the cells it passes as FREE and the end cell as OBSTACLE.
          many scans vote, so one bad depth frame is outvoted. Old info slowly fades (people move).
Decide: from the rover, test directions -90..+90 deg with a rover-wide corridor:
          clear ahead           -> STRAIGHT
          blocked ahead         -> GO LEFT / GO RIGHT  (most room, prefer small turns)
          blocked everywhere    -> TURN AROUND
          obstacle very close   -> STOP
Window: rover-centred bird's-eye view, rover at the bottom pointing up.
          white = free, black = obstacle, grey = unknown, arrow = chosen direction.
Output: the decision as text over UDP 127.0.0.1:5010 (the motor bridge will read it later).

  python3 local_map.py
  python3 local_map.py --no-window     # Pi without screen: prints decisions
"""
import argparse
import math
import socket
import struct
import threading
import time

import cv2
import numpy as np

L_FREE, L_OCC, L_MIN, L_MAX = -0.4, 0.9, -2.0, 3.5


class Grid:
    def __init__(self, size_m=30.0, cell=0.05):
        self.cell = cell
        self.n = int(size_m / cell)
        self.L = np.zeros((self.n, self.n), np.float32)        # log-odds, 0 = unknown
        self.o = size_m / 2                                       # world (0,0) at the centre

    def idx(self, x, z):
        return int((x + self.o) / self.cell), int((z + self.o) / self.cell)

    def ray(self, x0, z0, ang, r, hit, clear_max):
        """Free along the ray, obstacle at its end (if hit)."""
        rr = min(r, clear_max)
        steps = max(1, int(rr / (self.cell * 0.5)))
        d = np.linspace(0, rr, steps, endpoint=False)
        xs = x0 + np.sin(ang) * d
        zs = z0 - np.cos(ang) * d
        ix = ((xs + self.o) / self.cell).astype(int)
        iz = ((zs + self.o) / self.cell).astype(int)
        ok = (ix >= 0) & (ix < self.n) & (iz >= 0) & (iz < self.n)
        cells = np.unique(np.stack([iz[ok], ix[ok]], 1), axis=0)
        if hit:   # do not clear the last cell before the obstacle (depth noise)
            ex, ez = self.idx(x0 + np.sin(ang) * r, z0 - np.cos(ang) * r)
            cells = cells[(np.abs(cells[:, 0] - ez) > 1) | (np.abs(cells[:, 1] - ex) > 1)]
        self.L[cells[:, 0], cells[:, 1]] += L_FREE
        if hit:
            ex, ez = self.idx(x0 + np.sin(ang) * r, z0 - np.cos(ang) * r)
            if 0 <= ex < self.n and 0 <= ez < self.n:
                self.L[ez, ex] += L_OCC

    def clamp_and_fade(self, fade):
        np.clip(self.L, L_MIN, L_MAX, out=self.L)
        self.L *= fade

    def occupied(self, x, z):
        ix, iz = ((x + self.o) / self.cell).astype(int), ((z + self.o) / self.cell).astype(int)
        ok = (ix >= 0) & (ix < self.n) & (iz >= 0) & (iz < self.n)
        out = np.zeros(len(x), np.int8)                           # 0 unknown, 1 free, 2 occupied
        Lv = self.L[iz[ok], ix[ok]]
        out[ok] = np.where(Lv > 0.8, 2, np.where(Lv < -0.4, 1, 0))
        return out


def corridor_clearance(g, x, z, ang, half_w, max_d, step=0.05):
    """Distance the rover (width 2*half_w) can drive at world angle `ang` before an obstacle.
    Also returns how much of that corridor is known-free (0..1)."""
    d = np.arange(0.0, max_d + 1e-6, step)
    best, known = max_d, 0.0
    for off in (-half_w, 0.0, half_w):
        xs = x + np.sin(ang) * d + np.cos(ang) * off
        zs = z - np.cos(ang) * d + np.sin(ang) * off
        st = g.occupied(xs, zs)
        hit = np.where(st == 2)[0]
        reach = d[hit[0]] if len(hit) else max_d
        best = min(best, reach)
        n = max(1, int(reach / step))
        known += (st[:n] == 1).mean() / 3.0
    return best, known


def decide(g, pose, args):
    x, z, yaw = pose
    angles = np.arange(-90, 91, 10)
    res = []
    for a in angles:
        c, k = corridor_clearance(g, x, z, yaw + math.radians(a), args.half_width, args.look)
        # more room is better, small turns preferred, unknown space slightly penalised
        score = min(c, args.look) - 0.6 * abs(a) / 90.0 - 0.3 * (1.0 - k)
        res.append((a, c, k, score))
    ahead = min(r[1] for r in res if abs(r[0]) <= 10)
    if ahead < args.stop_dist:
        best = max(res, key=lambda r: r[3])
        return ("STOP", 0, ahead, res) if best[1] < args.go_dist else (turn_word(best[0]), best[0], ahead, res)
    if ahead >= args.go_dist:
        return "STRAIGHT", 0, ahead, res
    best = max(res, key=lambda r: r[3])
    if best[1] < args.go_dist:
        return "TURN AROUND", 180, ahead, res
    return turn_word(best[0]), best[0], ahead, res


def turn_word(a):
    return "STRAIGHT" if a == 0 else (f"GO LEFT {abs(a)} deg" if a < 0 else f"GO RIGHT {a} deg")


class ScanRx:
    def __init__(self, port):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("0.0.0.0", port))
        self.lock = threading.Lock()
        self.q = []
        threading.Thread(target=self.run, daemon=True).start()

    def run(self):
        while True:
            d, _ = self.sock.recvfrom(65535)
            if d[:1] != b"S" or len(d) < 25:
                continue
            ts, x, z, yaw, n = struct.unpack_from("<q3fi", d, 1)
            br = np.frombuffer(d, "<f4", n * 2, 25).reshape(-1, 2)
            with self.lock:
                self.q.append(((x, z, yaw), br.copy()))

    def take(self):
        with self.lock:
            q, self.q = self.q, []
            return q


def render(g, pose, decision, args, px=500):
    """Rover-centred view: rover near the bottom, heading up, `args.view` m wide."""
    x, z, yaw = pose
    mpp = args.view / px                                          # metres per pixel
    u0, v0 = px / 2, px * 0.75
    c, s = math.cos(yaw), math.sin(yaw)
    # output pixel (u, v) -> world: right = (u-u0)*mpp, fwd = (v0-v)*mpp
    # wx = x + fwd*sin(yaw) + right*cos(yaw) ; wz = z - fwd*cos(yaw) + right*sin(yaw)
    # grid col = (wx + o)/cell, row = (wz + o)/cell
    k = mpp / g.cell
    M = np.array([
        [c * k, -s * k, (x + g.o) / g.cell - (u0 * c - v0 * s) * k],
        [s * k, c * k, (z + g.o) / g.cell - (u0 * s + v0 * c) * k]], np.float32)
    p = 1.0 / (1.0 + np.exp(-g.L))
    img8 = (255 * (1.0 - p)).astype(np.uint8)
    view = cv2.warpAffine(img8, M, (px, px), flags=cv2.INTER_NEAREST | cv2.WARP_INVERSE_MAP,
                          borderMode=cv2.BORDER_CONSTANT, borderValue=128)
    view = cv2.cvtColor(view, cv2.COLOR_GRAY2BGR)
    for r in (1, 2, 3):
        cv2.circle(view, (int(u0), int(v0)), int(r / mpp), (200, 170, 120), 1)
        cv2.putText(view, f"{r} m", (int(u0) + 4, int(v0 - r / mpp) + 14), cv2.FONT_HERSHEY_SIMPLEX,
                    0.4, (200, 170, 120), 1)
    word, ang, ahead, res = decision
    for a, cl, _, _ in res:                                       # candidate corridors
        e = (int(u0 + math.sin(math.radians(a)) * cl / mpp), int(v0 - math.cos(math.radians(a)) * cl / mpp))
        cv2.line(view, (int(u0), int(v0)), e, (0, 200, 0) if cl >= args.go_dist else (0, 0, 220), 1)
    hw = args.half_width / mpp                                    # rover body
    cv2.rectangle(view, (int(u0 - hw), int(v0 - hw)), (int(u0 + hw), int(v0 + hw)), (255, 120, 0), 2)
    if word not in ("STOP", "TURN AROUND"):
        a = math.radians(ang)
        e = (int(u0 + math.sin(a) * 1.2 / mpp), int(v0 - math.cos(a) * 1.2 / mpp))
        cv2.arrowedLine(view, (int(u0), int(v0)), e, (255, 0, 255), 4, tipLength=0.2)
    col = (0, 0, 255) if word in ("STOP", "TURN AROUND") else (255, 0, 255)
    pad = np.zeros((60, px, 3), np.uint8)
    cv2.putText(pad, word, (10, 35), cv2.FONT_HERSHEY_SIMPLEX, 1.0, col, 2)
    cv2.putText(pad, f"clear ahead {ahead:.2f} m", (10, 54), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (220, 220, 220), 1)
    return np.vstack([pad, view])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=5009)
    ap.add_argument("--out", default="127.0.0.1:5010", help="decision goes here (motor bridge later)")
    ap.add_argument("--half-width", type=float, default=0.15, help="half the rover width + margin, m")
    ap.add_argument("--stop-dist", type=float, default=0.35, help="STOP if closer than this ahead, m")
    ap.add_argument("--go-dist", type=float, default=0.9, help="a direction is OK if this clear, m")
    ap.add_argument("--look", type=float, default=2.5, help="how far ahead to check, m")
    ap.add_argument("--clear-max", type=float, default=2.5, help="mark free up to this along clear rays, m")
    ap.add_argument("--fade", type=float, default=0.995, help="per-scan memory fade (1 = never forget)")
    ap.add_argument("--view", type=float, default=5.0, help="window width in metres")
    ap.add_argument("--no-window", action="store_true")
    args = ap.parse_args()

    g = Grid()
    rx = ScanRx(args.port)
    out = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    oh, op = args.out.split(":")
    pose, decision, last_word, n_scans = None, None, None, 0
    print("bird's-eye map: waiting for scans on UDP", args.port)
    while True:
        for (x, z, yaw), br in rx.take():
            for b, r in br:
                if r < 0:
                    continue                                       # not seen
                ang = yaw + math.radians(b)
                if r >= 90:
                    g.ray(x, z, ang, args.clear_max, False, args.clear_max)   # clear as far as we trust
                else:
                    g.ray(x, z, ang, r, True, args.clear_max)
            g.clamp_and_fade(args.fade)
            pose = (x, z, yaw)
            n_scans += 1
        if pose is not None:
            decision = decide(g, pose, args)
            word = decision[0]
            out.sendto(f"{word}|{decision[1]}|{decision[2]:.2f}".encode(), (oh, int(op)))
            if args.no_window and word != last_word:
                print(f"{time.strftime('%H:%M:%S')}  {word:16s} clear ahead {decision[2]:.2f} m  scans {n_scans}",
                      flush=True)
            last_word = word
        if not args.no_window:
            if pose is not None:
                cv2.imshow("MINUSZERO bird's-eye", render(g, pose, decision, args))
            if cv2.waitKey(50) & 0xFF == ord("q"):
                break
        else:
            time.sleep(0.05)


if __name__ == "__main__":
    main()
