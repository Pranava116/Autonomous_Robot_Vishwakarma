#!/usr/bin/env python3
"""
rover_brain.py : MINUSZERO autonomous driving. Type a command, the rover does it.

Commands (type in this terminal, Enter):
  move 1          drive 1 m forward (avoids obstacles on the way)      move -0.3   back up 0.3 m (straight, slow)
  turn 90         turn in place 90 deg right (-90 = left)
  goto 1.5 -2     drive to x=1.5, z=-2 in the map (start point = 0,0; straight ahead at start = -z)
  home            drive back to the start point
  explore [min]   map the whole place on its own, then come home (default 10 min)
  calib           find out which way the motors spin (do this once, rover on the floor, 1 m free ahead)
  stop            stop now (also: Space in the window)
  quit

Inputs : phone position (UDP 5015, forwarded by phone_viewer.py), depth scans (UDP 5009, depth_node.py),
         lasers (UDP 5012, tof_bridge.py)
Motors : motor ESP32 over USB ("V <left%> <right%>"), found automatically. --sim drives sim_rover.py instead.
Distance is measured by the phone (ARCore), so wheel slip does not fool it.
"""
import argparse
import csv
import heapq
import shutil
import signal
import json
import math
import os
import queue
import socket
import struct
import sys
import threading
import time

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import local_map as lm                                      # noqa: E402  (bird's-eye grid + drawing)
import sensors as sn                                        # noqa: E402  (8x8 + side + back sensors)
import lidar_view as lv                                     # noqa: E402  (LiDAR-style live map window)

CALIB_FILE = os.path.join(HERE, "motor_calib.json")


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def yaw_from_quat(qx, qy, qz, qw):
    """Heading of the phone camera: 0 = start direction (-Z), + = turned right."""
    fx = -(2 * (qx * qz + qy * qw))
    fz = -(1 - 2 * (qx * qx + qy * qy))
    return math.atan2(fx, -fz)


# ----------------------------------------------------------------------------- inputs
class Inputs:
    def __init__(self):
        self.lock = threading.Lock()
        self.pose = None              # (x, z, yaw)
        self.tracking = False
        self.t_pose = 0.0
        self.zone = None              # front 8x8: 64 values, metres (-1 = no reading)
        self.t_zone = 0.0
        self.side = None              # [left, right, back] metres (0 = nothing, -1 = error)
        self.safe_line = None
        self.t_side = 0.0
        self.scans = queue.Queue()
        self.t_scan = 0.0
        self.resets = 0

    def start(self, args):
        for port, fn in ((args.pose_port, self.rx_pose), (args.scan_port, self.rx_scan),
                         (args.laser_port, self.rx_laser)):
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.bind(("127.0.0.1", port))
            threading.Thread(target=self.loop, args=(s, fn), daemon=True).start()

    @staticmethod
    def loop(sock, fn):
        while True:
            d, _ = sock.recvfrom(65535)
            try:
                fn(d)
            except struct.error:
                pass

    def rx_pose(self, d):
        if d[:1] == b"R":
            with self.lock:
                self.resets += 1
            return
        if d[:1] != b"P" or len(d) < 39:
            return
        _, st, _, x, y, z, qx, qy, qz, qw = struct.unpack_from("<qbb7f", d, 1)
        with self.lock:
            self.pose = (x, z, yaw_from_quat(qx, qy, qz, qw))
            self.tracking = st == 0
            self.t_pose = time.time()

    def rx_scan(self, d):
        if d[:1] == b"S" and len(d) >= 25:
            _, x, z, yaw, n = struct.unpack_from("<q3fi", d, 1)
            br = np.frombuffer(d, "<f4", n * 2, 25).reshape(-1, 2).copy()
            self.scans.put(((x, z, yaw), br))
            self.t_scan = time.time()

    def rx_laser(self, d):
        if d[:1] == b"Z" and len(d) >= 1 + 64 * 4:
            v = np.frombuffer(d, "<f4", 64, 1).astype(float)
            with self.lock:
                self.zone, self.t_zone = v, time.time()
        elif d[:1] == b"T" and len(d) >= 1 + 4 * 4:
            v = np.frombuffer(d, "<f4", (len(d) - 1) // 4, 1).astype(float)
            if len(v) == 4:                                       # sensors4: left, right, back, safe
                with self.lock:
                    self.side, self.safe_line, self.t_side = v[:3], bool(v[3]), time.time()

    def get(self):
        with self.lock:
            fresh = self.pose is not None and time.time() - self.t_pose < 0.5
            now = time.time()
            las = dict(zone=self.zone if now - self.t_zone < 0.5 else None,
                       side=self.side if now - self.t_side < 0.5 else None)
            if las["zone"] is None and las["side"] is None:
                las = None
            return self.pose, (self.tracking and fresh), las, self.safe_line


# ----------------------------------------------------------------------------- motors
class SerialMotor:
    """Motor ESP32 over USB. Finds the port that prints 'S,' status lines."""

    def __init__(self, port, baud=115200):
        import serial
        self.serial = serial
        self.port, self.baud = port, baud
        self.ser = None
        self.status = {}
        self.lock = threading.Lock()
        threading.Thread(target=self.reader, daemon=True).start()

    def find(self):
        import glob
        pats = ("/dev/cu.usbserial*", "/dev/cu.SLAB*", "/dev/cu.wchusbserial*", "/dev/ttyUSB*", "/dev/ttyACM*")
        for p in [x for pat in pats for x in sorted(glob.glob(pat))]:
            try:
                ser = self.serial.Serial(p, self.baud, timeout=0.3, exclusive=True)
            except (self.serial.SerialException, OSError):
                continue
            t0 = time.time()
            while time.time() - t0 < 3.0:
                if ser.readline().decode(errors="ignore").startswith("S,"):
                    return ser
            ser.close()
        return None

    def reader(self):
        while True:
            try:
                if self.ser is None:
                    self.ser = self.serial.Serial(self.port, self.baud, timeout=0.3, exclusive=True) if self.port else self.find()
                    if self.ser is None:
                        print("[motor] waiting for the motor ESP32 on USB ...", flush=True)
                        time.sleep(2)
                        continue
                    print(f"[motor] connected on {self.ser.port}", flush=True)
                line = self.ser.readline().decode(errors="ignore").strip()
                if line.startswith("S,"):
                    p = line.split(",")
                    if len(p) >= 9:
                        with self.lock:
                            self.status = dict(armed=p[1] == "1", active=p[2] == "1", estop=p[3] == "1",
                                               fault=p[4] == "1", line_ok=p[5] == "1", a=int(p[6]),
                                               b=int(p[7]), reason=p[8], t=time.time())
            except (self.serial.SerialException, OSError, ValueError):
                print("[motor] USB lost, reconnecting ...", flush=True)
                self.ser = None
                time.sleep(1)

    def send(self, text):
        try:
            if self.ser is not None:
                self.ser.write((text + "\n").encode())
        except (self.serial.SerialException, OSError):
            self.ser = None

    def get_status(self):
        with self.lock:
            return dict(self.status)


class NoMotor:
    """Viewing only: the motors are never touched."""

    def send(self, text):
        pass

    def get_status(self):
        return dict(armed=False, active=False, estop=False, fault=False, line_ok=True, a=0, b=0,
                    reason="NO-MOTOR", t=time.time())


class SimMotor:
    """Talks to sim_rover.py instead of the real ESP32."""

    def __init__(self, port=5020):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.addr = ("127.0.0.1", port)
        self.status = dict(armed=True, active=False, estop=False, fault=False, line_ok=True, a=0, b=0,
                           reason="SIM", t=time.time())

    def send(self, text):
        self.sock.sendto(text.encode(), self.addr)

    def get_status(self):
        self.status["t"] = time.time()
        return dict(self.status)


# ----------------------------------------------------------------------------- planning
def plan_path(g, start, goal, args):
    """A* on the bird's-eye grid. Obstacles are grown by the rover's half width. Unknown space is allowed
    (costs a bit more). Returns a list of world (x, z) points, or None."""
    r = args.plan_radius
    sx, sz = start
    x0, z0 = min(sx, goal[0]) - r, min(sz, goal[1]) - r
    i0, k0 = g.idx(x0, z0)
    n_x = int((max(sx, goal[0]) + r - x0) / g.cell) + 1
    n_z = int((max(sz, goal[1]) + r - z0) / g.cell) + 1
    i0, k0 = max(0, i0), max(0, k0)
    L = g.L[k0:k0 + n_z, i0:i0 + n_x]
    occ = (L > 0.8).astype(np.uint8)
    rad = max(1, int(round(args.inflate / g.cell)))
    occ = cv2.dilate(occ, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * rad + 1, 2 * rad + 1)))
    unknown = (np.abs(L) <= 0.4)
    H, W = occ.shape

    def cell(x, z):
        return int((z + g.o) / g.cell) - k0, int((x + g.o) / g.cell) - i0

    s, t = cell(sx, sz), cell(*goal)
    if not (0 <= t[0] < H and 0 <= t[1] < W):
        return None
    cv2.circle(occ, (s[1], s[0]), rad, 0, -1)               # the rover's own spot is never "blocked"
    if occ[t]:                                               # goal inside an obstacle: nearest free cell
        ys, xs = np.where(occ == 0)
        if not len(ys):
            return None
        j = np.argmin((ys - t[0]) ** 2 + (xs - t[1]) ** 2)
        if math.hypot(ys[j] - t[0], xs[j] - t[1]) * g.cell > 0.35:
            return None
        t = (int(ys[j]), int(xs[j]))
    nb = [(-1, 0, 1), (1, 0, 1), (0, -1, 1), (0, 1, 1), (-1, -1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (1, 1, 1.414)]
    best = {s: 0.0}
    prev = {}
    pq = [(0.0, s)]
    while pq:
        f, c = heapq.heappop(pq)
        if c == t:
            break
        gc = best[c]
        for dy, dx, w in nb:
            n = (c[0] + dy, c[1] + dx)
            if not (0 <= n[0] < H and 0 <= n[1] < W) or occ[n]:
                continue
            ng = gc + w * (1.6 if unknown[n] else 1.0)
            if ng < best.get(n, 1e18):
                best[n] = ng
                prev[n] = c
                heapq.heappush(pq, (ng + math.hypot(n[0] - t[0], n[1] - t[1]), n))
    if t not in prev and t != s:
        return None
    pts, c = [], t
    while c != s:
        pts.append(c)
        c = prev[c]
    pts.reverse()
    return [((i0 + c[1] + 0.5) * g.cell - g.o, (k0 + c[0] + 0.5) * g.cell - g.o) for c in pts[::2]] + \
           [goal if not occ[cell(*goal)] else ((i0 + t[1] + 0.5) * g.cell - g.o, (k0 + t[0] + 0.5) * g.cell - g.o)]


# ----------------------------------------------------------------------------- brain
class Brain:
    def __init__(self, args, motor, inputs):
        self.a, self.motor, self.inp = args, motor, inputs
        self.g = lm.Grid()
        self.mission = None
        self.path = None
        self.cmd_q = queue.Queue()
        self.msg = "ready: type a command (move 1, turn 90, home, calib, stop)"
        self.last_cmd = (0, 0)
        self.inv = {"a": False, "b": False}
        if os.path.exists(CALIB_FILE):
            try:
                self.inv.update(json.load(open(CALIB_FILE)))
            except (OSError, ValueError):
                pass
        self.done_event = threading.Event()
        self.trail = []                                          # where the rover has been (for the saved map)

    def note_pose(self, pose):
        if pose is not None and (not self.trail or math.hypot(pose[0] - self.trail[-1][0], pose[1] - self.trail[-1][1]) > 0.05):
            self.trail.append(pose[:2])

    def save_map(self, tag="map", fixed_name=False):
        """Whole explored area as a picture: white = free, black = wall, grey = unknown, red = path."""
        g = self.g
        known = np.abs(g.L) > 0.4
        if not known.any():
            return None
        ys, xs = np.where(known)
        pad = 20
        k0, k1 = max(0, ys.min() - pad), min(g.L.shape[0], ys.max() + pad)
        i0, i1 = max(0, xs.min() - pad), min(g.L.shape[1], xs.max() + pad)
        sub = g.L[k0:k1, i0:i1]
        img = np.full(sub.shape + (3,), 150, np.uint8)
        img[sub < -0.4] = (255, 255, 255)
        img[sub > 0.8] = (20, 20, 20)
        sc = 4
        img = cv2.resize(img, None, fx=sc, fy=sc, interpolation=cv2.INTER_NEAREST)
        to = lambda wx, wz: (int(((wx + g.o) / g.cell - i0) * sc), int(((wz + g.o) / g.cell - k0) * sc))
        step = 0.5                                               # grid every 0.5 m, labels every 1 m (from the start point)
        wx0, wx1 = i0 * g.cell - g.o, i1 * g.cell - g.o
        wz0, wz1 = k0 * g.cell - g.o, k1 * g.cell - g.o
        for gx in np.arange(math.ceil(wx0 / step) * step, wx1, step):
            u = to(gx, 0)[0]
            cv2.line(img, (u, 0), (u, img.shape[0]), (200, 160, 120) if abs(gx % 1) < 1e-6 else (220, 200, 180), 1)
            if abs(gx % 1) < 1e-6:
                cv2.putText(img, f"{gx:+.0f}m", (u + 2, img.shape[0] - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (150, 90, 40), 1)
        for gz in np.arange(math.ceil(wz0 / step) * step, wz1, step):
            v = to(0, gz)[1]
            cv2.line(img, (0, v), (img.shape[1], v), (200, 160, 120) if abs(gz % 1) < 1e-6 else (220, 200, 180), 1)
            if abs(gz % 1) < 1e-6:
                cv2.putText(img, f"{-gz:+.0f}m", (2, v - 3), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (150, 90, 40), 1)
        wall = (sub > 0.8)
        wall_img = cv2.resize(wall.astype(np.uint8), None, fx=sc, fy=sc, interpolation=cv2.INTER_NEAREST)
        img[wall_img > 0] = (20, 20, 20)                         # walls on top of the grid
        if len(self.trail) > 1:
            cv2.polylines(img, [np.array([to(*p) for p in self.trail], np.int32)], False, (0, 0, 230), 2)
        cv2.circle(img, to(0.0, 0.0), 8, (0, 170, 0), -1)
        cv2.putText(img, "start", (to(0.0, 0.0)[0] + 10, to(0.0, 0.0)[1]), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 120, 0), 1)
        m_w = (i1 - i0) * g.cell
        cv2.putText(img, f"MINUSZERO map  {m_w:.1f} x {(k1 - k0) * g.cell:.1f} m  ({time.strftime('%H:%M')})",
                    (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1)
        os.makedirs(self.a.map_dir, exist_ok=True)
        path = os.path.join(self.a.map_dir, f"{tag}.png" if fixed_name else f"{tag}_{time.strftime('%Y%m%d_%H%M%S')}.png")
        cv2.imwrite(path, img)
        if not fixed_name:
            self.say(f"map saved: {path}")
        return path

    def say(self, m):
        self.msg = m
        print(f"{time.strftime('%H:%M:%S')}  {m}", flush=True)

    # ---- map updates
    def update_map(self, pose, las):
        while not self.inp.scans.empty():
            (x, z, yaw), br = self.inp.scans.get()
            for b, r in br:
                if r < 0:
                    continue
                ang = yaw + math.radians(b)
                if r >= 90:
                    self.g.ray(x, z, ang, self.a.clear_max, False, self.a.clear_max)
                else:
                    self.g.ray(x, z, ang, r, True, self.a.clear_max)
            self.g.clamp_and_fade(self.a.fade)
        sn.insert(self.g, pose, las, self.a)                     # 8x8 + side + back straight into the map

    # ---- motor output
    def drive(self, left, right):
        """left/right in %, applies dead band, limits and calibration."""
        def shape(v):
            if abs(v) < 1:
                return 0
            v = max(-self.a.max_speed, min(self.a.max_speed, v))
            return int(math.copysign(max(abs(v), self.a.min_speed), v))
        L, R = shape(left), shape(right)
        a = -L if self.inv["a"] else L
        b = -R if self.inv["b"] else R
        self.last_cmd = (L, R)
        self.motor.send(f"V {a} {b}")

    def stop(self):
        self.last_cmd = (0, 0)
        self.motor.send("V 0 0")

    def front_min(self, las):
        return sn.front_min(las, self.a)

    # ---- commands
    def handle(self, line, pose):
        p = line.strip().lower().split()
        if not p:
            return
        c = p[0]
        try:
            if c == "stop":
                self.mission = None
                self.stop()
                self.say("stopped")
            elif c == "savemap":
                self.save_map("map")
            elif c == "quit":
                self.save_map("map")
                self.mission = None
                self.stop()
                self.motor.send("STOP")
                self.done_event.set()
            elif pose is None:
                self.say("no phone position yet: is the phone streaming and TRACKING?")
            elif c == "move":
                d = float(p[1])
                x, z, yaw = pose
                tgt = (x + d * math.sin(yaw), z - d * math.cos(yaw))
                self.start_mission(dict(kind="reverse" if d < 0 else "goto", target=tgt, start=(x, z),
                                        dist=abs(d), name=f"move {d:g} m"))
            elif c == "turn":
                ang = math.radians(float(p[1]))
                self.start_mission(dict(kind="turn", yaw=wrap(pose[2] + ang), name=f"turn {p[1]} deg"))
            elif c == "goto":
                self.start_mission(dict(kind="goto", target=(float(p[1]), float(p[2])), start=pose[:2],
                                        dist=None, name=f"goto {p[1]} {p[2]}"))
            elif c == "home":
                self.start_mission(dict(kind="goto", target=(0.0, 0.0), start=pose[:2], dist=None, name="home"))
            elif c == "explore":
                mins = float(p[1]) if len(p) > 1 else self.a.explore_min
                self.start_mission(dict(kind="explore", name="explore", t_end=time.time() + 60 * mins,
                                        target=None, start=pose[:2], dist=None, bad=[], spin=None,
                                        home_after=self.a.explore_home))
            elif c == "calib":
                self.start_mission(dict(kind="calib", name="calib", step=0, start=pose))
            else:
                self.say(f"unknown command: {line.strip()}")
        except (IndexError, ValueError):
            self.say(f"bad command: {line.strip()}")

    def start_mission(self, m):
        self.motor.send("ARM")
        m.update(t0=time.time(), last_plan=0.0, stuck_ref=None, stuck_t=time.time(), fails=0, recover_until=0.0)
        self.mission = m
        self.path = None
        self.say(f"start: {m['name']}")

    def finish(self, text):
        self.stop()
        self.mission = None
        self.path = None
        self.say(text)

    # ---- one control step (20 Hz)
    def step(self, pose, tracking, las, safe_line):
        m = self.mission
        if m is None:
            return
        if not tracking:
            self.stop()
            self.msg = "waiting: phone tracking lost (go slow, point at textured stuff)"
            return
        if las is None or las.get("zone") is None:                # sensor ESP32 silent: never drive blind
            self.stop()
            self.msg = "waiting: no data from the sensor ESP32 (press its EN button / check its USB)"
            return
        x, z, yaw = pose
        st = self.motor.get_status()
        if st.get("estop") or st.get("fault"):
            self.finish(f"motor ESP32 says {st.get('reason')}: mission cancelled")
            return
        fmin = self.front_min(las)
        if time.time() < m["recover_until"]:                    # backing up after getting stuck
            back = sn.side_dist(las, 2)
            if back is not None and back < self.a.back_stop:
                m["recover_until"] = 0.0                         # something behind: don't back into it
            else:
                self.drive(-self.a.min_speed, -self.a.min_speed)
                return

        if m["kind"] == "turn":
            e = wrap(m["yaw"] - yaw)
            if abs(e) < math.radians(self.a.yaw_tol):
                self.finish(f"done: {m['name']} (heading error {math.degrees(e):+.1f} deg)")
                return
            s = self.a.turn_speed * (1.0 if abs(e) > math.radians(25) else 0.7)
            self.drive(s if e > 0 else -s, -s if e > 0 else s)
            return

        if m["kind"] == "calib":
            return self.calib_step(m, pose)

        if m["kind"] == "explore":
            return self.explore_step(m, pose, las, fmin)

        if m["kind"] == "reverse":
            moved = math.hypot(x - m["start"][0], z - m["start"][1])
            if moved >= m["dist"] - self.a.goal_tol:
                self.finish(f"done: {m['name']} (moved {moved:.2f} m)")
                return
            back = sn.side_dist(las, 2)
            if back is not None and back < self.a.back_stop:
                self.finish(f"stopped reversing: something {back:.2f} m behind (moved {moved:.2f} m)")
                return
            self.drive(-self.a.min_speed, -self.a.min_speed)
            self.msg = f"reversing {moved:.2f}/{m['dist']:.2f} m" + (f", back clear {back:.2f} m" if back else "")
            return

        # ---- goto (also "move")
        r = self.goto_step(m, pose, las, fmin)
        if r == "done":
            self.finish(f"done: {m['name']}  travelled {m['travelled']:.2f} m, {m['err'] * 100:.0f} cm from the target")
        elif r is not None:
            self.finish(r)

    def goto_step(self, m, pose, las, fmin):
        """Drive along a planned path to m['target']. Returns None (still going), 'done', or a failure text."""
        x, z, yaw = pose
        tx, tz = m["target"]
        err = math.hypot(tx - x, tz - z)
        along_done = False
        if m["dist"] is not None:                               # "move": stop when the distance is covered
            sx, sz = m["start"]
            dx0, dz0 = tx - sx, tz - sz
            along_done = ((x - sx) * dx0 + (z - sz) * dz0) / max(1e-6, m["dist"]) >= m["dist"] - self.a.goal_tol
        tol = m.get("tol", self.a.goal_tol)
        if err < tol or (along_done and err < 0.25):
            m["travelled"], m["err"] = math.hypot(x - m["start"][0], z - m["start"][1]), err
            return "done"
        now = time.time()
        if self.path is None or now - m["last_plan"] > self.a.replan:
            m["last_plan"] = now
            self.path = plan_path(self.g, (x, z), (tx, tz), self.a)
            if self.path is None:
                m["fails"] += 1
                self.stop()
                if m["fails"] > 6:
                    return "cannot find a way to the target: blocked"
                self.msg = "no path yet: waiting for the map to clear"
                return None
        # pure pursuit: aim at a point a little way along the path
        look = None
        for px, pz in self.path:
            if math.hypot(px - x, pz - z) >= self.a.lookahead:
                look = (px, pz)
                break
        if look is None:
            look = (tx, tz)
        want = math.atan2(look[0] - x, -(look[1] - z))
        e = wrap(want - yaw)
        if fmin is not None and fmin < self.a.stop_dist and abs(e) < math.radians(30):
            self.stop()                                          # laser says too close: re-plan around it
            ahead_x, ahead_z = x + fmin * math.sin(yaw), z - fmin * math.cos(yaw)
            i, k = self.g.idx(ahead_x, ahead_z)
            self.g.L[max(0, k - 2):k + 3, max(0, i - 2):i + 3] = 3.0
            self.path = None
            self.msg = f"obstacle {fmin:.2f} m ahead: re-planning"
            m["blocked"] = m.get("blocked", 0) + 1
            if err < 0.45:                                       # target is right behind the obstacle
                m["travelled"], m["err"] = math.hypot(x - m["start"][0], z - m["start"][1]), err
                self.say(f"{m['name']}: something {fmin:.2f} m ahead sits on the target, stopping here")
                return "done"
            if m["blocked"] > 40:                                # 2 s stuck facing it: back off, try another way
                m["blocked"] = 0
                m["fails"] += 1
                m["recover_until"] = now + 0.5
                if m["fails"] > 6:
                    return "blocked by an obstacle every way it tried"
            return None
        m["blocked"] = 0
        if abs(e) > math.radians(35):                            # big turn first, in place
            s = self.a.turn_speed
            self.drive(s if e > 0 else -s, -s if e > 0 else s)
            self.msg = f"{m['name']}: turning to the path ({math.degrees(e):+.0f} deg)"
            return None
        v = self.a.speed
        if fmin is not None and fmin < self.a.slow_dist:
            v *= 0.6
        if err < 0.3:
            v *= 0.7
        lft, rgt = sn.side_dist(las, 0), sn.side_dist(las, 1)      # keep off the walls
        if lft is not None and lft < self.a.side_keep:
            e += math.radians(15) * (1 - lft / self.a.side_keep)
        if rgt is not None and rgt < self.a.side_keep:
            e -= math.radians(15) * (1 - rgt / self.a.side_keep)
        k = self.a.k_steer * e
        self.drive(v + k, v - k)
        self.msg = f"{m['name']}: {err:.2f} m to go"
        # stuck check: pushing forward but not moving
        ref = m["stuck_ref"]
        if ref is None or math.hypot(x - ref[0], z - ref[1]) > 0.04:
            m["stuck_ref"], m["stuck_t"] = (x, z), now
        elif now - m["stuck_t"] > self.a.stuck_s:
            m["fails"] += 1
            m["stuck_ref"] = None
            m["recover_until"] = now + 0.6
            i, k = self.g.idx(x + 0.25 * math.sin(yaw), z - 0.25 * math.cos(yaw))
            self.g.L[max(0, k - 3):k + 4, max(0, i - 3):i + 4] = 3.0
            self.path = None
            self.say("stuck: backing up and trying another way")
            if m["fails"] > 6:
                return "gave up: stuck too many times"
        return None


    # ---- exploration: drive to the edge of the unknown, again and again
    def pick_frontier(self, pose, bad):
        """Nearest worthwhile edge between mapped free space and unknown space, as a world point."""
        g = self.g
        x, z, _ = pose
        W = int(self.a.explore_radius / g.cell)
        ci, ck = g.idx(x, z)
        i0, i1 = max(0, ci - W), min(g.L.shape[1], ci + W)
        k0, k1 = max(0, ck - W), min(g.L.shape[0], ck + W)
        sub = g.L[k0:k1, i0:i1]
        free = (sub < -0.4).astype(np.uint8)
        unknown = (np.abs(sub) <= 0.4).astype(np.uint8)
        occ = (sub > 0.8).astype(np.uint8)
        rad = max(1, int(round(self.a.inflate / g.cell)))
        occ_inf = cv2.dilate(occ, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * rad + 1, 2 * rad + 1)))
        front = free & cv2.dilate(unknown, np.ones((3, 3), np.uint8)) & (1 - occ_inf)
        n, lab, stats, cent = cv2.connectedComponentsWithStats(front, connectivity=8)
        best, best_score = None, 1e9
        for j in range(1, n):
            area = stats[j, cv2.CC_STAT_AREA]
            if area < self.a.frontier_min_cells:
                continue
            ys, xs = np.where(lab == j)
            q = int(np.argmin((ys - cent[j][1]) ** 2 + (xs - cent[j][0]) ** 2))
            wx = (i0 + xs[q] + 0.5) * g.cell - g.o
            wz = (k0 + ys[q] + 0.5) * g.cell - g.o
            d = math.hypot(wx - x, wz - z)
            if d < 0.35 or any(math.hypot(wx - bx, wz - bz) < 0.6 for bx, bz in bad):
                continue
            rr = int(0.5 / g.cell)                               # real unknown area behind it, not a speck
            cy, cx = ys[q], xs[q]
            if unknown[max(0, cy - rr):cy + rr + 1, max(0, cx - rr):cx + rr + 1].mean() < self.a.frontier_unknown:
                continue
            score = d - 0.01 * area
            if score < best_score:
                best, best_score = (wx, wz), score
        return best

    def still_frontier(self, p):
        i, k = self.g.idx(*p)
        win = self.g.L[max(0, k - 3):k + 4, max(0, i - 3):i + 4]
        return bool((np.abs(win) <= 0.4).any())

    def end_explore(self, m, why, pose):
        self.save_map("explore")
        if m.get("home_after") and pose is not None and math.hypot(pose[0], pose[1]) > 0.3:
            self.say(f"explore finished ({why}): going home")
            self.start_mission(dict(kind="goto", target=(0.0, 0.0), start=pose[:2], dist=None,
                                    name="home (explore finished)", tol=0.15))
        else:
            self.finish(f"explore finished: {why}")

    def explore_step(self, m, pose, las, fmin):
        x, z, yaw = pose
        now = time.time()
        if now > m["t_end"]:
            return self.end_explore(m, "time up", pose)
        if m["spin"] is not None:                                # look all around before giving up
            sp = m["spin"]
            sp["acc"] += abs(wrap(yaw - sp["last"]))
            sp["last"] = yaw
            if sp["acc"] >= 2 * math.pi * 0.95 or now > sp["t_end"]:
                m["spin"], m["spun_at"] = None, (x, z)
                self.stop()
            else:
                s = self.a.turn_speed * 0.8
                self.drive(s, -s)
                self.msg = f"explore: looking around ({math.degrees(sp['acc']):.0f} deg)"
            return
        if m["target"] is None:
            tgt = self.pick_frontier(pose, m["bad"])
            if tgt is None:
                sa = m.get("spun_at")
                if sa is None or math.hypot(x - sa[0], z - sa[1]) > 0.5:
                    m["spin"] = dict(acc=0.0, last=yaw, t_end=now + 25)
                    self.stop()
                    return
                return self.end_explore(m, "no unexplored edges left, map complete", pose)
            m.update(target=tgt, start=(x, z), fails=0, last_plan=0.0, tol=0.25, t_target=now, t_check=now,
                     stuck_ref=None, stuck_t=now)
            self.path = None
            self.say(f"explore: heading to unexplored edge at ({tgt[0]:.1f}, {tgt[1]:.1f}), "
                     f"{math.hypot(tgt[0] - x, tgt[1] - z):.1f} m away")
        r = self.goto_step(m, pose, las, fmin)
        if r == "done":
            m["bad"].append(m["target"])                         # been there: don't come back for it
            m["target"] = None
            return
        if r is not None or now - m["t_target"] > self.a.frontier_timeout:
            self.say(f"explore: giving up on that edge ({r or 'took too long'})")
            m["bad"].append(m["target"])
            m["target"] = None
            self.stop()
            return
        if now - m["t_check"] > 2.0:                             # edge got mapped on the way: pick a new one
            m["t_check"] = now
            if not self.still_frontier(m["target"]):
                m["target"] = None
        self.msg = f"explore: {self.msg}"

    def calib_step(self, m, pose):
        """Drive both sides +speed for 0.8 s and see what the phone says happened."""
        x, z, yaw = pose
        t = time.time() - m["t0"]
        if m["step"] == 0:
            if t < 0.8:
                v = self.a.speed
                self.motor.send(f"V {-v if self.inv['a'] else v} {-v if self.inv['b'] else v}")
                return
            self.stop()
            m["step"], m["t0"] = 1, time.time()
            return
        if t < 0.8:                                               # let it settle
            return
        sx, sz, syaw = m["start"]
        fwd = (x - sx) * math.sin(syaw) - (z - sz) * math.cos(syaw)
        dyaw = math.degrees(wrap(yaw - syaw))
        if abs(fwd) < 0.03 and abs(dyaw) < 4:
            self.finish("calib: the rover did not move. Check motor power, or raise --min-speed / --speed")
            return
        if abs(dyaw) > 12 and abs(fwd) < 0.06:
            if m.get("flipped"):
                self.finish("calib: still spinning after flipping one side. Check motor wiring")
                return
            self.inv["b"] = not self.inv["b"]
            m.update(step=0, t0=time.time(), start=pose, flipped=True)
            self.say("calib: one side ran backwards, flipped the right side, testing again")
            return
        if fwd < 0:
            self.inv["a"], self.inv["b"] = not self.inv["a"], not self.inv["b"]
        json.dump(self.inv, open(CALIB_FILE, "w"))
        self.finish(f"calib done: moved {abs(fwd) * 100:.0f} cm, turned {dyaw:+.0f} deg. "
                    f"left inverted={self.inv['a']} right inverted={self.inv['b']} (saved)")

    # ---- window
    def render(self, pose):
        dec = lm.decide(self.g, pose, self.a)
        img = lm.render(self.g, pose, dec, self.a)
        x, z, yaw = pose
        px = 500
        mpp = self.a.view / px
        u0, v0 = px / 2, px * 0.75 + 60

        def to_px(wx, wz):
            dx, dz = wx - x, wz - z
            fwd = dx * math.sin(yaw) - dz * math.cos(yaw)
            right = dx * math.cos(yaw) + dz * math.sin(yaw)
            return int(u0 + right / mpp), int(v0 - fwd / mpp)

        if self.path:
            pts = [to_px(px_, pz_) for px_, pz_ in [(x, z)] + self.path]
            cv2.polylines(img, [np.array(pts, np.int32)], False, (0, 200, 255), 2)
        m = self.mission
        if m and m.get("target"):
            cv2.drawMarker(img, to_px(*m["target"]), (0, 0, 255), cv2.MARKER_TILTED_CROSS, 20, 3)
        cv2.rectangle(img, (0, 0), (px, 58), (0, 0, 0), -1)
        cv2.putText(img, (m["name"] if m else "IDLE"), (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                    (0, 200, 255) if m else (200, 200, 200), 2)
        cv2.putText(img, self.msg[:70], (10, 48), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (230, 230, 230), 1)
        return img


WEB_COMMANDS = ("stop", "home", "savemap")                # the only things the web page may ask for


def web_command_listener(port, q):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", port))
    while True:
        d, _ = s.recvfrom(256)
        c = d.decode(errors="ignore").strip().lower()
        if c in WEB_COMMANDS:
            q.put(c)


def shell_command_listener(port, q):
    """Any terminal command (move 1, turn 90, calib, stop...) from ./cmd.sh in a second SSH window.
    Bound to 127.0.0.1 only, so only someone logged in on the Pi can send these."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", port))
    while True:
        d, _ = s.recvfrom(256)
        c = d.decode(errors="ignore").strip()
        if c:
            print(f"\n>> {c}   (from cmd.sh)", flush=True)
            q.put(c)


def write_jpg(path, img):
    ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 75])
    if ok:
        with open(path + ".tmp", "wb") as f:
            f.write(buf.tobytes())
        os.replace(path + ".tmp", path)


def preflight_checks(b, inp, motor, args, sim):
    """[(name, ok, detail)] : everything that must be fine before the rover may move."""
    now = time.time()
    pose, tracking, las, safe_line = inp.get()
    out = [("phone position", bool(tracking), "TRACKING" if tracking else
            ("no data from the phone" if pose is None else "not tracking: move it slowly, point at texture"))]
    if not sim:
        out.append(("depth from camera", now - inp.t_scan < 2.0,
                    "ok" if now - inp.t_scan < 2.0 else "no depth scans (is depth_node running?)"))
    zone = las.get("zone") if las else None
    nz = int((zone > 0).sum()) if zone is not None else 0
    out.append(("front 8x8", zone is not None, f"{nz}/64 zones" if zone is not None else "no data (sensor ESP32 / tof_bridge)"))
    if zone is not None:                                     # does the floor sit where rover.conf says?
        hs = []
        for r in (6, 7):
            pitch = math.radians((3.5 - r) * args.zone_deg + args.tof_tilt)
            if pitch >= math.radians(-5):
                continue
            for c in range(8):
                d = zone[r * 8 + c]
                if 0.03 < d < 1.5:
                    hs.append(d * math.sin(-pitch))
        if len(hs) >= 6:
            h = float(np.median(hs))
            good = abs(h - args.tof_height) < 0.04
            out.append(("8x8 height (info)", True if good else None,
                        f"floor says {h:.2f} m, rover.conf says {args.tof_height:.2f} m" +
                        ("" if good else "  -> fix CAM_HEIGHT / TOF_DOWN, or the floor looks like an obstacle")))
    side = las.get("side") if las else None
    for i, nm in enumerate(("left", "right", "back")):
        if not args.use_side:
            out.append((f"{nm} sensor", True, "OFF (USE_SIDE=0 in rover.conf): front 8x8 + camera only"))
            continue
        ok = side is not None and side[i] >= 0
        out.append((f"{nm} sensor", ok, "ok" if ok else ("no data" if side is None else "error: check its wires")))
    st = motor.get_status()
    fresh = now - st.get("t", 0) < 1.5
    if isinstance(motor, NoMotor):
        out.append(("motor ESP32", True, "not used (view only)"))
    else:
        out.append(("motor ESP32", fresh and not st.get("estop") and not st.get("fault"),
                    "ok" if fresh and not st.get("estop") else ("not found on USB" if not fresh else f"{st.get('reason')}")))
        out.append(("STOP wire", fresh and st.get("line_ok", False),
                    "safe" if st.get("line_ok") else "says STOP (something close in front, or wire loose)"))
    if args.rec_dir:
        free = shutil.disk_usage(args.rec_dir).free / 1e9
        out.append(("recording disk", free > args.min_free_gb, f"{free:.1f} GB free"))
    return out


def status_text(b, las):
    fm = b.front_min(las)
    sd = [sn.side_dist(las, i) for i in range(3)]
    f = lambda v: "--" if v is None else f"{v:.2f}"
    return f"front {f(fm)}  L {f(sd[0])}  R {f(sd[1])}  B {f(sd[2])} m   |  {b.msg}"


class Recorder:
    """Black box data: pose + every sensor + what the brain did, 10 times a second, as CSV."""

    def __init__(self, folder):
        os.makedirs(folder, exist_ok=True)
        self.f = open(os.path.join(folder, "log.csv"), "a", newline="")
        self.fz = open(os.path.join(folder, "zones.csv"), "a", newline="")
        self.w, self.wz = csv.writer(self.f), csv.writer(self.fz)
        if self.f.tell() == 0:
            self.w.writerow(["time", "x", "y", "heading_deg", "tracking", "front_min", "left", "right", "back",
                             "stop_line_safe", "motor_left", "motor_right", "mission", "status"])
        if self.fz.tell() == 0:
            self.wz.writerow(["time"] + [f"z{i}" for i in range(64)])
        self.t = 0.0
        self.n = 0

    def write(self, pose, tracking, las, safe_line, b):
        now = time.time()
        if now - self.t < 0.1:
            return
        self.t = now
        f = lambda v: "" if v is None else f"{v:.3f}"
        sd = [sn.side_dist(las, i) for i in range(3)]
        x, z, yaw = pose if pose is not None else (None, None, None)
        m = b.mission
        self.w.writerow([f"{now:.2f}", f(x), f(-z if z is not None else None),
                         "" if yaw is None else f"{math.degrees(yaw):.1f}", int(bool(tracking)), f(b.front_min(las)),
                         f(sd[0]), f(sd[1]), f(sd[2]), "" if safe_line is None else int(safe_line),
                         b.last_cmd[0], b.last_cmd[1], m["name"] if m else "", b.msg])
        if las is not None and las.get("zone") is not None:
            self.wz.writerow([f"{now:.2f}"] + [f"{v:.3f}" for v in las["zone"]])
        self.n += 1
        if self.n % 50 == 0:
            self.f.flush()
            self.fz.flush()

    def close(self):
        self.f.close()
        self.fz.close()


def stdin_reader(q):
    try:
        import readline  # noqa: F401  (arrow keys + command history when typing)
    except ImportError:
        pass
    while True:
        try:
            line = input()
        except (EOFError, OSError):
            break
        q.put(line)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sim", action="store_true", help="drive sim_rover.py instead of the motor ESP32")
    ap.add_argument("--motor-port", help="motor ESP32 serial port (default: find it)")
    ap.add_argument("--no-motor", action="store_true", help="viewing only: never talk to the motor ESP32")
    ap.add_argument("--pose-port", type=int, default=5015)
    ap.add_argument("--scan-port", type=int, default=5009)
    ap.add_argument("--laser-port", type=int, default=5012)
    ap.add_argument("--speed", type=float, default=35, help="cruise speed, motor %")
    ap.add_argument("--turn-speed", type=float, default=40, help="turn-in-place speed, motor %")
    ap.add_argument("--min-speed", type=float, default=25, help="below this the motors don't move, %")
    ap.add_argument("--max-speed", type=float, default=60, help="never command more than this, %")
    ap.add_argument("--k-steer", type=float, default=40, help="steering strength, % per radian")
    ap.add_argument("--stop-dist", type=float, default=0.25, help="front laser stop distance, m")
    ap.add_argument("--slow-dist", type=float, default=0.6, help="slow down when closer than this, m")
    ap.add_argument("--goal-tol", type=float, default=0.03, help="arrived when this close, m")
    ap.add_argument("--yaw-tol", type=float, default=6, help="turn finished when within this, deg")
    ap.add_argument("--lookahead", type=float, default=0.25)
    ap.add_argument("--replan", type=float, default=0.5, help="re-plan every this many s")
    ap.add_argument("--stuck-s", type=float, default=2.5)
    ap.add_argument("--inflate", type=float, default=0.22, help="rover half width + margin, m")
    ap.add_argument("--plan-radius", type=float, default=1.5, help="extra map area around start/goal for planning")
    ap.add_argument("--tof-yaw", default="-20,0,20")
    ap.add_argument("--laser-clear", type=float, default=1.0, help="laser sees nothing: free this far, m")
    # bird's-eye map settings (same as local_map.py)
    ap.add_argument("--half-width", type=float, default=0.15)
    ap.add_argument("--go-dist", type=float, default=0.9)
    ap.add_argument("--look", type=float, default=2.5)
    ap.add_argument("--clear-max", type=float, default=2.5)
    ap.add_argument("--fade", type=float, default=0.995)
    ap.add_argument("--view", type=float, default=5.0)
    ap.add_argument("--no-window", action="store_true")
    ap.add_argument("--rec-dir", help="black box: write log.csv, zones.csv and maps into this folder")
    ap.add_argument("--view-m", type=float, default=6.0, help="map window shows this many metres across")
    ap.add_argument("--view-jpg", help="headless: write the map picture here (web page)")
    ap.add_argument("--view-hz", type=float, default=3.0)
    ap.add_argument("--status-json", help="headless: write live status here (web page)")
    ap.add_argument("--cmd-port", type=int, default=5019, help="web page sends stop / home / savemap here")
    ap.add_argument("--shell-port", type=int, default=5021, help="./cmd.sh sends any terminal command here")
    ap.add_argument("--preflight", action="store_true", help="check everything before any command runs")
    ap.add_argument("--preflight-timeout", type=float, default=60)
    ap.add_argument("--min-free-gb", type=float, default=2.0)
    ap.add_argument("--log-every", type=float, default=0, help="print a status line every N s (headless)")
    ap.add_argument("--back-stop", type=float, default=0.20, help="back sensor: stop reversing this close, m")
    ap.add_argument("--side-keep", type=float, default=0.15, help="steer away from walls closer than this, m")
    ap.add_argument("--explore-min", type=float, default=10, help="explore time limit, minutes")
    ap.add_argument("--explore-home", type=int, default=1, help="1 = drive back to the start when done")
    ap.add_argument("--explore-radius", type=float, default=8.0, help="look for unknown edges this far, m")
    ap.add_argument("--frontier-min-cells", type=int, default=6, help="ignore edges smaller than this")
    ap.add_argument("--frontier-unknown", type=float, default=0.2, help="edge needs this share of unknown around it")
    ap.add_argument("--frontier-timeout", type=float, default=60, help="give up on one edge after s")
    ap.add_argument("--map-dir", default=os.path.join(HERE, "..", "maps"), help="where saved maps go")
    sn.add_args(ap)
    ap.add_argument("--script", help="commands separated by ';' (each waits for the previous to finish)")
    ap.add_argument("--exit-after-script", action="store_true")
    args = ap.parse_args()
    args.tof_yaw = [float(v) for v in args.tof_yaw.split(",")]
    sn.SIDE_MIN = args.side_min
    sn.USE_SIDE = bool(args.use_side)

    inp = Inputs()
    inp.start(args)
    motor = SimMotor() if args.sim else (NoMotor() if args.no_motor else SerialMotor(args.motor_port))
    b = Brain(args, motor, inp)
    script = [c.strip() for c in args.script.split(";")] if args.script else []
    threading.Thread(target=stdin_reader, args=(b.cmd_q,), daemon=True).start()   # you can always type
    print(__doc__.split("Inputs")[0])
    b.say(f"motor calibration: left inverted={b.inv['a']} right inverted={b.inv['b']}")
    last_draw = 0.0
    view_m = args.view_m
    rec = Recorder(args.rec_dir) if args.rec_dir else None
    if args.rec_dir:
        args.map_dir = args.rec_dir                              # maps go into the recording folder too
    last_snap = time.time()
    threading.Thread(target=web_command_listener, args=(args.cmd_port, b.cmd_q), daemon=True).start()
    threading.Thread(target=shell_command_listener, args=(args.shell_port, b.cmd_q), daemon=True).start()
    preflight_ok = not args.preflight
    pf_t0, pf_last_print, pf_items = time.time(), 0.0, []
    last_view = 0.0
    if args.view_jpg:
        os.makedirs(os.path.dirname(os.path.abspath(args.view_jpg)), exist_ok=True)
    signal.signal(signal.SIGTERM, lambda *_: b.done_event.set())   # start script stopping: shut down cleanly
    last_log = 0.0
    try:
        while not b.done_event.is_set():
            t0 = time.time()
            pose, tracking, las, safe_line = inp.get()
            if not preflight_ok and time.time() - pf_last_print > 1.0:
                pf_last_print = time.time()
                pf_items = preflight_checks(b, inp, motor, args, args.sim)
                if all(ok is not False for _, ok, _ in pf_items):
                    preflight_ok = True
                    for nm, ok, det in pf_items:
                        if ok is None:
                            print(f"  [!! ] {nm:18s} {det}", flush=True)
                    print("PREFLIGHT: all OK" + (f", starting: {'; '.join(script)}" if script else ""), flush=True)
                else:
                    print("\nPREFLIGHT (waiting, nothing will move yet):", flush=True)
                    for nm, ok, det in pf_items:
                        print(f"  [{'OK ' if ok else ('!! ' if ok is None else '-- ')}] {nm:18s} {det}", flush=True)
                    if time.time() - pf_t0 > args.preflight_timeout:
                        print(f"PREFLIGHT FAILED after {args.preflight_timeout:.0f} s: fix the [--] lines. "
                              f"Not starting {script or 'anything'}. You can still type commands.", flush=True)
                        script = []
                        preflight_ok = True
            if script and preflight_ok and b.mission is None and pose is not None and tracking:
                b.handle(script.pop(0), pose)
            elif args.exit_after_script and not script and b.mission is None and args.script:
                break
            while not b.cmd_q.empty():
                b.handle(b.cmd_q.get(), pose)
            b.update_map(pose, las)
            b.note_pose(pose)
            if rec:
                rec.write(pose, tracking, las, safe_line, b)
                if time.time() - last_snap > 30:                 # map snapshot every 30 s
                    last_snap = time.time()
                    b.save_map("map_latest", fixed_name=True)
            if args.log_every and time.time() - last_log > args.log_every:
                last_log = time.time()
                fm = b.front_min(las)
                sd = [sn.side_dist(las, i) for i in range(3)]
                f = lambda v: "--" if v is None else f"{v:.2f}"
                ps = f"x {pose[0]:+.2f} z {pose[1]:+.2f} yaw {math.degrees(pose[2]):+4.0f}" if pose else "no pose"
                print(f"[{time.strftime('%H:%M:%S')}] {ps} | front {f(fm)} L {f(sd[0])} R {f(sd[1])} B {f(sd[2])} "
                      f"| cmd {b.last_cmd} | {b.msg}", flush=True)
            b.step(pose, tracking, las, safe_line)
            if (args.view_jpg or args.status_json) and time.time() - last_view > 1.0 / args.view_hz:
                last_view = time.time()
                m = b.mission
                if args.view_jpg and pose is not None:
                    write_jpg(args.view_jpg, lv.render(b.g, pose, las, b.trail, b.path, (m or {}).get("target"),
                                                       status_text(b, las), m["name"] if m else None, args, view_m, 640))
                if args.status_json:
                    st = dict(time=time.time(), mission=m["name"] if m else None, msg=b.msg,
                              pose=None if pose is None else [round(pose[0], 3), round(-pose[1], 3),
                                                              round(math.degrees(pose[2]), 1)],
                              tracking=bool(tracking), status=status_text(b, las),
                              preflight=[[nm, ok is not False, det] for nm, ok, det in pf_items],
                              preflight_ok=preflight_ok, rec_dir=args.rec_dir)
                    with open(args.status_json + ".tmp", "w") as f:
                        json.dump(st, f)
                    os.replace(args.status_json + ".tmp", args.status_json)
            if not args.no_window and pose is not None and time.time() - last_draw > 0.1:
                last_draw = time.time()
                m = b.mission
                cv2.imshow("MINUSZERO map (LiDAR view)",
                           lv.render(b.g, pose, las, b.trail, b.path, (m or {}).get("target"),
                                     status_text(b, las), m["name"] if m else None, args, view_m))
                k = cv2.waitKey(1) & 0xFF
                if k in (ord("+"), ord("=")):
                    view_m = max(2.0, view_m / 1.4)
                elif k in (ord("-"), ord("_")):
                    view_m = min(40.0, view_m * 1.4)
                if k == ord(" "):
                    b.handle("stop", pose)
                elif k == ord("q"):
                    b.handle("quit", pose)
            time.sleep(max(0.0, 0.05 - (time.time() - t0)))
    except KeyboardInterrupt:
        pass
    b.stop()
    motor.send("STOP")
    if b.trail:
        b.save_map("map_final")
    if rec:
        rec.close()
    time.sleep(0.2)


if __name__ == "__main__":
    main()
