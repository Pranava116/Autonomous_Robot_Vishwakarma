#!/usr/bin/env python3
"""
rover_brain.py : MINUSZERO autonomous driving. Type a command, the rover does it.

Commands (type in this terminal, Enter):
  move 1          drive 1 m forward (avoids obstacles on the way)      move -0.3   back up 0.3 m (straight, slow)
  turn 90         turn in place 90 deg right (-90 = left)
  goto 1.5 -2     drive to x=1.5, z=-2 in the map (start point = 0,0; straight ahead at start = -z)
  home            drive back to the start point
  explore         wander on its own, avoiding obstacles (stop with 'stop')
  calib           find out which way the motors spin (do this once, rover on the floor, 1 m free ahead)
  stop            stop now (also: Space in the window)
  quit

Inputs : phone position (UDP 5015, forwarded by phone_viewer.py), depth scans (UDP 5009, depth_node.py),
         lasers (UDP 5012, tof_bridge.py)
Motors : motor ESP32 over USB ("V <left%> <right%>"), found automatically. --sim drives sim_rover.py instead.
Distance is measured by the phone (ARCore), so wheel slip does not fool it.
"""
import argparse
import heapq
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
        self.lasers = None            # metres, [front-L, front-C, front-R, left, right, cliff]
        self.safe_line = None
        self.t_las = 0.0
        self.scans = queue.Queue()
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

    def rx_laser(self, d):
        if d[:1] != b"T":
            return
        v = np.frombuffer(d, "<f4", (len(d) - 1) // 4, 1).astype(float)
        with self.lock:
            self.lasers = v[:6]
            self.safe_line = bool(v[6]) if len(v) >= 7 else None
            self.t_las = time.time()

    def get(self):
        with self.lock:
            fresh = self.pose is not None and time.time() - self.t_pose < 0.5
            las = self.lasers if time.time() - self.t_las < 0.5 else None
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
        if pose is not None and las is not None:                 # front lasers straight into the map
            x, z, yaw = pose
            for i, ydeg in enumerate(self.a.tof_yaw[:3]):
                r = las[i]
                if r < 0:
                    continue
                ang = yaw + math.radians(ydeg)
                if r == 0:
                    self.g.ray(x, z, ang, self.a.laser_clear, False, self.a.laser_clear)
                elif r < 2.0:
                    self.g.ray(x, z, ang, r, True, 2.0)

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
        if las is None:
            return None
        v = [r for r in las[:3] if 0.03 < r < 2.0]
        return min(v) if v else None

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
            elif c == "quit":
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
                self.start_mission(dict(kind="explore", name="explore", t_end=time.time() + 600))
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
        x, z, yaw = pose
        st = self.motor.get_status()
        if st.get("estop") or st.get("fault"):
            self.finish(f"motor ESP32 says {st.get('reason')}: mission cancelled")
            return
        fmin = self.front_min(las)
        if time.time() < m["recover_until"]:                    # backing up after getting stuck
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
            if time.time() > m["t_end"]:
                self.finish("explore: time up")
                return
            word, ang, ahead, _ = lm.decide(self.g, pose, self.a)
            if fmin is not None and fmin < self.a.stop_dist:
                word, ang = "TURN AROUND", 180
            if word == "STRAIGHT":
                v = self.a.speed * (0.6 if ahead < self.a.slow_dist else 1.0)
                self.drive(v, v)
            elif word in ("STOP", "TURN AROUND"):
                self.drive(self.a.turn_speed, -self.a.turn_speed)
            else:
                s = self.a.turn_speed
                self.drive(s if ang > 0 else -s, -s if ang > 0 else s)
            self.msg = f"explore: {word}"
            return

        if m["kind"] == "reverse":
            moved = math.hypot(x - m["start"][0], z - m["start"][1])
            if moved >= m["dist"] - self.a.goal_tol:
                self.finish(f"done: {m['name']} (moved {moved:.2f} m)")
                return
            self.drive(-self.a.min_speed, -self.a.min_speed)
            self.msg = f"reversing {moved:.2f}/{m['dist']:.2f} m (no rear sensors: careful)"
            return

        # ---- goto (also "move")
        tx, tz = m["target"]
        err = math.hypot(tx - x, tz - z)
        along_done = False
        if m["dist"] is not None:                               # "move": stop when the distance is covered
            sx, sz = m["start"]
            dx0, dz0 = tx - sx, tz - sz
            along_done = ((x - sx) * dx0 + (z - sz) * dz0) / max(1e-6, m["dist"]) >= m["dist"] - self.a.goal_tol
        if err < self.a.goal_tol or (along_done and err < 0.25):
            travelled = math.hypot(x - m["start"][0], z - m["start"][1])
            self.finish(f"done: {m['name']}  travelled {travelled:.2f} m, {err * 100:.0f} cm from the target")
            return
        now = time.time()
        if self.path is None or now - m["last_plan"] > self.a.replan:
            m["last_plan"] = now
            self.path = plan_path(self.g, (x, z), (tx, tz), self.a)
            if self.path is None:
                m["fails"] += 1
                self.stop()
                if m["fails"] > 6:
                    self.finish("cannot find a way to the target: blocked")
                else:
                    self.msg = "no path yet: waiting for the map to clear"
                return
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
            return
        if abs(e) > math.radians(35):                            # big turn first, in place
            s = self.a.turn_speed
            self.drive(s if e > 0 else -s, -s if e > 0 else s)
            self.msg = f"{m['name']}: turning to the path ({math.degrees(e):+.0f} deg)"
            return
        v = self.a.speed
        if fmin is not None and fmin < self.a.slow_dist:
            v *= 0.6
        if err < 0.3:
            v *= 0.7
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
                self.finish("gave up: stuck too many times")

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
        if m and "target" in m:
            cv2.drawMarker(img, to_px(*m["target"]), (0, 0, 255), cv2.MARKER_TILTED_CROSS, 20, 3)
        cv2.rectangle(img, (0, 0), (px, 58), (0, 0, 0), -1)
        cv2.putText(img, (m["name"] if m else "IDLE"), (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                    (0, 200, 255) if m else (200, 200, 200), 2)
        cv2.putText(img, self.msg[:70], (10, 48), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (230, 230, 230), 1)
        return img


def stdin_reader(q):
    for line in sys.stdin:
        q.put(line)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sim", action="store_true", help="drive sim_rover.py instead of the motor ESP32")
    ap.add_argument("--motor-port", help="motor ESP32 serial port (default: find it)")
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
    ap.add_argument("--script", help="commands separated by ';' (each waits for the previous to finish)")
    ap.add_argument("--exit-after-script", action="store_true")
    args = ap.parse_args()
    args.tof_yaw = [float(v) for v in args.tof_yaw.split(",")]

    inp = Inputs()
    inp.start(args)
    motor = SimMotor() if args.sim else SerialMotor(args.motor_port)
    b = Brain(args, motor, inp)
    script = [c.strip() for c in args.script.split(";")] if args.script else []
    if not script:
        threading.Thread(target=stdin_reader, args=(b.cmd_q,), daemon=True).start()
    print(__doc__.split("Inputs")[0])
    b.say(f"motor calibration: left inverted={b.inv['a']} right inverted={b.inv['b']}")
    last_draw = 0.0
    try:
        while not b.done_event.is_set():
            t0 = time.time()
            pose, tracking, las, safe_line = inp.get()
            if script and b.mission is None and pose is not None and tracking:
                b.handle(script.pop(0), pose)
            elif args.exit_after_script and not script and b.mission is None and args.script:
                break
            while not b.cmd_q.empty():
                b.handle(b.cmd_q.get(), pose)
            b.update_map(pose, las)
            b.step(pose, tracking, las, safe_line)
            if not args.no_window and pose is not None and time.time() - last_draw > 0.1:
                last_draw = time.time()
                cv2.imshow("MINUSZERO rover brain", b.render(pose))
                k = cv2.waitKey(1) & 0xFF
                if k == ord(" "):
                    b.handle("stop", pose)
                elif k == ord("q"):
                    b.handle("quit", pose)
            time.sleep(max(0.0, 0.05 - (time.time() - t0)))
    except KeyboardInterrupt:
        pass
    b.stop()
    motor.send("STOP")
    time.sleep(0.2)


if __name__ == "__main__":
    main()
