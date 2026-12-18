"""
Live top-down view of what the phone sensor sends.

  blue line   = path the phone travelled (ARCore position, metres)
  arrow       = where the phone is now and which way the camera faces
  grey dots   = ARCore 3D feature points seen at "wall height" (a sparse map)
  green star  = start (0, 0)
  orange x    = tracking was lost and came back here (a possible jump)
  purple sq   = home marker; the title shows the last drift it corrected
  teal dots   = walls seen by the depth model (depth_node.py), fills blank walls

Run on the Mac (same Wi-Fi as the phone):
  python3 phone_viewer.py                 # phone held in the hand
  python3 phone_viewer.py --mode rover    # phone mounted low on the rover

Close the window to stop. A PNG of the map and a CSV of the path are saved.
Install: pip install matplotlib numpy
"""
import argparse
import os
import csv
import math
import socket
import struct
import threading
import time

import numpy as np

STATES = {0: "TRACKING", 1: "PAUSED", 2: "STOPPED"}
REASONS = {0: "", 1: "bad state", 2: "too dark", 3: "moving too fast",
           4: "not enough texture", 5: "camera unavailable", 9: "unknown"}


def forward_xz(qx, qy, qz, qw):
    """Camera looks along its -Z axis. Rotate (0,0,-1) by the quaternion, keep x,z."""
    fx = -2 * (qx * qz + qw * qy)
    fz = -(1 - 2 * (qx * qx + qy * qy))
    return fx, fz


class Receiver:
    def __init__(self, port, cell, min_h, max_h, min_conf):
        self.port, self.cell = port, cell
        self.min_h, self.max_h, self.min_conf = min_h, max_h, min_conf
        self.lock = threading.Lock()
        self.state, self.reason = "waiting for phone", ""
        self.n_pose = self.n_cloud = 0
        self.t_last = 0.0
        self.clear()

    def clear(self):
        """New run on the phone (START pressed): forget the old path and map."""
        self.path = []            # (t, x, y, z, segment)
        self.cells = {}           # (ix, iz) -> hits
        self.dcells = {}          # depth-model cells (ix, iz) -> hits
        self.n_depth = 0
        self.yaw = (0.0, -1.0)
        self.y0 = None
        self.seg = 0              # path segment, +1 every time tracking comes back
        self.jumps = []           # (x, z) where tracking resumed
        self.was_tracking = None
        self.n_track = self.n_all = 0
        self.marker = None        # (x, z)
        self.marker_fixes = 0
        self.last_drift = 0.0

    def handle(self, data):
        if not data:
            return
        kind = data[0:1]
        if kind == b"R":
            with self.lock:
                self.clear()
                print("phone started a new run: map cleared")
        elif kind == b"D" and len(data) >= 13:
            ts, n = struct.unpack_from("<qi", data, 1)
            n = min(n, (len(data) - 13) // 8)
            xz = np.frombuffer(data, dtype="<f4", count=n * 2, offset=13).reshape(-1, 2)
            keys = np.round(xz / self.cell).astype(int)
            with self.lock:
                self.n_depth += 1
                for k in map(tuple, np.unique(keys, axis=0)):    # one vote per cell per frame
                    self.dcells[k] = self.dcells.get(k, 0) + 1
        elif kind == b"M" and len(data) >= 21:
            drift, mx, mz = struct.unpack_from("<3f", data, 9)
            with self.lock:
                self.marker = (mx, mz)
                if drift > 0:
                    self.marker_fixes += 1
                    self.last_drift = drift
        elif kind == b"P" and len(data) >= 39:
            ts, st, rs = struct.unpack_from("<qbb", data, 1)
            x, y, z, qx, qy, qz, qw = struct.unpack_from("<7f", data, 11)
            with self.lock:
                self.n_pose += 1
                self.t_last = time.time()
                self.state, self.reason = STATES.get(st, "?"), REASONS.get(rs, "?")
                self.n_all += 1
                if st == 0:
                    self.n_track += 1
                    if self.was_tracking is False:      # tracking came back: new segment
                        self.seg += 1
                        self.jumps.append((x, z))
                    if self.y0 is None:
                        self.y0 = y
                    if not self.path or math.dist(self.path[-1][1:4], (x, y, z)) > 0.01:
                        self.path.append((ts / 1e9, x, y, z, self.seg))
                    self.yaw = forward_xz(qx, qy, qz, qw)
                if self.path or st == 0:
                    self.was_tracking = st == 0
        elif kind == b"C" and len(data) >= 13:
            ts, n = struct.unpack_from("<qi", data, 1)
            n = min(n, (len(data) - 13) // 16)
            pts = np.frombuffer(data, dtype="<f4", count=n * 4, offset=13).reshape(-1, 4)
            with self.lock:
                self.n_cloud += 1
                if self.y0 is None:
                    return
                h = pts[:, 1] - self.y0
                keep = (pts[:, 3] >= self.min_conf) & (h >= self.min_h) & (h <= self.max_h)
                for px, pz in pts[keep][:, [0, 2]]:
                    key = (int(round(px / self.cell)), int(round(pz / self.cell)))
                    self.cells[key] = self.cells.get(key, 0) + 1

    def run(self):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
        sock.bind(("0.0.0.0", self.port))
        fwd = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        while True:
            data, _ = sock.recvfrom(65535)
            if data[:1] in (b"P", b"R", b"M"):               # phone position -> rover_brain.py
                fwd.sendto(data, ("127.0.0.1", 5015))
            self.handle(data)

    def snapshot(self, min_hits):
        with self.lock:
            path = np.array([(p[1], p[3], p[4]) for p in self.path]) if self.path else np.zeros((0, 3))
            cells = np.array([k for k, v in self.cells.items() if v >= min_hits], dtype=float)
            dcells = np.array([k for k, v in self.dcells.items() if v >= self.depth_hits], dtype=float)
            stats = dict(state=self.state, reason=self.reason, yaw=self.yaw,
                         n_pose=self.n_pose, n_cloud=self.n_cloud,
                         age=time.time() - self.t_last if self.t_last else None,
                         jumps=list(self.jumps), marker=self.marker,
                         fixes=self.marker_fixes, drift=self.last_drift, n_depth=self.n_depth,
                         dpts=dcells * self.cell if len(dcells) else np.zeros((0, 2)),
                         track_pct=100.0 * self.n_track / self.n_all if self.n_all else 0.0)
        pts = cells * self.cell if len(cells) else np.zeros((0, 2))
        return path, pts, stats


def summary(path):
    """travelled = sum of steps inside each tracked segment (gaps not counted).
    from_start = distance of the latest position from the start point (0, 0)."""
    if len(path) < 2:
        return 0.0, 0.0
    steps = np.diff(path[:, :2], axis=0)
    same = np.diff(path[:, 2]) == 0
    travelled = float(np.sum(np.linalg.norm(steps[same], axis=1)))
    from_start = float(np.linalg.norm(path[-1, :2]))
    return travelled, from_start


def draw(ax, rx, min_hits):
    path, pts, s = rx.snapshot(min_hits)
    ax.clear()
    # plot (x, -z): the direction the phone faced at start points UP on screen
    if len(s["dpts"]):
        ax.scatter(s["dpts"][:, 0], -s["dpts"][:, 1], s=3, c="tab:cyan", label="depth model")
    if len(pts):
        ax.scatter(pts[:, 0], -pts[:, 1], s=4, c="0.45", label="feature points")
    if len(path):
        first = True
        for seg in np.unique(path[:, 2]):
            p = path[path[:, 2] == seg]
            ax.plot(p[:, 0], -p[:, 1], "-", c="tab:blue", lw=2, label="path" if first else None)
            first = False
        ax.plot(0, 0, "*", c="tab:green", ms=16, label="start")
        fx, fz = s["yaw"]
        ax.arrow(path[-1, 0], -path[-1, 1], 0.4 * fx, -0.4 * fz, width=0.04, color="tab:red")
    if s["jumps"]:
        j = np.array(s["jumps"])
        ax.plot(j[:, 0], -j[:, 1], "x", c="tab:orange", ms=10, mew=3, label="tracking lost + back")
    if s["marker"]:
        ax.plot(s["marker"][0], -s["marker"][1], "s", c="purple", ms=12, label="home marker")
    travelled, from_start = summary(path)
    ok = s["state"] == "TRACKING" and s["age"] is not None and s["age"] < 1.0
    mk = f"marker fixes {s['fixes']} (last {s['drift']:.2f} m)" if s["marker"] else "marker not seen"
    ax.set_title(f"{s['state']} {s['reason']}   travelled {travelled:.2f} m   "
                 f"distance from start {from_start:.2f} m\n"
                 f"tracking {s['track_pct']:.0f}% of time   jumps {len(s['jumps'])}   {mk}\n"
                 f"poses {s['n_pose']}  clouds {s['n_cloud']}  map cells {len(pts)}  "
                 f"depth frames {s['n_depth']}  depth cells {len(s['dpts'])}",
                 color="black" if ok else "red", fontsize=10)
    ax.set_aspect("equal", adjustable="datalim")
    ax.grid(True, alpha=0.3)
    ax.set_xlabel("x (m)")
    ax.set_ylabel("forward (m)")
    if len(path) or len(pts):
        ax.legend(loc="upper right", fontsize=8)


def save(rx, min_hits, prefix):
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(8, 8))
    draw(ax, rx, min_hits)
    fig.savefig(prefix + ".png", dpi=120)
    with rx.lock, open(prefix + "_path.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_s", "x_m", "y_m", "z_m", "segment"])
        w.writerows(rx.path)
    print(f"saved {prefix}.png and {prefix}_path.csv")


def my_ips():
    ips = set()
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("10.255.255.255", 1))
        ips.add(s.getsockname()[0])
        s.close()
    except OSError:
        pass
    try:
        ips.update(i[4][0] for i in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET))
    except OSError:
        pass
    return sorted(ip for ip in ips if not ip.startswith("127."))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=5005)
    ap.add_argument("--mode", choices=["hand", "rover"], default="hand",
                    help="sets which point heights count as walls")
    ap.add_argument("--cell", type=float, default=0.05, help="map cell size, m")
    ap.add_argument("--min-hits", type=int, default=2, help="points needed before a cell is shown")
    ap.add_argument("--min-conf", type=float, default=0.2, help="ARCore point confidence 0-1")
    ap.add_argument("--depth-hits", type=int, default=3, help="depth frames needed before a cell is shown")
    ap.add_argument("--headless", type=float, default=0, help="no window: record N seconds, save, exit")
    ap.add_argument("--out", default="phone_map")
    ap.add_argument("--view-jpg", help="no window: keep writing the map picture here (Pi / web page)")
    ap.add_argument("--view-hz", type=float, default=1.0)
    args = ap.parse_args()

    # height band relative to where tracking started (the phone's own height)
    min_h, max_h = (-1.0, 1.0) if args.mode == "hand" else (-0.12, 1.2)
    rx = Receiver(args.port, args.cell, min_h, max_h, args.min_conf)
    rx.depth_hits = args.depth_hits
    threading.Thread(target=rx.run, daemon=True).start()

    print("Listening on UDP port", args.port)
    print("Type this IP into the phone app:", ", ".join(my_ips()) or "run: ipconfig getifaddr en0")

    if args.view_jpg:                                     # Pi: no screen, picture for the web page
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(6.4, 6.4), dpi=100)
        try:
            while True:
                t0 = time.time()
                try:
                    draw(ax, rx, args.min_hits)
                    tmp = args.view_jpg + ".tmp.jpg"
                    fig.savefig(tmp, format="jpg", dpi=100)
                    os.replace(tmp, args.view_jpg)
                except Exception as e:                    # a bad frame must never stop the pose forwarding
                    print("view:", e, flush=True)
                time.sleep(max(0.05, 1.0 / args.view_hz - (time.time() - t0)))
        except KeyboardInterrupt:
            pass
        save(rx, args.min_hits, args.out)
        return

    if args.headless:
        time.sleep(args.headless)
        save(rx, args.min_hits, args.out)
        return

    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation
    fig, ax = plt.subplots(figsize=(8, 8))
    fig.canvas.manager.set_window_title("MINUSZERO phone sensor")
    anim = FuncAnimation(fig, lambda _: draw(ax, rx, args.min_hits), interval=200,
                         cache_frame_data=False)
    plt.show()
    del anim
    save(rx, args.min_hits, args.out)


if __name__ == "__main__":
    main()
