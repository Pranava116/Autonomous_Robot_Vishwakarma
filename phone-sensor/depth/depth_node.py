#!/usr/bin/env python3
"""
depth_node.py : dense depth from the phone camera, in metres. Runs on the Mac now, the Pi later.

Per camera frame from the phone (UDP 5008):
  1. depth model (Depth Anything V2 Small, or MiDaS small) -> relative depth for every pixel
  2. metric anchors, any of:
       a. ARCore points from the last 2 s (real metres), projected into the image
       b. the FLOOR: phone at a known height (--cam-height), so floor pixels have a known distance
       c. LASER ToF sensors (VL53L0X via ESP32 + tof_bridge.py, UDP 5011): true distances.
          They correct the scale every frame (k factor), or set it alone when a and b fail
  3. fit  model_value = s * (1/true_depth) + t   (robust least squares)  -> metric depth everywhere
  4. turn pixels into 3D points, keep wall height, send them to phone_viewer.py (UDP 5005)
     so blank walls show up on the map

Window: camera | depth, with the distance at the centre cross in metres (aim it at a wall and
compare with a tape measure), fit error, fps.

  python3 depth_node.py                                  # Depth Anything V2 Small (default)
  python3 depth_node.py --model models/midas_small.onnx  # faster, lower quality
  python3 depth_node.py --no-window                      # Pi without a screen
"""
import argparse
import os
import socket
import struct
import threading
import time
from collections import deque

import cv2
import numpy as np
import onnxruntime as ort

HERE = os.path.dirname(os.path.abspath(__file__))
MEAN = np.array([0.485, 0.456, 0.406], np.float32)
STD = np.array([0.229, 0.224, 0.225], np.float32)


# ----------------------------------------------------------------------------- packets
def write_jpg(path, img, width=None):
    """Atomic JPEG write (the web page never sees half a file)."""
    if width and img.shape[1] > width:
        img = cv2.resize(img, (width, int(img.shape[0] * width / img.shape[1])), interpolation=cv2.INTER_AREA)
    ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 75])
    if ok:
        tmp = path + ".tmp"
        with open(tmp, "wb") as f:
            f.write(buf.tobytes())
        os.replace(tmp, path)


def parse_image_packet(d):
    """'I' packet (camera JPEG) or 'J' packet (depth computed on the phone) -> dict, or None."""
    kind = d[0:1]
    if len(d) < 69 or kind not in (b"I", b"J"):
        return None
    ts = struct.unpack_from("<q", d, 1)[0]
    pose = np.array(struct.unpack_from("<7f", d, 9), np.float64)
    fx, fy, cx, cy = struct.unpack_from("<4f", d, 37)
    w, h, n = struct.unpack_from("<3H", d, 53)
    off = 59
    pts = np.frombuffer(d, "<f4", n * 4, off).reshape(-1, 4).astype(np.float64) if n else np.zeros((0, 4))
    off += n * 16
    if kind == b"J":
        dw, dh = struct.unpack_from("<2H", d, off)
        lo, hi = struct.unpack_from("<2f", d, off + 4)
        q = np.frombuffer(d, "<u2", dw * dh, off + 12).astype(np.float32)
        depth = (lo + q * np.float32((hi - lo) / 65535.0)).reshape(dh, dw)
        return dict(ts=ts, t=pose[:3], q=pose[3:], K=(fx, fy, cx, cy), w=w, h=h, pts=pts, jpeg=None, depth=depth)
    jl = struct.unpack_from("<i", d, off)[0]
    jpeg = np.frombuffer(d, np.uint8, jl, off + 4)
    return dict(ts=ts, t=pose[:3], q=pose[3:], K=(fx, fy, cx, cy), w=w, h=h, pts=pts, jpeg=jpeg, depth=None)


def quat_to_R(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


# ----------------------------------------------------------------------------- geometry
# ARCore camera axes (cam.pose): +X right, +Y up, -Z forward, matching the image readout.
def project(pts_w, t, R, K):
    """world points -> pixel (u, v) and depth along the view direction."""
    fx, fy, cx, cy = K
    pc = (pts_w - t) @ R                       # R^T (p - t)
    depth = -pc[:, 2]
    with np.errstate(divide="ignore", invalid="ignore"):
        u = fx * pc[:, 0] / depth + cx
        v = cy - fy * pc[:, 1] / depth
    return u, v, depth


def backproject(D, t, R, K, step):
    """metric depth image -> world points (every `step` pixels)."""
    fx, fy, cx, cy = K
    h, w = D.shape
    vv, uu = np.mgrid[step // 2:h:step, step // 2:w:step]
    d = D[vv, uu]
    pc = np.stack([(uu - cx) / fx * d, -(vv - cy) / fy * d, -d], -1).reshape(-1, 3)
    with np.errstate(all="ignore"):                  # macOS Accelerate gives spurious matmul warnings
        P = pc @ R.T + t
    return P, d.reshape(-1)


def fit_affine_inverse(model_vals, true_depth, iters=4):
    """Robust fit of model = s / depth + t. Returns s, t, inlier mask, median relative error."""
    inv = 1.0 / true_depth
    keep = np.ones(len(inv), bool)
    s = t = None
    for _ in range(iters):
        if keep.sum() < 8:
            return None
        A = np.stack([inv[keep], np.ones(keep.sum())], 1)
        s, t = np.linalg.lstsq(A, model_vals[keep], rcond=None)[0]
        r = model_vals - (s * inv + t)
        mad = np.median(np.abs(r[keep] - np.median(r[keep]))) + 1e-9
        keep = np.abs(r) < 3.0 * 1.4826 * mad + 1e-6
    if s is None or s <= 0:
        return None
    pred_inv = (model_vals - t) / s
    ok = keep & (pred_inv > 0)
    if ok.sum() < 8:
        return None
    rel = np.abs(1.0 / pred_inv[ok] - true_depth[ok]) / true_depth[ok]
    return s, t, keep, float(np.median(rel)), float(ok.mean())


def predicted_depth(model_vals, fit):
    s, t = fit[0], fit[1]
    inv = (model_vals - t) / s
    return np.where(inv > 1e-6, 1.0 / np.maximum(inv, 1e-6), np.inf)


def floor_samples(t, R, K, w, h, cam_height, max_depth, n_side=24):
    max_depth = min(max_depth, 1.5)       # only near floor: far "floor" is often a wall or object
    """Pixels in the lower image whose ray hits the floor plane (cam_height below the camera)
    within max_depth. Returns u, v, depth. Real obstacles there become outliers in the fit."""
    fx, fy, cx, cy = K
    vv, uu = np.mgrid[int(h * 0.5):h - 2:max(1, int(h * 0.5) // n_side), 2:w - 2:max(1, w // n_side)]
    uu, vv = uu.ravel().astype(float), vv.ravel().astype(float)
    dc = np.stack([(uu - cx) / fx, -(vv - cy) / fy, -np.ones_like(uu)], 1)   # camera frame, depth 1
    dw = dc @ R.T
    down = dw[:, 1] < -0.05
    lam = np.full(len(uu), np.inf)
    lam[down] = -cam_height / dw[down, 1]                                      # = depth along view axis
    ok = (lam > 0.3) & (lam < max_depth)
    return uu[ok], vv[ok], lam[ok]


def make_scan(P, d, t, R, args):
    """LiDAR-style 2D scan from the dense depth: for each bearing (2 deg bins), the nearest
    obstacle in the rover's height band, as horizontal range from the camera.
    Bearing 0 = straight ahead, + = right."""
    fwd = R @ np.array([0.0, 0.0, -1.0])
    fh = np.array([fwd[0], 0.0, fwd[2]])
    if np.linalg.norm(fh) < 1e-3:
        return None
    fh /= np.linalg.norm(fh)
    right = np.array([-fh[2], 0.0, fh[0]])
    if args.cam_height > 0:                       # band above the floor, up to rover height
        floor_y = t[1] - args.cam_height
        lo, hi = floor_y + args.scan_lo, floor_y + args.scan_hi
    else:                                         # hand held: around the phone's own height
        lo, hi = t[1] - 0.6, t[1] + 0.3
    valid = np.isfinite(P).all(1) & (d > 0.2)
    edges = np.arange(-args.scan_fov / 2, args.scan_fov / 2 + 0.01, args.scan_bin)
    ranges = np.full(len(edges) - 1, np.nan)
    # which bearings the camera actually saw (any height): there, "no obstacle" means clear
    va = P[valid] - t
    seen_idx = np.unique(np.digitize(np.degrees(np.arctan2(va @ right, va @ fh)), edges) - 1)
    for i in seen_idx:
        if 0 <= i < len(ranges):
            ranges[i] = np.inf                       # seen, nothing at rover height so far
    ok = valid & (d < args.max_depth) & (P[:, 1] >= lo) & (P[:, 1] <= hi)
    v = P[ok] - t
    rng = np.hypot(v @ fh, v @ right)
    brg = np.degrees(np.arctan2(v @ right, v @ fh))
    idx = np.digitize(brg, edges) - 1
    for i in range(len(ranges)):
        r = rng[idx == i]
        if len(r) >= 2:
            ranges[i] = np.percentile(r, 10)        # near side, robust to a stray pixel
    centers = (edges[:-1] + edges[1:]) / 2
    yaw = float(np.arctan2(fh[0], -fh[2]))          # heading: 0 = start direction (-Z), + = right
    return centers, ranges, (float(t[0]), float(t[2]), yaw)


def to_metric(model_map, s, t, max_depth):
    inv = (model_map - t) / s
    D = np.where(inv > 1.0 / (max_depth * 3), 1.0 / np.maximum(inv, 1e-6), 0.0)
    return D.astype(np.float32)


# ----------------------------------------------------------------------------- model
class DepthModel:
    """Any ONNX relative-depth model (Depth Anything / MiDaS). Output: bigger = closer."""

    def __init__(self, path, long_side, threads):
        so = ort.SessionOptions()
        so.intra_op_num_threads = threads
        self.sess = ort.InferenceSession(path, so, providers=["CPUExecutionProvider"])
        inp = self.sess.get_inputs()[0]
        self.name = inp.name
        shp = inp.shape
        self.nchw = shp[1] == 3
        dims = shp[2:4] if self.nchw else shp[1:3]
        self.fixed = all(isinstance(x, int) and x > 0 for x in dims)
        self.fixed_hw = tuple(dims) if self.fixed else None
        self.long_side = long_side
        self.name_short = os.path.basename(path)

    def size_for(self, w, h):
        if self.fixed:
            return self.fixed_hw
        if w >= h:
            W = self.long_side
            H = h * W / w
        else:
            H = self.long_side
            W = w * H / h
        return int(round(H / 14) * 14), int(round(W / 14) * 14)       # ViT patch size 14

    def __call__(self, bgr):
        h, w = bgr.shape[:2]
        H, W = self.size_for(w, h)
        x = cv2.resize(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB), (W, H), interpolation=cv2.INTER_AREA)
        x = (x.astype(np.float32) / 255.0 - MEAN) / STD
        x = x.transpose(2, 0, 1)[None] if self.nchw else x[None]
        out = np.squeeze(self.sess.run(None, {self.name: x.astype(np.float32)})[0]).astype(np.float32)
        return cv2.resize(out, (w, h), interpolation=cv2.INTER_LINEAR)


# ----------------------------------------------------------------------------- receiver
class Latest:
    """Keeps only the newest frame: the model is slower than the phone, never build a queue."""

    def __init__(self, port, forward=()):
        self.forward = list(forward)            # every raw frame is also passed on here (black box recorder)
        self.fsock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 << 20)
        self.sock.bind(("0.0.0.0", port))
        self.lock = threading.Lock()
        self.pkt = None
        self.n_rx = 0
        self.last_jpeg = None                   # newest camera picture (shown with the phone's depth)
        self.t_phone = 0.0                      # last time the phone sent its own depth
        threading.Thread(target=self.run, daemon=True).start()

    def run(self):
        while True:
            d, _ = self.sock.recvfrom(65535)
            for addr in self.forward:
                try:
                    self.fsock.sendto(d, addr)
                except OSError:
                    pass
            p = parse_image_packet(d)
            if p:
                with self.lock:
                    if p["depth"] is not None:          # the phone ran the model: use that
                        p["jpeg"] = self.last_jpeg
                        self.t_phone = time.time()
                        self.pkt = p
                        self.n_rx += 1
                    else:
                        self.last_jpeg = p["jpeg"]
                        if time.time() - self.t_phone > 2.0:   # no depth from the phone: run the model here
                            self.pkt = p
                            self.n_rx += 1

    def take(self):
        with self.lock:
            p, self.pkt = self.pkt, None
            return p


class PointMemory:
    """ARCore points from the last few seconds (world frame). A plain wall or a pause no longer
    drops the scale. Points are de-duplicated on a 2 cm grid."""

    def __init__(self, seconds):
        self.seconds = seconds
        self.buf = deque()

    def add_and_get(self, pts):
        now = time.time()
        if len(pts):
            self.buf.append((now, pts))
        while self.buf and now - self.buf[0][0] > self.seconds:
            self.buf.popleft()
        if not self.buf:
            return np.zeros((0, 4))
        allp = np.vstack([p for _, p in self.buf])
        _, idx = np.unique(np.round(allp[:, :3] / 0.02).astype(np.int64), axis=0, return_index=True)
        return allp[np.sort(idx)]


MEMORY = None


class ScaleKeeper:
    """Smooths the scale over frames and holds the last good one through short dropouts."""

    def __init__(self, hold_s, alpha):
        self.hold_s, self.alpha = hold_s, alpha
        self.st = None          # smoothed (s, t)
        self.t_good = 0.0
        self.err = 0.0

    def update(self, fit):
        now = time.time()
        if fit is not None:
            s, t = fit[0], fit[1]
            if self.st is None or now - self.t_good > self.hold_s:
                self.st = (s, t)
            else:
                a = self.alpha
                self.st = (a * s + (1 - a) * self.st[0], a * t + (1 - a) * self.st[1])
            self.t_good, self.err = now, fit[3]
            return self.st, "live"
        if self.st is not None and now - self.t_good <= self.hold_s:
            return self.st, "held"
        return None, "none"


KEEPER = None
TOFK = {"k": 1.0, "t": 0.0}


class TofRx:
    """Latest laser readings from tof_bridge.py: 'T' + n floats (metres; 0 = nothing in range, -1 = error)."""

    def __init__(self, port):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", port))
        self.lock = threading.Lock()
        self.vals, self.t = None, 0.0          # old front lasers (tof3 / tof6)
        self.zone, self.tz = None, 0.0         # front 8x8: 64 values
        threading.Thread(target=self.run, daemon=True).start()

    def run(self):
        while True:
            d, _ = self.sock.recvfrom(1024)
            if d[:1] == b"Z" and len(d) >= 1 + 64 * 4:
                v = np.frombuffer(d, "<f4", 64, 1).astype(np.float64)
                with self.lock:
                    self.zone, self.tz = v, time.time()
            elif d[:1] == b"T" and len(d) >= 1 + 6 * 4:      # only old front lasers; sensors4 T = sides (not in view)
                n = (len(d) - 1) // 4
                v = np.frombuffer(d, "<f4", n, 1).astype(np.float64)
                with self.lock:
                    self.vals, self.t = v, time.time()

    def latest(self, max_age):
        """('zone', 64 values) if the 8x8 is live, else ('lasers', values), else (None, None)."""
        with self.lock:
            now = time.time()
            if self.zone is not None and now - self.tz <= max_age:
                return "zone", self.zone.copy()
            if self.vals is not None and now - self.t <= max_age:
                return "lasers", self.vals.copy()
            return None, None


TOF = None


def tof_anchors(t, R, K, w, h, dists, args):
    """Laser readings -> (u, v, true depth along the camera axis, label) in this image.
    Each beam's direction is fixed to the phone: yaw left/right, pitch up/down, from the camera axis.
    Uses gravity so phone roll does not matter."""
    f = R @ np.array([0.0, 0.0, -1.0])
    up = np.array([0.0, 1.0, 0.0])
    r = np.cross(f, up)
    if np.linalg.norm(r) < 1e-3:
        return []
    r /= np.linalg.norm(r)
    u_ax = np.cross(r, f)
    origin = t - u_ax * args.tof_down                      # sensors sit a little below the camera
    out = []
    for i, d in enumerate(dists):
        if i >= len(args.tof_yaw):
            break
        if not (0.03 < d < args.tof_max):
            continue
        yb, pb = np.radians(args.tof_yaw[i]), np.radians(args.tof_pitch[i])
        dirv = np.cos(pb) * (np.cos(yb) * f + np.sin(yb) * r) + np.sin(pb) * u_ax
        P = origin + d * dirv
        uu, vv, zz = project(P[None, :], t, R, K)
        if zz[0] > 0.05 and 0 <= uu[0] < w and 0 <= vv[0] < h:
            out.append((float(uu[0]), float(vv[0]), float(zz[0]), i))
    return out


def zone_anchors(t, R, K, w, h, zone, args):
    """Front 8x8 -> (u, v, true depth along the camera axis, zone index) in this image.
    Zone (row r, col c): row 0 = top, col 0 = left; each zone covers zone_deg x zone_deg."""
    f = R @ np.array([0.0, 0.0, -1.0])
    up = np.array([0.0, 1.0, 0.0])
    r_ax = np.cross(f, up)
    if np.linalg.norm(r_ax) < 1e-3:
        return []
    r_ax /= np.linalg.norm(r_ax)
    u_ax = np.cross(r_ax, f)
    origin = t - u_ax * args.tof_down
    out = []
    for i, d in enumerate(zone):
        if not (0.03 < d < args.z_max):
            continue
        rr, cc = divmod(i, 8)
        yb = np.radians((cc - 3.5) * args.zone_deg * args.tof_col_sign)
        pb = np.radians((3.5 - rr) * args.zone_deg + args.tof_tilt)
        dirv = np.cos(pb) * (np.cos(yb) * f + np.sin(yb) * r_ax) + np.sin(pb) * u_ax
        uu, vv, zz = project((origin + d * dirv)[None, :], t, R, K)
        if zz[0] > 0.05 and 0 <= uu[0] < w and 0 <= vv[0] < h:
            out.append((float(uu[0]), float(vv[0]), float(zz[0]), i))
    return out


def fit_from_anchors(mz, min_spread):
    """(model value, true depth) pairs -> (s, t) with model = s / z + t, dropping the worst 20%."""
    if len(mz) < 4:
        return None
    mv = np.array([a for a, _ in mz])
    zs = np.array([b for _, b in mz])
    if zs.max() / zs.min() < min_spread:
        return None
    keep = np.ones(len(zs), bool)
    for _ in range(2):
        A = np.stack([1.0 / zs[keep], np.ones(keep.sum())], 1)
        sf, tf = np.linalg.lstsq(A, mv[keep], rcond=None)[0]
        if sf <= 0:
            return None
        pred = sf / np.maximum(mv - tf, 1e-6)
        err = np.where(mv - tf > 0, np.abs(pred - zs) / zs, 9.0)
        keep = err <= max(np.percentile(err, 80), 0.03)
        if keep.sum() < 4:
            break
    return float(sf), float(tf)


def patch_median(img, u, v, r, positive=True):
    h, w = img.shape
    y0, y1 = max(0, int(v - r)), min(h, int(v + r) + 1)
    x0, x1 = max(0, int(u - r)), min(w, int(u + r) + 1)
    p = img[y0:y1, x0:x1]
    p = p[np.isfinite(p) & (p > 0)] if positive else p[np.isfinite(p)]
    return float(np.median(p)) if len(p) else None


def process(pkt, model, args):
    """One frame -> result dict (metric depth map, points for the map, stats)."""
    t, R, K = pkt["t"], quat_to_R(pkt["q"]), pkt["K"]
    if pkt.get("depth") is not None:                    # depth already computed on the phone
        w, h = int(pkt["w"]), int(pkt["h"])
        bgr = cv2.imdecode(pkt["jpeg"], cv2.IMREAD_COLOR) if pkt["jpeg"] is not None else None
        if bgr is None:
            bgr = np.full((h, w, 3), 50, np.uint8)
        elif bgr.shape[1] != w or bgr.shape[0] != h:
            bgr = cv2.resize(bgr, (w, h))
        m = cv2.resize(pkt["depth"], (w, h), interpolation=cv2.INTER_LINEAR)
    else:
        bgr = cv2.imdecode(pkt["jpeg"], cv2.IMREAD_COLOR)
        if bgr is None:
            return None
        m = model(bgr)
    res = dict(bgr=bgr, model=m, D=None, fit=None, n_pts=0, center=None, phone=pkt.get("depth") is not None)

    pts = pkt["pts"]
    res["n_rx"] = len(pts)
    if len(pts):
        pts = pts[pts[:, 3] >= args.min_conf]
    res["n_conf"] = len(pts)
    pts = MEMORY.add_and_get(pts)                       # + points from the last few seconds
    h, w = m.shape
    U, V, Z = [], [], []
    res["sources"] = []
    if len(pts):
        u, v, dz = project(pts[:, :3], t, R, K)
        ok = (dz > 0.15) & (dz < args.max_depth * 2) & (u >= 0) & (u < w - 1) & (v >= 0) & (v < h - 1)
        res["n_pts"] = int(ok.sum())
        if ok.sum():
            U.append(u[ok]); V.append(v[ok]); Z.append(dz[ok])
            res["proj"] = (u[ok], v[ok])
            res["sources"].append(f"arcore {int(ok.sum())}")
    if args.cam_height > 0:
        fu, fv, fz = floor_samples(t, R, K, w, h, args.cam_height, args.max_depth)
        if len(fu):
            U.append(fu); V.append(fv); Z.append(fz)
            res["floor"] = (fu, fv)
            res["sources"].append(f"floor {len(fu)}")
    # ARCore first. The floor is only an assumption (something may stand on it), so:
    #   enough ARCore points -> keep only floor samples that agree with the ARCore fit (adds density)
    #   few ARCore points    -> floor alone, accepted only if it fits cleanly (it really is floor)
    fit_a = None
    if U and len(U[0]) >= 8:
        mv = m[V[0].astype(int), U[0].astype(int)]
        fit_a = fit_affine_inverse(mv, Z[0])
    if "floor" in res:
        fu, fv = res["floor"]
        fz = Z[-1]
        fm = m[fv.astype(int), fu.astype(int)]
        if fit_a is not None and len(U[0]) >= 15:
            agree = np.abs(predicted_depth(fm, fit_a) - fz) / fz < 0.10
            if agree.sum() >= 8:
                mv = np.concatenate([m[V[0].astype(int), U[0].astype(int)], fm[agree]])
                res["fit"] = fit_affine_inverse(mv, np.concatenate([Z[0], fz[agree]]))
            res["floor"] = (fu[agree], fv[agree])
            res["sources"][-1] = f"floor {int(agree.sum())}"
        elif fit_a is None or len(U[0]) < 15:
            fit_f = fit_affine_inverse(fm, fz)
            if fit_f is not None and fit_f[3] < 0.12 and fit_f[4] > 0.6:
                res["fit"] = fit_f
                res["sources"] = [f"floor {len(fu)}"]
            else:
                res.pop("floor")
                res["sources"] = [x for x in res["sources"] if not x.startswith("floor")]
                res["floor_rejected"] = True
    if res["fit"] is None:
        res["fit"] = fit_a
    last_t = KEEPER.st[1] if KEEPER.st is not None else 0.0
    st, res["scale_state"] = KEEPER.update(res["fit"])
    if res["fit"] is None and st is not None:               # held: reuse last good scale
        res["fit"] = (st[0], st[1], None, KEEPER.err, 0.0)

    # ---- laser ToF: true distances at a few spots
    anchors = []
    kind, vals = TOF.latest(0.4) if TOF is not None else (None, None)
    if kind == "zone":
        res["tof_raw"], res["tof_kind"] = vals, "zone"
        anchors = zone_anchors(t, R, K, w, h, vals, args)
        r_px = K[0] * np.tan(np.radians(min(args.tof_patch_deg, args.zone_deg / 2)))
    else:
        if kind == "lasers":
            res["tof_raw"], res["tof_kind"] = vals, "lasers"
            anchors = tof_anchors(t, R, K, w, h, vals, args)
        r_px = K[0] * np.tan(np.radians(args.tof_patch_deg))
    res["tof_px"] = []

    many = len(anchors) >= args.z_min_anchors                # enough 8x8 zones: they set the scale
    if anchors and (st is None or many):
        mz = [(patch_median(m, u, v, r_px, positive=False), z) for u, v, z, _ in anchors]
        mz = [(mv, z) for mv, z in mz if mv is not None]
        zs = np.array([z for _, z in mz]) if mz else np.zeros(0)
        fz = fit_from_anchors(mz, 1.12) if many else None
        if fz is not None:
            st = fz
        elif st is None and len(mz) >= 2 and zs.max() / zs.min() > 1.08:   # few lasers: fit scale + offset
            A = np.stack([1.0 / zs, np.ones(len(zs))], 1)
            sf, tf = np.linalg.lstsq(A, np.array([mv for mv, _ in mz]), rcond=None)[0]
            if sf > 0:
                st = (float(sf), float(tf))
        if st is None and mz:                                # same distance: keep the last known offset
            if KEEPER.st is not None:
                t0 = last_t
            else:                                            # cold start: offset just below the farthest pixel
                lo = float(np.percentile(m, 1))
                t0 = 0.0 if lo > 0 else lo - 0.05 * float(np.ptp(m))
            ss = [(mv - t0) * z for mv, z in mz if (mv - t0) > 0]
            if ss:
                st = (float(np.median(ss)), t0)
                res["tof_approx"] = KEEPER.st is None
        if st is not None:
            res["fit"] = (st[0], st[1], None, 0.0, 0.0)
            res["scale_state"] = "tof"
            res["sources"] = ([f"8x8 {len(mz)} zones"] if fz is not None else
                              [f"tof {len(mz)} only" + (" (approx)" if res.get("tof_approx") else "")])
    if st is None:
        res["fit"] = None
        return res
    s, tt = st
    D = to_metric(m, s, tt, args.max_depth)
    h, w = D.shape

    def centre(img):
        pc = img[h // 2 - 5:h // 2 + 6, w // 2 - 5:w // 2 + 6]
        pc = pc[pc > 0]
        return float(np.median(pc)) if len(pc) else None

    res["center_base"] = centre(D)
    ks = []
    for u, v, z, i in anchors:
        dm = patch_median(D, u, v, r_px)
        if dm:
            ks.append(z / dm)
        res["tof_px"].append((u, v, z, i, dm))
    if ks and res.get("scale_state") != "tof":
        k = float(np.clip(np.median(ks), 0.6, 1.6))
        a = args.tof_smooth if time.time() - TOFK["t"] < 1.0 else 1.0
        TOFK["k"] = a * k + (1 - a) * TOFK["k"]
        TOFK["t"] = time.time()
        D = D * TOFK["k"]
        res["tof_k"] = TOFK["k"]
        res["sources"] = res.get("sources", []) + [f"tof {len(ks)}"]
    res["D"] = D
    res["center"] = centre(D)

    P, d = backproject(D, t, R, K, args.step)
    res["scan"] = make_scan(P, d, t, R, args)
    keep = (np.isfinite(P).all(1) & (d > 0.3) & (d < args.max_depth)
            & (P[:, 1] >= args.min_h) & (P[:, 1] <= args.max_h))
    xz = P[keep][:, [0, 2]]
    # one point per map cell: far fewer bytes to send
    cells = np.unique(np.round(xz / args.cell).astype(np.int32), axis=0) if len(xz) else np.zeros((0, 2))
    res["world_xz"] = (cells * args.cell).astype(np.float32)
    return res


def send_to_viewer(sock, addr, ts, xz, chunk=1000):
    # macOS limits UDP datagrams to ~9 KB: 1000 points x 8 bytes per packet
    for i in range(0, len(xz), chunk):
        part = xz[i:i + chunk]
        sock.sendto(b"D" + struct.pack("<qi", ts, len(part)) + part.astype("<f4").tobytes(), addr)


HOVER = {"xy": None, "panel": None}
args_win_width = 720          # whole window width in px; the window must fit a laptop screen


def on_mouse(event, x, y, flags, param):
    HOVER["xy"] = (x, y)


def draw_grid(vis, D, rows=3, cols=3):
    h, w = D.shape
    for i in range(rows):
        for j in range(cols):
            y0, y1 = i * h // rows, (i + 1) * h // rows
            x0, x1 = j * w // cols, (j + 1) * w // cols
            cell = D[y0:y1, x0:x1]
            cell = cell[cell > 0]
            cv2.rectangle(vis, (x0, y0), (x1 - 1, y1 - 1), (255, 255, 255), 1)
            if len(cell):
                txt = f"{np.median(cell):.2f}"
                cv2.putText(vis, txt, (x0 + 8, y0 + 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 4)
                cv2.putText(vis, txt, (x0 + 8, y0 + 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)


def draw_radar(width, scan, max_r=4.0, height=230):
    img = np.zeros((height, width, 3), np.uint8)
    cx, cy = width // 2, height - 15
    k = (height - 40) / max_r
    for r in (1, 2, 3, 4):
        cv2.ellipse(img, (cx, cy), (int(r * k), int(r * k)), 0, 180, 360, (60, 60, 60), 1)
        cv2.putText(img, f"{r} m", (cx + int(r * k) - 30, cy - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (120, 120, 120), 1)
    title = "LIDAR-STYLE SCAN (rover height band)"
    if scan is None:
        cv2.putText(img, title + ": no data", (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1)
        return img
    brg, rng = scan[0], scan[1]
    for b, r in zip(brg, rng):
        a = np.radians(b)
        dx, dy = np.sin(a), -np.cos(a)
        if np.isnan(r):
            end = (int(cx + dx * max_r * k), int(cy + dy * max_r * k))
            cv2.line(img, (cx, cy), end, (40, 40, 40), 1)
            continue
        if np.isinf(r):                                       # seen and clear
            end = (int(cx + dx * max_r * k), int(cy + dy * max_r * k))
            cv2.line(img, (cx, cy), end, (0, 90, 0), 1)
            continue
        rr = min(r, max_r)
        col = (0, 0, 255) if r < 0.6 else (0, 200, 255) if r < 1.2 else (0, 220, 0)
        end = (int(cx + dx * rr * k), int(cy + dy * rr * k))
        cv2.line(img, (cx, cy), end, col, 2)
        cv2.circle(img, end, 3, (255, 255, 255), -1)
    cv2.circle(img, (cx, cy), 6, (255, 120, 0), -1)
    if np.isfinite(rng).any():
        i = int(np.nanargmin(np.where(np.isfinite(rng), rng, np.nan)))
        side = "ahead" if abs(brg[i]) < 3 else f"{abs(brg[i]):.0f} deg {'right' if brg[i] > 0 else 'left'}"
        title += f"   nearest {rng[i]:.2f} m, {side}"
    cv2.putText(img, title, (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (230, 230, 230), 1)
    return img


def draw(res, fps, model_name):
    bgr = res["bgr"].copy()
    h, w = bgr.shape[:2]
    many = len(res.get("tof_px", [])) > 8
    for u, v, z, i, dm in res.get("tof_px", []):              # laser / 8x8 spots with true distance
        if many:
            cv2.circle(bgr, (int(u), int(v)), 5, (255, 0, 255), -1)
            continue
        cv2.circle(bgr, (int(u), int(v)), 14, (255, 0, 255), 3)
        cv2.putText(bgr, f"{z:.2f}", (int(u) + 16, int(v) + 6), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4)
        cv2.putText(bgr, f"{z:.2f}", (int(u) + 16, int(v) + 6), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 0, 255), 2)
    if "floor" in res:
        for x, y in zip(*res["floor"]):
            cv2.circle(bgr, (int(x), int(y)), 2, (255, 160, 0), -1)
    if "proj" in res:
        for x, y in zip(*res["proj"]):
            cv2.circle(bgr, (int(x), int(y)), 3, (0, 255, 255), -1)
    m = res["model"]
    if res["D"] is not None:
        D = res["D"]
        vis = np.clip(255 - D / 4.0 * 255, 0, 255).astype(np.uint8)    # near = bright
        vis = cv2.applyColorMap(vis, cv2.COLORMAP_INFERNO)
        vis[D <= 0] = 0
    else:
        mm = (m - m.min()) / (np.ptp(m) + 1e-6)
        vis = cv2.applyColorMap((mm * 255).astype(np.uint8), cv2.COLORMAP_BONE)
    for img in (bgr, vis):
        cv2.drawMarker(img, (w // 2, h // 2), (0, 255, 0), cv2.MARKER_CROSS, 30, 2)
    rot = cv2.ROTATE_90_CLOCKWISE                                # phone held upright
    bgr_r, vis_r = cv2.rotate(bgr, rot), cv2.rotate(vis, rot)
    D_r = cv2.rotate(res["D"], rot) if res["D"] is not None else None
    if D_r is not None:
        draw_grid(vis_r, D_r)
    both = np.hstack([bgr_r, vis_r])
    f = args_win_width / both.shape[1]
    if f != 1.0:
        both = cv2.resize(both, None, fx=f, fy=f)
    HOVER["panel"] = (both.shape[1] // 2, f, D_r)              # hover lookup on the depth half
    if HOVER["xy"] is not None and D_r is not None:
        mx, my = HOVER["xy"]
        my -= 70                                                # header height
        if mx >= both.shape[1] // 2 and 0 <= my < both.shape[0]:
            dx = int((mx - both.shape[1] // 2) / f)
            dy = int(my / f)
            if 0 <= dy < D_r.shape[0] and 0 <= dx < D_r.shape[1] and D_r[dy, dx] > 0:
                txt = f"{D_r[dy, dx]:.2f} m"
                cv2.circle(both, (mx, my), 5, (0, 255, 0), 2)
                cv2.putText(both, txt, (mx + 8, my - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 4)
                cv2.putText(both, txt, (mx + 8, my - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
    if res["fit"] is not None:
        held = res.get("scale_state") == "held"
        line1 = f"CENTER {res['center']:.2f} m" if res["center"] else "CENTER --"
        if res.get("tof_k") and res.get("center_base"):
            line1 += f"   (model alone {res['center_base']:.2f})"
        if held:
            line1 += "  (HELD)"
        src = " + ".join(res["sources"]) if res.get("sources") else "last good scale"
        kk = f"  laser fix x{res['tof_k']:.2f}" if res.get("tof_k") else ""
        tr = res.get("tof_raw")
        if tr is not None and res.get("tof_kind") == "zone":
            good = [x for x in tr if 0.03 < x < 8]
            lz = f"  8x8 {len(good)}/64" + (f" closest {min(good):.2f}" if good else "")
        else:
            lz = ("  lasers " + " ".join("--" if not (0.03 < x < 8) else f"{x:.2f}" for x in tr)) if tr is not None else "  lasers: none"
        line2 = f"scale: {src}{kk}{lz}  {fps:.1f} fps"
        col = (0, 220, 255) if held else (0, 255, 0)
    else:
        line1 = "NO SCALE: no ARCore dots / floor / laser hits"
        tr = res.get("tof_raw")
        if tr is not None and res.get("tof_kind") == "zone":
            lz = f"8x8 {sum(1 for x in tr if 0.03 < x < 8)}/64 zones"
        else:
            lz = ("lasers " + " ".join("--" if not (0.03 < x < 8) else f"{x:.2f}" for x in tr[:3])) if tr is not None else "lasers: NOT RECEIVED"
        line2 = (f"{lz}  ARCore dots {res['n_pts']}"
                 f"  floor: {'not visible' if res.get('floor_rejected') else ('on' if 'floor' in res else 'off (set --cam-height)')}"
                 f"  {fps:.1f} fps")
        col = (0, 0, 255)
    pad = np.zeros((70, both.shape[1], 3), np.uint8)
    cv2.putText(pad, line1, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.9, col, 2)
    cv2.putText(pad, line2 + "  " + model_name, (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (220, 220, 220), 1)
    return np.vstack([pad, both, draw_radar(both.shape[1], res.get("scan"))])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", default=os.path.join(HERE, "models", "depth_anything_v2_small.onnx"))
    ap.add_argument("--port", type=int, default=5008, help="camera frames from the phone")
    ap.add_argument("--view-jpg", help="write the view as a JPEG here (headless / web page)")
    ap.add_argument("--view-hz", type=float, default=3.0)
    ap.add_argument("--fwd-img", default="", help="also pass every camera frame to host:port (black box recorder)")
    ap.add_argument("--viewer", default="127.0.0.1:5005", help="where to send depth points (phone_viewer)")
    ap.add_argument("--brain", default="127.0.0.1:5009", help="where to send scans (local_map.py)")
    ap.add_argument("--size", type=int, default=336, help="model input long side (multiple of 14)")
    ap.add_argument("--threads", type=int, default=4)
    ap.add_argument("--mode", choices=["hand", "rover"], default="hand")
    ap.add_argument("--max-depth", type=float, default=4.0, help="ignore depth beyond this, m")
    ap.add_argument("--min-conf", type=float, default=0.0, help="ARCore point confidence for scaling")
    ap.add_argument("--memory", type=float, default=3.0, help="seconds of ARCore points to remember")
    ap.add_argument("--hold", type=float, default=1.5, help="seconds to keep the last good scale")
    ap.add_argument("--smooth", type=float, default=0.4, help="scale smoothing 0-1 (1 = no smoothing)")
    ap.add_argument("--cam-height", type=float, default=None,
                    help="camera height above the floor, m. Turns on floor scaling. "
                         "Default: 0.25 in rover mode, off in hand mode")
    ap.add_argument("--step", type=int, default=6, help="pixel step for map points")
    ap.add_argument("--cell", type=float, default=0.05, help="map cell size, m (same as the viewer)")
    ap.add_argument("--no-window", action="store_true")
    ap.add_argument("--tof-port", type=int, default=5011, help="laser readings from tof_bridge.py")
    ap.add_argument("--no-tof", action="store_true")
    ap.add_argument("--tof-yaw", default="-20,0,20", help="beam directions left/right of the camera, deg")
    ap.add_argument("--tof-pitch", default="0,0,0", help="beam tilt up (+) / down (-), deg")
    ap.add_argument("--tof-down", type=float, default=0.03, help="sensors this far below the camera, m")
    ap.add_argument("--tof-max", type=float, default=2.0, help="ignore laser readings beyond this, m")
    ap.add_argument("--tof-patch-deg", type=float, default=5.0, help="image area compared with each laser")
    ap.add_argument("--tof-smooth", type=float, default=0.5, help="laser correction smoothing 0-1")
    ap.add_argument("--zone-deg", type=float, default=45.0 / 8, help="8x8 zone size, deg")
    ap.add_argument("--tof-tilt", type=float, default=0.0, help="8x8 tilt vs the camera, deg (+ up)")
    ap.add_argument("--tof-col-sign", type=float, default=1.0, help="-1 if the 8x8 left/right is mirrored")
    ap.add_argument("--z-max", type=float, default=4.0, help="ignore 8x8 readings beyond this, m")
    ap.add_argument("--z-min-anchors", type=int, default=8, help="this many 8x8 zones in view = 8x8 sets the scale")
    ap.add_argument("--win", type=int, default=720, help="window width, px (smaller if it does not fit)")
    ap.add_argument("--scan-fov", type=float, default=80, help="scan width, deg")
    ap.add_argument("--scan-bin", type=float, default=2, help="scan resolution, deg")
    ap.add_argument("--scan-lo", type=float, default=0.05, help="scan band bottom above floor, m")
    ap.add_argument("--scan-hi", type=float, default=0.6, help="scan band top above floor, m (rover height)")
    args = ap.parse_args()
    args.min_h, args.max_h = (-1.0, 1.0) if args.mode == "hand" else (-0.12, 1.2)
    if args.cam_height is None:
        args.cam_height = 0.25 if args.mode == "rover" else 0.0
    global MEMORY, KEEPER, args_win_width, TOF
    args.tof_yaw = [float(x) for x in args.tof_yaw.split(",")]
    args.tof_pitch = [float(x) for x in args.tof_pitch.split(",")]
    while len(args.tof_pitch) < len(args.tof_yaw):
        args.tof_pitch.append(0.0)
    if not args.no_tof:
        TOF = TofRx(args.tof_port)
    args_win_width = args.win
    MEMORY = PointMemory(args.memory)
    KEEPER = ScaleKeeper(args.hold, args.smooth)

    if not os.path.exists(args.model):
        print("model not found:", args.model, "\nrun: python3 download_models.py")
        return
    model = DepthModel(args.model, args.size, args.threads)
    rx = Latest(args.port, [(h, int(pt)) for h, pt in (x.split(":") for x in args.fwd_img.split(",") if x)])
    out = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    vh, vp = args.viewer.split(":")
    bh, bp = args.brain.split(":")
    print(f"model {model.name_short}, waiting for camera frames on UDP {args.port} ...")

    fps, t_last, n = 0.0, time.time(), 0
    t_view = 0.0
    while True:
        pkt = rx.take()
        if pkt is None:
            if not args.no_window:
                cv2.waitKey(10)
            else:
                time.sleep(0.01)
            continue
        t0 = time.time()
        res = process(pkt, model, args)
        if res is None:
            continue
        dt = time.time() - t0
        fps = 0.8 * fps + 0.2 * (1.0 / max(dt, 1e-3)) if fps else 1.0 / max(dt, 1e-3)
        if res.get("world_xz") is not None and len(res["world_xz"]):
            send_to_viewer(out, (vh, int(vp)), pkt["ts"], res["world_xz"])
        if res.get("scan") is not None:                 # 'S' scan -> local_map.py (the driving brain)
            brg, rng, (sx, sz, syaw) = res["scan"]
            enc = np.where(np.isnan(rng), -1.0, np.where(np.isinf(rng), 99.0, rng))   # -1 unseen, 99 clear
            out.sendto(b"S" + struct.pack("<q3fi", pkt["ts"], sx, sz, syaw, len(brg))
                       + np.stack([brg, enc], 1).astype("<f4").tobytes(), (bh, int(bp)))
        n += 1
        if args.view_jpg and time.time() - t_view > 1.0 / args.view_hz:   # headless: picture for the web page
            t_view = time.time()
            write_jpg(args.view_jpg, draw(res, fps, "depth ON PHONE" if res.get("phone") else model.name_short), 640)
        if args.no_window:
            if time.time() - t_last > 2:
                t_last = time.time()
                fe = (f"{res['fit'][3] * 100:.0f}% ({res.get('scale_state')}: {' + '.join(res['sources'])})"
                      if res["fit"] else "--")
                c = f"{res['center']:.2f} m" if res.get("center") else "--"
                sc = res.get("scan")
                fin = sc[1][np.isfinite(sc[1])] if sc is not None else []
                near = f"{fin.min():.2f} m" if len(fin) else "--"
                print(f"frames {n}  {fps:.1f} fps  centre {c}  nearest {near}  fit err {fe}  "
                      f"ARCore pts sent {res.get('n_rx', 0)} conf ok {res.get('n_conf', 0)} in view {res['n_pts']}",
                      flush=True)
        else:
            cv2.imshow("MINUSZERO depth", draw(res, fps, "depth ON PHONE" if res.get("phone") else model.name_short))
            if n == 1:
                cv2.setMouseCallback("MINUSZERO depth", on_mouse)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break


if __name__ == "__main__":
    main()
