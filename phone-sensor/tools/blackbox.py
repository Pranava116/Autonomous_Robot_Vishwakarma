#!/usr/bin/env python3
"""
blackbox.py : records the phone camera to disk while the rover runs, like a flight recorder.

depth_node.py passes every camera frame here (--fwd-img 127.0.0.1:5018). The frames are written
straight to disk as they arrive (no re-encoding, almost no CPU). When you stop (Ctrl+C) they are
turned into camera.mp4.

  recordings/<date_time>/camera.mjpeg     raw camera stream (plays in VLC as is)
  recordings/<date_time>/frames.csv       frame number, phone timestamp, Mac/Pi time, camera position
  recordings/<date_time>/camera.mp4       made when recording stops
  (rover_brain.py writes log.csv, zones.csv and the maps into the same folder)

Recording stops by itself (nothing is deleted) when the disk has less than --min-free-gb left.

  python3 tools/blackbox.py --dir recordings/20261218_180000
  python3 tools/blackbox.py --convert recordings/20261218_180000     # make camera.mp4 again
"""
import argparse
import csv
import os
import shutil
import signal
import socket
import struct
import sys
import time

import numpy as np

STOP = False


def on_signal(*_):
    global STOP
    STOP = True


def parse(d):
    if len(d) < 69 or d[:1] != b"I":
        return None
    ts = struct.unpack_from("<q", d, 1)[0]
    pose = struct.unpack_from("<7f", d, 9)
    n = struct.unpack_from("<3H", d, 53)[2]
    off = 59 + n * 16
    jl = struct.unpack_from("<i", d, off)[0]
    return ts, pose, d[off + 4:off + 4 + jl]


def to_mp4(folder, fps=None):
    """camera.mjpeg -> camera.mp4 (frame rate taken from frames.csv)."""
    import cv2
    src = os.path.join(folder, "camera.mjpeg")
    if not os.path.exists(src):
        print("nothing to convert in", folder)
        return
    data = open(src, "rb").read()
    times = []
    try:
        with open(os.path.join(folder, "frames.csv")) as f:
            times = [float(r["wall_time"]) for r in csv.DictReader(f)]
    except (OSError, KeyError, ValueError):
        pass
    if fps is None:
        fps = (len(times) - 1) / (times[-1] - times[0]) if len(times) > 2 and times[-1] > times[0] else 15.0
    fps = max(1.0, min(60.0, fps))
    out, i, n = None, 0, 0
    while True:
        a = data.find(b"\xff\xd8", i)
        b = data.find(b"\xff\xd9", a + 2) if a >= 0 else -1
        if a < 0 or b < 0:
            break
        img = cv2.imdecode(np.frombuffer(data[a:b + 2], np.uint8), cv2.IMREAD_COLOR)
        i = b + 2
        if img is None:
            continue
        if out is None:
            h, w = img.shape[:2]
            out = cv2.VideoWriter(os.path.join(folder, "camera.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), fps, (w, h))
        out.write(img)
        n += 1
    if out is not None:
        out.release()
    print(f"camera.mp4: {n} frames at {fps:.1f} fps  ({folder})")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dir", help="recording folder (made if missing)")
    ap.add_argument("--port", type=int, default=5018)
    ap.add_argument("--min-free-gb", type=float, default=2.0, help="stop recording below this much free space")
    ap.add_argument("--convert", metavar="FOLDER", help="only make camera.mp4 from an existing recording")
    ap.add_argument("--no-mp4", action="store_true", help="don't convert at the end (do it later with --convert)")
    a = ap.parse_args()
    if a.convert:
        return to_mp4(a.convert)
    if not a.dir:
        ap.error("--dir is needed")
    os.makedirs(a.dir, exist_ok=True)
    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)
    if hasattr(signal, "SIGHUP"):
        signal.signal(signal.SIGHUP, signal.SIG_IGN)      # keep saving if the SSH / tmux window closes
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 << 20)
    sock.bind(("127.0.0.1", a.port))
    sock.settimeout(0.5)
    vid = open(os.path.join(a.dir, "camera.mjpeg"), "ab")
    fr = open(os.path.join(a.dir, "frames.csv"), "a", newline="")
    w = csv.writer(fr)
    if fr.tell() == 0:
        w.writerow(["frame", "phone_ts_ns", "wall_time", "x", "y", "z", "qx", "qy", "qz", "qw"])
    n, recording, last_check, last_print = 0, True, 0.0, time.time()
    print(f"black box recording camera into {a.dir}", flush=True)
    while not STOP:
        try:
            d, _ = sock.recvfrom(65535)
        except socket.timeout:
            continue
        except OSError:
            break
        now = time.time()
        if now - last_check > 5:
            last_check = now
            free = shutil.disk_usage(a.dir).free / 1e9
            if recording and free < a.min_free_gb:
                recording = False
                print(f"\nDISK ALMOST FULL ({free:.1f} GB free): camera recording PAUSED. "
                      f"Delete old recordings to continue.", flush=True)
            elif not recording and free > a.min_free_gb + 0.5:
                recording = True
                print("\nspace freed: camera recording resumed", flush=True)
        if not recording:
            continue
        p = parse(d)
        if p is None:
            continue
        ts, pose, jpeg = p
        vid.write(jpeg)
        w.writerow([n, ts, f"{now:.3f}"] + [f"{v:.4f}" for v in pose])
        n += 1
        if now - last_print > 10:
            last_print = now
            fr.flush()
            vid.flush()
            print(f"black box: {n} frames, {os.path.getsize(vid.name) / 1e6:.0f} MB", flush=True)
    vid.close()
    fr.close()
    print(f"\nblack box stopped: {n} frames saved")
    if not a.no_mp4 and n:
        to_mp4(a.dir)


if __name__ == "__main__":
    main()
