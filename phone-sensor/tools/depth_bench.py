#!/usr/bin/env python3
"""
depth_bench.py : how fast does the depth model run on this computer (Pi)?

Tries every model in depth/models with a few input sizes, prints frames per second and the CPU
temperature, and says which setting to put in rover.conf (DEPTH_MODEL, DEPTH_SIZE).
The 8x8 sensor gives the true distances, so ~2 fps of depth is enough.

  python3 tools/depth_bench.py
  python3 tools/depth_bench.py --seconds 20 --threads 4
"""
import argparse
import glob
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "depth"))
from depth_node import DepthModel  # noqa: E402


def cpu_temp():
    try:
        return int(open("/sys/class/thermal/thermal_zone0/temp").read()) / 1000
    except OSError:
        return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", type=float, default=8, help="per setting")
    ap.add_argument("--threads", type=int, default=os.cpu_count() or 4)
    ap.add_argument("--sizes", default="224,252,336")
    ap.add_argument("--target-fps", type=float, default=2.0)
    a = ap.parse_args()
    models = sorted(glob.glob(os.path.join(HERE, "..", "depth", "models", "*.onnx")))
    if not models:
        print("no models: run  python3 depth/download_models.py --pi")
        return
    img = (np.random.default_rng(0).random((480, 640, 3)) * 255).astype(np.uint8)
    rows = []
    for mp in models:
        for size in [int(x) for x in a.sizes.split(",")]:
            try:
                m = DepthModel(mp, size, a.threads)
            except Exception as e:
                print(f"{os.path.basename(mp)} size {size}: cannot load ({e})")
                continue
            m(img)                                   # warm-up
            n, t0 = 0, time.time()
            while time.time() - t0 < a.seconds:
                m(img)
                n += 1
            fps = n / (time.time() - t0)
            t = cpu_temp()
            rows.append((os.path.basename(mp), size, fps))
            print(f"{os.path.basename(mp):38s} size {size:3d}: {fps:5.2f} fps"
                  + (f"   CPU {t:.0f} C" if t else ""), flush=True)
    ok = [r for r in rows if r[2] >= a.target_fps]
    if ok:
        best = max(ok, key=lambda r: (r[1], "int8" not in r[0], r[2]))   # biggest size that still makes the target
        print(f"\nput in rover.conf:  DEPTH_MODEL={best[0]}  DEPTH_SIZE={best[1]}   ({best[2]:.1f} fps)")
    elif rows:
        best = max(rows, key=lambda r: r[2])
        print(f"\nnothing reaches {a.target_fps} fps; fastest: DEPTH_MODEL={best[0]} DEPTH_SIZE={best[1]} ({best[2]:.1f} fps)")
    t = cpu_temp()
    if t:
        print(f"CPU temperature now {t:.0f} C" + ("  (hot: add a fan / heatsink, the Pi slows down above ~80 C)" if t > 75 else ""))


if __name__ == "__main__":
    main()
