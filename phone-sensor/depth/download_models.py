#!/usr/bin/env python3
"""Downloads the depth models into depth/models/ (run once, on the Mac and later on the Pi).

  python3 download_models.py            # Depth Anything V2 Small (fp32, best on the Mac)
  python3 download_models.py --pi       # + int8 version (faster on the Pi CPU)
  python3 download_models.py --midas    # + MiDaS small (fastest, lower quality)
"""
import argparse
import os
import sys
import urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
HF = "https://huggingface.co"
MODELS = {
    "depth_anything_v2_small.onnx": [
        f"{HF}/onnx-community/depth-anything-v2-small/resolve/main/onnx/model.onnx"],
    "depth_anything_v2_small_int8.onnx": [
        f"{HF}/onnx-community/depth-anything-v2-small/resolve/main/onnx/model_quantized.onnx",
        f"{HF}/onnx-community/depth-anything-v2-small/resolve/main/onnx/model_int8.onnx"],
    "midas_small.onnx": [
        f"{HF}/Heliosoph/midas-small-onnx/resolve/main/midas_v21_small_256.onnx"],
}


def fetch(name):
    dst = os.path.join(HERE, "models", name)
    if os.path.exists(dst) and os.path.getsize(dst) > 1_000_000:
        print("already have", name)
        return True
    os.makedirs(os.path.dirname(dst), exist_ok=True)
    for url in MODELS[name]:
        try:
            print("downloading", name, "from", url)
            def hook(b, bs, total):
                if total > 0:
                    sys.stdout.write(f"\r  {min(100, b * bs * 100 // total)}%")
                    sys.stdout.flush()
            urllib.request.urlretrieve(url, dst + ".part", hook)
            os.replace(dst + ".part", dst)
            print(f"\r  done, {os.path.getsize(dst) / 1e6:.0f} MB")
            return True
        except Exception as e:
            print("\n  failed:", e)
    print(f"Could not download {name}. Open the link above in a browser, save it as depth/models/{name}")
    return False


ap = argparse.ArgumentParser()
ap.add_argument("--pi", action="store_true")
ap.add_argument("--midas", action="store_true")
a = ap.parse_args()
fetch("depth_anything_v2_small.onnx")
if a.pi:
    fetch("depth_anything_v2_small_int8.onnx")
if a.midas:
    fetch("midas_small.onnx")
