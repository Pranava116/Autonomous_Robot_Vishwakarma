"""
lidar_view.py : the live map window, LiDAR style.

Dark = not seen yet, grey = free floor, bright = walls / objects (built up as the rover moves).
The rover is drawn where it is, pointing where it faces, with its path, the home point, the
planned route, and the live beams of every sensor (front 8x8 in green, left/right/back in orange).
North-up: "up" on the screen is the direction the rover faced at the start.
"""
import math

import cv2
import numpy as np

import sensors as sn

UNKNOWN = (28, 28, 28)
FREE = (75, 75, 75)
WALL = (255, 230, 60)          # cyan-ish (BGR)
GRID = (45, 45, 45)
GRID_1M = (70, 70, 70)
BEAM_F = (80, 220, 80)
BEAM_S = (40, 150, 255)


def render(g, pose, las, trail, path, target, status, mission, a, view_m=6.0, size=720):
    x, z, yaw = pose
    mpp = view_m / size                                      # metres per pixel
    n = int(math.ceil(view_m / g.cell)) + 4                  # grid cells across the view
    ci, ck = g.idx(x, z)
    i0, k0 = ci - n // 2, ck - n // 2
    sub = np.zeros((n, n), np.float32)
    si0, sk0 = max(0, i0), max(0, k0)
    si1, sk1 = min(g.L.shape[1], i0 + n), min(g.L.shape[0], k0 + n)
    if si1 > si0 and sk1 > sk0:
        sub[sk0 - k0:sk1 - k0, si0 - i0:si1 - i0] = g.L[sk0:sk1, si0:si1]
    col = np.empty((n, n, 3), np.uint8)
    col[:] = UNKNOWN
    col[sub < -0.4] = FREE
    col[sub > 0.8] = WALL
    # place the cell image so the rover sits in the middle
    sc = g.cell / mpp
    cx_cells = (x + g.o) / g.cell - i0                       # rover position inside `sub`, in cells
    cz_cells = (z + g.o) / g.cell - k0
    M = np.float32([[sc, 0, size / 2 - cx_cells * sc], [0, sc, size / 2 - cz_cells * sc]])
    img = cv2.warpAffine(col, M, (size, size), flags=cv2.INTER_NEAREST, borderValue=UNKNOWN)

    to = lambda wx, wz: (int(round((wx - x) / mpp + size / 2)), int(round((wz - z) / mpp + size / 2)))

    # metre grid (0.5 m lines, labels every 1 m, measured from the start point)
    for k in range(int(math.floor((x - view_m) / 0.5)), int(math.ceil((x + view_m) / 0.5)) + 1):
        gx = k * 0.5
        u = to(gx, z)[0]
        if 0 <= u < size:
            cv2.line(img, (u, 0), (u, size), GRID_1M if k % 2 == 0 else GRID, 1)
            if k % 2 == 0:
                cv2.putText(img, f"{gx:+.0f}", (u + 2, size - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (140, 140, 140), 1)
    for k in range(int(math.floor((z - view_m) / 0.5)), int(math.ceil((z + view_m) / 0.5)) + 1):
        gz = k * 0.5
        v = to(x, gz)[1]
        if 0 <= v < size:
            cv2.line(img, (0, v), (size, v), GRID_1M if k % 2 == 0 else GRID, 1)
            if k % 2 == 0:
                cv2.putText(img, f"{-gz:+.0f}", (3, v - 3), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (140, 140, 140), 1)
    # walls again on top of the grid lines
    wall_mask = cv2.warpAffine((sub > 0.8).astype(np.uint8), M, (size, size), flags=cv2.INTER_NEAREST)
    img[wall_mask > 0] = WALL

    # live sensor beams
    if las is not None and las.get("zone") is not None:
        zd = math.radians(a.zone_deg)
        pts = sn.zone_points(las["zone"], a)
        for c in range(8):
            yo = math.radians((c - 3.5) * a.zone_deg * a.tof_col_sign)
            colp = [p for p in pts if abs(p[0] - yo) < zd / 2]
            hits = [p[1] for p in colp if p[3] in ("obst", "hole")]
            ang = yaw + yo
            if hits:
                d, hit = min(hits), True
            else:
                free = [p[1] for p in colp if p[3] in ("floor", "over")]
                d, hit = (min(max(free), 2.5) if free else 1.0), False
            end = to(x + d * math.sin(ang), z - d * math.cos(ang))
            cv2.line(img, to(x, z), end, BEAM_F, 1, cv2.LINE_AA)
            if hit:
                cv2.circle(img, end, 3, (60, 255, 60), -1)
    if las is not None and las.get("side") is not None:
        fx, fz = math.sin(yaw), -math.cos(yaw)
        rx, rz = math.cos(yaw), math.sin(yaw)
        mounts = [(x - a.side_back * fx - a.side_half * rx, z - a.side_back * fz - a.side_half * rz, yaw - math.pi / 2),
                  (x - a.side_back * fx + a.side_half * rx, z - a.side_back * fz + a.side_half * rz, yaw + math.pi / 2),
                  (x - a.back_off * fx, z - a.back_off * fz, yaw + math.pi)]
        for (ox, oz, ang), d in zip(mounts, las["side"]):
            if d < 0:
                continue
            hit = 0 < d <= a.side_range
            dd = d if hit else 0.8
            end = to(ox + dd * math.sin(ang), oz - dd * math.cos(ang))
            cv2.line(img, to(ox, oz), end, BEAM_S, 1, cv2.LINE_AA)
            if hit:
                cv2.circle(img, end, 4, BEAM_S, -1)

    # path driven, planned route, target, home
    if len(trail) > 1:
        cv2.polylines(img, [np.array([to(*p) for p in trail[-3000:]], np.int32)], False, (60, 60, 230), 2, cv2.LINE_AA)
    if path:
        cv2.polylines(img, [np.array([to(x, z)] + [to(*p) for p in path], np.int32)], False, (0, 200, 255), 1, cv2.LINE_AA)
    if target:
        cv2.drawMarker(img, to(*target), (0, 0, 255), cv2.MARKER_TILTED_CROSS, 18, 2)
    hp = to(0.0, 0.0)
    cv2.circle(img, hp, 7, (0, 200, 0), 2)
    cv2.putText(img, "home", (hp[0] + 9, hp[1] + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 200, 0), 1)

    # the rover: outline from the phone (front) back to the back sensor, heading arrow
    L, Wd = a.back_off + 0.05, 2 * a.side_half + 0.06
    fx, fz = math.sin(yaw), -math.cos(yaw)
    rx, rz = math.cos(yaw), math.sin(yaw)
    corners = []
    for f, r in ((0.03, -Wd / 2), (0.03, Wd / 2), (-L, Wd / 2), (-L, -Wd / 2)):
        corners.append(to(x + f * fx + r * rx, z + f * fz + r * rz))
    cv2.fillPoly(img, [np.array(corners, np.int32)], (180, 120, 255))
    cv2.polylines(img, [np.array(corners, np.int32)], True, (255, 255, 255), 1, cv2.LINE_AA)
    cv2.arrowedLine(img, to(x - 0.1 * fx, z - 0.1 * fz), to(x + 0.35 * fx, z + 0.35 * fz), (255, 255, 255), 2,
                    cv2.LINE_AA, tipLength=0.35)

    # header
    hdr = np.zeros((70, size, 3), np.uint8)
    cv2.putText(hdr, mission or "IDLE", (10, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                (0, 200, 255) if mission else (200, 200, 200), 2)
    cv2.putText(hdr, f"x {x:+.2f}  y {-z:+.2f} m   heading {math.degrees(yaw):+.0f} deg   view {view_m:.0f} m (+/- zoom)",
                (260, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (220, 220, 220), 1)
    cv2.putText(hdr, status[:95], (10, 56), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (230, 230, 230), 1)
    return np.vstack([hdr, img])
