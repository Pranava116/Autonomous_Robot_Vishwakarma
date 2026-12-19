"""
sensors.py : where each distance sensor sits on the rover and how its readings go into the map.

Positions are relative to the phone camera (the rover's pose comes from the phone):
  front 8x8   : just below the phone, looking forward. 64 zones, 45 deg x 45 deg.
  left, right : on the deck edges, a little behind the phone, looking straight out sideways.
  back        : at the back edge, looking straight back.
Angles: yaw 0 = forward, + = right (same as the rest of the code). Forward is -z, right is +x.
"""
import math

import numpy as np


def add_args(ap):
    g = ap.add_argument_group("sensor mounting")
    g.add_argument("--zone-deg", type=float, default=45.0 / 8, help="8x8 zone size, deg")
    g.add_argument("--tof-height", type=float, default=0.12, help="8x8 height above the floor, m")
    g.add_argument("--tof-tilt", type=float, default=0.0, help="8x8 tilt, deg (+ up, - down)")
    g.add_argument("--tof-col-sign", type=float, default=1.0, help="-1 if the 8x8 left/right is mirrored")
    g.add_argument("--obst-min-h", type=float, default=0.04, help="lower = floor, m")
    g.add_argument("--obst-max-h", type=float, default=0.60, help="higher = overhead, the rover fits under, m")
    g.add_argument("--side-back", type=float, default=0.15, help="side sensors this far behind the phone, m")
    g.add_argument("--side-half", type=float, default=0.12, help="side sensors this far left/right of centre, m")
    g.add_argument("--back-off", type=float, default=0.45, help="back sensor this far behind the phone, m")
    g.add_argument("--side-range", type=float, default=1.2, help="side/back sensors: max trusted range, m")
    g.add_argument("--use-side", type=int, default=1,
                   help="0 = ignore the left/right/back sensors, map with the front 8x8 + camera only")
    g.add_argument("--side-min", type=float, default=0.0,
                   help="side/back readings closer than this are the rover's own body/wires: ignored, m")
    g.add_argument("--hole-check", type=int, default=1, help="1 = 8x8 bottom rows watch for holes in the floor")


def _fwd(yaw):
    return math.sin(yaw), -math.cos(yaw)


def _right(yaw):
    return math.cos(yaw), math.sin(yaw)


def zone_points(zone, a):
    """64 readings -> list of (col_yaw_rad, horizontal_range, height, kind) for valid zones.
    kind: 'obst' (something the rover would hit), 'floor', 'over' (overhead), 'hole' (floor missing)."""
    out = []
    if zone is None:
        return out
    zd = a.zone_deg
    for r in range(8):
        pitch = math.radians((3.5 - r) * zd + a.tof_tilt)
        for c in range(8):
            yaw_off = math.radians((c - 3.5) * zd * a.tof_col_sign)
            d = float(zone[r * 8 + c])
            if pitch < math.radians(-4) and a.hole_check:
                e = a.tof_height / math.sin(-pitch)          # where the floor should be along this zone
                if e < 1.8 and d > e * 1.4 + 0.10:           # reading much farther than the floor: hole
                    out.append((yaw_off, e * math.cos(pitch), 0.0, "hole"))
                    continue
            if d <= 0:
                continue
            rh = d * math.cos(pitch)
            hgt = a.tof_height + d * math.sin(pitch)
            if hgt < a.obst_min_h:
                kind = "floor"
            elif hgt > a.obst_max_h:
                kind = "over"
            else:
                kind = "obst"
            out.append((yaw_off, rh, hgt, kind))
    return out


def insert(g, pose, las, a):
    """Put the 8x8 + side + back readings into the bird's-eye grid."""
    if pose is None or las is None:
        return
    x, z, yaw = pose
    zone = las.get("zone")
    if zone is not None:
        pts = zone_points(zone, a)
        zd = math.radians(a.zone_deg)
        for c in range(8):                                   # one ray per column
            yo = math.radians((c - 3.5) * a.zone_deg * a.tof_col_sign)
            col = [p for p in pts if abs(p[0] - yo) < zd / 2]
            hits = [p[1] for p in col if p[3] in ("obst", "hole")]
            ang = yaw + yo
            if hits:
                g.ray(x, z, ang, min(hits), True, 4.0)
            else:
                free = [p[1] for p in col if p[3] in ("floor", "over")]
                reach = min(max(free), 2.5) if free else 1.0
                g.ray(x, z, ang, reach, False, reach)
    side = las.get("side") if a.use_side else None
    if side is not None:
        fx, fz = _fwd(yaw)
        rx, rz = _right(yaw)
        mounts = [
            (x - a.side_back * fx - a.side_half * rx, z - a.side_back * fz - a.side_half * rz, yaw - math.pi / 2),
            (x - a.side_back * fx + a.side_half * rx, z - a.side_back * fz + a.side_half * rz, yaw + math.pi / 2),
            (x - a.back_off * fx, z - a.back_off * fz, yaw + math.pi),
        ]
        for (ox, oz, ang), d in zip(mounts, side):
            if d < 0 or (0 < d < a.side_min):
                continue                                     # error, or the sensor seeing the rover itself
            if d == 0 or d > a.side_range:
                g.ray(ox, oz, ang, 0.8, False, 0.8)
            else:
                g.ray(ox, oz, ang, d, True, a.side_range)


def front_min(las, a, half_width=None):
    """Closest thing in the rover's path ahead (obstacle or hole), metres, or None."""
    if las is None or las.get("zone") is None:
        return None
    hw = (half_width if half_width is not None else a.half_width) + 0.05
    best = None
    for yo, rh, _, kind in zone_points(las["zone"], a):
        if kind not in ("obst", "hole"):
            continue
        if abs(rh * math.sin(yo)) > hw:                     # beside the path, not in it
            continue
        ahead = rh * math.cos(yo)
        if best is None or ahead < best:
            best = ahead
    return best


SIDE_MIN = 0.0                                               # set from --side-min at start
USE_SIDE = True                                              # set from --use-side at start


def side_dist(las, i):
    """0 = left, 1 = right, 2 = back. Metres, None = nothing / no data."""
    if not USE_SIDE or las is None or las.get("side") is None:
        return None
    d = las["side"][i]
    return d if d > max(0.0, SIDE_MIN) else None
