"""2026-12-13 goal keeper core (no ROS). Map = OccupancyGrid-like: data[row][col] in 0..100 or -1, row 0 = origin y.
Clearance = shortest distance from the robot OUTLINE (footprint at the goal pose) to an occupied/unknown map cell [m]."""
import math
import numpy as np
from scipy.ndimage import distance_transform_edt

FOOTPRINT = ((0.162, 0.30), (0.162, -0.30), (-0.498, -0.30), (-0.498, 0.30))   # nav2_params.yaml:85 (same as costmaps)


class ClearanceMap:
    def __init__(self, data, width, height, resolution, origin_x, origin_y, occupied=65, unknown_blocks=True):
        g = np.asarray(data, dtype=np.int16).reshape(height, width)
        blocked = g >= occupied
        if unknown_blocks:
            blocked |= g < 0
        self.res, self.ox, self.oy = resolution, origin_x, origin_y
        self.w, self.h = width, height
        # distance [m] from every cell centre to the nearest blocked cell centre, minus half a cell = to its edge
        self.dist = distance_transform_edt(~blocked) * resolution - resolution / 2.0
        self.dist[blocked] = 0.0

    def _sample(self, xs, ys):
        c = np.floor((xs - self.ox) / self.res).astype(int)
        r = np.floor((ys - self.oy) / self.res).astype(int)
        out = np.zeros(xs.shape)
        ok = (c >= 0) & (c < self.w) & (r >= 0) & (r < self.h)
        out[ok] = np.maximum(self.dist[r[ok], c[ok]], 0.0)
        return out                               # outside the map = 0 (blocked)


def outline_points(step=0.025, footprint=FOOTPRINT):
    """Points on the footprint edge and inside it (robot frame)."""
    xs = [p[0] for p in footprint]; ys = [p[1] for p in footprint]
    gx = np.arange(min(xs), max(xs) + 1e-9, step); gy = np.arange(min(ys), max(ys) + 1e-9, step)
    X, Y = np.meshgrid(np.append(gx, max(xs)), np.append(gy, max(ys)))
    return np.stack([X.ravel(), Y.ravel()], axis=1)


_PTS = outline_points()


def clearance(cm, x, y, yaw, pts=_PTS):
    c, s = math.cos(yaw), math.sin(yaw)
    wx = x + c * pts[:, 0] - s * pts[:, 1]
    wy = y + s * pts[:, 0] + c * pts[:, 1]
    return float(cm._sample(wx, wy).min())


def centre_distance(cm, x, y):
    """Distance from the rotation centre (base_footprint) to the nearest blocked cell [m]."""
    return float(cm._sample(np.array([x]), np.array([y]))[0])


SPIN_RADIUS = math.hypot(0.498, 0.30)   # 0.581 m: circle swept by the rear corners when turning on the spot


def adjust_goal(cm, x, y, yaw, spin_margin=0.10, need_outline=0.25, search=1.0, step=0.05):
    """Move a goal (same heading) to the NEAREST position within `search` m that is
       tier 1 "spin-safe":  rotation centre >= SPIN_RADIUS + spin_margin from any wall cell (the robot can turn on the
                            spot there afterwards, e.g. for the next U-turn), else
       tier 2 "clear":      robot outline >= need_outline from any wall cell, else
       tier 3:              the position with the largest outline clearance (never worse than the click).
    Returns dict(x, y, moved, tier, clear_before, clear_after, centre_before, centre_after)."""
    need_centre = SPIN_RADIUS + spin_margin
    cb, kb = clearance(cm, x, y, yaw), centre_distance(cm, x, y)
    n = int(round(search / step))
    cands = sorted(((i * step) ** 2 + (j * step) ** 2, i, j) for i in range(-n, n + 1) for j in range(-n, n + 1))
    cands = [(math.sqrt(d2), x + i * step, y + j * step) for d2, i, j in cands if d2 <= search * search + 1e-9]
    found = {1: None, 2: None}; best3 = (cb, 0.0, x, y)
    for d, cx, cy in cands:                      # nearest first (the click itself is first, d = 0)
        cl = clearance(cm, cx, cy, yaw)
        if found[1] is None and cl > 0.0 and centre_distance(cm, cx, cy) >= need_centre:
            found[1] = (d, cx, cy); break
        if found[2] is None and cl >= need_outline:
            found[2] = (d, cx, cy)
        if cl > best3[0] + 1e-6:
            best3 = (cl, d, cx, cy)
    if found[1]:
        tier, (d, nx, ny) = 1, found[1]
    elif found[2]:
        tier, (d, nx, ny) = 2, found[2]
    else:
        tier, d, nx, ny = 3, best3[1], best3[2], best3[3]
    return dict(x=nx, y=ny, moved=d, tier=tier, clear_before=cb, clear_after=clearance(cm, nx, ny, yaw),
                centre_before=kb, centre_after=centre_distance(cm, nx, ny))
