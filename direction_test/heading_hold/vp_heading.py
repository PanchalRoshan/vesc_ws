"""Heading vs the corridor from ONE camera picture (2026-12-13): the floor tile grout lines run along the corridor, so they
meet at the vanishing point; its column gives the heading without any odometry:  heading = atan((u_vp - cx) / fx)
(+ = robot turned LEFT/counter-clockwise of the corridor direction: the corridor then appears to the RIGHT of the image centre). Lines across the corridor (near-horizontal in the image) are ignored.
usage: python3 vp_heading.py IMAGE [IMAGE ...]"""
import math, sys
import cv2, numpy as np
FX, CX, CY = 1032.095, 629.45, 359.64

def vp_heading(path, debug=None):
    img = cv2.imread(path); g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY); H, W = g.shape
    floor = g[int(CY) + 50:, :]                                        # floor only (below the horizon + margin)
    e = cv2.Canny(cv2.GaussianBlur(floor, (5, 5), 0), 30, 90)
    L = cv2.HoughLinesP(e, 1, np.pi / 720, 60, minLineLength=80, maxLineGap=8)
    if L is None: return None
    L = L[:, 0, :].astype(float); L[:, [1, 3]] += int(CY) + 50
    keep = []
    for x1, y1, x2, y2 in L:
        dx, dy = x2 - x1, y2 - y1
        if abs(dy) < 0.12 * abs(dx) + 1e-9: continue                    # across-corridor lines (near horizontal)
        keep.append((x1, y1, x2, y2))
    if len(keep) < 4: return None
    A = []; b = []
    for x1, y1, x2, y2 in keep:                                         # line: a*x + c*y = d  (normal form)
        nx, ny = y2 - y1, -(x2 - x1); nn = math.hypot(nx, ny); nx, ny = nx / nn, ny / nn
        A.append((nx, ny)); b.append(nx * x1 + ny * y1)
    A, b = np.array(A), np.array(b)
    best = None                                                          # RANSAC on line pairs, then least squares on inliers
    rng = np.random.default_rng(0)
    for _ in range(400):
        i, j = rng.choice(len(A), 2, replace=False)
        try: p = np.linalg.solve(A[[i, j]], b[[i, j]])
        except np.linalg.LinAlgError: continue
        if not (-2 * W < p[0] < 3 * W and 0 < p[1] < CY + 120): continue
        inl = np.abs(A @ p - b) < 3.0
        if best is None or inl.sum() > best[0]: best = (inl.sum(), inl)
    if best is None or best[0] < 4: return None
    inl = best[1]; p, *_ = np.linalg.lstsq(A[inl], b[inl], rcond=None)
    res = np.abs(A[inl] @ p - b[inl])
    return dict(u=p[0], v=p[1], heading=math.degrees(math.atan((p[0] - CX) / FX)), lines=int(inl.sum()), of=len(A), resid=float(np.median(res)))

if __name__ == '__main__':
    for f in sys.argv[1:]:
        r = vp_heading(f)
        print(f'{f.split("/")[-1]}: ' + ('no vanishing point found' if r is None else
              f'heading {r["heading"]:+.2f} deg vs corridor (vp at u {r["u"]:.0f}, v {r["v"]:.0f}; {r["lines"]}/{r["of"]} lines, median miss {r["resid"]:.1f} px)'))
