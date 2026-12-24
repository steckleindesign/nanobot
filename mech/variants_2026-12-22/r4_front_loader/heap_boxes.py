"""Copied from ../r4_tip_dump/heap.py (2026-12-23), pictures only: brick heaps as boxes the size of a LEGO 2x4 dropped one by one (seeded random), each lowered until it
touches a wall, the floor or another box (separating-axis test). No physics after contact: resting tilts are random, up to 25 deg."""
import math
import numpy as np
HE = np.array([15.9, 7.9, 5.7])
C8 = np.array([(a, b, c) for a in (-1, 1) for b in (-1, 1) for c in (-1, 1)], float)
E20 = np.vstack([C8] + [np.array([np.insert(q, k, 0.0) for q in ((-1, -1), (-1, 1), (1, -1), (1, 1))]) for k in range(3)])

def rot(yaw, pitch, roll):
    cy, sy, cp, sp, cr, sr = [f(math.radians(a)) for a in (yaw, pitch, roll) for f in (math.cos, math.sin)]
    return np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]) @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]]) @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
def sat(c1, R1, h1, c2, R2, h2):     # True if the boxes overlap
    t = c2 - c1
    if np.linalg.norm(t) > np.linalg.norm(h1) + np.linalg.norm(h2): return False
    ax = np.vstack([R1.T, R2.T, np.cross(R1.T[:, None], R2.T[None]).reshape(-1, 3)])
    n = np.linalg.norm(ax, axis=1); ax = ax[n > 1e-6] / n[n > 1e-6][:, None]
    return bool(np.all(np.abs(ax @ t) < (np.abs(ax @ R1) @ h1 + np.abs(ax @ R2) @ h2) - 0.05))
def inside(P, poly):
    a, b = poly, np.roll(poly, -1, 0); x, y = P[:, :1], P[:, 1:2]
    dy = np.where(b[:, 1] == a[:, 1], 1e-9, b[:, 1] - a[:, 1])
    return ((((a[:, 1] > y) != (b[:, 1] > y)) & (x < a[:, 0] + (y - a[:, 1]) * (b[:, 0] - a[:, 0]) / dy)).sum(1) % 2 == 1).all()
def heap(poly, floor, rim, n, seed=1, blocks=(), tries=250, tilt=25.0):
    """rim(x) -> height the centre must stay under. Returns [(centre, R), ...] for up to n bricks."""
    rng, poly, out = np.random.default_rng(seed), np.asarray(poly, float), []
    lo, hi = poly.min(0), poly.max(0)
    for _ in range(n):
        best = None
        for k in range(tries):
            c = np.append(rng.uniform(lo, hi), 0.0)
            f = 0.0 if k % 2 else 1.0
            R = rot(rng.uniform(0, 360), f * rng.uniform(-tilt, tilt), f * rng.uniform(-tilt, tilt))
            P = (E20 * HE) @ R.T
            if not inside(P[:, :2] + c[:2], poly): continue
            zlow = floor - P[:, 2].min(); z = zlow + 70.0
            hit = lambda z: any(sat(np.array([c[0], c[1], z]), R, HE, q, Rq, h) for q, Rq, h in [(q, Rq, HE) for q, Rq in out] + list(blocks))
            if hit(z): continue
            while z - 1.0 >= zlow and not hit(z - 1.0): z -= 1.0
            if z - 1.0 < zlow and not hit(zlow): z = zlow
            if best is None or z < best[0][2]: best = (np.array([c[0], c[1], z]), R)
        if best is None or best[0][2] > rim(best[0][0]): break
        out.append(best)
    return out
def mats(hp):
    out = []
    for c, R in hp:
        M = np.eye(4); M[:3, :3] = R; M[:3, 3] = c - R @ np.array([0, 0, 5.7]); out.append(M)
    return out
