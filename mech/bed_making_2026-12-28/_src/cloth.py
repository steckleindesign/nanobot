"""Duvet on a single bed, position-based cloth. Makes the bed messy, then pulls the two top-edge loops to the pillow line
the way a winch on a cord would, and saves the cloth at each stage for the pictures.

Units mm, s. x across the bed (robot's dock side is -x), y along it (head at +y), z up.
Run: python cloth.py <out.npz> [preview.png]
"""
import sys, numpy as np
from scipy.spatial import cKDTree

BW, BL, BH = 990.0, 1900.0, 520.0            # mattress width, length, top height (twin bed)
S = 30.0; NX, NY = 48, 68                    # duvet 1410 x 2010
PILLOW_Y = 500.0                             # the made duvet's top edge: pillows sit between here and the headboard
TH = 13.0                                    # half thickness of the duvet
G = 9810.0; DT = 1 / 240; ITER = 8
MU_S, MU_K = 0.55, 0.45                      # duvet cover on a cotton sheet (guess)
JL, JR = 7, NX - 8                           # columns of the two loops: where the top edge crosses the mattress edges (x = -/+ 490)
rng = np.random.default_rng(4)


def made():
    P = np.zeros((NY, NX, 3))
    P[..., 0] = (np.arange(NX) - (NX - 1) / 2) * S
    P[..., 1] = PILLOW_Y - (NY - 1 - np.arange(NY))[:, None] * S
    P[..., 2] = BH + TH + 1
    return P


class Pillow:
    def __init__(s, c, r, yaw): s.c = np.array(c, float); s.r = np.array(r, float); a = np.radians(yaw); s.R = np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]])
    def push(s, X):
        q = (X - s.c) @ s.R / (s.r + TH); k = np.linalg.norm(q, axis=-1)
        m = k < 1
        if m.any(): X[m] = s.c + ((q[m] / k[m][:, None]) * (s.r + TH)) @ s.R.T


def sets():
    """Independent groups of (a, b, rest, stiffness) index pairs for Gauss-Seidel by slices."""
    I, J = np.meshgrid(np.arange(NY), np.arange(NX), indexing="ij"); out = []
    def add(di, dj, k, par):
        ok = (I + di < NY) & (J + dj < NX) & (J + dj >= 0)
        for p in par:
            m = ok & p(I, J); a = (I[m], J[m]); b = (I[m] + di, J[m] + dj)
            out.append((a, b, S * np.hypot(di, dj), k))
    add(0, 1, 1.0, [lambda i, j: j % 2 == 0, lambda i, j: j % 2 == 1])
    add(1, 0, 1.0, [lambda i, j: i % 2 == 0, lambda i, j: i % 2 == 1])
    add(1, 1, 0.6, [lambda i, j: i % 2 == 0, lambda i, j: i % 2 == 1])
    add(1, -1, 0.6, [lambda i, j: i % 2 == 0, lambda i, j: i % 2 == 1])
    add(0, 2, 0.25, [lambda i, j: j % 4 < 2, lambda i, j: j % 4 >= 2])
    add(2, 0, 0.25, [lambda i, j: i % 4 < 2, lambda i, j: i % 4 >= 2])
    return out


class Sim:
    def __init__(s):
        s.P = made(); s.V = np.zeros_like(s.P); s.C = sets(); s.pillows = []; s.pin = {}; s.t = 0.0; s.tension = 0.0
        ii, jj = np.meshgrid(np.arange(NY), np.arange(NX), indexing="ij"); s.gi, s.gj = ii.ravel(), jj.ravel()

    def collide(s, X, prev):
        # mattress and base as one block down to the floor
        px = BW / 2 + TH - np.abs(X[..., 0]); py = BL / 2 + TH - np.abs(X[..., 1]); pz = BH + TH - X[..., 2]
        ins = (px > 0) & (py > 0) & (pz > 0)
        top = ins & (pz <= px) & (pz <= py)
        if top.any():
            pen = pz[top]; X[..., 2][top] += pen
            d = X[top][:, :2] - prev[top][:, :2]; n = np.linalg.norm(d, axis=1) + 1e-12
            keep = np.where(n < MU_S * pen, 0.0, np.maximum(0.0, 1 - MU_K * pen / n))
            Xt = X[top]; Xt[:, :2] = prev[top][:, :2] + d * keep[:, None]; X[top] = Xt
        sx = ins & ~top & (px <= py)
        if sx.any(): X[..., 0][sx] += np.sign(X[..., 0][sx]) * px[sx]; X[..., 2][sx] = prev[..., 2][sx] + (X[..., 2][sx] - prev[..., 2][sx]) * 0.6
        sy = ins & ~top & ~sx
        if sy.any(): X[..., 1][sy] += np.sign(X[..., 1][sy]) * py[sy]
        hb = X[..., 1] > BL / 2 - TH                                       # headboard
        X[..., 1][hb & (X[..., 2] > BH)] = BL / 2 - TH
        fl = X[..., 2] < TH
        if fl.any(): X[..., 2][fl] = TH; X[..., :2][fl] = prev[..., :2][fl] + (X[..., :2][fl] - prev[..., :2][fl]) * 0.3
        for p in s.pillows: p.push(X)

    def selfc(s, X, dmin=2 * TH):
        F = X.reshape(-1, 3); pr = cKDTree(F).query_pairs(dmin, output_type="ndarray")
        if not len(pr): return
        a, b = pr[:, 0], pr[:, 1]
        far = (np.abs(s.gi[a] - s.gi[b]) > 2) | (np.abs(s.gj[a] - s.gj[b]) > 2)
        a, b = a[far], b[far]
        if not len(a): return
        d = F[a] - F[b]; n = np.linalg.norm(d, axis=1) + 1e-9; c = (0.5 * (dmin - n) / n)[:, None] * d * 0.7
        np.add.at(F, a, c); np.add.at(F, b, -c)

    def step(s, n=1):
        for _ in range(n):
            prev = s.P.copy(); s.V[..., 2] -= G * DT; s.V *= 0.992; X = s.P + s.V * DT
            for (i, j), q in s.pin.items(): X[i, j] = q
            for it in range(ITER):
                for a, b, L, k in s.C:
                    d = X[b] - X[a]; n_ = np.linalg.norm(d, axis=1) + 1e-9; c = (k * 0.5 * (n_ - L) / n_)[:, None] * d
                    X[a] += c; X[b] -= c
                for (i, j), q in s.pin.items(): X[i, j] = q
                s.collide(X, prev)
            s.selfc(X); s.collide(X, prev)
            for (i, j), q in s.pin.items(): X[i, j] = q
            s.V = (X - prev) / DT; s.P = X; s.t += DT

    def patch(s, i0, j0, r=1): return [(i, j) for i in range(max(0, i0 - r), min(NY, i0 + r + 1)) for j in range(max(0, j0 - r), min(NX, j0 + r + 1))]

    def carry(s, cells, path, secs, hold=0.0):
        """Move a group of particles rigidly along a polyline of offsets, then let go."""
        base = {c: s.P[c].copy() for c in cells}; path = np.array([[0, 0, 0]] + list(path), float); n = int(secs / DT)
        seg = np.linspace(0, len(path) - 1, n)
        for k in range(n):
            f = seg[k]; a = int(min(f, len(path) - 2)); off = path[a] + (path[a + 1] - path[a]) * (f - a)
            s.pin = {c: base[c] + off for c in cells}; s.step()
        for _ in range(int(hold / DT)): s.step()
        s.pin = {}

    def stretch(s, i, j):
        """Mean strain of the links around a particle: a rough sign of how hard the cord is pulling."""
        e = []
        for di, dj in ((0, 1), (0, -1), (-1, 0), (-1, 1), (-1, -1)):
            a, b = i + di, j + dj
            if 0 <= a < NY and 0 <= b < NX: e.append(np.linalg.norm(s.P[a, b] - s.P[i, j]) / (S * np.hypot(di, dj)) - 1)
        return float(np.mean(e))

    def winch(s, j, target, speed=180.0, log=None):
        """Pull the loop at the top edge, column j, in a straight line to target at the given cord speed."""
        cells = s.patch(NY - 1, j, 1); c0 = s.P[NY - 1, j].copy(); d = np.array(target, float) - c0; L = np.linalg.norm(d); n = int(L / speed / DT)
        base = {c: s.P[c].copy() for c in cells}; worst = 0.0
        for k in range(n):
            f = (k + 1) / n
            s.pin = {c: base[c] + d * f for c in cells}; s.step(); worst = max(worst, s.stretch(NY - 3, j))
            if log is not None and k == n // 2: log.append(s.P.copy())
        for _ in range(int(0.6 / DT)): s.step()
        s.pin = {}; return L, worst


def flat_error(P):
    """How far the duvet is from made: share of the mattress top that is uncovered, and mean height above a flat duvet."""
    T = made(); on = (np.abs(T[..., 0]) < BW / 2) & (np.abs(T[..., 1]) < BL / 2)
    gx, gy = np.meshgrid(np.arange(-BW / 2 + 15, BW / 2, 30), np.arange(-BL / 2 + 15, PILLOW_Y, 30)); cells = np.c_[gx.ravel(), gy.ravel()]
    Q = P.reshape(-1, 3); Q = Q[Q[:, 2] > BH]
    d, _ = cKDTree(Q[:, :2]).query(cells); cover = float(np.mean(d < 32))
    return cover, float(np.mean(np.abs(P[on] - T[on]).max(axis=-1)))


if __name__ == "__main__":
    s = Sim(); out = {}
    made_pillows = [Pillow((-250, 730, BH + 60), (235, 180, 62), 0), Pillow((250, 730, BH + 60), (235, 180, 62), 0)]
    messy_pillows = [Pillow((-270, 745, BH + 60), (235, 180, 62), 14), Pillow((290, 770, BH + 60), (235, 180, 62), -8)]
    s.pillows = made_pillows; s.step(300); out["made_ref"] = s.P.copy(); print("settled", flat_error(s.P), flush=True)
    # someone gets out on the -x side: the top is thrown back toward the foot and the far side
    s.pillows = messy_pillows
    s.carry(s.patch(NY - 2, 12, 3), [(120, -250, 330), (330, -640, 300), (420, -900, 120)], 1.3, 0.5)
    s.carry(s.patch(NY - 3, NX - 11, 2), [(-60, -150, 220), (-170, -420, 160), (-220, -560, 60)], 1.0, 0.4)
    s.carry(s.patch(38, 3, 2), [(60, 40, 260), (260, 90, 240), (330, 60, 60)], 0.9, 0.4)       # the side they slid out from
    for k in range(5):                                                                        # rumples
        i, j = int(rng.integers(8, NY - 8)), int(rng.integers(8, NX - 8))
        if s.P[i, j, 2] > BH: a = rng.uniform(0, 6.28); s.carry(s.patch(i, j, 2), [(70 * np.cos(a), 70 * np.sin(a), 50), (130 * np.cos(a), 130 * np.sin(a), 0)], 0.35, 0.15)
    s.step(360); out["messy"] = s.P.copy(); print("messy", flat_error(s.P), "loops at", s.P[NY - 1, JL].round(), s.P[NY - 1, JR].round(), flush=True)
    mid = []
    L1, w1 = s.winch(JL, (-BW / 2 + 20, PILLOW_Y, BH + TH + 4), log=mid); out["pull1_mid"] = mid[0]; out["pull1"] = s.P.copy(); print("pull 1: cord %.0f mm, worst strain near the loop %.3f" % (L1, w1), flat_error(s.P), flush=True)
    mid = []
    L2, w2 = s.winch(JR, (BW / 2 - 20, PILLOW_Y, BH + TH + 4), log=mid); out["pull2_mid"] = mid[0]; s.step(240); out["pull2"] = s.P.copy(); print("pull 2: cord %.0f mm, worst strain near the loop %.3f" % (L2, w2), flat_error(s.P), flush=True)
    s.pillows = made_pillows; s.step(120); out["done"] = s.P.copy(); print("done", flat_error(s.P), flush=True)
    np.savez_compressed(sys.argv[1], **out, pillows_messy=np.array([[*p.c, *p.r, np.degrees(np.arctan2(p.R[1, 0], p.R[0, 0]))] for p in messy_pillows]), pillows_made=np.array([[*p.c, *p.r, 0] for p in made_pillows]))
    if len(sys.argv) > 2:
        import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
        ks = ["messy", "pull1_mid", "pull1", "pull2_mid", "pull2", "done"]; fig = plt.figure(figsize=(18, 11))
        for n, k in enumerate(ks):
            ax = fig.add_subplot(2, 6, n + 1); P = out[k]; ax.scatter(P[..., 0], P[..., 1], c=P[..., 2], s=3, cmap="viridis", vmin=0, vmax=BH + 300)
            ax.plot([-BW/2, BW/2, BW/2, -BW/2, -BW/2], [-BL/2, -BL/2, BL/2, BL/2, -BL/2], "r-", lw=.8); ax.set_aspect("equal"); ax.set_title(k); ax.set_xlim(-1000, 1000); ax.set_ylim(-1700, 1100)
            ax = fig.add_subplot(2, 6, n + 7, projection="3d"); ax.plot_surface(P[..., 0], P[..., 1], P[..., 2], cmap="copper", linewidth=0, antialiased=False, rstride=1, cstride=1)
            ax.set_box_aspect((2000, 2800, 900)); ax.set_xlim(-1000, 1000); ax.set_ylim(-1700, 1100); ax.set_zlim(0, 900); ax.view_init(32, -58)
        fig.tight_layout(); fig.savefig(sys.argv[2], dpi=70)
