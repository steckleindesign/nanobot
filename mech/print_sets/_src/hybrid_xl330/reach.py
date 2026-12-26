"""Collision-checked reach of the front left claw into the tray. Usage: reach.py"""
import sys, itertools, numpy as np, trimesh, collections
from kin import *
import tray as TR
P0 = DATA["poses"][0]; H0 = P0["h"]; ids = [x[0] for x in P0["parts"]]
W0 = [T(0, 0, -H0) @ mat(x[1]) for x in P0["parts"]]
FR = frames(0, *P0["angles"][0][:3])
def mesh(j, m): t = trimesh.Trimesh(V[ids[j]], F[ids[j]], process=True); t.apply_transform(m); return t
LEG = {}                                        # name -> (frame, mesh in that frame)
for j in range(16, 28):
    f = 0 if j < 19 else 1 if j < 22 else 2
    LEG[NAMES[ids[j]]] = (f, mesh(j, np.linalg.inv(FR[f]) @ W0[j]))
C, Fi = LEG["cshin"][1], LEG["finger"][1]
# finger pivot: fixed point of the finger's relative motion between two openings of the pose viewer
def rel(k): 
    q = DATA["poses"][k]["parts"]; return np.linalg.inv(mat(q[22][1])) @ mat(q[26][1])
c2s = np.linalg.inv(FR[2]) @ W0[22]
R1, R2 = c2s @ rel(0) @ np.linalg.inv(c2s), c2s @ rel(9) @ np.linalg.inv(c2s)   # finger mesh frame -> shin frame, 30 and 50 deg open
M = R2 @ np.linalg.inv(R1); A2 = (np.eye(3) - M[:3, :3])[np.ix_([0, 2], [0, 2])]
PIV = np.linalg.solve(A2, M[[0, 2], 3])
def ry(a): m = np.eye(4); c, s = np.cos(a*D), np.sin(a*D); m[0, 0], m[0, 2], m[2, 0], m[2, 2] = c, s, -s, c; return m
def openby(a, z=1): p = T(PIV[0], 0, z*PIV[1]); return p @ ry(z*(a-30)) @ np.linalg.inv(p)     # a = opening in deg, meshes are stored 30 open
STAT = {f"{NAMES[ids[j]]}{j}": mesh(j, W0[j]) for j in list(range(0, 10)) + [12, 13, 14, 15, 29]}
BR = trimesh.creation.box((11.4, 31.8, 15.8))   # 2x4 brick: 11.4 along the shin, 31.8 along the hinge, 15.8 between the jaws
def setup(flip):
    z = -1 if flip else 1; S = np.diag([1, 1, z, 1.0]); L = {}
    for n, (f, m) in LEG.items():
        m = m.copy()
        if flip and n in ("cshin", "cap", "shoe", "micro", "finger", "fpad"): m.apply_transform(S)
        L[n] = (f, m)
    shoe = LEG["shoe"][1].bounds; b = BR.copy(); b.apply_translation((64.0, 0, z*(shoe[0][2] - 7.9 - 0.3)))
    L["brick"] = (2, b); return L, z
def cm(d):
    c = trimesh.collision.CollisionManager(); [c.add_object(n, m) for n, m in d.items()]; return c
class Rig:
    def __init__(s, flip, tr):
        s.L, s.z = setup(flip); s.stat = cm(dict(STAT, tray=tr)); s.g = [cm({n: m for n, (f, m) in s.L.items() if f == k}) for k in range(3)]
        s.base = {}; s.shut = None
        for a in range(80, -1, -1):              # finger closes on the brick
            p = s.L["fpad"][1].copy(); p.apply_transform(openby(a, s.z))
            if cm({"p": p}).in_collision_single(s.L["brick"][1]): s.shut = a + 1; break
        s.skip = set(); s.skip = set(map(tuple, s.hits(45, 13.8, 103.8, s.shut, True, raw=True)))
    def hits(s, h, t, a, op, brick, raw=False):
        fr = frames(0, h, t, a)
        for k in range(3):
            for n, (f, m) in s.L.items():
                if f == k: s.g[k].set_transform(n, fr[k] @ (openby(op, s.z) if n in ("finger", "fpad") else np.eye(4)) if (n != "brick" or brick) else T(0, 0, 900))
        out = set()
        for k in range(3): out |= {tuple(sorted(x)) for x in s.stat.in_collision_other(s.g[k], return_names=True)[1]}
        out |= {tuple(sorted(x)) for x in s.g[2].in_collision_other(s.g[0], return_names=True)[1]}
        out |= {tuple(sorted(x)) for x in s.g[2].in_collision_other(s.g[1], return_names=True)[1]}
        return out if raw else out - s.skip
    def brick_c(s, h, t, a): return (frames(0, h, t, a)[2] @ np.append(s.L["brick"][1].bounds.mean(0), 1))[:3]
