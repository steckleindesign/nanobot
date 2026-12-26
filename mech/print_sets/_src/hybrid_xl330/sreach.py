"""Collision rig: hybrid body with the stacked-knee legs. HB = underside of the hip servo's case above the belly."""
import numpy as np, trimesh, cadquery as cq
import reach as R, stack as K, build
from kin import *
HB = 12.0; KZ = HB + K.KZ0
STAT = {n: m for n, m in R.STAT.items() if not n.startswith(("hip", "horn_hip", "drawer"))}
def tm(s, t=.2): v, f = s.val().tessellate(t); return trimesh.Trimesh([p.toTuple() for p in v], f)
for i, (sx, sy, rot) in enumerate(((1, 1, 0), (1, -1, 0), (-1, 1, 180), (-1, -1, 180))):
    for n in ("hip", "horn_hip"):
        m = K.PARTS[n][1].copy(); m.apply_transform(T(sx*HX, sy*HY, HB) @ RZ(rot)); STAT[f"{n}_{i}"] = m
_O = K.HERE.parents[1] / "hybrid_xl330"
for n in [n for n in STAT if not n.startswith(("hip_", "horn_hip_", "cam", "lens", "rim"))]: STAT.pop(n)          # website meshes out, new CAD in
for n in ("pan", "lid", "drawer"): STAT[n] = tm(cq.importers.importStep(str(_O / (n + ".step"))))
def frames(leg, hip, thigh, ankle):
    sx, sy = (1, 1, -1, -1)[leg], (1, -1, 1, -1)[leg]
    A = T(sx*HX, sy*HY, HB) @ RZ({0: hip, 1: -hip, 2: 180-hip, 3: 180+hip}[leg])
    B = A @ T(K.XK, 0, K.KZ0) @ PITCH(thigh)
    return A, B, B @ T(K.FEM, 0, 0) @ PITCH(-ankle)
PIV = (30.8, -6.0)                              # finger pivot in the shin frame (x along the shin, z outer)
def openby(a, z=1): p = T(PIV[0]-8, 0, z*PIV[1]); return p @ R.ry(z*a) @ np.linalg.inv(p)
CLAW = ("cshin", "cap", "shoe", "micro", "finger", "fpad")
def plain_tray(x0=-59.0, x1=59.0, y=53.0, r=14.0, zt=58.8, z0=41.8):
    def o(i, z, h):
        w = cq.Workplane("XY").workplane(offset=z).center((x0+x1)/2, 0).rect(x1-x0-2*i, 2*y-2*i).extrude(h).edges("|Z").fillet(r-i)
        return w.cut(cq.Workplane("XY").workplane(offset=z-1).center((45.5-i+100)/2, 0).rect(54.5+i, 2*(17+i)).extrude(h+2))
    return o(0, z0, zt-z0).cut(o(2.0, z0+2.0, zt))
class Rig:
    def __init__(s, flip, tr, cap=None):
        z = s.z = -1 if flip else 1; s.L = {}
        for n, (f, m) in K.PARTS.items():
            if f == "fixed" or n in ("shin", "boot"): continue
            m = (cap if n == "cap" and cap is not None else m).copy()
            if flip and n in CLAW and not (n == "cap" and cap is not None): m.apply_transform(np.diag([1, 1, -1, 1.]))
            s.L[n] = (f, m)
        s.L["brick"] = (2, None); b = R.BR.copy(); b.apply_translation((64., 0, z*(-3.6-7.9-.3))); s.L["brick"] = (2, b)
        s.stat = R.cm(dict(STAT, tray=tr) if tr is not None else STAT); s.g = [R.cm({n: m for n, (f, m) in s.L.items() if f == k}) for k in range(3)]
        for a in range(80, -1, -1):
            p = s.L["fpad"][1].copy(); p.apply_transform(openby(a, z))
            if R.cm({"p": p}).in_collision_single(b): s.shut = a+1; break
        s.skip = set(); s.skip = {p for p in s.hits(45, -10, 80, s.shut, True, raw=True) if not any(q in p for q in ("tray", "pan", "lid"))}
    def hits(s, h, t, a, op, brick, raw=False, body=True):
        fr = frames(0, h, t, a)
        for k in range(3):
            for n, (f, m) in s.L.items():
                if f == k: s.g[k].set_transform(n, T(0, 0, 900) if n == "brick" and not brick else fr[k] @ (openby(op, s.z) if n in ("finger", "fpad") else np.eye(4)))
        out = set()
        if body:
            for k in range(3): out |= {tuple(sorted(x)) for x in s.stat.in_collision_other(s.g[k], return_names=True)[1]}
        for k in (0, 1): out |= {tuple(sorted(x)) for x in s.g[2].in_collision_other(s.g[k], return_names=True)[1]}
        return out if raw else out - s.skip
    def brick_c(s, h, t, a): return (frames(0, h, t, a)[2] @ np.append(s.L["brick"][1].bounds.mean(0), 1))[:3]
    def low(s, h, t, a, skip=("brick",)):
        fr = frames(0, h, t, a); return min((m.vertices @ fr[f][2, :3] + fr[f][2, 3]).min() for n, (f, m) in s.L.items() if n not in skip)
