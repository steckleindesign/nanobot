"""Concept models for more ankle fold on the front (claw) legs, 2026-12-25. NOT print-ready: screw holes, lead paths and wall rules are not worked out.
The claw itself (servo housing, thumb, finger, cover, shoe) is reused unchanged as one block; only how it hangs from the ankle servo changes.
  beside    block moved sideways past the thigh, carried on the horn side only
  straddle  fork wider than the thigh, block moved down the shin (and a little away from the thigh)
  bent      wide fork with a crank: block moved down and turned towards the fold
variant(name, **kw) -> dict part -> (frame, trimesh) in the frames of stack.py (shin: x along the shin, z = CAD x)."""
import sys, pathlib, pickle, os, math, numpy as np, trimesh
HERE = pathlib.Path(__file__).resolve().parent; SRC = HERE.parents[1]
sys.path[:0] = [str(HERE.parent), str(SRC / "boards_on_edge_xl330"), str(SRC / "base_xl330")]
import cadquery as cq
import base_xl330 as b, fixes
from base_xl330 import box, yc
YH_, YI_ = 19.6, 21.6                 # inner faces of a fork that clears the thigh link and its screw heads: horn side, idler side
AT = 3.0                              # arm plate
PRESET = dict(beside=dict(dy=YH_ + 22.0 + 0.4, dz=0.0, dx=0.0, bend=0.0, wide=False),
              straddle=dict(dy=0.0, dz=-30.0, dx=-10.0, bend=0.0, wide=True),
              bent=dict(dy=0.0, dz=-22.0, dx=-16.0, bend=35.0, wide=True))
def Mblock(dx, dy, dz, bend):         # claw block: turned by `bend` about the old bar (towards +x = the thigh side when folded), then moved
    p = b.Tr(0, 0, -b.BAR0); return b.Tr(dx, dy, dz) @ p @ b.Ry_up(bend) @ np.linalg.inv(p)
def solids(dx, dy, dz, bend, wide):
    M = Mblock(dx, dy, dz, bend); cut = box(-60, 60, -60, 60, -200, -b.BAR0 + 0.1)
    blk = fixes.cshin().intersect(cut)
    yh = YH_ if (wide or dy > 1) else b.PY0; yi = YI_ if wide else b.PI0
    top = [(-9.0, -b.BAR0 - 4.0), (9.0, -b.BAR0 - 4.0), (9.0, -b.BAR0 + 1.0), (-9.0, -b.BAR0 + 1.0)]                 # bridge section, block frame
    tp = [tuple((M @ np.array([x, 0, z, 1.0]))[[0, 2]]) for x, z in top]
    arm = lambda y0, y1: b.hull_plate(tp, 0, 0, b.RING, y0, y1)
    pcs = [arm(yh, yh + AT), yc(0, 0, b.RING, b.PY0, yh + 0.01)]                                                     # horn-side arm + spacer on the horn
    y0b, y1b = (-yi - AT if dy < 1 else yh), (yh + AT if dy < 1 else dy + b.PY1)
    if dy < 1: pcs += [arm(-yi - AT, -yi), yc(0, 0, b.HR, -yi - 0.01, -b.HY - b.HT)]                                  # idler-side arm + spacer on the idler
    pcs += [b.tf(box(-9.0, 9.0, y0b - dy, y1b - dy, -b.BAR0 - 4.0, -b.BAR0 + 1.0), M), b.tf(blk, M)]
    out = dict(cshin=pcs)
    for n, f in (("cap", fixes.b.cap), ("shoe", fixes.shoe), ("micro", b.micro), ("finger", fixes.finger), ("fpad", fixes.fpad)): out[n] = [b.tf(f(), M)]
    return out, M
def variant(name, **kw):
    p = dict(PRESET[name], **kw); key = name + "_" + "_".join(f"{k}{v}" for k, v in sorted(p.items()))
    f = pathlib.Path(os.environ["SHELL_TMP"]) / ("ank2_" + key + ".pkl")
    if f.exists(): return pickle.load(open(f, "rb"))
    sol, M = solids(**p); out = {}
    for n, pcs in sol.items():
        ms = []
        for s in pcs:
            v, fc = s.val().tessellate(0.15, 0.3); v = np.array([q.toTuple() for q in v]); ms.append(trimesh.Trimesh(np.c_[-v[:, 2], v[:, 1], v[:, 0]], fc, process=True))
        out[n] = (3 if n in ("finger", "fpad") else 2, trimesh.util.concatenate(ms))
    S = np.array([[0, 0, -1, 0], [0, 1, 0, 0], [1, 0, 0, 0], [0, 0, 0, 1.0]])                                        # CAD shin frame -> stack shin frame
    r = (out, S @ M @ np.linalg.inv(S), p, None); pickle.dump(r, open(f, "wb")); return r
def export(name, outdir):
    sol, _ = solids(**PRESET[name]); a = cq.Assembly()
    for i, s in enumerate(sol["cshin"]): a.add(s, name=f"p{i}")
    a.save(str(pathlib.Path(outdir) / f"{name}_claw_shin_concept.step"))
