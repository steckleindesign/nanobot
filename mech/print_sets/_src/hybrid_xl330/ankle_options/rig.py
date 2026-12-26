"""Collision rig for a front-left leg with a variant claw shin. Run from ankle_options with SHELL_TMP set."""
import sys, pathlib, collections; sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))
from sreach import *; from sreach import _O
import opts
Z = np.diag([1, 1, -1, 1.0])          # front legs carry the claw mirrored (thumb towards the thigh in the fold)
PIVS = np.array([30.8 - 8, 0, 6.0, 1.0])
class Leg:
    def __init__(s, name=None, slide=0.0, mirror=False, **kw):
        s.P = {n: (f, m.copy()) for n, (f, m) in K.PARTS.items() if f != "fixed" and n not in ("shin", "boot") and n not in CLAW}
        if name is None:
            for n in CLAW: m = K.PARTS[n][1].copy(); m.apply_transform(Z); s.P[n] = (3 if n in ("finger", "fpad") else 2, m)
            s.M = np.eye(4); s.par = {}
        else:
            parts, M, s.par, _ = opts.variant(name, **kw)
            for n, (f, m) in parts.items(): m = m.copy(); m.apply_transform(Z); s.P[n] = (f, m)
            s.M = Z @ M @ Z
        if mirror:
            Y = np.diag([1, -1, 1, 1.0]); s.M = Y @ s.M @ Y
            for n, (f, m) in s.P.items(): m.apply_transform(Y)
        s.piv = s.M @ T(*PIVS[:3]); s.pin = np.linalg.inv(s.piv)
        br = R.BR.copy(); br.apply_transform(s.M @ T(64.0, 0, 11.8)); s.P["brick"] = (2, br)
        st = dict(STAT, tray=tm(cq.importers.importStep(str(_O / "tray.step")))); st["drawer"] = st["drawer"].copy(); st["drawer"].apply_translation((slide, 0, 0))
        s.stat = R.cm(st); s.g = [R.cm({n: m for n, (f, m) in s.P.items() if f == k}) for k in range(4)]
        s.shut = 0
        for a in range(80, -1, -1):
            p = s.P["fpad"][1].copy(); p.apply_transform(s.op(a))
            if R.cm({"p": p}).in_collision_single(br): s.shut = a + 1; break
        s.base = set(); s.base = s.hits(45, -32, 58, 24, False)
    def op(s, a): return s.piv @ R.ry(-a) @ s.pin
    def hits(s, h, t, a, op=24, brick=False):
        fr = list(frames(0, h, t, a)); fr.append(fr[2] @ s.op(op))
        for n, (f, m) in s.P.items(): s.g[f].set_transform(n, T(0, 0, 900) if n == "brick" and not brick else fr[f])
        o = set()
        for k in range(4): o |= {tuple(sorted(x)) for x in s.stat.in_collision_other(s.g[k], return_names=True)[1]}
        for i, j in ((2, 0), (2, 1), (1, 0), (3, 0), (3, 1)): o |= {tuple(sorted(x)) for x in s.g[i].in_collision_other(s.g[j], return_names=True)[1]}
        return o - s.base - {('cshin', 'horn_foot')}
    def brick(s, h, t, a): m = s.P["brick"][1].copy(); m.apply_transform(frames(0, h, t, a)[2]); return m
    def low(s, h, t, a, op=24):
        fr = list(frames(0, h, t, a)); fr.append(fr[2] @ s.op(op))
        return min((m.vertices @ fr[f][2, :3] + fr[f][2, 3]).min() for n, (f, m) in s.P.items() if n != "brick")
