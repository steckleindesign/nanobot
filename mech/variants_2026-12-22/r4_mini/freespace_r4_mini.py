"""Free top space of r4_mini through the full joint ranges (shared method: ../freespace.py). Basket and holstered tools count
as body; the finger is swept through its clear opening and folded into the shin group. Run r4_mini.py check first."""
import os, sys, json, math
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, ".."))
import r4_mini as d
import freespace as fs
sk = d.sk
d.patch()
R = json.load(open(os.path.join(d.TMP, "r4m_analysis.json")))
s = d.solids()
m = {n: fs.mesh_of(v) for n, v in s.items() if n != "bristles"}
def flip(M, V, F):                   # placed mesh
    return fs.mv(M, V), F
body = [(n, *m[n]) for n in d.BODY] + [(n, *flip(M, *m[n])) for n, M in d.tools_docked() if n != "bristles"]
drawn = [flip(M, *m[n]) for k in d.SIDES for n, M in d.leg_items(k, d.DRAWN)]
F0 = np.zeros((0, 3), int)
Vf = np.vstack([m[n][0] for n in d.MOVC])
swept = np.vstack([fs.mv(d.Rd(p), fs.hull_of(Vf)[0]) for p in np.linspace(0, R["phi"][1], 16)])
fp = {g: [m[n] for n in d.GF[g]] for g in ("fixed", "coxa", "thigh")}
fp["shin"] = [m[n] for n in d.FIXC] + [(swept, F0)]
rp = {g: [m[n] for n in ns] for g, ns in d.GR.items()}
DEP = dict(fixed=0, coxa=1, thigh=2, shin=3)
def mats(S):
    return lambda h, k, a: {g: S @ M for g, M in sk.leg_mats(h, k, a).items()}
legs = [dict(name=k, parts=fp if k[0] == "F" else rp, dep=DEP, mats=mats(np.diag([sx, sy, 1.0, 1.0]))) for k, (sx, sy) in d.SIDES.items()]
rg = lambda q, st: (q[0], q[1], (q[1] - q[0]) / math.ceil((q[1] - q[0]) / st))
top = max(m[n][0][:, 2].max() for n in d.GF["coxa"])
x, y = d.BL / 2 + d.BT + 1.2, d.BWI / 2 + d.BT + 1.2
fs.run(slug=d.SLUG, title="Mini Nanobot: free top space", body=body, drawn=drawn, legs=legs, ranges=[rg(R["hip"], 3.0), rg(R["knee"], 5.0), rg(R["ankle"], 8.0)],
       top_z=d.DZ1, top=[m["deck"]], top_label="lid", ref_z=float(top), ref_label="top of the knee servos (hip stacks), drawn stance",
       out=os.path.join(HERE, "r4_mini_freespace.png"),
       notes=[f"Basket: {2*x:.0f} x {2*y:.0f} mm over the rim ({d.BL:.0f} x {d.BWI:.0f} inside), centred on the lid, corners rounded {d.BR:.0f}; it fills the free rectangle and rises {d.DZ1+d.BT+d.BD-top:.0f} mm above the hip stacks.",
              "Ranges from the design's own check. The hip range is the one with an EMPTY holster; a holstered tool shortens the backward swing (see check)."])
