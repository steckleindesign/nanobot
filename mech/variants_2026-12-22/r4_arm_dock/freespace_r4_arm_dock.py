"""Free top space of r4_arm_dock through the full joint ranges (shared method: ../freespace.py).
Basket, nose carrier, caddy and its tools count as body. The top surface is still the lid; the basket's rectangle is in a note.
Front legs carry the wrist: the turning lower shin (post, rails, tip) is swept about its axis over the wrist's 300 deg travel.
Ranges come from the design's own check (run that first)."""
import os, sys, json, math
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, ".."))
import r4_arm_dock as d
import freespace as fs
sk, sa = d.sk, d.sa
s, files, info, pts, ang = d.build()
R = json.load(open(os.path.join(d.TMP, "rad_analysis.json")))
FR = dict(hip=R["hip"][:2], knee=R["knee"][:2], ankle=R["ankle"][:2])
RE = dict(hip=R["hip_r"][:2], knee=R["knee_r"][:2], ankle=R["ankle_r"][:2])
m = {n: fs.mesh_of(v) for n, v in s.items()}
C = d.hung(d.I4)
things = [("caddy", C)] + d.tools_in(C, d.KINDS[1:])
body = [(n, *m[n]) for n in d.BODY] + [(n, fs.mv(M, m[n][0]), m[n][1]) for n, M in things]
P0 = d.Tr(0, 0, 0)
qS = dict(d.STAND, FR=(d.SPLAY, d.AF, d.PSIF, d.WALK_R))
tl = {"FL": sa.grip("stow"), "FR": d.on_post("rake")}
drawn = [(fs.mv(M, m[n][0]), m[n][1]) for l in d.LEG for n, M in d.leg_items(P0, l, qS[l], tl.get(l, ()))]
NOF = np.zeros((0, 3), int)
V = np.vstack([fs.hull_of(m[n][0])[0] for n in sa.GROUPS_A["post"]])
fp = {g: [m[n] for n in sa.GROUPS_A[g]] for g in ("fixed", "coxa", "thigh", "shin")}
fp["shin"].append((np.vstack([fs.mv(d.Rz(r), V) for r in np.arange(-195, 106, 15.0)]), NOF))
rp = {g: [m[n] for n in names] for g, names in sk.GROUPS.items()}
DEP = dict(fixed=0, coxa=1, thigh=2, shin=3)
cl = lambda v, r: min(max(v, r[0]), r[1])
def mats(S, fn, r):
    return lambda h, k, a: {g: S @ M for g, M in fn(cl(h, r["hip"]), cl(k, r["knee"]), cl(a, r["ankle"])).items() if g in DEP}
legs = [dict(name=l, parts=fp if l[0] == "F" else rp, dep=DEP, mats=mats(d.side_S(l), (lambda h, k, a: sa.arm_mats(h, k, a, 0.0)) if l[0] == "F" else sk.leg_mats, FR if l[0] == "F" else RE)) for l in d.LEG]
U = {j: (min(FR[j][0], RE[j][0]), max(FR[j][1], RE[j][1])) for j in FR}
fs.run(slug="r4_arm_dock", title="Arm dock: free top space", body=body, drawn=drawn, legs=legs,
       ranges=[(*U["hip"], 3.0), (*U["knee"], 4.0), (*U["ankle"], 7.0)], joint_names=("hip", "knee", "ankle"),
       top_z=float(m["deck"][0][:, 2].max()), top=[m["deck"]], top_label="lid",
       ref_z=float(m["knee"][0][:, 2].max()), ref_label="top of the knee servos (hip stacks), drawn stance", out=os.path.join(HERE, "r4_arm_dock_freespace.png"),
       notes=[f"Basket: {2 * d.KX:.0f} x {2 * d.KY_:.0f} mm where it stands on the lid, {d.BX1 - d.BX0:.0f} x {2 * d.BY:.0f} mm above the hip stacks (X {d.BX0:.0f} to {d.BX1:.0f}, Y +-{d.BY:.0f}); rim {d.BZ2 - d.DZ1:.0f} mm above the lid.",
              "Basket, carrier, caddy and tools are counted as body. Front and rear legs each clamped to their own checked ranges."])
