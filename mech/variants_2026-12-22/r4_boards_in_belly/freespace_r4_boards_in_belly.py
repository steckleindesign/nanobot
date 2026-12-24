"""Free top space of r4_boards_in_belly (shared method: ../freespace.py). Adapter after ../r4_claw_basket/freespace_r4_claw_basket.py.
This design has no lid: the top surface is taken as the clamp ring's level with the basket well counted as surface (the shared tool fills holes).
The basket, its handle, the dock and the tools count as body. Hip range limit forward (17 deg) is the docked tool's; the drawn sweep uses the hip's own range."""
import os, sys, math
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, ".."))
import geo as g
import freespace as fs
d, sk, cc = g.d, g.sk, g.cc
# ranges printed by this design's own check, basket on, dock off
FRONT = dict(hip=(-6.0, 133.0), knee=(-36.0, 112.0), ankle=(-111.0, 85.0))
REAR = dict(hip=(-6.0, 133.0), knee=(-36.0, 112.0), ankle=(-119.0, 119.0))
FING = 125.0
s = g.build()[0]
m = {n: fs.mesh_of(v) for n, v in s.items() if n in set(g.BODY) | {x for G in (d.GROUPS_C, d.GROUPS_S) for v_ in G.values() for x in v_}}
body = [(n, fs.mv(M, m[n][0]), m[n][1]) for n, M in g.body_items()]
drawn = [(fs.mv(M, m[n][0]), m[n][1]) for S, front in ((np.eye(4), 1), (g.FR_M, 1), (g.RL_M, 0), (g.RR_M, 0))
         for n, M in (d.claw_items(S, g.WALK, False) if front else d.stock_items(S, g.WALK[:3]))]
def swept(V):
    return np.vstack([fs.mv(d.Rd(p), fs.hull_of(V)[0]) for p in np.append(np.arange(0.0, FING, 5.0), FING)])
fp = {k: [m[n] for n in d.GROUPS_C[k]] for k in ("fixed", "coxa", "thigh")}
fp["shin"] = [m[n] for n in d.CLAW_FIXED] + [(swept(np.vstack([m[n][0] for n in d.CLAW_MOVING])), np.zeros((0, 3), int))]
rp = {k: [m[n] for n in v] for k, v in d.GROUPS_S.items()}
DEP = dict(fixed=0, coxa=1, thigh=2, shin=3)
cl = lambda v, r: min(max(v, r[0]), r[1])
def mats(S, r):
    def f(h, k, a):
        M = sk.leg_mats(cl(h, r["hip"]), cl(k, r["knee"]), cl(a, r["ankle"]))
        return {x: S @ M[x] for x in DEP}
    return f
legs = [dict(name=n, parts=fp if sx > 0 else rp, dep=DEP, mats=mats(np.diag([sx, sy, 1.0, 1.0]), FRONT if sx > 0 else REAR)) for n, sx, sy in sk.LEGS]
top_z = float(m["deck"][0][:, 2].max())
ml = g.cavity().val().Volume() / 1000
fs.run(slug="r4_boards_in_belly", title="Boards in the belly, one deep basket: free top space", body=body, drawn=drawn, legs=legs,
       ranges=[(-6.0, 133.0, 139 / 47), (-36.0, 112.0, 4.0), (-119.0, 119.0, 7.0)], top_z=top_z, top=[m["deck"]], top_label="clamp ring and the basket well inside it",
       ref_z=g.RIM, ref_label="top of the knee servos (hip stacks) = basket rim", out=os.path.join(HERE, "r4_boards_in_belly_freespace.png"),
       notes=[f"The basket is already in the well: {2*g.b.HX:.0f} x {2*g.b.HW:.0f} mm outside, scalloped round the hips, {ml:.0f} ml, {g.DEPTH:.0f} mm deep, its floor {top_z-g.ZIN:.0f} mm BELOW this surface.",
              "Ranges from the design's check with the basket on; the docked tools stop the front hips at +17 deg unless the leg is lifted. Front and rear legs clamped to their own ranges; finger swept 0-125 deg."])
