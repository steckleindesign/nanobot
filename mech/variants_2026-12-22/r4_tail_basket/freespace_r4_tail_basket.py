"""Free top space of r4_tail_basket through the full joint ranges (shared method: ../freespace.py). The code frame (+X = tail) is turned half round here, so
the picture has the nose at +X like the other designs. Basket, tool rack, parked tools and mast count as body; the top surface is the lid."""
import os, sys, json, math
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, ".."))
import geo as g
import freespace as fs
sk, sc = g.sk, g.sc
R = json.load(open(os.path.join(g.TMP, f"{g.PRE}_analysis.json")))        # written by r4_tail_basket.py check
CLAW = dict(hip=tuple(R["hip_up"][:2]), knee=tuple(R["knee"][:2]), ankle=tuple(R["ankle"][:2]))
STOCK = dict(hip=tuple(R["hip_nose"][:2]), knee=(-36.0, 112.0), ankle=(-119.0, 119.0))
TURN = np.diag([-1.0, -1.0, 1.0, 1.0])
sc.use(g.GROUPS_C)
s, _, info, _ = g.build()
m = {n: fs.mesh_of(v) for n, v in s.items()}
put = lambda M, n: (n, fs.mv(TURN @ M, m[n][0]), m[n][1])
body = [put(g.I4, n) for n in g.BODY] + [put(g.M_DOCK, "rake"), put(g.FR_M @ g.M_DOCK, "brush"), put(g.FR_M @ g.M_DOCK, "bristles")]
drawn = [put(M, n)[1:] for n, M in g.scene(tool_l=None, tool_r=None) if n not in g.BODY]
swept = lambda V: np.vstack([fs.mv(g.Rd(p), fs.hull_of(V)[0]) for p in np.arange(0.0, 126.0, 5.0)])
cp = {k: [m[n] for n in g.GROUPS_C[k]] for k in ("fixed", "coxa", "thigh")}
cp["shin"] = [m[n] for n in g.CLAW_FIXED] + [(swept(np.vstack([m[n][0] for n in g.CLAW_MOVING])), np.zeros((0, 3), int))]
kp = {k: [m[n] for n in names] for k, names in g.GROUPS_S.items()}
DEP = dict(fixed=0, coxa=1, thigh=2, shin=3)
cl = lambda v, r: min(max(v, r[0]), r[1])
def mats(S, r):
    def f(h, k, a):
        M = sk.leg_mats(cl(h, r["hip"]), cl(k, r["knee"]), cl(a, r["ankle"]))
        return {x: TURN @ S @ M[x] for x in DEP}
    return f
legs = [dict(name=n, parts=cp if sx > 0 else kp, dep=DEP, mats=mats(np.diag([sx, sy, 1.0, 1.0]), CLAW if sx > 0 else STOCK)) for n, sx, sy in sk.LEGS]
U = {j: (min(CLAW[j][0], STOCK[j][0]), max(CLAW[j][1], STOCK[j][1])) for j in CLAW}
P = np.array(g.inset(g.PLAN, g.BW))
steps = lambda r, d: (r[0], r[1], (r[1] - r[0]) / math.ceil((r[1] - r[0]) / d))
fs.run(slug=g.SLUG, title="Tail basket: free top space", body=body, drawn=drawn, legs=legs, ranges=[steps(U["hip"], 3.0), steps(U["knee"], 4.0), steps(U["ankle"], 7.0)],
       joint_names=("hip", "knee", "ankle"), top_z=float(m["deck"][0][:, 2].max()), top=[(np.asarray(fs.mv(TURN, m["deck"][0])), m["deck"][1])], top_label="lid",
       ref_z=float(max(info["knee"][2][2], info["coxa"][2][2])), ref_label="top of the knee servos (hip stacks), drawn stance", out=os.path.join(HERE, f"{g.SLUG}_freespace.png"),
       notes=[f"The basket is NOT on the lid: inside {np.ptp(P[:, 0]):.0f} x {2 * P[:, 1].max():.0f} mm at most, behind the tail (bottom here). The rack's base takes 14 x 63 mm of the lid, the mast's foot 30 x 14.",
              "Hip range of the rear legs is the one with the thigh raised; at walking height the basket stops them earlier. Parked tools stand above the hip stacks."])
