"""Free top space of r4_forward_reach (shared method: ../freespace.py). There is no lid: the top surface is the basket's mouth at rim height.
Ranges: this design's own check cache. Basket, docks and both parked tools count as body. Run r4_forward_reach.py check first."""
import json
from geo_forward import *
import freespace as fs
R = json.load(open(os.path.join(lc.TMP, "r4fr_ranges.json")))["v"]
FRONT = dict(hip=(-80.0, R["hip"][1]), knee=tuple(R["knee"][:2]), ankle=tuple(R["ankle"][:2]))          # -80: inward with the other claw out of the way
REAR = dict(hip=tuple(R["hip_rear"][:2]), knee=tuple(R["knee_rear"][:2]), ankle=(-119.0, 119.0))
FING = min(float(R["finger_own"][0]), 150.0)
s = solids()
s["rake"], s["wand"] = tf(s["rake"], M_DOCK), mirror_y(tf(s["wand"], M_DOCK))
m = {n: fs.mesh_of(v) for n, v in s.items()}
body = [(n, *m[n]) for n in BODY + ("basket", "handle", "rake", "wand")]
P = np.eye(4)
drawn = [(fs.mv(M, m[n][0]), m[n][1]) for n, M in d.claw_items(P, WALKF, False) + d.claw_items(P @ FR_M, WALKF, False) + d.stock_items(P @ RL_M, WALKR) + d.stock_items(P @ RR_M, WALKR)]
swept = lambda V: np.vstack([fs.mv(d.Rd(p), fs.hull_of(V)[0]) for p in np.append(np.arange(0.0, FING, 5.0), FING)])
fp = {g: [m[n] for n in d.GROUPS_C[g]] for g in ("fixed", "coxa", "thigh")}
fp["shin"] = [m[n] for n in d.CLAW_FIXED] + [(swept(np.vstack([m[n][0] for n in d.CLAW_MOVING])), np.zeros((0, 3), int))]
rp = {g: [m[n] for n in names] for g, names in d.GROUPS_S.items()}
DEP = dict(fixed=0, coxa=1, thigh=2, shin=3)
clamp = lambda v, r: min(max(v, r[0]), r[1])
def mats(S, rg, fn):
    def f(h, k, a):
        M = fn(clamp(h, rg["hip"]), clamp(k, rg["knee"]), clamp(a, rg["ankle"]))
        return {g: S @ M[g] for g in DEP}
    return f
legs = [dict(name=n, parts=fp if sx > 0 else rp, dep=DEP, mats=mats(np.diag([sx, sy, 1.0, 1.0]), FRONT if sx > 0 else REAR, leg_mats if sx > 0 else sk.leg_mats)) for n, sx, sy in sk.LEGS]
U = {j: (min(FRONT[j][0], REAR[j][0]), max(FRONT[j][1], REAR[j][1])) for j in FRONT}
ml = cavity().val().Volume() / 1000
fs.run(slug="r4_forward_reach", title="Forward reach: free top space", body=body, drawn=drawn, legs=legs,
       ranges=[(*U["hip"], 3.0), (*U["knee"], 4.0), (*U["ankle"], (U["ankle"][1] - U["ankle"][0]) / 34)], joint_names=("hip", "knee", "ankle"),
       top_z=RIM, top=[fs.mesh_of(g0.plan(0, RIM - 1, RIM))], top_label="basket mouth", ref_z=RIM, ref_label="top of the knee servos = basket rim",
       out=os.path.join(HERE, "r4_forward_reach_freespace.png"),
       notes=[f"No lid: the top surface is the basket's mouth, {2 * g0.HXB:.0f} x {2 * HYC:.0f} mm at its widest, sunk {RIM - ZB - WT:.0f} mm, {ml:.0f} ml.",
              f"Basket rectangle: well {2 * (g0.HXB - WT):.0f} x {2 * (g0.HYB - WT):.0f} mm less four scallops. The two parked tools (body) stand over both sides of the mouth."])
