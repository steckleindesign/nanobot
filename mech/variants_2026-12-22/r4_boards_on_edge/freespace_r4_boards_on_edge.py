"""Free top space of r4_boards_on_edge (shared method: ../freespace.py). There is no lid: the top surface is taken as the basket's mouth at rim height,
the only thing on top. Ranges: this design's own check cache (front claw legs, rear stock legs). The parked rake and the dock count as body."""
import json, math, glob
from geo import *
import freespace as fs
R = json.load(open(os.path.join(lc.TMP, "r4be_ranges.json")))["v"]
FRONT = dict(hip=tuple(R["hip"][:2]), knee=tuple(R["knee"][:2]), ankle=tuple(R["ankle"][:2]))
REAR = dict(hip=tuple(R["hip_rear"][:2]), knee=tuple(R["knee"][:2]), ankle=(-119.0, 119.0))
FING = float(R["finger_own"][0])
s = solids()
s["rake"] = tf(s["rake"], M_DOCK)
m = {n: fs.mesh_of(v) for n, v in s.items()}
NAMES = BODY + ("basket", "handle", "blade", "rake")
body = [(n, *m[n]) for n in NAMES]
P = np.eye(4)
drawn = [(fs.mv(M, m[n][0]), m[n][1]) for n, M in d.claw_items(P, WALK, False) + d.claw_items(P @ FR_M, WALK, False) + d.stock_items(P @ RL_M, WALK[:3]) + d.stock_items(P @ RR_M, WALK[:3])]
def swept(V):
    return np.vstack([fs.mv(d.Rd(p), fs.hull_of(V)[0]) for p in np.append(np.arange(0.0, FING, 5.0), FING)])
fp = {g: [m[n] for n in d.GROUPS_C[g]] for g in ("fixed", "coxa", "thigh")}
fp["shin"] = [m[n] for n in d.CLAW_FIXED] + [(swept(np.vstack([m[n][0] for n in d.CLAW_MOVING])), np.zeros((0, 3), int))]
rp = {g: [m[n] for n in names] for g, names in d.GROUPS_S.items()}
DEP = dict(fixed=0, coxa=1, thigh=2, shin=3)
clamp = lambda v, r: min(max(v, r[0]), r[1])
def mats(S, rg):
    def f(h, k, a):
        M = sk.leg_mats(clamp(h, rg["hip"]), clamp(k, rg["knee"]), clamp(a, rg["ankle"]))
        return {g: S @ M[g] for g in DEP}
    return f
legs = [dict(name=n, parts=fp if sx > 0 else rp, dep=DEP, mats=mats(np.diag([sx, sy, 1.0, 1.0]), FRONT if sx > 0 else REAR)) for n, sx, sy in sk.LEGS]
U = {j: (min(FRONT[j][0], REAR[j][0]), max(FRONT[j][1], REAR[j][1])) for j in FRONT}
top = plan(0, RIM - 1, RIM)
ml = cavity().val().Volume() / 1000
fs.run(slug="r4_boards_on_edge", title="Boards on edge, sunken basket: free top space", body=body, drawn=drawn, legs=legs,
       ranges=[(*U["hip"], 3.0), (*U["knee"], 4.0), (*U["ankle"], 238.0 / 34)], joint_names=("hip", "knee", "ankle"),
       top_z=RIM, top=[fs.mesh_of(top)], top_label="basket mouth", ref_z=RIM, ref_label="top of the knee servos = basket rim",
       out=os.path.join(HERE, "r4_boards_on_edge_freespace.png"),
       notes=[f"No lid: the top surface here is the basket's mouth, {2 * HXB:.0f} x {2 * HYC:.0f} mm at its widest, sunk {RIM - ZB - WT:.0f} mm, {ml:.0f} ml. No height is left above it under the hip tops.",
              f"Basket rectangle: the full-depth well inside is {2 * (HXB - WT):.0f} x {2 * (HYB - WT):.0f} mm less four scallops. The parked rake (body) covers part of the mouth's front left."])
