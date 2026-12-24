"""Free top space of r4_long_body through the full joint ranges (shared method: ../freespace.py), after the adapter of
stack_leg_claw. Basket, troughs and the parked rake and brush count as chassis body; the top surface is the lid."""
import os, sys, json, math
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, ".."))
import r4_long_body as d
import freespace as fs
sk = d.sk
R = json.load(open(os.path.join(d.TMP, f"{d.PRE}_analysis.json")))        # written by r4_long_body.py check
FRONT = dict(hip=tuple(R["hip"][:2]), knee=tuple(R["knee"][:2]), ankle=tuple(R["ankle"][:2]))
REAR = dict(hip=tuple(R["hip_rear"][:2]), knee=(-36.0, 112.0), ankle=(-119.0, 119.0))
FING = 125.0                         # the finger's clear opening against its own shin (stack_leg_claw's check)
s, _, info, _ = d.build()
m = {n: fs.mesh_of(v) for n, v in s.items()}
put = lambda M, n: (n, fs.mv(M, m[n][0]), m[n][1])
body = [(n, *m[n]) for n in d.BODY] + [put(d.M_DOCK, "rake"), put(d.FR_M @ d.M_DOCK, "brush"), put(d.FR_M @ d.M_DOCK, "bristles")]
drawn = [(fs.mv(M, m[n][0]), m[n][1]) for n, M in d.scene(tool_l=None, tool_r=None) if n not in d.BODY]
swept = lambda V: np.vstack([fs.mv(d.Rd(p), fs.hull_of(V)[0]) for p in np.arange(0.0, FING + 1, 5.0)])
NOF = np.zeros((0, 3), int)
fp = {g: [m[n] for n in d.GROUPS_C[g]] for g in ("fixed", "coxa", "thigh")}
fp["shin"] = [m[n] for n in d.CLAW_FIXED] + [(swept(np.vstack([m[n][0] for n in d.CLAW_MOVING])), NOF)]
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
span = U["ankle"][1] - U["ankle"][0]
P = np.array(d.inset(d.PLAN, d.BW))
fs.run(slug=d.SLUG, title="Long body: free top space", body=body, drawn=drawn, legs=legs,
       ranges=[(*U["hip"], 3.0), (*U["knee"], 4.0), (*U["ankle"], span / math.ceil(span / 7.0))], joint_names=("hip", "knee", "ankle"),
       top_z=float(m["deck"][0][:, 2].max()), top=[m["deck"]], top_label="lid",
       ref_z=float(max(info["knee"][2][2], info["coxa"][2][2])), ref_label="top of the knee servos (hip stacks), drawn stance",
       out=os.path.join(HERE, f"{d.SLUG}_freespace.png"),
       notes=[f"Basket (body): inside {np.ptp(P[:, 0]):.0f} mm long, {2 * abs(P[P[:, 0] > 50][:, 1]).max():.0f} to {2 * abs(P[:, 1]).max():.0f} mm wide, on the lid; rake and brush parked on the sides.",
              "Lid has two openings: the board window (as stock) and the basket's well."])
