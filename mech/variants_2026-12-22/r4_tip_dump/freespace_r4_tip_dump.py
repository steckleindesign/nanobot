"""Free top space of r4_tip_dump (shared method: ../freespace.py). The basket (down), its hinge posts, pedal and the dock count as body;
the surface is the lid at z = 35. Front legs claw (finger swept with the shin), rear legs stock. Joint ranges: the design's own check."""
import os, sys, json, math
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, ".."))
import r4_tip_dump as t
import freespace as fs
d, sk = t.d, t.sk
d.use(d.GROUPS_C)
s, _, info, pts = t.build()
R = t.get_analysis(s, info, pts)
m = {n: fs.mesh_of(cqs) for n, cqs in ((n, v if len(v.vals()) == 1 else v.combine()) for n, v in s.items() if n not in t.OBJ)}
P0 = t.Pose()
place = lambda n, M: (fs.mv(M, m[n][0]), m[n][1])
body = [(n, *place(n, M)) for n, M in P0.body_items()] + [(n, *place(n, M)) for _, n, M in P0.tool_items()]
drawn = [place(n, M) for k in P0.legs for _, n, M in P0.leg_items(k)]
def swept(V):
    return np.vstack([fs.mv(d.Rd(p), fs.hull_of(V)[0]) for p in np.arange(0.0, 125.1, 5.0)])
front = {g: [m[n] for n in d.GROUPS_C[g]] for g in ("fixed", "coxa", "thigh")}
front["shin"] = [m[n] for n in d.CLAW_FIXED] + [(swept(np.vstack([m[n][0] for n in d.CLAW_MOVING])), np.zeros((0, 3), int))]
rear = {g: [m[n] for n in ns] for g, ns in d.GROUPS_S.items()}
DEP = dict(fixed=0, coxa=1, thigh=2, shin=3)
RG = {k: dict(hip=R["hip_" + k][:2], knee=R["knee"][:2] if k[0] == "F" else (-36.0, 112.0), ankle=R["ankle"][:2] if k[0] == "F" else (-119.0, 119.0)) for k in t.SG}
RG["RR"]["hip"] = (RG["RR"]["hip"][0], max(RG["RR"]["hip"][1], t.press(0)[0]))      # it also swings (thigh raised) to the pedal
RG["FL"]["hip"] = (RG["FL"]["hip"][0], max(RG["FL"]["hip"][1], t.TH_D + 25.0))        # and the front left one to the dock
cl = lambda v, r: min(max(v, r[0]), r[1])
def mats(k):
    def f(h, a, b):
        M = sk.leg_mats(cl(h, RG[k]["hip"]), cl(a, RG[k]["knee"]), cl(b, RG[k]["ankle"]))
        return {g: t.MIR[k] @ M[g] for g in DEP}
    return f
legs = [dict(name=k, parts=front if k[0] == "F" else rear, dep=DEP, mats=mats(k)) for k in t.SG]
U = {j: (min(RG[k][j][0] for k in RG), max(RG[k][j][1] for k in RG)) for j in ("hip", "knee", "ankle")}
x0, x1, y0, y1 = -47.0, 47.0, -36.0, 52.5
fs.run(slug=t.SLUG, title="Dump truck: free top space", body=body, drawn=drawn, legs=legs,
       ranges=[(*U["hip"], 3.0), (*U["knee"], 4.0), (*U["ankle"], (U["ankle"][1] - U["ankle"][0]) / math.ceil((U["ankle"][1] - U["ankle"][0]) / 7.0))],
       joint_names=("hip", "knee", "ankle"), top_z=float(sk.DZ1), top=[fs.mesh_of(sk.deck())], top_label="lid",
       ref_z=float(info["knee"][2][2]), ref_label="top of the knee servos (hip stacks), drawn stance", out=os.path.join(HERE, f"{t.SLUG}_freespace.png"),
       notes=[f"Basket rectangle {x1 - x0:.0f} x {y1 - y0:.0f} mm (X {x0:.0f}..{x1:.0f}, Y {y0:.0f}..{y1:.0f}; a ten-sided outline inside it), hinged on the left; tipping swings it over the left edge.",
              "The basket covers the usable lid. Nothing else can be carried there. Pedal (right), hinge posts (left), dock (front) are body."])
