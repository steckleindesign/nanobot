"""Free top space of r4_four_claws through the full joint ranges (shared method: ../freespace.py). All four legs are claw
legs; front and rear hips differ only in how far they swing past the docks. Basket, docks and parked tools count as body."""
import os, sys, json, math
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, ".."))
sys.dont_write_bytecode = True
import r4_four_claws as d
import freespace as fs
sk = d.sk
R = json.load(open(os.path.join(d.TMP, f"{d.PRE}_analysis.json")))        # written by r4_four_claws.py check
RG = {sx: dict(hip=tuple(R[k][:2]), knee=tuple(R["knee"][:2]), ankle=tuple(R["ankle"][:2])) for sx, k in ((1.0, "hip"), (-1.0, "hip_rl"))}
FING = float(R["finger"][0])
s, _, info, _ = d.build()
m = {n: fs.mesh_of(v) for n, v in s.items()}
put = lambda M, n: (n, fs.mv(M, m[n][0]), m[n][1])
body = [(n, *m[n]) for n in d.BODY] + [put(d.M_DOCK, "rake"), put(d.MIR["RR"] @ d.M_DOCK, "brush"), put(d.MIR["RR"] @ d.M_DOCK, "bristles")]
drawn = [(fs.mv(M, m[n][0]), m[n][1]) for n, M in d.scene(tools=()) if n not in d.BODY]
swept = lambda V: np.vstack([fs.mv(d.Rd(p), fs.hull_of(V)[0]) for p in np.arange(0.0, FING + 1, 6.0)])
NOF = np.zeros((0, 3), int)
parts = {g: [m[n] for n in d.GROUPS_C[g]] for g in ("fixed", "coxa", "thigh")}
parts["shin"] = [m[n] for n in d.CLAW_FIXED] + [(swept(np.vstack([m[n][0] for n in d.CLAW_MOVING])), NOF)]
DEP = dict(fixed=0, coxa=1, thigh=2, shin=3)
clamp = lambda v, r: min(max(v, r[0]), r[1])
def mats(S, rg):
    def f(h, k, a):
        M = sk.leg_mats(clamp(h, rg["hip"]), clamp(k, rg["knee"]), clamp(a, rg["ankle"]))
        return {g: S @ M[g] for g in DEP}
    return f
legs = [dict(name=n, parts=parts, dep=DEP, mats=mats(np.diag([sx, sy, 1.0, 1.0]), RG[sx])) for n, sx, sy in sk.LEGS]
U = {j: (min(RG[1.0][j][0], RG[-1.0][j][0]), max(RG[1.0][j][1], RG[-1.0][j][1])) for j in ("hip", "knee", "ankle")}
span = U["ankle"][1] - U["ankle"][0]
fs.run(slug=d.SLUG, title="Four claws: free top space", body=body, drawn=drawn, legs=legs,
       ranges=[(*U["hip"], 3.0), (*U["knee"], 4.0), (*U["ankle"], span / math.ceil(span / 7.0))], joint_names=("hip", "knee", "ankle"),
       top_z=float(m["deck"][0][:, 2].max()), top=[m["deck"]], top_label="lid",
       ref_z=float(max(info["knee"][2][2], info["coxa"][2][2])), ref_label="top of the knee servos (hip stacks), drawn stance",
       out=os.path.join(HERE, f"{d.SLUG}_freespace.png"),
       notes=[f"Basket (body): inside {2 * (d.HX - d.WT):.0f} mm long, {2 * (d.HW - d.WT):.0f} mm wide at the middle, scalloped round the four hips, on the lid.",
              "Rake and brush parked on the flanks, partly beside the lid: counted as body, not as lid."])
