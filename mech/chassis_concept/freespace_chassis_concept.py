"""Free top space of the BASELINE chassis (chassis_concept) through the full joint ranges (shared method:
../variants_2026-12-22/freespace.py).

Frame: X forward, Y left, z as the baseline leg frame (z = 0 = underside of the hip servos).
Angles: hip = degrees the leg is turned from straight out towards its own end of the body (front legs forward,
rear legs back), drawn 45, as the baseline's swing check; knee = degrees the knee servo has turned the link UP from
the drawn pose; ankle = degrees the foot servo has turned the shin OUTWARD relative to the link, from the drawn pose."""
import os, sys, math
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, "..", "variants_2026-12-22"))
import chassis_concept as cc
import freespace as fs

hh, hk, hf = cc.horns()
s = dict(hip=cc.servo_hip(), horn_hip=hh, coxa=cc.coxa(), knee=cc.servo_side(cc.COXA, cc.KZ), link=cc.link(), horn_knee=hk, horn_foot=hf,
         foot=cc.servo_side(cc.XA, cc.ZA), shin=cc.shin(), rail_shin=cc.rail_shin(), boot=cc.boot(),
         tub=cc.tub(), rail_nose=cc.rail_nose(), deck=cc.deck(), board=cc.board())
m = {n: fs.mesh_of(v) for n, v in s.items()}
BODY = ("tub", "rail_nose", "deck", "board")
GROUPS = dict(fixed=("hip", "horn_hip"), coxa=("coxa", "knee"), thigh=("link", "horn_knee", "horn_foot"), shin=("foot", "shin", "rail_shin", "boot"))
DEP = dict(fixed=0, coxa=1, thigh=2, shin=3)

def Rz(deg):
    a = math.radians(deg)
    return np.array([[math.cos(a), -math.sin(a), 0, 0], [math.sin(a), math.cos(a), 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.0]])

def raise_about(px, pz, deg):        # leg frame: turn about the y-parallel line through (px, pz), points further out go UP
    a = math.radians(-deg)
    R = np.array([[math.cos(a), 0, math.sin(a), 0], [0, 1, 0, 0], [-math.sin(a), 0, math.cos(a), 0], [0, 0, 0, 1.0]])
    T = np.eye(4); T[:3, 3] = (px, 0, pz)
    Ti = np.eye(4); Ti[:3, 3] = (-px, 0, -pz)
    return T @ R @ Ti

def base_m(xh, d, sd):               # cc.leg_matrices() without its floor offset
    return np.array([[0, d, 0, xh], [sd, 0, 0, sd * cc.YH], [0, 0, 1, 0], [0, 0, 0, 1.0]])

def mats_for(M):
    def f(h, k, a):
        MR = M @ Rz(-h)
        K = raise_about(cc.COXA, cc.KZ, k)
        ax, _, az, _ = K @ np.array([cc.XA, 0, cc.ZA, 1.0])
        return dict(fixed=M, coxa=MR, thigh=MR @ K, shin=MR @ raise_about(ax, az, a) @ K)
    return f

LEGS = [(f"{fr} {side}", base_m(xh, d, sd)) for xh, d, fr in ((cc.XH, -1.0, "front"), (-cc.XH, 1.0, "rear")) for sd, side in ((1.0, "left"), (-1.0, "right"))]
parts = {g: [m[n] for n in names] for g, names in GROUPS.items()}
legs = [dict(name=name, parts=parts, dep=DEP, mats=mats_for(M)) for name, M in LEGS]
body = [(n, *m[n]) for n in BODY]
drawn = []
for _, M in LEGS:
    G = mats_for(M)(cc.SPLAY, 0.0, 0.0)
    drawn += [(fs.mv(G[g], m[n][0]), m[n][1]) for g, names in GROUPS.items() for n in names]
top_z = float(m["board"][0][:, 2].max())
G0 = mats_for(LEGS[0][1])(cc.SPLAY, 0.0, 0.0)
ref_z = max(float(fs.mv(G0[g], m[n][0])[:, 2].max()) for g in ("fixed", "coxa") for n in GROUPS[g])
fs.run(slug="chassis_concept", title="Baseline chassis: free top space",
       body=body, drawn=drawn, legs=legs, ranges=[(-60.0, 90.0, 3.0), (-40.0, 80.0, 5.0), (-25.0, 120.0, 5.0)],
       joint_names=("hip", "knee", "ankle"), top_z=top_z, top=[m["board"]], top_label="main board on its posts",
       ref_z=ref_z, ref_label="top of the knee servos (hip stacks), drawn stance",
       out=os.path.join(HERE, "chassis_concept_freespace.png"),
       notes=["Top surface: the main board, on posts above the deck and above the hip stacks (so the height is negative). Hip: the baseline's own check (15 deg steps).",
              "Knee and ankle (not computed by the baseline): leg_sprung_shin's joint_ranges on this leg, 5 deg steps, from the drawn pose; ankle +120 = end of that check."])
