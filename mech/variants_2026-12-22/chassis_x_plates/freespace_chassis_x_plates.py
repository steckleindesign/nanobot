"""Free top space of chassis_x_plates through the full joint ranges (shared method: ../freespace.py).

Frame: X forward, Y left, z as the leg frame (z = 0 = underside of the hip servos), as the design's chassis solids.
Angles: hip swing as the design (degrees from the drawn 45 deg splay, + towards the nose for a front leg, towards the
tail for a rear leg); knee = degrees the knee servo has turned the link UP from the drawn pose; ankle = degrees the
foot servo has turned the shin OUTWARD relative to the link, from the drawn pose. The leg is the baseline leg."""
import os, sys, math
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, ".."))
import chassis_x_plates as d
import freespace as fs
cc = d.cc

hh, hk, hf = cc.horns()
s = dict(hip=cc.servo_hip(), horn_hip=hh, coxa=cc.coxa(), knee=cc.servo_side(cc.COXA, cc.KZ), link=cc.link(), horn_knee=hk, horn_foot=hf,
         foot=cc.servo_side(cc.XA, cc.ZA), shin=cc.shin(), rail_shin=cc.rail_shin(), boot=cc.boot(),
         plate_bot=d.plate(-d.PT, False), plate_top=d.plate(cc.HC, True), sleeves=d.sleeves(), posts=d.posts(), bolts=d.bolts(), nose=d.nose(),
         rail_nose=d.rail_nose(), board=cc.board(), battery=d.battery())
m = {n: fs.mesh_of(v) for n, v in s.items()}
BODY = d.CHASSIS + ("battery",)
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

def mats_for(sx, sy):
    T = np.eye(4); T[:3, 3] = (d.XH, d.YH, 0.0)
    M = np.diag([sx, sy, 1.0, 1.0]) @ T @ Rz(d.SPLAY)                # = d.corner(): the hip servo, turned 45 deg, fixed
    def f(sw, k, a):
        MR = M @ Rz(-sw)                                             # = d.place(sol, sw)
        K = raise_about(cc.COXA, cc.KZ, k)
        ax, _, az, _ = K @ np.array([cc.XA, 0, cc.ZA, 1.0])
        return dict(fixed=M, coxa=MR, thigh=MR @ K, shin=MR @ raise_about(ax, az, a) @ K)
    return f

LEGS = [(f"{fr} {side}", sx, sy) for sx, fr in ((1.0, "front"), (-1.0, "rear")) for sy, side in ((1.0, "left"), (-1.0, "right"))]
parts = {g: [m[n] for n in names] for g, names in GROUPS.items()}
legs = [dict(name=name, parts=parts, dep=DEP, mats=mats_for(sx, sy)) for name, sx, sy in LEGS]
body = [(n, *m[n]) for n in BODY]
drawn = []
for _, sx, sy in LEGS:
    G = mats_for(sx, sy)(0.0, 0.0, 0.0)
    drawn += [(fs.mv(G[g], m[n][0]), m[n][1]) for g, names in GROUPS.items() for n in names]
top_z = float(m["board"][0][:, 2].max())
G0 = mats_for(1.0, 1.0)(0.0, 0.0, 0.0)
ref_z = max(float(fs.mv(G0[g], m[n][0])[:, 2].max()) for g in ("fixed", "coxa") for n in GROUPS[g])
fs.run(slug="chassis_x_plates", title="X-shaped plate sandwich: free top space",
       body=body, drawn=drawn, legs=legs, ranges=[(-100.0, 60.0, 3.2), (-40.0, 80.0, 5.0), (-25.0, 120.0, 5.0)],
       joint_names=("hip", "knee", "ankle"), top_z=top_z, top=[m["board"]], top_label="main board on its posts",
       ref_z=ref_z, ref_label="top of the knee servos (hip stacks), drawn stance",
       out=os.path.join(HERE, "chassis_x_plates_freespace.png"),
       notes=["Top surface: the main board, on posts above the top plate and above the hip stacks (height negative). Hip: the design's own check against the chassis.",
              "Knee and ankle (not computed by the design): leg_sprung_shin's joint_ranges on this leg, 5 deg steps, from the drawn pose; ankle +120 = end of that check."])
