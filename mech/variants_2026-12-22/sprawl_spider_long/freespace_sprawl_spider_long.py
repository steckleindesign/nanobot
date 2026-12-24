"""Free top space of sprawl_spider_long through the full joint ranges (shared method: ../freespace.py)."""
import os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, ".."))
import sprawl_spider_long as d
import freespace as fs
cc = d.cc

def rng(lo, hi, n):                  # n equal steps from lo to hi, both ends on the grid
    return (lo, hi, (hi - lo) / n * (1 - 1e-9))

s = dict(hip=cc.servo_hip(), horn_hip=cc.horns()[0], coxa=d.coxa(), knee=d.servo_lying(0.0), foot=d.servo_lying(d.FEM, True), horn_knee=d.horn_lying(0.0),
         horn_foot=d.horn_lying(d.FEM), thigh=d.thigh(), shin=d.shin(), rail_shin=d.rail_shin(), boot=d.boot(), tub=d.tub(), rail_nose=d.rail_nose(),
         frame=d.frame(), board=d.board(d.BZ), board2=d.board(d.B2Z), pillars=d.pillars())
m = {n: fs.mesh_of(v) for n, v in s.items()}
body = [(n, *m[n]) for n in d.BODY]
GROUPS = dict(fixed=d.G_FIXED, coxa=d.G_COXA, thigh=d.G_THIGH, shin=d.G_SHIN)
parts = {g: [m[n] for n in names] for g, names in GROUPS.items()}
WHICH = {n: g for g, names in GROUPS.items() for n in names}

def leg_mats(sx, sy, h, k, a):       # h = hip swing from the drawn 45 (+ = to the nose / tail), k = thigh above level, a = shin to thigh line (phi)
    mm = d.leg_mats(k, a + 90.0 + k, sx, sy, swing=h)                    # the design's beta = phi + 90 + alpha
    return {g: mm[names[0]] for g, names in GROUPS.items()}

drawn = []
for sx in (1.0, -1.0):
    for sy in (1.0, -1.0):
        mm = d.leg_mats(d.A0, d.B0, sx, sy)
        drawn += [(fs.mv(M, m[n][0]), m[n][1]) for n, M in mm.items()]
legs = []
for name, sx, sy in (("front left", 1.0, 1.0), ("front right", 1.0, -1.0), ("rear left", -1.0, 1.0), ("rear right", -1.0, -1.0)):
    legs.append(dict(name=name, parts=parts, dep=dict(fixed=0, coxa=1, thigh=2, shin=3),
                     mats=(lambda sx, sy: lambda h, k, a: leg_mats(sx, sy, h, k, a))(sx, sy)))
top_z = float(m["frame"][0][:, 2].max())
mats0 = leg_mats(1.0, 1.0, 0.0, d.A0, d.B0 - 90.0 - d.A0)
ref_z = max(float(fs.mv(mats0[g], m[n][0])[:, 2].max()) for g in ("fixed", "coxa") for n in GROUPS[g])
fs.run(slug="sprawl_spider_long", title="Long-legged spider: free top space",
       body=body, drawn=drawn, legs=legs, ranges=[rng(-94.0, 94.0, 63), rng(-95.0, 95.0, 38), rng(-158.0, 99.0, 37)],
       joint_names=("hip", "knee", "ankle"), top_z=top_z, top=[m["frame"]], top_label="top frame",
       ref_z=ref_z, ref_label="top of the hip brackets (hip stacks), drawn stance",
       out=os.path.join(HERE, "sprawl_spider_long_freespace.png"),
       notes=["Ranges: the design's own check (hip swing from the drawn 45, against chassis and own hip servo; knee = thigh above level; ankle = shin to thigh line).",
              "Top surface: the frame that clamps the hip servos, its window over the boards counted; both boards sit below it, inside the tub."])
