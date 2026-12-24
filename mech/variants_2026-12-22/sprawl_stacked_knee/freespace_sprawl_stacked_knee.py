"""Free top space of sprawl_stacked_knee through the full joint ranges (shared method: ../freespace.py)."""
import os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, ".."))
import sprawl_stacked_knee as d
import freespace as fs
cc = d.cc
s = dict(hip=cc.servo_hip(), horn_hip=cc.horns()[0], coxa=d.coxa(), knee=d.servo_knee(), horn_knee=d.discs_y(d.XK, d.KZ), link=d.link(),
         foot=d.servo_foot(), horn_foot=d.discs_y(d.FEM, 0), shin=d.shin(), rail_shin=d.rail_shin(), boot=d.from_cc_shin(cc.boot()),
         tub=d.tub(), rail_nose=d.rail_nose(), deck=d.deck(), board=d.board(d.BZ), board2=d.board(d.B2Z), pillars=d.pillars())
m = {n: fs.mesh_of(v) for n, v in s.items()}
body = [(n, *m[n]) for n in d.BODY]
drawn = [(fs.mv(M, m[n][0]), m[n][1]) for n, M in d.robot_items(dz=0.0, body=()) ]
parts = {g: [m[n] for n in names] for g, names in d.GROUPS.items()}
legs = []
for name, sx, sy in d.LEGS:
    S = np.diag([sx, sy, 1.0, 1.0])
    legs.append(dict(name=name, parts=parts, dep=dict(fixed=0, coxa=1, thigh=2, shin=3),
                     mats=(lambda S: lambda h, k, a: {g: S @ M for g, M in d.leg_mats(h, k, a).items()})(S)))
top_z = float(m["deck"][0][:, 2].max())
mats0 = d.leg_mats(d.SPLAY, d.A0, d.PSI0)
ref_z = max(float(fs.mv(mats0[g], m[n][0])[:, 2].max()) for g in ("fixed", "coxa") for n in d.GROUPS[g])
fs.run(slug="sprawl_stacked_knee", title="Knee stacked on the hip: free top space",
       body=body, drawn=drawn, legs=legs, ranges=[(-6.0, 160.0, 3.0), (-36.0, 112.0, 4.0), (-119.0, 119.0, 7.0)],
       joint_names=("hip", "knee", "ankle"), top_z=top_z, top=[m["deck"]], top_label="lid",
       ref_z=ref_z, ref_label="top of the knee servos (hip stacks), drawn stance",
       out=os.path.join(HERE, "sprawl_stacked_knee_freespace.png"),
       notes=["Ranges from the design's own check: hip swing 51 forward / 115 back of the drawn 45 deg; knee -36..+112; ankle -119..+119.",
              "The window in the lid over the second board counts as surface: a tray can bridge it."])
