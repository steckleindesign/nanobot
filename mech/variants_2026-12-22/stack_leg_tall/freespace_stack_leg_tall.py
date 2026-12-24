"""Free top space of stack_leg_tall through the full joint ranges (shared method: ../freespace.py).
Pattern of ../sprawl_stacked_knee/freespace_sprawl_stacked_knee.py: same stock chassis and hip stack, goose-neck thigh."""
import os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, ".."))
import stack_leg_tall as d
import freespace as fs
ssk, cc = d.ssk, d.cc

def rng(lo, hi, approx):             # equal steps of about `approx` that land on both ends
    return (lo, hi, (hi - lo) / max(1, round((hi - lo) / approx)))

s = dict(hip=cc.servo_hip(), horn_hip=cc.horns()[0], coxa=d.coxa(), knee=ssk.servo_knee(), horn_knee=ssk.discs_y(d.XK, d.KZ), link=d.link(),
         rail_thigh=d.rail_thigh(), foot=d.servo_foot(), horn_foot=ssk.discs_y(d.UA, d.VA), shin=ssk.shin(), rail_shin=ssk.rail_shin(),
         boot=ssk.from_cc_shin(cc.boot()), tub=ssk.tub(), rail_nose=ssk.rail_nose(), deck=ssk.deck(), board=ssk.board(d.BZ), board2=ssk.board(d.B2Z),
         pillars=ssk.pillars())
m = {n: fs.mesh_of(v) for n, v in s.items()}
body = [(n, *m[n]) for n in d.BODY]
drawn = [(fs.mv(M, m[n][0]), m[n][1]) for n, M in d.robot_items(dz=0.0, body=())]
parts = {g: [m[n] for n in names] for g, names in d.GROUPS.items()}
legs = []
for name, sx, sy in d.LEGS:
    S = np.diag([sx, sy, 1.0, 1.0])
    legs.append(dict(name=name, parts=parts, dep=dict(fixed=0, coxa=1, thigh=2, shin=3),
                     mats=(lambda S: lambda h, k, a: {g: S @ M for g, M in d.leg_mats(h, k, a).items()})(S)))
top_z = float(m["deck"][0][:, 2].max())
print(f"deck top {top_z:.1f}, second board top {float(m['board2'][0][:, 2].max()):.1f} (under the lid's window)")
mats0 = d.leg_mats(d.SPLAY, d.A0, d.PSI0)
ref_z = max(float(fs.mv(mats0[g], m[n][0])[:, 2].max()) for g in ("fixed", "coxa") for n in d.GROUPS[g])
fs.run(slug="stack_leg_tall", title="Tall-stand leg: free top space",
       body=body, drawn=drawn, legs=legs, ranges=[rng(-6.0, 158.0, 3.0), rng(-66.0, 117.0, 5.0), rng(-118.0, 119.0, 7.0)],
       joint_names=("hip", "knee", "ankle"), top_z=top_z, top=[m["deck"]], top_label="lid",
       ref_z=ref_z, ref_label="top of the knee servos (hip stacks), drawn stance",
       out=os.path.join(HERE, "stack_leg_tall_freespace.png"),
       notes=["Ranges from the design's own check: hip theta -6..+158 (51 forward / 113 back of the drawn 45 deg); knee (knee-ankle line) -66..+117; "
              "ankle -118..+119.",
              "Chassis, hip servo, hip bracket and knee servo are the stock (sprawl_stacked_knee) parts. "
              "The window in the lid over the second board counts as surface: a tray can bridge it."])
