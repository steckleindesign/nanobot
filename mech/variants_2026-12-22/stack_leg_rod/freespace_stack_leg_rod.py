"""Free top space of stack_leg_rod through the full joint ranges (shared method: ../freespace.py).
Pattern of ../sprawl_stacked_knee/freespace_sprawl_stacked_knee.py. The ankle servo sits beside the knee servo on the hip
bracket, so it is part of the hip stack (dep 1). Crank and rod depend on knee AND ankle: dep 3, through the design's own
leg_mats (M_crank, M_rod), which already fold both joints in."""
import os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, ".."))
import stack_leg_rod as d
import freespace as fs
sk, cc = d.sk, d.cc

def rng(lo, hi, approx):             # equal steps of about `approx` that land on both ends
    return (lo, hi, (hi - lo) / max(1, round((hi - lo) / approx)))

ro, rs = d.rails()
s = dict(hip=cc.servo_hip(), horn_hip=cc.horns()[0], coxa=d.coxa(), knee=sk.servo_knee(), horn_knee=sk.discs_y(d.XK, d.KZ), ankle=d.servo_ankle(),
         horn_ankle=d.discs_ankle(), thigh=d.thigh(), crank=d.crank(), rod=d.rod(), shin=d.shin(), rail_o=ro, rail_s=rs, boot=d.from_cc(cc.boot()),
         tub=sk.tub(), rail_nose=sk.rail_nose(), deck=sk.deck(), board=sk.board(sk.BZ), board2=sk.board(sk.B2Z), pillars=sk.pillars())
m = {n: fs.mesh_of(v) for n, v in s.items()}
body = [(n, *m[n]) for n in d.BODY]
drawn = [(fs.mv(M, m[n][0]), m[n][1]) for n, M in d.robot_items(dz=0.0, body=())]
parts = {g: [m[n] for n in names] for g, names in d.GROUPS.items()}
legs = []
for name, sx, sy in d.LEGS:
    S = np.diag([sx, sy, 1.0, 1.0])
    legs.append(dict(name=name, parts=parts, dep=dict(fixed=0, coxa=1, thigh=2, crank=3, rod=3, shin=3),
                     mats=(lambda S: lambda h, k, a: {g: S @ M for g, M in d.leg_mats(h, k, a).items()})(S)))
top_z = float(m["deck"][0][:, 2].max())
mats0 = d.leg_mats(d.SPLAY, d.A0, d.PSI0)
ref_z = max(float(fs.mv(mats0[g], m[n][0])[:, 2].max()) for g in ("fixed", "coxa") for n in d.GROUPS[g])
fs.run(slug="stack_leg_rod", title="Light leg: free top space",
       body=body, drawn=drawn, legs=legs, ranges=[rng(-6.0, 119.0, 3.0), rng(-62.0, 115.0, 5.0), rng(20.0, 127.0, 5.0)],
       joint_names=("hip", "knee", "ankle"), top_z=top_z, top=[m["deck"]], top_label="lid",
       ref_z=ref_z, ref_label="top of the knee and ankle servos (hip stacks), drawn stance",
       out=os.path.join(HERE, "stack_leg_rod_freespace.png"),
       notes=[f"Ranges from the design's own check: hip theta -6..+119 (30 forward / 95 back of the drawn {d.SPLAY:.0f} deg); knee -62..+115; "
              "ankle psi +20..+127 (linkage limit / coxa-shin clash).",
              "The ankle servo rides on the hip bracket beside the knee servo: counted in the hip stack. Crank and rod follow knee and ankle "
              "(dep 3, the design's own M_crank / M_rod). The lid's window over the second board counts as surface."])
