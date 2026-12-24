"""Free top space of sprawl_top_hips through the full joint ranges (shared method: ../freespace.py)."""
import os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, ".."))
import sprawl_top_hips as d
import freespace as fs
cc = d.cc

def rng(lo, hi, n):                  # n equal steps from lo to hi, both ends on the grid
    return (lo, hi, (hi - lo) / n * (1 - 1e-9))

s = dict(hip=cc.servo_hip(), horn_hip=cc.horns()[0], coxa=d.coxa(), knee=d.servo_knee(), horn_knee=d.discs(d.COXA, d.KZ), link=d.link(),
         foot=cc.servo_side(0, 0), horn_foot=d.discs(0, 0), shin=d.to_foot(cc.shin()), rail_shin=d.to_foot(cc.rail_shin()), boot=d.to_foot(cc.boot()),
         deck=d.deck(), rail_nose=cc.rail_nose().translate((d.NX - cc.NX, 0, 0)), clamp_l=d.clamp(1.0), clamp_r=d.clamp(-1.0),
         board=d.board(d.BZ), board2=d.board(d.B2Z), pillars=d.pillars())
m = {n: fs.mesh_of(v) for n, v in s.items()}
body = [(n, *m[n]) for n in d.BODY]
drawn = [(fs.mv(M, m[n][0]), m[n][1]) for n, M in d.leg_items()]
GROUPS = dict(fixed=d.LEG_FIXED, coxa=d.G_COXA, link=d.G_LINK, foot=d.G_FOOT)
parts = {g: [m[n] for n in names] for g, names in GROUPS.items()}

def leg_mats(h, k, a):               # front left leg, chassis frame; hip theta, knee alpha, ankle beta in the design's convention
    K, F = d.pose(k, a)
    M = d.Tr(d.XH, d.YH, 0.0)
    MR = M @ d.Rz(h)
    return dict(fixed=M, coxa=MR, link=MR @ K, foot=MR @ F)

legs = []
for name, sx, sy in (("front left", 1.0, 1.0), ("front right", 1.0, -1.0), ("rear left", -1.0, 1.0), ("rear right", -1.0, -1.0)):
    S = np.diag([sx, sy, 1.0, 1.0])
    legs.append(dict(name=name, parts=parts, dep=dict(fixed=0, coxa=1, link=2, foot=3),
                     mats=(lambda S: lambda h, k, a: {g: S @ M for g, M in leg_mats(h, k, a).items()})(S)))
top_z = float(m["board2"][0][:, 2].max())
mats0 = leg_mats(d.SPLAY, d.A0, d.B0)
ref_z = max(float(fs.mv(mats0[g], m[n][0])[:, 2].max()) for g in ("fixed", "coxa") for n in GROUPS[g])
fs.run(slug="sprawl_top_hips", title="Hips on top: free top space",
       body=body, drawn=drawn, legs=legs, ranges=[rng(-19.0, 110.0, 43), rng(-110.0, 61.0, 38), rng(-26.0, 150.0, 32)],
       joint_names=("hip", "knee", "ankle"), top_z=top_z, top=[m["board2"]], top_label="second board (top board)",
       ref_z=ref_z, ref_label="top of the hip brackets (hip stacks), drawn stance",
       out=os.path.join(HERE, "sprawl_top_hips_freespace.png"),
       notes=["Ranges: the design's own check (hip 0 = straight ahead, drawn 45; knee = thigh above level; ankle = shin out from vertical).",
              "Top surface: the second board, between the hip servo rows; the narrow clamp bars and nose stand 3.8 mm higher, not counted."])
