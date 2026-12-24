"""Free top space of chassis_inline_low through the full joint ranges (shared method: ../freespace.py).

Frame: X forward, Y left, z as the leg frame (z = 0 = underside of the hip servos), as the design's chassis solids.
Angles: hip theta as the design (0 = straight along the body away from the middle, 90 = straight out, drawn 45);
knee = degrees the knee servo has turned the link UP from the drawn pose; ankle = degrees the foot servo has turned the
shin OUTWARD relative to the link, from the drawn pose (servo angles; the design's own alpha / beta are absolute)."""
import os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, ".."))
import chassis_inline_low as d
import freespace as fs
cc = d.cc

hh, hk, hf = cc.horns()
s = dict(hip=cc.servo_hip(), horn_hip=hh, coxa=d.coxa(), knee=cc.servo_side(d.COXA, d.KZ), link=cc.link(), horn_knee=hk, horn_foot=hf,
         foot=cc.servo_side(d.XA, d.ZA), shin=cc.shin(), rail_shin=cc.rail_shin(), boot=cc.boot(),
         pan=d.pan(), frame=d.frame(), rail_nose=cc.rail_nose().translate((d.NX - cc.NX, 0, 0)), board=d.board(d.BZ), board2=d.board(d.B2Z),
         pillars=d.pillars(), screws_l=d.screws_hip(1), screws_r=d.screws_hip(-1), screws_top=d.screws_top())
m = {n: fs.mesh_of(v) for n, v in s.items()}
GROUPS = dict(fixed=d.LEG_FIXED, coxa=d.G_COXA, thigh=d.G_LINK + ("horn_foot",), shin=("foot", "shin", "rail_shin", "boot"))
DEP = dict(fixed=0, coxa=1, thigh=2, shin=3)

def mats_for(M):
    def f(th, k, a):
        MR = M @ d.Rz(th)
        K = d.raise_about(d.COXA, d.KZ, k)
        ax, _, az, _ = K @ np.array([d.XA, 0, d.ZA, 1.0])
        return dict(fixed=M, coxa=MR, thigh=MR @ K, shin=MR @ d.raise_about(ax, az, a) @ K)
    return f

LEGS = [(name, M) for name, M, _ in d.leg_frames(d.SPLAY, dz=0.0)]
parts = {g: [m[n] for n in names] for g, names in GROUPS.items()}
legs = [dict(name=name, parts=parts, dep=DEP, mats=mats_for(M)) for name, M in LEGS]
body = [(n, *m[n]) for n in d.BODY]
drawn = []
for _, M in LEGS:
    G = mats_for(M)(d.SPLAY, 0.0, 0.0)
    drawn += [(fs.mv(G[g], m[n][0]), m[n][1]) for g, names in GROUPS.items() for n in names]
top_z = max(float(m["frame"][0][:, 2].max()), float(m["board2"][0][:, 2].max()))
G0 = mats_for(LEGS[0][1])(d.SPLAY, 0.0, 0.0)
ref_z = max(float(fs.mv(G0[g], m[n][0])[:, 2].max()) for g in ("fixed", "coxa") for n in GROUPS[g])
fs.run(slug="chassis_inline_low", title="Inline and low: free top space",
       body=body, drawn=drawn, legs=legs, ranges=[(-16.0, 107.0, 3.0), (-40.0, 80.0, 5.0), (-25.0, 120.0, 5.0)],
       joint_names=("hip", "knee", "ankle"), top_z=top_z, top=[m["frame"], m["board2"]], top_label="frame with the second board in its window",
       ref_z=ref_z, ref_label="top of the knee servos (hip stacks), drawn stance",
       out=os.path.join(HERE, "chassis_inline_low_freespace.png"),
       notes=["Top surface: the frame with the second board in its window (0.2 mm proud); screw heads ignored. Hip: the design's own check, no tools.",
              "Knee and ankle (not computed by the design): leg_sprung_shin's joint_ranges on this leg, 5 deg steps, from the drawn pose; ankle +120 = end of that check."])
