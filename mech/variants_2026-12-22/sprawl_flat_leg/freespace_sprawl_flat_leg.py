"""Free top space of sprawl_flat_leg through the full joint ranges (shared method: ../freespace.py).

Frame: X forward, Y left, z as the leg frame (z = 0 = underside of the hip servos), as the design's chassis solids.
Angles, the design's own: hip theta (0 = straight along the body away from the middle, 90 = straight out, drawn 45);
knee alpha = thigh above level (drawn 15); ankle gamma = bend between thigh and shin (0 = in line, drawn 76), which is
the foot servo's own angle, so the shin lean is beta = 90 + alpha - gamma."""
import os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, ".."))
import sprawl_flat_leg as d
import freespace as fs
cc, cil = d.cc, d.cil

s = dict(hip=cc.servo_hip(), knee=d.servo_flat(d.COXA, d.KZ), foot=d.servo_flat(d.XA0, d.ZA0), horn_knee=d.discs(d.COXA, d.KZ), horn_foot=d.discs(d.XA0, d.ZA0),
         horn_hip=cc.zc(0, 0, cc.HR, cc.HC + cc.HG, cc.HC + cc.ARM0).union(cc.zc(0, 0, cc.HR, -cc.ARM0, -cc.HG)), coxa=d.coxa(), link=d.thigh(), shin=d.shin(),
         rail_shin=cc.rail_shin().translate(d.DG), boot=cc.boot().translate(d.DG), pan=cil.pan(), frame=cil.frame(),
         rail_nose=cc.rail_nose().translate((d.NX - cc.NX, 0, 0)), board=cil.board(d.BZ), board2=cil.board(d.B2Z), pillars=cil.pillars(),
         screws_l=cil.screws_hip(1), screws_r=cil.screws_hip(-1), screws_top=cil.screws_top())
m = {n: fs.mesh_of(v) for n, v in s.items()}
GROUPS = dict(fixed=d.LEG_FIXED, coxa=d.G_COXA, thigh=d.G_LINK, shin=d.G_FOOT)
DEP = dict(fixed=0, coxa=1, thigh=2, shin=3)

def mats_for(M):
    def f(th, al, ga):
        K, FB = d.chain(al, 90.0 + al - ga)
        MR = M @ d.Rz(th)
        return dict(fixed=M, coxa=MR, thigh=MR @ K, shin=MR @ FB)
    return f

G0_ = d.gamma_of(d.ALPHA, d.BETA)
LEGS = [(name, M) for name, M, _ in d.leg_frames(d.SPLAY, dz=0.0)]
parts = {g: [m[n] for n in names] for g, names in GROUPS.items()}
legs = [dict(name=name, parts=parts, dep=DEP, mats=mats_for(M)) for name, M in LEGS]
body = [(n, *m[n]) for n in d.BODY]
drawn = []
for _, M in LEGS:
    G = mats_for(M)(d.SPLAY, d.ALPHA, G0_)
    drawn += [(fs.mv(G[g], m[n][0]), m[n][1]) for g, names in GROUPS.items() for n in names]
top_z = max(float(m["frame"][0][:, 2].max()), float(m["board2"][0][:, 2].max()))
G0 = mats_for(LEGS[0][1])(d.SPLAY, d.ALPHA, G0_)
ref_z = max(float(fs.mv(G0[g], m[n][0])[:, 2].max()) for g in ("fixed", "coxa") for n in GROUPS[g])
fs.run(slug="sprawl_flat_leg", title="Every servo lies flat: free top space",
       body=body, drawn=drawn, legs=legs, ranges=[(-15.0, 100.0, 2.875), (-95.0, 88.0, 6.1), (-115.0, 116.0, 7.0)],
       joint_names=("hip", "knee", "ankle"), top_z=top_z, top=[m["frame"], m["board2"]], top_label="frame with the second board in its window",
       ref_z=ref_z, ref_label="top of the hip brackets (hip stacks), drawn stance",
       out=os.path.join(HERE, "sprawl_flat_leg_freespace.png"),
       notes=["Top surface: inline_low's frame with the second board in its window (0.2 mm proud); screw heads ignored.",
              "Ranges: the design's own check, no gripper. Knee: thigh with foot servo; ankle (bend, 0 = in line): at the drawn knee only, used at every knee."])
