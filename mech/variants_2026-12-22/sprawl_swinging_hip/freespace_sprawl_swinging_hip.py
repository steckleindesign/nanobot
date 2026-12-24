"""Free top space of sprawl_swinging_hip through the full joint ranges (shared method: ../freespace.py).

Frame: X forward, Y left, z as the leg frame (z = 0 = underside of the hip servo's case), as the design's chassis solids.
Angles, the design's own: hip swing = degrees from the drawn 45 deg splay, + towards the nose for a front leg (towards
the tail for a rear leg); knee = thigh above level (drawn 20); ankle = shin leaning outward from vertical (drawn 0).
The hip servo's CASE turns with the leg, so it is in the hip stack (dep 1) with the adapter and the knee servo; only
its two discs, bolted to the plates, are fixed."""
import os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, ".."))
import sprawl_swinging_hip as d
import freespace as fs

P = d.parts()
m = {n: fs.mesh_of(sol) for n, (_, sol) in P.items() if n not in ("lobes", "gripper", "gripper_servo")}
GROUPS = dict(fixed=d.G_FIX, hipcase=d.G_HIP, thigh=d.G_THIGH, shin=d.G_SHIN)
DEP = dict(fixed=0, hipcase=1, thigh=2, shin=3)

def mats_for(sx, sy):
    def f(sw, a, b):
        M = d.Tr(sx * d.XH, sy * d.YH, 0.0) @ np.diag([sx, sy, 1.0, 1.0]) @ d.Rz(d.SPLAY - sw)      # = d.on_robot(sol, SPLAY - sw)
        return dict(fixed=M, hipcase=M, thigh=M @ d.KM(a), shin=M @ d.SM(a, b))
    return f

LEGS = [(f"{fr} {side}", sx, sy) for sx, fr in ((1.0, "front"), (-1.0, "rear")) for sy, side in ((1.0, "left"), (-1.0, "right"))]
parts = {g: [m[n] for n in names] for g, names in GROUPS.items()}
legs = [dict(name=name, parts=parts, dep=DEP, mats=mats_for(sx, sy)) for name, sx, sy in LEGS]
body = [(n, *m[n]) for n in d.CHASSIS]
drawn = []
for _, sx, sy in LEGS:
    G = mats_for(sx, sy)(0.0, d.A, d.B)
    drawn += [(fs.mv(G[g], m[n][0]), m[n][1]) for g, names in GROUPS.items() for n in names]
top_z = float(m["lid"][0][:, 2].max())
G0 = mats_for(1.0, 1.0)(0.0, d.A, d.B)
ref_z = max(float(fs.mv(G0[g], m[n][0])[:, 2].max()) for g in ("fixed", "hipcase") for n in GROUPS[g])
fs.run(slug="sprawl_swinging_hip", title="The hip servo swings with the leg: free top space",
       body=body, drawn=drawn, legs=legs, ranges=[(-101.0, 83.0, 2.875), (-144.0, 132.0, 6.0), (-13.0, 120.0, 7.0)],
       joint_names=("hip", "knee", "ankle"), top_z=top_z, top=[m["lid"]], top_label="top plate",
       ref_z=ref_z, ref_label="top of the hip servos' discs (hip stacks), drawn stance",
       out=os.path.join(HERE, "sprawl_swinging_hip_freespace.png"),
       notes=["Top surface: the top plate, window counted; both boards are inside. Hip stacks (hip case, adapter, knee servo) stay under it, so the height is negative.",
              "Ranges: the design's own check. Hip: whole leg vs chassis and resting neighbours; knee: thigh alone; ankle: at the drawn knee only, used at every knee."])
