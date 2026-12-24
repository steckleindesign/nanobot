"""Free top space of sprawl_corner_pods through the full joint ranges (shared method: ../freespace.py).
The four pods are bolted to the box, so they count as chassis; the hip servo in each pod is the fixed (dep 0) part of its leg."""
import os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, ".."))
import sprawl_corner_pods as d
import freespace as fs

def rng(lo, hi, n):                  # n equal steps from lo to hi, both ends on the grid
    return (lo, hi, (hi - lo) / n * (1 - 1e-9))

P = d.parts()                        # name -> (frame, solid)
m = {n: fs.mesh_of(sol) for n, (_, sol) in P.items()}
FR = {n: f for n, (f, _) in P.items()}
POD_BODY = ("pod", "bolts", "plug")  # bolted to the box: chassis
FIXED = ("hip", "horn_hip")          # the hip servo and its discs stay in the pod
body = [(n, *m[n]) for n in d.ROBOT]
for cn, sx, sy in d.CORNERS:
    M = d.corner_M(sx, sy)
    body += [(f"{n} {cn}", fs.mv(M, m[n][0]), m[n][1]) for n in POD_BODY]
GROUPS = dict(fixed=FIXED, coxa=d.LEGF, thigh=d.THIGH, shin=d.SHANK)
FRAME_OF = dict(fixed="pod", coxa="leg", thigh="thigh", shin="shin")
parts = {g: [m[n] for n in names] for g, names in GROUPS.items()}
assert all(FR[n] == FRAME_OF[g] for g, names in GROUPS.items() for n in names)

def leg_mats(sx, sy, h, k, a):       # h = hip turned forward of the drawn pose, k = knee servo above level, a = ankle psi from the knee servo's axis
    F = d.frames(sx, sy, h, k, a)    # the design's own frames: one pod set, placed at each corner by a pure rotation
    return {g: F[f] for g, f in FRAME_OF.items()}

drawn = []
for cn, sx, sy in d.CORNERS:
    F = leg_mats(sx, sy, 0.0, d.A, d.PSI0)
    drawn += [(fs.mv(F[g], m[n][0]), m[n][1]) for g, names in GROUPS.items() for n in names]
legs = [dict(name=cn, parts=parts, dep=dict(fixed=0, coxa=1, thigh=2, shin=3),
             mats=(lambda sx, sy: lambda h, k, a: leg_mats(sx, sy, h, k, a))(sx, sy)) for cn, sx, sy in d.CORNERS]
box_V = m["box"][0]
top_z = float(box_V[:, 2].max())                                           # top of the box walls and upper ears (ZTOP)
b2_top = float(m["board2"][0][:, 2].max())
F0 = leg_mats(1, 1, 0.0, d.A, d.PSI0)
ref_z = max(float(fs.mv(F0[g], m[n][0])[:, 2].max()) for g in ("fixed", "coxa") for n in GROUPS[g])
fs.run(slug="sprawl_corner_pods", title="Bolt-on leg pods: free top space",
       body=body, drawn=drawn, legs=legs, ranges=[rng(-95.0, 95.0, 63), rng(-98.0, 90.0, 40), rng(-101.0, 157.0, 40)],
       joint_names=("hip", "knee", "ankle"), top_z=top_z, top=[m["box"]], top_label="box top (rim, with the second board inside)",
       ref_z=ref_z, ref_label="top of the hip brackets (hip stacks), drawn stance",
       out=os.path.join(HERE, "sprawl_corner_pods_freespace.png"),
       notes=["Ranges: the design's own check (hip from the drawn 45, + forward; knee = knee servo above level; ankle = shin from the knee servo's axis, drawn 129).",
              f"Top surface: the box outline at its rim height; the second board inside is {top_z - b2_top:.1f} mm below the rim, so a lid or tray spans both. "
              "Pods count as chassis."])
