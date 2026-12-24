"""Free top space of r4_low_drawer (shared method: ../freespace.py). Top surface = the lid's outline including its window over the open drawer
(windows count as surface there). The drawer IS that window. Ranges: the design's own check; hip from the inward limit with the door off (front legs)."""
import os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, ".."))
import r4_low_drawer as d
import freespace as fs
s, files, info, PTS = d.build()
names = set(d.BODY) | set(d.G_FIX + d.G_COXA + d.G_LINK + d.G_FOOT) | {"sweeper", "socket"}
m = {n: fs.mesh_of(s[n]) for n in names}
DEP = dict(fix=0, coxa=1, link=2, foot=3)
def mats(name):
    return lambda th, al, ga: d.leg_mats(name, (th, al, 90.0 + al - ga))
def legs(front):
    return [dict(name=n, parts={g: [m[k] for k in ks] for g, ks in d.leg_groups(n).items()}, dep=DEP, mats=mats(n)) for n in d.SIDE if n.startswith(front)]
drawn = [(fs.mv(mats(n)(45.0, 15.0, 76.0)[g], m[k][0]), m[k][1]) for n in d.SIDE for g, ks in d.leg_groups(n).items() for k in ks]
wx, wy = (d.DXI, d.BX0), 2 * d.DYI
fs.run(slug="r4_low_drawer", title="Low drawer: free top space", body=[(n, *m[n]) for n in d.BODY + ("sweeper",)], drawn=drawn, legs=legs("f") + legs("r"),
       ranges=[(-78.0, 99.0, 2.95), (-93.0, 87.0, 6.0), (-113.0, 115.0, 7.0)], joint_names=("hip", "knee", "ankle"), top_z=d.ZD1, top=[m["lid"]], top_label="lid, drawer window included",
       ref_z=d.ZT1, ref_label="top of the hip brackets", out=os.path.join(HERE, "r4_low_drawer_freespace.png"),
       notes=[f"The open drawer takes {wx[1]-wx[0]:.0f} x {wy:.0f} mm of this top (X {wx[0]:.0f} to {wx[1]:.0f}); closed lid behind it: X {d.XR:.0f} to {d.XC1:.0f}, {2*d.YI1:.0f} wide.",
              "Hip range of the front left leg with the door off is used for all four legs (rear legs really stop at 3 deg): conservative.",
              "Only 4.5 mm lies between the lid and the hip bracket tops. No tool rack on top; the camera placeholder on the bridge is ignored."])
