"""Free top space of r4_cone_coupling (shared method: ../freespace.py). Basket, tool belt and the parked tools count as body."""
import os, sys, json
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, ".."))
import r4_cone_coupling as d
import freespace as fs
s, _, _, _, _ = d.build()
R = json.load(open(os.path.join(d.TMP, "rcc_analysis.json")))
m = {n: fs.mesh_of(v) for n, v in s.items()}
moved = lambda it: [(n, fs.mv(M, m[n][0]), m[n][1]) for n, M in it]
nb = len(d.CHASSIS)
sc = d.scene(d.STAND, dict.fromkeys(d.SGN, "walk"))
nl = sum(len(d.leg_parts(d.STAND[n], "walk")) for n in d.SGN)
body = moved(sc[:nb] + sc[nb + nl:])
drawn = [(V, F) for _, V, F in moved(sc[nb:nb + nl])]
G = dict(fixed=("hip", "horn_hip"), coxa=("coxa", "knee", "horn_knee"), thigh=("link", "foot", "horn_foot"), shin=d.BARE + d.W4)
parts = {g: [m[n] for n in ns] for g, ns in G.items()}
legs = [dict(name=n, parts=parts, dep=dict(fixed=0, coxa=1, thigh=2, shin=3), mats=(lambda S: lambda h, k, a: {g: S @ M for g, M in d.leg_M(h, k, a).items()})(S)) for n, S in d.SGN.items()]
mats0 = d.leg_M(d.SPLAY, d.A0, d.PSI0)
ref_z = max(float(fs.mv(mats0[g], m[n][0])[:, 2].max()) for g in ("fixed", "coxa") for n in G[g])
bi = d.slab(d.WALL, 0, 1).val().BoundingBox()
hip = (min(R["hip"][0], R["hip"][0]), d.TH_D)      # lifted legs go back to the dock, further than at walking height
fs.run(slug=d.SLUG, title="Cone coupling: free top space", body=body, drawn=drawn, legs=legs,
       ranges=[hip + (3.0,), (R["knee"][0], R["knee"][1], 4.0), (R["ankle"][0], R["ankle"][1], 7.0)], top_z=d.DZ1, top=[m["deck"]], top_label="lid",
       ref_z=ref_z, ref_label="top of the knee servos (hip stacks), drawn stance", out=os.path.join(HERE, f"{d.SLUG}_freespace.png"),
       notes=[f"Basket on the lid: {bi.xlen:.0f} x {bi.ylen:.0f} mm inside at its widest, corners cut to pass the hip stacks and the docked thighs; rim {d.BZR - ref_z:+.0f} mm against the hip stacks.",
              "Sprung nests and parked tools (brush left, hook right) hang beside the chassis; nothing but the basket stands on the lid."])
