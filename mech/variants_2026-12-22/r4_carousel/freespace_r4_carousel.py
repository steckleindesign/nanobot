"""Free top space of r4_carousel (shared method: ../freespace.py). Basket, tool ring and the parked tools count as body."""
import os, sys, json
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, ".."))
import numpy as np
import r4_carousel as d
import freespace as fs
s, _, _, _, _ = d.build()
R = json.load(open(os.path.join(d.TMP, "rcr_analysis.json")))
m = {n: fs.mesh_of(v) for n, v in s.items()}
moved = lambda it: [(n, fs.mv(M, m[n][0]), m[n][1]) for n, M in it]
body = moved(d.body_items(d.HOME) + d.parked_items(d.P_BEFORE, d.HOME))
G = dict(fixed=("hip", "horn_hip"), coxa=("coxa", "knee", "horn_knee"), thigh=("link", "foot", "horn_foot"), shin=d.BARE + d.W4)
drawn = [(V, F) for n in d.SGN for _, V, F in moved([(p, d.SGN[n] @ M) for p, M in d.leg_parts(d.STAND[n], "walk")])]
parts = {g: [m[n] for n in ns] for g, ns in G.items()}
legs = [dict(name=n, parts=parts, dep=dict(fixed=0, coxa=1, thigh=2, shin=3), mats=(lambda S: lambda h, k, a: {g: S @ M for g, M in d.leg_M(h, k, a).items()})(S)) for n, S in d.SGN.items()]
mats0 = d.leg_M(d.SPLAY, d.A0, d.PSI0)
ref_z = max(float(fs.mv(mats0[g], m[n][0])[:, 2].max()) for g in ("fixed", "coxa") for n in G[g])
fs.run(slug=d.SLUG, title="Tool carousel: free top space", body=body, drawn=drawn, legs=legs,
       ranges=[(R["hip"][0], d.TH_D, 3.0), (R["knee"][0], R["knee"][1], 4.0), (R["ankle"][0], R["ankle"][1], 7.0)], top_z=d.DZ1, top=[m["deck"]], top_label="lid",
       ref_z=ref_z, ref_label="top of the knee servos (hip stacks), drawn stance", out=os.path.join(HERE, f"{d.SLUG}_freespace.png"),
       notes=[f"Basket: round, {2*(d.BRO-d.WALL):.0f} mm inside (largest square in it {1.414*(d.BRO-d.WALL):.0f} x {1.414*(d.BRO-d.WALL):.0f} mm); rim {d.BZR - ref_z:+.0f} mm against the hip stacks.",
              f"Tool ring round it: {2*d.RF:.0f} mm flange, tools up to 70 mm from the centre; drawn at rest with walking tip, brush and hook parked."])
