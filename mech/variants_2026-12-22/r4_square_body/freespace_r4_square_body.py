"""Free top space of r4_square_body (shared method: ../freespace.py). Basket, docks and parked tools count as body.
Needs the analysis written by `r4_square_body.py check` in the same SHELL_TMP."""
import os, sys, json
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, ".."))
import r4_square_body as d
import freespace as fs
s = d.build()[0]
R = json.load(open(os.path.join(d.TMP, "rsq_analysis.json")))
m = {n: fs.mesh_of(v) for n, v in s.items()}
moved = lambda it: [(n, fs.mv(M, m[n][0]), m[n][1]) for n, M in it]
walk = {k: ("walk", 0) for k in range(4)}
nb, np_ = len(d.CHASSIS), len(d.parked(d.PARK))
sc = d.scene(d.STAND, walk)
body = moved(sc[:nb] + sc[len(sc) - np_:])
drawn = [(V, F) for _, V, F in moved(sc[nb:len(sc) - np_])]
G = dict(d.LEGG, shin=d.BARE + d.TOOLSET["walk"])
parts = {g: [m[n] for n in ns] for g, ns in G.items()}
legs = [dict(name=f"leg {k}", parts=parts, dep=dict(fixed=0, coxa=1, thigh=2, shin=3), mats=(lambda S: lambda h, k_, a: {g: S @ M for g, M in d.leg_M(h, k_, a).items()})(d.ROT[k])) for k in range(4)]
ref_z = d.KZ + d.W / 2
fs.run(slug=d.SLUG, title="Square body: free top space", body=body, drawn=drawn, legs=legs,
       ranges=[(R["hip_up"][0], R["hip_up"][1], 3.0), (R["knee"][0], R["knee"][1], 4.0), (R["ankle"][0], R["ankle"][1], 7.0)], top_z=d.DZ1, top=[m["deck"]], top_label="lid",
       ref_z=ref_z, ref_label="top of the knee servos (hip stacks), drawn stance", out=os.path.join(HERE, f"{d.SLUG}_freespace.png"),
       notes=[f"Basket on the lid: {2*(d.BH-d.WALL):.0f} x {2*(d.BH-d.WALL):.0f} mm inside, a square set at 45 deg to the body with its points cut off; rim {d.BZR - ref_z:+.0f} mm against the hip stacks.",
              "The free rectangle is measured along the body's sides; the free area itself is the 45 deg square the basket fills.",
              "Four docks hang beside the chassis below the lid; nothing but the basket stands on the lid."])
