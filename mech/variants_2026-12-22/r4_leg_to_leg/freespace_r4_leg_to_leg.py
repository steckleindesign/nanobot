"""Free top space of r4_leg_to_leg (shared method: ../freespace.py). The basket counts as body; the saddles and parked tools ride on
the rear thighs and move with them, so they count as leg parts."""
import os, sys, json
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, ".."))
import r4_leg_to_leg as d
import freespace as fs
s, _, _, _, _ = d.build()
R = json.load(open(os.path.join(d.TMP, d.PRE + "_analysis.json")))
m = {n: fs.mesh_of(v) for n, v in s.items()}
moved = lambda it: [(n, fs.mv(M, m[n][0]), m[n][1]) for n, M in it]
nb = len(d.CHASSIS)
sc = d.scene(d.STAND, d.WALK)
body, drawn = moved(sc[:nb]), [(V, F) for _, V, F in moved(sc[nb:])]
INSIDE = ("pogo", "lead", "ring", "horn_hip", "horn_knee", "horn_foot", "mag_i", "mag_o")      # enclosed by their neighbours: left out of the sweep, for speed
legs = []
for n, S in d.SGN.items():
    G = dict(fixed=d.FIXED, coxa=d.COXA, thigh=d.thigh_parts(n, d.PARK), shin=d.BARE + d.W4)
    legs.append(dict(name=n, parts={g: [m[k] for k in ks if k.split("@")[0] not in INSIDE] for g, ks in G.items()}, dep=dict(fixed=0, coxa=1, thigh=2, shin=3),
                     mats=(lambda S: lambda h, k, a: {g: S @ M for g, M in d.sk.leg_mats(h, k, a).items()})(S)))
r = R["rng"]["front"]
hip1 = max(R["hip_up"]["30.0"][1], R["rng"]["front"]["hip"][1])
bi = d.slab(d.WALL, 0, 1).val().BoundingBox()
ref = d.KZ + d.W / 2
fs.run(slug=d.SLUG, title="Leg to leg: free top space", body=body, drawn=drawn, legs=legs,
       ranges=[(r["hip"][0], hip1, 3.0), (r["knee"][0], r["knee"][1], 4.0), (r["ankle"][0], r["ankle"][1], 7.0)], top_z=d.DZ1, top=[m["deck"]], top_label="lid",
       ref_z=ref, ref_label="top of the knee servos (hip stacks), drawn stance", out=os.path.join(HERE, f"{d.SLUG}_freespace.png"),
       notes=[f"Basket on the lid: {bi.xlen:.0f} x {bi.ylen:.0f} mm inside, corners cut to pass the hip stacks; rim {d.BZR - ref:+.0f} mm against the knee servos.",
              "No tool rack on the body: spare tools ride on the rear thighs (brush left, hook right) and are counted as leg parts."])
