"""Free top space of r4_front_loader (shared method: ../freespace.py). Basket, docks with parked tools, loader and the scoop on the floor count as
body; the surface is the lid. Joint ranges: the design's own check."""
import os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, ".."))
import r4_front_loader as d
import freespace as fs
s, _, info, pts = d.setup()
R = d.analysis(s, info, pts)
names = set(d.TUBS) | {n for g in d.GROUPS.values() for n in g} | {"docks", "blade_p", "blade_edge_p", "brush_p", "bristles_hp", "scoop"}
m = {n: fs.mesh_of(s[n]) for n in names}
body = [(n, *m[n]) for n in d.TUBS + ("docks", "blade_p", "blade_edge_p", "brush_p", "bristles_hp")] + [("scoop", fs.mv(d.M_scoop(0), m["scoop"][0]), m["scoop"][1])]
parts = {g: [m[n] for n in ns] for g, ns in d.GROUPS.items()}
mats = lambda S: (lambda h, k, a: {g: S @ M for g, M in d.sk.leg_mats(h, k, a).items()})
legs = [dict(name=n, parts=parts, dep=dict(fixed=0, coxa=1, thigh=2, shin=3), mats=mats(d.smat(n))) for n in d.SIDE]
drawn = [(fs.mv(L["mats"](*d.DRAWN)[g], V), F) for L in legs for g in parts for V, F in parts[g]]
h0, h1 = R["hip"][0], max(R["hip"][1], R["swing"][3][1]); k0, k1 = R["knee"][:2]; a0, a1 = R["ankle"][:2]
fs.run(slug=d.SLUG, title="Front loader: free top space", body=body, drawn=drawn, legs=legs, ranges=[(h0, h1, 3.0), (k0, k1, 4.0), (a0, a1, 7.0)],
       top_z=float(d.DZ1), top=[m["deck"]], top_label="lid", ref_z=float(info["knee"][2][2]), ref_label="top of the knee servos (hip stacks), drawn stance",
       out=os.path.join(HERE, f"{d.SLUG}_freespace.png"),
       notes=[f"Basket: well 63 x 100 mm inside standing on the lid between the hip stacks, flared to 156 x 116 mm above them (rim {d.RIM - d.FLOOR:.0f} mm above the floor).",
              "The basket covers the usable lid and the scoop sweeps over its front half, so nothing else can be carried on top."])
