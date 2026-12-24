"""Free top space of r4_belly_magazine through the full joint ranges (shared method: ../freespace.py). Basket, magazine and parked tools count as body."""
import os, sys, json
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, ".."))
import r4_belly_magazine as d
import freespace as fs
R = json.load(open(os.path.join(d.TMP, "rbm_analysis.json")))              # written by the design's own check: run that first
s, files, info, pts = d.build()
m = {n: fs.mesh_of(v) for n, v in s.items()}
body = [(n, fs.mv(M, m[n][0]), m[n][1]) for n, M in d.body_mats(heap=False)]
stand = {n: (d.SPLAY, d.A0, d.PSI0) for n in d.NAMES}
drawn = [(fs.mv(M, m[n][0]), m[n][1]) for nm in d.NAMES for _, n, M in d.leg_groups(nm, stand[nm], "walk")]
parts = {g: [m[n] for n in ns] for g, ns in dict(d.GROUPS, shin=d.GROUPS["shin"] + d.TOOLS["walk"]).items()}
legs = []
for name, sx, sy in d.LEGS:
    S = np.diag([sx, sy, 1.0, 1.0])
    legs.append(dict(name=name, parts=parts, dep=dict(fixed=0, coxa=1, thigh=2, shin=3), mats=(lambda S: lambda h, k, a: {g: S @ M for g, M in d.sk.leg_mats(h, k, a).items()})(S)))
r = lambda k: (float(np.ceil(R[k][0])), float(R[k][1]))
fs.run(slug=d.SLUG, title="Belly magazine: free top space, basket on the lid", body=body, drawn=drawn, legs=legs, ranges=[(*r("hip"), 3.0), (*r("knee"), 4.0), (*r("ankle"), 7.0)],
       joint_names=("hip", "knee", "ankle"), top_z=d.DZ1, top=[m["deck"]], top_label="lid", ref_z=d.KZ + d.W / 2, ref_label="top of the knee servos (hip stacks), drawn stance",
       out=os.path.join(HERE, f"{d.SLUG}_freespace.png"),
       notes=[f"Basket {2 * d.BX:.0f} x {2 * d.BY:.0f} mm outside ({d.BIN[0]:.0f} x {d.BIN[1]:.0f} inside): x {-d.BX:+.0f}..{d.BX:+.0f}, y {-d.BY:+.0f}..{d.BY:+.0f}; it overhangs the lid ({2 * d.YW:.0f} wide) by {d.BY - d.YW:.0f} mm on each side, over the magazine.",
              f"Basket rim {d.BZ1 - d.DZ1:.0f} mm above the lid = {d.BZ1 - d.KZ - d.W / 2:.1f} mm above the knee servos. All tools hang below lid level, so none of the lid is used by them."])
