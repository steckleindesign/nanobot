"""Saves the rev F robot (website model, CAD-true) in a few poses as plain meshes, so the bed pictures need no CAD.
Run from print_sets/_src/hybrid_xl330:  python <this file> <out.pkl>"""
import sys, pickle; sys.path.insert(0, ".")
from site_model import *
BY = {p["label"]: p for p in POSES}
P = dict(stand=BY["Standing"], crouch=BY["Crouched"], reach=BY["Reach forward"], tall=BY["Tall"], step=BY["Diagonal step"])
out = {}
for k, p in P.items():
    out[k] = [(n, np.asarray(world(m, M).vertices, "f4"), np.asarray(m.faces, "i4"), c[0]) for key, n, m, c, M in assembly(p)]
    print(k, len(out[k]), "meshes", flush=True)
pickle.dump(out, open(sys.argv[1], "wb"))
