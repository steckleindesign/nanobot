"""Stacked-knee leg (base_xl330 with the boards_on_edge fixes) on the hybrid body: meshes, frames, collision rig.
Angles as in kin.py: hip 0 = straight ahead, thigh + = up, ankle = fold (shin angle = thigh - ankle, plumb = -90)."""
import os, sys, pathlib, pickle, numpy as np, trimesh
HERE = pathlib.Path(__file__).resolve().parent
XK, FEM, TIB, KZ0 = 7.5, 46.0, 70.0, None
CACHE = pathlib.Path(os.environ.get("SHELL_TMP", "/tmp")) / "stack_leg.pkl"
def _build():
    sys.path[:0] = [str(HERE.parent / "boards_on_edge_xl330"), str(HERE.parent / "base_xl330")]
    import base_xl330 as b, fixes
    s = dict(hip=b.servo_hip(), horn_hip=b.horn_hip(), knee=b.servo_knee(), horn_knee=b.discs_y(b.XK, b.KZ), foot=b.servo_foot(), horn_foot=b.discs_y(b.FEM, 0),
             micro=b.micro(), cap=b.cap(), boot=b.boot()); fixes.apply(s, False)
    fr = dict(hip="fixed", horn_hip="fixed", coxa=0, knee=0, horn_knee=0, link=1, foot=1, horn_foot=1)
    out = {}
    for n, sol in s.items():
        v, f = sol.val().tessellate(0.15, 0.3); v = np.array([p.toTuple() for p in v])
        k = fr.get(n, 2)
        if k == 2: v = np.c_[-v[:, 2], v[:, 1], v[:, 0]]                 # shin parts -> x along the shin, z = its outer side
        if k == 0: v = v - 0
        t = trimesh.Trimesh(v, f, process=True); out[n] = (k, t)
    pickle.dump((b.KZ, b.HC, b.ZB0, out), open(CACHE, "wb"))
if not CACHE.exists(): _build()
KZ0, HC, ZB0, PARTS = pickle.load(open(CACHE, "rb"))
