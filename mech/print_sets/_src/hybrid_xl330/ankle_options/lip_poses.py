"""Poses the page uses (gait with the hip turned in, pick-up, sweep) against the longer lip. arg: poses.json"""
import sys, json; from rig import *
L = Leg(None); lip = trimesh.creation.box((20, 80, 1.6)); lip.apply_translation((88, 0, 0.8)); LM = R.cm({"lip": lip})
for k, ps in json.load(open(sys.argv[1])).items():
    n = 0; gap = 1e9
    for h, t, a in ps:
        fr = list(frames(0, h, t, a)); fr.append(fr[2] @ L.op(24))
        for nm, (f, m) in L.P.items(): L.g[f].set_transform(nm, T(0, 0, 900) if nm == "brick" else fr[f])
        hit = any(LM.in_collision_other(L.g[i]) for i in range(4)); n += hit
        gap = min(gap, min(LM.min_distance_other(L.g[i]) for i in range(2, 4)))
    print(k, "poses", len(ps), "touching the longer lip:", n, "smallest gap to it %.1f mm" % gap)
