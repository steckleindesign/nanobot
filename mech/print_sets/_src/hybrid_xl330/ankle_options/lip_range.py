"""Does a drawer lip 20 mm longer take away any leg pose? Front-left leg, every joint, 4 deg grid. args: hip0 hip1"""
import sys; from rig import *
L = Leg(None); lip = trimesh.creation.box((20, 80, 1.6)); lip.apply_translation((88, 0, 0.8)); LM = R.cm({"lip": lip}); n = lost = 0; ex = []
for h in range(int(sys.argv[1]), int(sys.argv[2]), 4):
    for t in range(-40, 117, 4):
        for a in range(-100, 101, 4):
            fr = list(frames(0, h, t, a)); fr.append(fr[2] @ L.op(24))
            for nm, (f, m) in L.P.items(): L.g[f].set_transform(nm, T(0, 0, 900) if nm == "brick" else fr[f])
            n += 1
            if not any(LM.in_collision_other(L.g[k]) for k in range(4)): continue
            if not L.hits(h, t, a): lost += 1; ex.append((h, t, a, round(L.low(h, t, a), 1)))
print("poses", n, "allowed today but blocked by the longer lip:", lost, ex[:6], ex[-3:])
