"""Closest a held brick gets to a spot from which it would fall into the pulled-out drawer. args: option out.json"""
import sys, json; from rig import *
opt = sys.argv[1]; KW = dict(now={}, beside=dict(mirror=True), straddle=dict(dz=-12, dx=-10), bent=dict(dz=-22, dx=-16, bend=45))[opt]
L = Leg(None if opt == "now" else opt, slide=58.0, **KW); G = L.M @ np.array([64.0, 0, 11.8, 1]); c = []
for h in range(-56, 61, 3):
    for t in range(-40, 117, 4):
        for a in range(-20, 181, 4):
            p = (frames(0, h, t, a)[2] @ G)[:3]
            if p[2] < 42 or p[2] > 120: continue
            d = np.hypot(max(82 - p[0], 0, p[0] - 102), max(abs(p[1]) - 33, 0))
            if d < 60: c.append((d, h, t, a))
c.sort(); best = None; n = 0
for d, h, t, a in c:
    n += 1
    if L.brick(h, t, a).bounds[0][2] < 37: continue
    if not L.hits(h, t, a, L.shut, True): best = (d, h, t, a); break
mf = max(a for t in (60, 90, 110) for a in range(40, 181, 2) if not L.hits(45, t, a))
r = dict(opt=opt, miss=round(float(best[0]), 1), pose=best[1:], shut=L.shut, maxfold=mf, tried=n, bend=L.par.get("bend", 0)); print(r); json.dump(r, open(sys.argv[2], "w"))
