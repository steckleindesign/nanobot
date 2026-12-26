"""Joint ranges and step length, solids only (no cables, no servo torque). args: front | rear"""
import sys
from sreach import *; from sreach import _O
WHICH = sys.argv[1]; leg = 0 if WHICH == "front" else 2
SC = R.cm(dict(STAT, tray=tm(cq.importers.importStep(str(_O / "tray.step"))))); hipn = f"horn_hip_{leg}"
P = {}
for n, (f, m) in K.PARTS.items():
    if f == "fixed" or (leg == 0 and n in ("shin", "boot")) or (leg == 2 and n in CLAW): continue
    m = m.copy()
    if n in CLAW: m.apply_transform(np.diag([1, 1, -1, 1.]))
    if n in ("finger", "fpad"): m.apply_transform(openby(24, -1))
    if leg == 2: m.apply_transform(np.diag([1, -1, 1, 1.]))
    P[n] = (f, m)
G = [R.cm({n: m for n, (f, m) in P.items() if f == k}) for k in range(3)]
def pose(h, t, a, g=G, l=leg):
    fr = frames(l, h, t, a)
    for k in range(3):
        for n, (f, m) in P.items():
            if f == k: g[k].set_transform(n, fr[k])
def raw(h, t, a):
    pose(h, t, a); o = set()
    for k in range(3): o |= {tuple(sorted(x)) for x in SC.in_collision_other(G[k], return_names=True)[1]}
    for i, j in ((2, 0), (2, 1), (1, 0)): o |= {tuple(sorted(x)) for x in G[i].in_collision_other(G[j], return_names=True)[1]}
    return o
base = raw(45, -32, 58); print(WHICH, "contacts by design:", base)
hit = lambda *q: raw(*q) - base
def rng(f, q0, lo, hi, st=2):
    out = []
    for s in (-1, 1):
        q = q0; why = "none"
        while lo <= q + s*st <= hi:
            x = f(q + s*st)
            if x: why = sorted(x)[0]; break
            q += s*st
        out.append((q, why))
    return out
print("hip, standing (45 = drawn, 0 = ahead/astern, 90 = sideways):", rng(lambda h: hit(h, -32, 58), 45, -180, 180))
print("hip, leg straight out level:", rng(lambda h: hit(h, 0, 0), 45, -180, 180))
print("knee (thigh above level), leg straight:", rng(lambda t: hit(45, t, 0), 0, -180, 180))
print("knee, shin folded 58 under:", rng(lambda t: hit(45, t, 58), -32, -180, 180))
print("ankle fold (+ down/in, - up/over), thigh level:", rng(lambda a: hit(45, 0, a), 0, -180, 180), " standing thigh:", rng(lambda a: hit(45, -32, a), 58, -180, 180))
if leg == 0:
    r = Rig(1, tm(cq.importers.importStep(str(_O / "tray.step"))))
    print("finger opening standing:", rng(lambda o: r.hits(45, -32, 58, o, False), 24, 0, 160, 3), " leg lifted straight:", rng(lambda o: r.hits(45, 0, 0, o, False), 24, 0, 160, 3))
# foot workspace on the floor, belly height 41.4 and 25; foot tip = 70 along the shin
for belly in (25, 41.4, 55):
    W = {}
    for t in range(-70, 41, 4):
        z = KZ + K.FEM*np.sin(t*D) + belly; 
        if not -70 < z - 0 < 70: continue
        for sh in (-np.degrees(np.arcsin(z/70)), -180 + np.degrees(np.arcsin(z/70))):
            if not -115 <= sh <= -55: continue                                       # shin within 35 deg of plumb on the inner side, 25 outer
            rad = K.XK + K.FEM*np.cos(t*D) + 70*np.cos(sh*D)
            H = rng(lambda h: hit(h, t, t - sh), 45, -100, 130, 5); W[round(rad)] = (H[0][0], H[1][0], t, round(sh))
    if not W: print("belly", belly, "none"); continue
    rr = sorted(W); y0 = 34.3 if belly else 0; best = []
    for y in (20, 30, 34, 40, 50):                                                  # straight step along the body, foot y beyond the hip axis
        xs = [np.sqrt(q*q - y*y)*s for q in range(rr[0], rr[-1]+1) if q >= y for s in (1, -1) if (lambda w, h: w[0] <= h <= w[1])(W[min(rr, key=lambda v: abs(v-q))], np.degrees(np.arctan2(y, s*np.sqrt(q*q-y*y))))]
        if xs: best.append((y, round(min(xs)), round(max(xs))))
    print("belly", belly, "foot radius", rr[0], "-", rr[-1], "step line (y, back, ahead) from hip axis:", best)
