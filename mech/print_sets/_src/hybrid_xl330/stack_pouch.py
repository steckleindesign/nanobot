"""Can the bare claw set a held 2x4 brick into the front pouch? Pose search, finger opening, then a path back to a floor pick."""
import heapq, sys
from sreach import *
LID = sys.argv[1] if len(sys.argv) > 1 else "full"
if LID == "none": STAT.pop("monolid5")
r = Rig(1, tm(plain_tray())); inside = []
for h in range(-90, 61, 5):
    for t in range(-80, 61, 4):
        for a in range(-100, 101, 4):
            c = r.brick_c(h, t, a)
            if not (30 < c[0] < 84 and abs(c[1]) < 46 and 3 < c[2] < 28): continue
            fr = frames(0, h, t, a)[2]; v = r.L["brick"][1].vertices @ fr[:3, :3].T + fr[:3, 3]
            if v[:, 2].min() < 1.7 or r.low(h, t, a) < -41.3 or r.hits(h, t, a, r.shut, True): continue
            mx = 0
            for o in range(30, 91, 10):
                if r.hits(h, t, a, o, False): break
                mx = o
            inside.append((round(c[0], 1), round(c[1]), round(v[:, 2].min(), 1), round(r.low(h, t, a), 1), mx, (h, t, a)))
inside.sort(key=lambda q: q[0])
print("lid", LID, "poses", len(inside), "deepest", inside[:4])
good = [q for q in inside if q[0] < 72 and q[2] < 14 and q[4] >= 50]
print("centre x<72, drop <12, opens >=50:", len(good), good[:4], "| usable sitting on the belly:", sum(q[3] >= 0 for q in good))
for name, floor in (("standing", -41.4), ("sitting", 0.0)):
    ok = {}
    def free(q):
        if q not in ok: ok[q] = abs(q[2]) <= 100 and -90 <= q[0] <= 90 and -84 <= q[1] <= 120 and r.low(*q, skip=()) > floor - .1 and not r.hits(*q, r.shut, True)
        return ok[q]
    g = [q[5] for q in good if q[3] >= floor]
    if not g: print(name, "no goal"); continue
    seen = {g[0]}; st = [g[0]]; done = None
    dist = {g[0]: 0}; pq = [(0, g[0])]
    while pq and len(ok) < 9000:
        _, q = heapq.heappop(pq); c = r.brick_c(*q)
        if c[0] > 110 and r.low(*q, skip=()) < floor + 6: done = q; break
        for i in range(3):
            for d in (-4, 4):
                p = tuple(v + d*(k == i) for k, v in enumerate(q))
                if dist[q] + 4 < dist.get(p, 1e9) and free(p): dist[p] = dist[q] + 4; heapq.heappush(pq, (dist[p] + max(0, 110 - r.brick_c(*p)[0]), p))
    print(name, "goal", g[0], "floor pick reached", done, "steps", dist.get(done, 0)//4 if done else None, "nodes", len(ok))
