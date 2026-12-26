"""Final check of the hybrid: carry path floor -> tray with the paddle fitted, and the changed drawer. Prints results."""
import heapq, build
from reach import *
import paddle as PD
def tm(s): v, f = s.val().tessellate(.2); return trimesh.Trimesh([p.toTuple() for p in v], f)
STAT["drawer2"] = tm(build.drawer())
r = Rig(1, tm(TR.tray(build.FLARE))); pm = tm(PD.paddle()); r.L["cap"] = (2, pm); r.g[2].remove_object("cap"); r.g[2].add_object("cap", pm)
GOAL = (40, 92, -32); ok = {}
def free(q):
    if q not in ok:
        fr = frames(0, *q); low = min((m.vertices @ fr[f][2, :3] + fr[f][2, 3]).min() for n, (f, m) in r.L.items())
        ok[q] = 0 <= q[0] <= 88 and -20 <= q[1] <= 100 and abs(q[2]) <= 102 and low > -41.4 + (0 if q[1] > 14 else .3) and not r.hits(*q, r.shut, True)
    return ok[q]
s0 = next(q for q in ((40, t, t + 90 - d) for t in (16, 20, 24, 28) for d in (2, 6, 10, 14, 18)) if free(q))
dist, prev, pq, q = {s0: 0}, {}, [(0, s0)], s0; H = lambda q: sum(abs(a - b) for a, b in zip(q, GOAL)); found = False
while pq:
    _, q = heapq.heappop(pq)
    if H(q) < 6: found = True; break
    for i in range(3):
        for d in (-4, 4):
            p = tuple(v + d * (k == i) for k, v in enumerate(q))
            if dist[q] + 4 < dist.get(p, 1e9) and free(p): dist[p] = dist[q] + 4; prev[p] = q; heapq.heappush(pq, (dist[p] + H(p), p))
path = [q]
while q in prev: q = prev[q]; path.append(q)
print("start", s0, "found", found, "steps", len(path), "nodes", len(ok), path[::-1][::6], "brick at", r.brick_c(*path[0]).round(0))
print("goal clashes", r.hits(*GOAL, r.shut, True), "opening clear to", max(o for o in range(30, 96, 5) if not any(r.hits(*GOAL, k, False) for k in range(30, o + 1, 5))))
print("standing hip range clear", [h for h in range(-90, 111, 5) if not r.hits(h, 13.8, 103.8, 30, False)][::1])
