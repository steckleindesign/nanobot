#!/usr/bin/env python3
"""Route the signals of unrouted.kicad_pcb with maze.cpp (F, In2, B) -> routed.kicad_pcb. python3 maze.py [seconds]"""
import json, math, shutil, subprocess, sys, collections, pcbnew
from pcbnew import FromMM, ToMM
import netl, os
D = os.environ.get("MZ", ".")                                                                   # MZ = folder for state and result, SEED = net order: several runs side by side
if "--fresh" in sys.argv: [os.path.exists(f) and os.remove(f) for f in (D + "/maze_state.txt", D + "/maze_hist.bin")]
LIM = sys.argv[1] if len(sys.argv) > 1 else "50"; G = .05; OX = OY = 100.0; W, HT = 72.0, 56.0; NX, NY = int(W / G) + 1, int(HT / G) + 1
b = pcbnew.LoadBoard("unrouted.kicad_pcb"); LY = [pcbnew.F_Cu, pcbnew.In2_Cu, pcbnew.B_Cu]; VR = .225
CL = [(.15, .13, .225, .2), (.35, .13, .225, .2), (.5, .13, .3, .3), (.7, .15, .35, .4)]      # track width, clearance, via radius, via drill: wider supply tracks get larger vias
def cls(n): s = netl.short(n); return 3 if s.startswith("+5V_T") else 2 if s == "+5V_P" else 1 if s in ("+3V3", "V3_IN", "SW_3V3", "VBUS_MCU", "LED1_D", "LED2_D", "LIGHT1_5V", "LIGHT2_5V", "XT_F") else 0
nets = sorted({p.GetNetname() for p in b.GetPads() if p.GetNetname()}); NID = {n: i for i, n in enumerate(nets)}; RAIL = {"GND", "+5V_SA", "+5V_SB", "+5V_P", "VIN"}
mm = lambda p: (ToMM(p.x) - OX, ToMM(p.y) - OY); O, items = [], []                          # O: (kind, mask, net, r, cl, pts); items: (net, [layer indexes], pts polygon, r, ref.pad)
def poly(ps): return [[mm(ps.Outline(k).CPoint(i)) for i in range(ps.Outline(k).PointCount())] for k in range(ps.OutlineCount())]
for f in b.GetFootprints():
    for p in f.Pads():
        n = NID.get(p.GetNetname(), -1); th = p.GetDrillSize().x > 0; name = f"{f.GetReference()}.{p.GetNumber()}"
        if p.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH: O.append((1, 7, -1, ToMM(p.GetDrillSize().x) / 2, .25, [mm(p.GetPosition())])); continue
        for l, L in enumerate(LY):
            if not p.IsOnLayer(L): continue
            ps = pcbnew.SHAPE_POLY_SET(); p.TransformShapeToPolygon(ps, L, 0, FromMM(.005), pcbnew.ERROR_INSIDE)
            for q in poly(ps):
                O.append((0, 1 << l, n, 0, .13, q)); items.append((n, [0, 1, 2] if th else [l], q, 0, name))
                if not th: O.append((0, 0, -1, -.08, .13, q))                                     # no signal via in any SMD pad
        if th: d = p.GetDrillSize(); O.append((1, 0, -1, max(ToMM(d.x), ToMM(d.y)) / 2, .13, [mm(p.GetPosition())]))
for u, v in ((3.5, 3.5), (68.5, 3.5), (3.5, 52.5), (68.5, 52.5), (7, 26.13), (65, 26.13)): O.append((1, 5, -1, 2.55, .1, [(u, v)]))      # screw heads and nuts
for q in ([(0, -1), (W, -1), (W, .3), (0, .3)], [(0, HT - .3), (W, HT - .3), (W, HT + 1), (0, HT + 1)], [(-1, 0), (.3, 0), (.3, HT), (-1, HT)], [(W - .3, 0), (W + 1, 0), (W + 1, HT), (W - .3, HT)]): O.append((0, 7, -1, .05, .13, q))
for t in b.GetTracks():
    n = NID[t.GetNetname()]
    if t.GetClass() == "PCB_VIA": c = mm(t.GetPosition()); r = ToMM(t.GetWidth(pcbnew.F_Cu)) / 2; O.append((1, 7, n, r, .13, [c])); items.append((n, [0, 1, 2], [c], r, "via")); O.append((1, 0, n if 0 else -1, ToMM(t.GetDrill()) / 2 - .13 + .13, .13, [c]))
    else: l = LY.index(t.GetLayer()); q = [mm(t.GetStart()), mm(t.GetEnd())]; w = ToMM(t.GetWidth()) / 2; O.append((1, 1 << l, n, w, .13, q)); items.append((n, [l], q, w, "trk"))
for z in b.Zones():
    if z.GetLayer() not in LY or z.GetZoneName() == "gndfill": continue
    n, l = NID[z.GetNetname()], LY.index(z.GetLayer()); wide = z.GetZoneName().startswith(("out_", "pi_", "can_"))
    ps = pcbnew.SHAPE_POLY_SET(z.GetFilledPolysList(z.GetLayer())); ps.Fracture()
    for q in poly(ps): O.append((0, (1 << l) | (16 if wide else 0), n, 0, .2, q)); items.append((n, [l], q, 0, "pour"))
# ---- clusters of copper that is already connected
def inpoly(x, y, P):
    c = False
    for (a, d), (e, f) in zip(P, P[1:] + P[:1]):
        if (d > y) != (f > y) and x < (e - a) * (y - d) / (f - d) + a: c = not c
    return c
def pd(x, y, q, closed):
    m = 1e9; n = len(q)
    for i in range(n if closed else max(1, n - 1)):
        a, c = q[i], q[(i + 1) % n]; dx, dy = c[0] - a[0], c[1] - a[1]; L = dx * dx + dy * dy; t = max(0, min(1, ((x - a[0]) * dx + (y - a[1]) * dy) / L)) if L else 0; m = min(m, math.hypot(x - a[0] - t * dx, y - a[1] - t * dy))
    return m
def cells(it):                                                                                     # grid cells well inside an item
    n, ls, q, r, nm = it; x0, x1 = min(a for a, _ in q) - r, max(a for a, _ in q) + r; y0, y1 = min(c for _, c in q) - r, max(c for _, c in q) + r; o = []; pol = len(q) > 2; s = 1 if (x1 - x0) * (y1 - y0) < 12 else 4
    for y in range(math.ceil(y0 / G), math.floor(y1 / G) + 1, s):
        for x in range(math.ceil(x0 / G), math.floor(x1 / G) + 1, s):
            px, py = x * G, y * G
            if (inpoly(px, py, q) and pd(px, py, q, True) > .03) if pol else pd(px, py, q, False) < r - .03: o.append((x, y))
    return o
RID = {s: i for i, s in enumerate(sorted(RAIL))}; REG = {s: [] for s in RAIL}
for z in b.Zones():                                                                                # where a via reaches the rail: its inner plane region or its wide outer pour
    s = netl.short(z.GetNetname())
    if s in RAIL and (z.GetLayer() == pcbnew.In3_Cu or (s == "GND" and z.GetLayer() == pcbnew.In1_Cu)): REG[s] += [[mm(z.Outline().Outline(0).CPoint(i)) for i in range(z.Outline().Outline(0).PointCount())]]
    elif s in RAIL and z.GetZoneName().startswith(("out_", "pi_", "can_")): REG[s] += poly(z.GetFilledPolysList(z.GetLayer()))
by = collections.defaultdict(list); [by[it[0]].append(it) for it in items if it[0] >= 0]; T = []
for n, its in by.items():
    s = netl.short(nets[n]); cs = [cells(i) for i in its]; par = list(range(len(its)))
    def fi(a):
        while par[a] != a: a = par[a]
        return a
    where = {}
    for i, (it, c) in enumerate(zip(its, cs)):
        for l in it[1]:
            for xy in c:
                k = (l, *xy)
                if k in where: par[fi(i)] = fi(where[k])
                else: where[k] = i
    if s in RAIL:                                                                                   # everything with a via or through pin hangs on the plane
        base = next(i for i, it in enumerate(its) if len(it[1]) == 3)
        for i, it in enumerate(its):
            if len(it[1]) == 3: par[fi(i)] = fi(base)
    g = collections.defaultdict(list); [g[fi(i)].append(i) for i in range(len(its))]
    if len(g) < 2: continue
    def term(ix): return sorted({(l * NY + y) * NX + x for i in ix for l in its[i][1] for x, y in cs[i]})
    size = lambda ix: max(min(max(a for a, _ in its[i][2]) - min(a for a, _ in its[i][2]), max(a for _, a in its[i][2]) - min(a for _, a in its[i][2])) for i in ix)
    grp = sorted(g.values(), key=lambda ix: -(1e6 * any(len(its[i][1]) == 3 or its[i][4] == "pour" for i in ix) + len(ix) + 100 * size(ix))); c = cls(nets[n])
    if s in RAIL:                                                                                   # each left-over pad on its own to the rail
        for ix in grp[1:]: T.append((2 if s == "+5V_P" and size(ix) >= .8 else 1 if s == "GND" and size(ix) >= .5 else 0, n, [term(ix)], RID[s]))
    else:
        small = [ix for ix in grp[1:] if c >= 2 and size(ix) < .58]; big = [ix for ix in grp if ix not in small]
        if len(big) > 1: T.append((c, n, [term(ix) for ix in big]))
        for ix in small: T.append((0, n, [term(grp[0]), term(ix)]))
out = [f"{NX} {NY} {G} {len(CL)} {VR}"] + [f"{w} {c} {vr}" for w, c, vr, _ in CL] + [str(len(O))] + [f"{k} {m} {n} {r:.4f} {c} {len(q)} " + " ".join(f"{x:.4f} {y:.4f}" for x, y in q) for k, m, n, r, c, q in O] + [str(len(RID))] + [f"{len(REG[s])} " + " ".join(f"{len(p)} " + " ".join(f"{x:.4f} {y:.4f}" for x, y in p) for p in REG[s]) for s in sorted(RID, key=RID.get)] + [str(len(T))]
T = [t if len(t) == 4 else (*t, -1) for t in T]
for c, n, t, pl in T: out.append(f"{c} {n} {pl} {len(t)} " + " ".join(f"{len(q)} " + " ".join(map(str, q)) for q in t))
print("connections", sum(max(1, len(t) - 1) for _, _, t, _ in T), "in", len(T), "trees; empty terminals", [nets[n] for _, n, t, _ in T if any(not q for q in t)])
sig = [[c, CL[c][2], nets[n], pl, [[q[0], q[-1], len(q)] for q in t]] for c, n, t, pl in T]
if os.path.exists(D + "/maze_state.txt") and os.path.exists(D + "/maze_sig.json"):                            # keep the paths of unchanged connections only
    old = json.load(open(D + "/maze_sig.json")); st = [l.split(" ") for l in open(D + "/maze_state.txt").read().strip().split("\n")]; byk = {json.dumps(o): l for o, l in zip(old, st)}
    new = [byk.get(json.dumps(q)) for q in sig]; print("kept paths", sum(x is not None for x in new), "of", len(sig)); open(D + "/maze_state.txt", "w").write("\n".join(" ".join([str(i), *x[1:]]) if x else f"{i} 1 0" for i, x in enumerate(new)) + "\n")
json.dump(sig, open(D + "/maze_sig.json", "w"))
r = subprocess.run(["./maze", "80", LIM], input="\n".join(out), capture_output=True, text=True); L = r.stderr.strip().split("\n")
for l in [l for l in L if l.startswith("FAIL")]:
    v = list(map(int, l.split()[1:])); print("blocked", nets[T[v[0]][1]], [(round(q[0] % (NX * NY) % NX * G, 1), round(q[0] % (NX * NY) // NX * G, 1), q[0] // (NX * NY)) for q in (T[v[0]][2][k] for k in (v[1:] or [0]))], "from", (lambda q: (round(q % (NX * NY) % NX * G, 1), round(q % (NX * NY) // NX * G, 1)))(T[v[0]][2][0][0]))
for l in [l for l in L if l.startswith("CLASH")]: v = l.split(); print("clash", netl.short(nets[T[int(v[1])][1]]), "layer", LY[int(v[2])] and ("F", "In2", "B")[int(v[2])], v[3], v[4])
L = [l for l in L if not l.startswith(("FAIL", "CLASH"))]; print("\n".join(L[:3] + ["..."] + L[-4:]))
open(D + "/maze_state.txt", "w").write(r.stdout)
fails = []
for line in r.stdout.strip().split("\n"):
    v = list(map(int, line.split())); c, n, t, _ = T[v[0]]; net = b.FindNet(nets[n]); a = v[3:]; i = 0
    if v[1]: fails.append(nets[n])
    while i < len(a):
        m = -a[i]; p = [(q // (NX * NY), q % NX, (q // NX) % NY) for q in a[i + 1:i + 1 + m]]; i += m + 1; k = 0
        while k < len(p) - 1:
            (l, x, y), (l2, x2, y2) = p[k], p[k + 1]
            if l != l2:
                if k + 2 < len(p) and p[k + 2][0] != l2: k += 1; continue
                q = pcbnew.PCB_VIA(b); q.SetPosition(pcbnew.VECTOR2I_MM(OX + x * G, OY + y * G)); q.SetDrill(FromMM(CL[c][3])); q.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu); q.SetWidth(pcbnew.F_Cu, FromMM(2 * CL[c][2])); q.SetNet(net); b.Add(q); k += 1; continue
            d = (x2 - x, y2 - y); e = k + 1
            while e + 1 < len(p) and p[e + 1][0] == l and (p[e + 1][1] - p[e][1], p[e + 1][2] - p[e][2]) == d: e += 1
            q = pcbnew.PCB_TRACK(b); q.SetStart(pcbnew.VECTOR2I_MM(OX + x * G, OY + y * G)); q.SetEnd(pcbnew.VECTOR2I_MM(OX + p[e][1] * G, OY + p[e][2] * G)); q.SetWidth(FromMM(CL[c][0])); q.SetLayer(LY[l]); q.SetNet(net); b.Add(q); k = e
print("no path:", fails); pcbnew.SaveBoard(D + "/routed.kicad_pcb", b)
for e in ("kicad_pro", "kicad_sch"): shutil.copy("rev_f." + e, D + "/routed." + e)
