#!/usr/bin/env python3
"""Rev F board: placement.json + rev_f.net -> unrouted.kicad_pcb (planes, power copper, vias) and route.kicad_pcb / route.dsn for the autorouter.
72 x 56 mm, 6 layers: F parts + power, In1 GND, In2 signals, In3 5 V rails + VIN, In4 GND, B parts + signals. Then: route.py. Run with the system python3 (pcbnew)."""
import json, math, shutil, sys
from pathlib import Path
import pcbnew
from pcbnew import VECTOR2I_MM as V, FromMM, ToMM
import netl, place as pl
H = Path(__file__).resolve().parent; OX = OY = 100.0; W, HT = pl.W, pl.HT
F, I1, SIG, I2, I4, B = pcbnew.F_Cu, pcbnew.In1_Cu, pcbnew.In2_Cu, pcbnew.In3_Cu, pcbnew.In4_Cu, pcbnew.B_Cu; VD, VH, CL = .5, .3, .15; SVD, SVH, SC = .45, .2, .13
PCB = H / "unrouted.kicad_pcb"; P = json.load(open(H / "placement.json")); N = netl.load()
PCB.write_text('(kicad_pcb (version 20241229) (generator "pcbnew") (generator_version "9.0")\n)'); bd = pcbnew.LoadBoard(str(PCB))
ds = bd.GetDesignSettings(); ds.SetCopperLayerCount(6); ds.m_MinResolvedSpokes = 1; ds.SetBoardThickness(FromMM(1.6))
for k, v in dict(m_MinThroughDrill=.2, m_MinClearance=.127, m_TrackMinWidth=.15, m_ViasMinSize=.45, m_ViasMinAnnularWidth=.1, m_HoleToHoleMin=.25, m_HoleClearance=.2, m_CopperEdgeClearance=.3, m_MinSilkTextHeight=.6, m_MinSilkTextThickness=.08, m_SilkClearance=0, m_SolderMaskMinWidth=0).items(): setattr(ds, k, FromMM(v))
nc = ds.m_NetSettings.GetDefaultNetclass(); nc.SetClearance(FromMM(SC)); nc.SetTrackWidth(FromMM(.15)); nc.SetViaDiameter(FromMM(SVD)); nc.SetViaDrill(FromMM(SVH))      # signals finer than power copper
CLASSES = {"Rail": (.5, ("+5V_P",)), "Mid": (.35, ("+3V3", "V3_IN", "SW_3V3", "LIGHT*", "LED?_D", "VBUS_MCU")), "Tool": (.7, ("+5V_T", "+5V_T?"))}
NET = {}
for r in N.values():
    for n in r[2].values():
        if n not in NET: it = pcbnew.NETINFO_ITEM(bd, n); bd.Add(it); NET[n] = it
SH = {netl.short(n): it for n, it in NET.items()}
FP = {}
for ref, (val, fp, pins, (sp, tu)) in N.items():
    lib, name = fp.split(":"); f = pcbnew.FootprintLoad(str(H / "revf.pretty") if lib == "revf" else f"/usr/share/kicad/footprints/{lib}.pretty", name)
    f.SetFPID(pcbnew.LIB_ID(lib, name)); f.SetReference(ref); f.SetValue(val); f.SetPath(pcbnew.KIID_PATH(sp.rstrip("/") + "/" + tu)); u, v, a, s = P[ref]
    for p in f.Pads():
        if p.GetNumber() in pins: p.SetNet(NET[pins[p.GetNumber()]])
    f.SetOrientationDegrees(a); f.SetPosition(V(OX + u, OY + v)); bd.Add(f)
    if s == "B": f.Flip(f.GetPosition(), pcbnew.FLIP_DIRECTION_LEFT_RIGHT)
    FP[ref] = f
def pads(ref, num): return [p for p in FP[ref].Pads() if p.GetNumber() == str(num)]
def at(ref, num): p = pads(ref, num)[0].GetPosition(); return ToMM(p.x) - OX, ToMM(p.y) - OY
def line(pts, layer, w=.1):
    for a, b in zip(pts, pts[1:]): s = pcbnew.PCB_SHAPE(bd); s.SetShape(pcbnew.SHAPE_T_SEGMENT); s.SetStart(V(OX + a[0], OY + a[1])); s.SetEnd(V(OX + b[0], OY + b[1])); s.SetLayer(layer); s.SetWidth(FromMM(w)); bd.Add(s)
R = 2.0                                                                  # rounded outline
line([(R, 0), (W - R, 0)], pcbnew.Edge_Cuts); line([(W, R), (W, HT - R)], pcbnew.Edge_Cuts); line([(W - R, HT), (R, HT)], pcbnew.Edge_Cuts); line([(0, HT - R), (0, R)], pcbnew.Edge_Cuts)
for cx, cy, a in ((R, R, 180), (W - R, R, 270), (W - R, HT - R, 0), (R, HT - R, 90)):
    q = [(cx + R * math.cos(math.radians(a + t)), cy + R * math.sin(math.radians(a + t))) for t in (0, 45, 90)]; s = pcbnew.PCB_SHAPE(bd); s.SetShape(pcbnew.SHAPE_T_ARC); s.SetArcGeometry(*[V(OX + x, OY + y) for x, y in q]); s.SetLayer(pcbnew.Edge_Cuts); s.SetWidth(FromMM(.1)); bd.Add(s)
for i, (u, v) in enumerate(pl.HOLES):
    f = pcbnew.FootprintLoad("/usr/share/kicad/footprints/MountingHole.pretty", "MountingHole_2.7mm_M2.5"); f.SetFPID(pcbnew.LIB_ID("MountingHole", "MountingHole_2.7mm_M2.5")); f.SetReference(f"H{i + 1}"); f.SetPosition(V(OX + u, OY + v)); f.Reference().SetVisible(False); f.SetAttributes(pcbnew.FP_BOARD_ONLY | pcbnew.FP_EXCLUDE_FROM_BOM | pcbnew.FP_EXCLUDE_FROM_POS_FILES); bd.Add(f)
# ---------------------------------------------------------------- copper helpers
OBS = []                                                                 # (x0, y0, x1, y1, net, thru)
for f in FP.values():
    for p in f.Pads():
        b = p.GetBoundingBox(); th = p.GetDrillSize().x > 0; OBS.append((ToMM(b.GetLeft()) - OX, ToMM(b.GetTop()) - OY, ToMM(b.GetRight()) - OX, ToMM(b.GetBottom()) - OY, netl.short(p.GetNetname()) if p.GetNumber() else "?", th))
VIAS, TRK, ZN = [], [], []
def clear(u, v, net, VD=VD):
    r = VD / 2
    if not (.65 <= u <= W - .65 and .65 <= v <= HT - .65) or any(math.hypot(u - a, v - b) < 1.35 + r + .35 for a, b in pl.HOLES): return False
    for a, b, n in VIAS:
        if math.hypot(u - a, v - b) < (VD + .1 if n == net else VD + CL + .02): return False
    for x0, y0, x1, y1, n, th in OBS:
        d = math.hypot(max(x0 - u, 0, u - x1), max(y0 - v, 0, v - y1))
        if d < (r + .08 if n == net else r + CL + .03) or (th and d < r + .3): return False       # never in a pad
    for a, b, w, l, n in TRK:
        if n != net:
            L = math.dist(a, b) or 1e-9; t = max(0, min(1, ((u - a[0]) * (b[0] - a[0]) + (v - a[1]) * (b[1] - a[1])) / L ** 2))
            if math.hypot(u - a[0] - t * (b[0] - a[0]), v - a[1] - t * (b[1] - a[1])) < r + w / 2 + CL + .03: return False
    return True
def via(u, v, net, VD=VD, VH=VH):
    q = pcbnew.PCB_VIA(bd); q.SetPosition(V(OX + u, OY + v)); q.SetDrill(FromMM(VH)); q.SetLayerPair(F, B); q.SetWidth(F, FromMM(VD)); q.SetNet(SH[net]); q.SetLocked(True); bd.Add(q); VIAS.append((u, v, net))
def track(a, b, w, layer, net):
    if math.dist(a, b) < .02: return
    t = pcbnew.PCB_TRACK(bd); t.SetStart(V(OX + a[0], OY + a[1])); t.SetEnd(V(OX + b[0], OY + b[1])); t.SetWidth(FromMM(w)); t.SetLayer(layer); t.SetNet(SH[net]); t.SetLocked(True); bd.Add(t); TRK.append((a, b, w, layer, net))
def farm(net, x0, y0, x1, y1, n, step=.65):
    c = 0; ny = int((y1 - y0) / step + 1e-6) + 1; nx = int((x1 - x0) / step + 1e-6) + 1
    for j in range(ny):
        for i in range(nx):
            u, v = x0 + i * step, y0 + j * step
            if c < n and clear(u, v, net): via(u, v, net); c += 1
    print(f"  vias {net:8s} {c}/{n} at u {x0:.1f}..{x1:.1f} v {y0:.1f}..{y1:.1f}" + ("   <-- FEW" if c < n * .6 else "")); return c
def zone(net, layer, pts, prio, name, conn=pcbnew.ZONE_CONNECTION_FULL, cl=.2):
    z = pcbnew.ZONE(bd); z.SetLayer(layer); z.SetNet(SH[net]); z.SetAssignedPriority(prio); z.SetZoneName(name); z.SetLocalClearance(FromMM(cl)); z.SetMinThickness(FromMM(.2)); z.SetPadConnection(conn); z.SetThermalReliefGap(FromMM(.25)); z.SetThermalReliefSpokeWidth(FromMM(.5)); z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
    z.Outline().NewOutline()
    for x, y in pts: z.Outline().Append(FromMM(OX + x), FromMM(OY + y))
    bd.Add(z); ZN.append((net, layer, pts, name)); return z
def box(x0, y0, x1, y1): return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
def hull(pts):
    pts = sorted(set(pts)); o = []
    for S in (pts, pts[::-1]):
        k = []
        for p in S:
            while len(k) > 1 and (k[-1][0] - k[-2][0]) * (p[1] - k[-2][1]) - (k[-1][1] - k[-2][1]) * (p[0] - k[-2][0]) <= 0: k.pop()
            k.append(p)
        o += k[:-1]
    return o
def pour(net, layer, pins, name, extra=(), m=.3, chain=True, w=1.0):
    q = list(extra); c = []
    for r, n in pins:
        for p in pads(r, n):
            b = p.GetBoundingBox(); x0, y0, x1, y1 = ToMM(b.GetLeft()) - OX - m, ToMM(b.GetTop()) - OY - m, ToMM(b.GetRight()) - OX + m, ToMM(b.GetBottom()) - OY + m; q += [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
        c.append(at(r, n))
    zone(net, layer, hull(q), 6, name)
    if chain:
        for a, b in zip(c, c[1:]): track(a, b, w, layer, net)
def ring(ref, num, net, n, rmax=1.9):                                       # vias round one pad, each on a short wide track
    p = pads(ref, num)[0]; b = p.GetBoundingBox(); x0, y0, x1, y1 = ToMM(b.GetLeft()) - OX, ToMM(b.GetTop()) - OY, ToMM(b.GetRight()) - OX, ToMM(b.GetBottom()) - OY; c = 0; lay = B if P[ref][3] == "B" else F
    cand = sorted((math.hypot(max(x0 - u, 0, u - x1), max(y0 - v, 0, v - y1)), u, v) for u in [x0 - rmax + .1 * i for i in range(int((x1 - x0 + 2 * rmax) / .1) + 1)] for v in [y0 - rmax + .1 * j for j in range(int((y1 - y0 + 2 * rmax) / .1) + 1)])
    for d, u, v in cand:
        if c >= n or d > rmax: break
        if clear(u, v, net):
            q = (min(max(u, x0 + .1), x1 - .1), min(max(v, y0 + .1), y1 - .1)); wd = .4
            if all(n2 == net or max(x2 - max(u, q[0]) - wd / 2, min(u, q[0]) - wd / 2 - X2, y2 - max(v, q[1]) - wd / 2, min(v, q[1]) - wd / 2 - Y2) > CL for x2, y2, X2, Y2, n2, th in OBS if th or True): via(u, v, net); track(q, (u, v), wd, lay, net); c += 1
    return c
# ---------------------------------------------------------------- planes
CI = .45
zone("GND", I1, box(CI, CI, W - CI, HT - CI), 0, "gnd", pcbnew.ZONE_CONNECTION_THT_THERMAL)
zone("GND", I4, box(CI, CI, W - CI, HT - CI), 0, "gnd4", pcbnew.ZONE_CONNECTION_THT_THERMAL)
zone("+5V_SA", I2, [(CI, CI), (W - CI, CI), (W - CI, 18.0), (24.7, 18.0), (24.7, 8.7), (16.3, 8.7), (16.3, 28.4), (CI, 28.4)], 2, "sa")
zone("VIN", I2, [(16.6, 9.0), (24.4, 9.0), (24.4, 43.6), (9.0, 43.6), (9.0, 28.7), (16.6, 28.7)], 2, "vin")
zone("+5V_P", I2, box(24.7, 18.3, W - CI, 28.5), 2, "p5")
zone("+5V_SB", I2, [(24.7, 28.8), (W - CI, 28.8), (W - CI, HT - CI), (CI, HT - CI), (CI, 28.7), (8.7, 28.7), (8.7, 43.9), (24.7, 43.9)], 2, "sb")
for l in (F, B): zone("GND", l, box(CI, CI, W - CI, HT - CI), 0, "gndfill", pcbnew.ZONE_CONNECTION_THERMAL)
# ---------------------------------------------------------------- buck power stages (top)
for k, (u, c, ic, ind, ci, cb, co) in pl.ROWS.items():
    rail = {"A": "+5V_SA", "B": "+5V_SB", "P": "+5V_P"}[k]; can = {"A": "C103", "P": "C104"}.get(k)
    x0 = at(can, 1)[0] - 1.2 if can else at(ci[1], 1)[0] - 1.6
    zone("VIN", F, [(x0, c - 4.6), (u + .55, c - 4.6), (u + .55, c - 2.25), (u - 1.85, c - 2.25), (u - 2.0, c - 1.9), (x0, c - 1.9)], 6, f"vin_{k}")
    if k == "P": zone("VIN", F, box(x0, c - 7.2, x0 + 2.4, c - 4.5), 8, "vin_p2"); track(at(can, 1), (at(can, 1)[0], c - 4.0), 1.5, F, "VIN")
    ch = ([(at(can, 1)[0], c - (4.0 if k == "P" else 3.4))] if can else []) + [at(ci[1], 1), at(ci[0], 1), at(ci[2], 1), (u - .65, c - 2.6)]
    for a, b in zip(ch, ch[1:]): track(a, b, .5, F, "VIN")
    zone(f"SW_{k}", F, [(u - .05, c - 2.02), (u + 2.0, c - 2.02), (u + 2.6, c - 3.9), (u + 2.6, c - 5.0), (u + .9, c - 5.0), (u + .9, c - 6.4), (u + 3.6, c - 6.4), (u + 4.9, c - 4.0), (u + 5.2, c - 3.7), (u + 5.2, c - .1), (u + 2.6, c - .1), (u + 1.75, c - 1.55), (u - .05, c - 1.72)], 7, f"sw_{k}")
    track((u + .85, c - 1.87), at(ind, 1), .24, F, f"SW_{k}"); track(at(cb, 2), (u + 3.2, c - 5.73), .5, F, f"SW_{k}"); track((u + 3.2, c - 5.73), at(ind, 1), .5, F, f"SW_{k}")
    track(at(ic, 7), (u + 1.55, c - 2.9), .25, F, f"BST_{k}"); track((u + 1.55, c - 2.9), at(cb, 1), .3, F, f"BST_{k}")
    o = [(u + 8.6, c - 3.8), (u + 11.3, c - 3.8), (u + 11.3, c - 1.75)]
    zone(rail, F, o + ([(47.6, c - 1.75), (47.6, 7.4), (51.6, 7.4), (51.6, c + 1.75), (u + 17.9, c + 1.75)] if k == "A" else [(u + 17.9, c - 1.75)]) + [(u + 17.9, c + 3.6), (u + 14.6, c + 3.6), (u + 14.6, c + 1.75), (u + 8.6, c + 1.75)], 6, f"out_{k}")
    for a, b in ((at(ind, 2), at(co[0], 1)), (at(co[0], 1), at(co[2], 1)), (at(ind, 2), at(co[1], 1))): track(a, b, 1.0, F, rail)
    farm(rail, u + 14.95, c + .1, u + 17.6, c + 3.3, 14)
    farm("VIN", 17.0 if k != "B" else 9.6, c - 2.5, u - 2.9, c - 1.85, 14 if k != "B" else 10, .6)
    x, y = at(ic, 9); track((x - .9, y), (at(ci[2], 2)[0], at(ci[2], 2)[1]), .4, F, "GND"); farm("GND", u + .25, c - .745, u + .3, c - .7, 1); farm("GND", u - 2.12, c - 1.75, u - 1.95, c - .3, 2, .08)
    for r, n in ((ci[0], 4), (ci[1], 4), (ci[2], 2), (co[0], 3), (co[1], 4), (co[2], 3)): ring(r, 2, "GND", n)
zone("+5V_SB", F, box(47.0, 25.2, 52.2, 30.4), 6, "can_b"); farm("+5V_SB", 47.5, 29.35, 52.0, 30.1, 8)
zone("+5V_P", F, [(56.8, .6), (63.2, .6), (63.2, 28.2), (54.2, 28.2), (54.2, 6.6), (61.3, 6.6), (61.3, 3.0), (56.8, 3.0)], 6, "pi_5v")
track(at("J31", 4), at("J31", 2), 1.0, F, "+5V_P"); track(at("J31", 2), (62.3, 1.86), 1.0, F, "+5V_P"); track((62.3, 1.86), (62.3, 27.0), 1.0, F, "+5V_P"); farm("+5V_P", 57.5, 19.5, 62.6, 25.5, 12, .9)
track(at("C210", 1), (at("C210", 1)[0], 11.9), 1.0, F, "+5V_SA"); track((at("C210", 1)[0], 11.9), at(pl.ROWS["A"][6][2], 1), 1.0, F, "+5V_SA")
# ---------------------------------------------------------------- input chain and leg outputs (bottom, follow the placement)
def flood(net, pts, name, tr=(), w=1.0): zone(net, B, pts, 6, name); [track(a, b, w, B, net) for a, b in tr]
x, y = at("F101", 2); a, b = at("Q101", 1); a3, b3 = at("Q101", 3)
flood("XT_RAW", box(15.6, 39.4, 20.4, 45.2), "xt_raw", [(at("F101", 1), at("J1", 2))], 2.0)
flood("XT_F", [(8.6 + 3.4, 37.2), (15.6, 34.0), (22.2, 34.0), (22.2, 33.3), (24.7, 33.3), (24.7, 36.7), (19.2, 36.7), (15.0, 38.0), (15.0, 40.0), (12.0, 40.0)], "xt_f", [((x, y), (19.0, 34.5)), ((19.0, 34.5), (21.5, 34.5)), ((21.5, 34.5), (24.2, 34.5)), ((x - .7, y), (16.3, 38.0)), ((16.3, 38.0), at("D101", 1))]); track((a, b), (a3, b3), .5, B, "XT_F")
x, y = at("R101", 1); flood("VIN_OR", [(22.9, 28.6), (26.7, 28.6), (30.6, 31.8), (30.6, 38.8), (28.3, 38.8), (25.6, 36.8), (25.6, 31.4), (22.9, 30.9)], "vin_or", [((x, y), (x + 1.2, y)), ((x + 1.2, y), at("Q101", 5)), (at("Q101", 5), (28.9, 36.3))], 1.5); track((28.75, 36.3), (28.75, 39.6), .3, B, "VIN_OR"); track((28.75, 38.2), at("C110", 1), .3, B, "VIN_OR")
flood("VIN", [(16.9, 21.4), (26.7, 21.4), (26.7, 24.9), (22.4, 24.9), (22.4, 26.0), (19.8, 26.0), (19.8, 23.4), (16.9, 23.4)], "vin_in", [(at("R101", 2), (at("R101", 2)[0], 22.1)), ((at("R101", 2)[0], 22.1), (17.2, 22.1)), (at("D102", 1), (at("D102", 1)[0], 22.1))], .8)
# Kelvin connections of the current sensor to the inner edges of the shunt pads
x1, y1 = at("R101", 1); x2, y2 = at("R101", 2); p8, p9, p10 = (at("U104", n) for n in (8, 9, 10))
track(p10, (x1 - 1.2, p10[1]), .2, B, "VIN_OR"); track(p8, p9, .2, B, "VIN"); track(p8, (23.0, p8[1]), .2, B, "VIN"); track((23.0, p8[1]), (23.6, p8[1] - .6), .2, B, "VIN"); track((23.6, p8[1] - .6), (23.6, y2 + .3), .2, B, "VIN")
pour("VBUS_PD", F, [("J2", "A4"), ("J2", "B4")], "vbus_f", extra=[(25.8, 44.3), (31.6, 44.3)], chain=False); farm("VBUS_PD", 26.4, 44.8, 31.2, 45.9, 10)
for a in ("A4", "B4"): x, y = at("J2", a); track((x, y), (x, 46.9), .5, F, "VBUS_PD")
track((at("J2", "A4")[0], 46.9), (at("J2", "B4")[0], 46.9), .6, F, "VBUS_PD")
flood("VBUS_PD", [(26.0, 44.4), (27.4, 44.4), (27.4, 42.1), (28.8, 42.1), (28.8, 44.4), (31.8, 44.4), (31.8, 43.6), (34.6, 43.6), (34.6, 46.4), (26.0, 46.4)], "vbus_b", [((26.6, 45.1), at("D103", 1)), ((28.25, 45.1), (28.25, 43.6))], .8); track((28.25, 43.6), (28.25, 41.6), .3, B, "VBUS_PD")
for n, (u, v, sd) in pl.EF.items():
    rail = "+5V_SB" if n in (3, 4) else "+5V_SA"; out = f"+5V_L{n}" if n < 5 else "+5V_T"; ci_, co_ = ("C304", "C309", "C314", "C319", "C323")[n - 1], ("C305", "C310", "C315", "C320", "C324")[n - 1]
    zone(rail, B, [(u - .1, v - 3.3), (u + 2.7, v - 3.3), (u + 2.7, v - 1.6), (u + .5, v - 1.5), (u + .5, v - 1.0), (u + .0, v - 1.0)], 6, f"in{n}"); track((u + .25, v - 1.0), (u + .25, v - 1.75), .3, B, rail); track((u + .25, v - 1.75), at(ci_, 1), .5, B, rail); track(at(ci_, 1), (u + 1.8, v - 2.4), .8, B, rail)
    print(f"  U30{n}", end=""); farm(rail, u + 1.25, v - 3.0, u + 2.5, v - 1.6, 6, .6); ring(ci_, 2, "GND", 2)
    track((u - .25, v + 1.0), (u - .25, v + 1.8), .3, B, out); track((u - .25, v + 1.8), at(co_, 1), .5, B, out)
    if n < 5:
        px, py = at(f"J1{n}", 2); s = 1 if px > u else -1; zone(out, B, [(u - .45, v + 1.0), (u, v + 1.0), (u + .1, v + 1.45), (max(px, u) + .5, v + 1.45) if s > 0 else (u + .4, v + 1.45), (max(px, u) + .5, py + 1.0) if s > 0 else (u + .4, py + 1.0), (min(px, u) - .5, py + 1.0), (min(px, u) - .5, v + 1.45)] , 6, f"leg{n}"); track(at(co_, 1), (px, at(co_, 1)[1]), 1.0, B, out); track((px, at(co_, 1)[1]), (px, py), 1.0, B, out)
    else: zone(out, B, box(u - .5, v + 1.4, u + 1.3, v + 3.6), 6, "leg5")
    ring(co_, 2, "GND", 3)
for r, n, k in (("D101", 2, 4), ("D102", 2, 4), ("D103", 2, 4), ("C103", 2, 3), ("C104", 2, 3), ("C210", 2, 3), ("C220", 2, 3), ("C230", 2, 2), ("C232", 2, 2), ("C233", 2, 2), ("U204", 2, 1), ("U102", 11, 0), ("Q401", 2, 1), ("Q402", 2, 1)):
    if k: ring(r, n, "GND", k)
# ---------------------------------------------------------------- one via (or a pour) for every small pad on a plane net
REG = {n: pts for n, l, pts, _ in ZN if l == I2}
def inside(x, y, pts):
    c = False
    for (a, b), (d, e) in zip(pts, pts[1:] + pts[:1]):
        if (b > y) != (e > y) and x < (d - a) * (y - b) / (e - b) + a: c = not c
    return c
pcbnew.ZONE_FILLER(bd).Fill(bd.Zones()); STRAY, nd = [], 0
RAILS = ("GND", "+5V_SA", "+5V_SB", "+5V_P", "VIN"); POUR = [(z, netl.short(z.GetNetname())) for z in bd.Zones() if z.GetLayer() in (F, B) and z.GetZoneName() != "gndfill"]
def poured(p, net): return any(n == net and z.GetFilledPolysList(z.GetLayer()).Collide(p.GetPosition(), FromMM(.05)) for z, n in POUR if p.IsOnLayer(z.GetLayer()))
def touched(ref, num, net):
    p = pads(ref, num)[0]; b = p.GetBoundingBox(); x0, y0, x1, y1 = ToMM(b.GetLeft()) - OX, ToMM(b.GetTop()) - OY, ToMM(b.GetRight()) - OX, ToMM(b.GetBottom()) - OY; l = B if P[ref][3] == "B" else F
    return any(n == net and w == l and any(x0 < q[0] < x1 and y0 < q[1] < y1 for q in (a, b_)) for a, b_, _, w, n in TRK)
def drop(ref, p, net, rmax=2.2):
    """via beside the pad with a straight track that keeps clear of everything"""
    b = p.GetBoundingBox(); x0, y0, x1, y1 = ToMM(b.GetLeft()) - OX, ToMM(b.GetTop()) - OY, ToMM(b.GetRight()) - OX, ToMM(b.GetBottom()) - OY; l = B if P[ref][3] == "B" else F; w = min(.3, x1 - x0, y1 - y0); best = None
    near = [o for o in OBR if o[2] > x0 - rmax - 1 and o[0] < x1 + rmax + 1 and o[3] > y0 - rmax - 1 and o[1] < y1 + rmax + 1]; cand = [(x0 - rmax + .1 * i, y0 - rmax + .1 * j) for i in range(int((x1 - x0 + 2 * rmax) / .1) + 1) for j in range(int((y1 - y0 + 2 * rmax) / .1) + 1)]
    cand = sorted((math.hypot(max(x0 - u, 0, u - x1), max(y0 - v, 0, v - y1)), u, v) for u, v in cand)
    for d, u, v in cand:
        if d > rmax or best: break
        if 1:
            if d > rmax or (best and d >= best[0]) or (net != "GND" and not all(inside(u + s, v + t, REG[net]) for s in (-.5, 0, .5) for t in (-.5, 0, .5)) and not any(n_ == net and all(z.GetFilledPolysList(z.GetLayer()).Contains(V(OX + u + s, OY + v + t)) for s in (-.3, 0, .3) for t in (-.3, 0, .3)) for z, n_ in POUR)) or not clear(u, v, net, SVD): continue
            q = (min(max(u, x0 + w / 2), x1 - w / 2), min(max(v, y0 + w / 2), y1 - w / 2)); n = max(2, int(math.dist(q, (u, v)) / .08)); ok = True
            for k in range(n + 1):
                a, c = q[0] + (u - q[0]) * k / n, q[1] + (v - q[1]) * k / n; r = w / 2 + CL + .02
                if any(nn != net and math.hypot(max(X0 - a, 0, a - X1), max(Y0 - c, 0, c - Y1)) < r and (th or (P[rf][3] == P[ref][3])) for X0, Y0, X1, Y1, nn, th, rf in near) or any(nn != net and math.hypot(a - X, c - Y) < r + VD / 2 for X, Y, nn in VIAS): ok = False; break
                for (a0, b0), (a1, b1), ww, ll, nn in TRK:
                    if nn != net and ll == l:
                        L = math.dist((a0, b0), (a1, b1)) or 1e-9; t = max(0, min(1, ((a - a0) * (a1 - a0) + (c - b0) * (b1 - b0)) / L ** 2))
                        if math.hypot(a - a0 - t * (a1 - a0), c - b0 - t * (b1 - b0)) < r + ww / 2: ok = False; break
                if not ok: break
            if ok: best = (d, u, v, q)
    if not best: return False
    via(best[1], best[2], net, SVD, SVH); track(best[3], (best[1], best[2]), w, l, net); return True
OBR = []
for r_, f in FP.items():
    for p in f.Pads(): b = p.GetBoundingBox(); OBR.append((ToMM(b.GetLeft()) - OX, ToMM(b.GetTop()) - OY, ToMM(b.GetRight()) - OX, ToMM(b.GetBottom()) - OY, netl.short(p.GetNetname()) if p.GetNumber() else "?", p.GetDrillSize().x > 0, r_))
todo = [(min(p.GetSizeX(), p.GetSizeY()), r_, p.GetNumber(), p) for r_, f in FP.items() for p in f.Pads() if netl.short(p.GetNetname()) in RAILS and p.GetDrillSize().x == 0]
for _, r_, num, p in sorted(todo, key=lambda q: q[:3]):
    net = netl.short(p.GetNetname())
    if poured(p, net) or touched(r_, num, net): continue
    if "--freerouting" in sys.argv and drop(r_, p, net): nd += 1      # maze.py places these vias itself
    else: STRAY.append((r_, num, net))
print("plane drops", nd, "left for the router:", STRAY)
if __name__ == "__main__":
    # ------------------------------------------------------------ router copy: outer pours replaced by their locked tracks + no-track areas
    pcbnew.SaveBoard(str(PCB), bd); pro = json.load(open(H / "rev_f.kicad_pro")); st = pro.setdefault("net_settings", {})
    base = next((c for c in st.get("classes", []) if c["name"] == "Default"), {"name": "Default"}); st["classes"] = [{**base, "name": "Default", "clearance": SC, "track_width": .15, "via_diameter": SVD, "via_drill": SVH, "priority": 2147483647}] + [{**base, "name": k, "clearance": SC, "track_width": w, "via_diameter": SVD, "via_drill": SVH, "priority": i} for i, (k, (w, _)) in enumerate(CLASSES.items())]
    st["netclass_patterns"] = [{"netclass": k, "pattern": "*" + p if not p.startswith("+") else p} for k, (_, ps) in CLASSES.items() for p in ps]; st["netclass_assignments"] = None; (H / "rev_f.kicad_pro").write_text(json.dumps(pro, indent=2)); [shutil.copy(H / f"rev_f.{e}", H / f"{n}.{e}") for e in ("kicad_pro", "kicad_sch") for n in ("route", "unrouted", "routed")]
    if "--freerouting" not in sys.argv: raise SystemExit(print(len(VIAS), "vias", len(TRK), "tracks"))
    rb = pcbnew.LoadBoard(str(PCB))
    # router copy: plane nets are done (no net, so only obstacles) except the left-over pads, which may connect to the nearest pour of their rail. Pours: solid areas of their net
    left = {(a, b) for a, b, _ in STRAY}; rails = {n for _, _, n in STRAY}; keep = {}
    pcbnew.ZONE_FILLER(rb).Fill(rb.Zones())
    for a, b, n in STRAY:                                               # target for a left-over pad: the nearest via of its rail (reachable on every layer)
        u, v = at(a, b)
        if n != "GND": keep.setdefault(n, set()).add(min((math.dist((u, v), q[:2]), q[:2]) for q in VIAS if q[2] == n)[1])
    print("rail vias kept as targets", keep)
    for f in rb.GetFootprints():
        for p in f.Pads():
            n = netl.short(p.GetNetname())
            if n in RAILS and (f.GetReference(), p.GetNumber()) not in left: p.SetNetCode(0)
    KO = []; NM = {F: "F.Cu", SIG: "In2.Cu", B: "B.Cu"}
    def keepout(pts, layers):
        [KO.append((l, [(round(ToMM(int(x)) * 1000), -round(ToMM(int(y)) * 1000)) for x, y in pts], "keepout")) for l in layers]
    for t in list(rb.GetTracks()):
        n = netl.short(t.GetNetname())
        if n not in RAILS: continue
        if t.GetClass() == "PCB_VIA" and any(math.dist((ToMM(t.GetPosition().x) - OX, ToMM(t.GetPosition().y) - OY), k) < .01 for k in keep.get(n, ())): continue
        if t.GetClass() == "PCB_VIA":
            c, r = t.GetPosition(), t.GetWidth(F) / 2 / math.cos(math.pi / 8); keepout([(c.x + r * math.cos((k + .5) * math.pi / 4), c.y + r * math.sin((k + .5) * math.pi / 4)) for k in range(8)], (F, SIG, B))
        else:
            a, b, w = t.GetStart(), t.GetEnd(), t.GetWidth() / 2; L = math.hypot(b.x - a.x, b.y - a.y) or 1; x, y = (b.x - a.x) / L * w, (b.y - a.y) / L * w; keepout([(a.x - y, a.y + x), (b.x - y, b.y + x), (b.x + y, b.y - x), (a.x + y, a.y - x)], (t.GetLayer(),))
        rb.Remove(t)
    for z in list(rb.Zones()):
        n = netl.short(z.GetNetname()); nm = z.GetZoneName()
        if z.GetLayer() not in (F, B) or nm == "gndfill": rb.Remove(z); continue
        ps = pcbnew.SHAPE_POLY_SET(z.GetFilledPolysList(z.GetLayer())); ps.Simplify(); ps.Fracture(); src = ps
        if n in RAILS:                                                  # finished rail pours: closed to tracks; the wide 5 V output pours may be pierced by signal vias
            for k in range(ps.OutlineCount()): o = ps.Outline(k); KO.append((z.GetLayer(), [(round(ToMM(o.CPoint(c).x) * 1000), -round(ToMM(o.CPoint(c).y) * 1000)) for c in range(o.PointCount())], "wire_keepout" if nm.startswith(("out_", "pi_", "can_")) else "keepout"))
            rb.Remove(z); continue
        z.Outline().RemoveAllContours()
        for k in range(src.OutlineCount()): z.Outline().AddOutline(src.Outline(k))
    (H / "keepouts.json").write_text(json.dumps([(NM[l], p, k) for l, p, k in KO]))
    rb.SetLayerType(I1, pcbnew.LT_POWER); rb.SetLayerType(I2, pcbnew.LT_POWER); rb.SetLayerType(I4, pcbnew.LT_POWER); pcbnew.SaveBoard(str(H / "route.kicad_pcb"), rb); rb = pcbnew.LoadBoard(str(H / "route.kicad_pcb")); print("dsn", pcbnew.ExportSpecctraDSN(rb, str(H / "route.dsn")), len(VIAS), "vias", len(TRK), "tracks")
