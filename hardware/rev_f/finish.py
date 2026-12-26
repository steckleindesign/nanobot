#!/usr/bin/env python3
"""routed.kicad_pcb -> rev_f.kicad_pcb: labels, values, ground stitching vias, zone fill. Then: drc.py rev_f.kicad_pcb, gen_fab.py."""
import math, sys, pcbnew
from pcbnew import FromMM, ToMM, VECTOR2I_MM as V
import netl, place as pl
b = pcbnew.LoadBoard("routed.kicad_pcb"); N = netl.load(); O = 100.0; F, B = pcbnew.F_Cu, pcbnew.B_Cu
def tip(t, p): return any(o.m_Uuid.AsString() != t.m_Uuid.AsString() and o.GetNetCode() == t.GetNetCode() and o.IsOnLayer(t.GetLayer()) and o.HitTest(p) for o in list(b.GetTracks()) + list(b.GetPads()))
for t in list(b.GetTracks()):                                                                       # tiny leftovers of the router that end nowhere
    if t.GetClass() != "PCB_VIA" and t.GetLength() < FromMM(.12) and not (tip(t, t.GetStart()) and tip(t, t.GetEnd())): print("removed stub", t.GetNetname()); b.Delete(t)
fine = [p for p in b.GetPads() if 0 < min(p.GetSize().x, p.GetSize().y) <= FromMM(.31) and p.GetDrillSize().x == 0]; seen = set()
for t in list(b.GetTracks()):                                                                       # no wide track at a fine-pitch pin, no hole drilled twice
    if t.GetClass() == "PCB_VIA":
        k = (t.GetPosition().x, t.GetPosition().y, t.GetNetCode())
        if k in seen: b.Delete(t)
        seen.add(k)
    elif t.GetWidth() > FromMM(.3) and t.GetLength() < FromMM(1.5) and any(p.IsOnLayer(t.GetLayer()) and p.GetNetCode() == t.GetNetCode() and (p.HitTest(t.GetStart()) or p.HitTest(t.GetEnd())) for p in fine): t.SetWidth(FromMM(.25))
for f in b.GetFootprints():
    r = f.GetReference(); f.Value().SetVisible(False)
    if r in N: f.SetValue(N[r][0])
    f.Reference().SetVisible(False)
def R(bb): return (ToMM(bb.GetLeft()) - O, ToMM(bb.GetTop()) - O, ToMM(bb.GetRight()) - O, ToMM(bb.GetBottom()) - O)
OB = {F: [], B: []}; BODY = {}                                                                                 # what a label must not touch, per side: part outlines, pads, holes, other marks
for f in b.GetFootprints():
    s = f.GetLayer(); q = [R(g.GetBoundingBox()) for g in f.GraphicalItems() if g.GetLayer() in (pcbnew.F_Fab, pcbnew.B_Fab) and g.GetClass() == "PCB_SHAPE"]
    if q: BODY[f.GetReference()] = (min(a[0] for a in q), min(a[1] for a in q), max(a[2] for a in q), max(a[3] for a in q)); OB[s].append(BODY[f.GetReference()])
    for g in f.GraphicalItems():
        for l, k in ((pcbnew.F_SilkS, F), (pcbnew.B_SilkS, B)):
            if g.GetLayer() == l: OB[k].append(R(g.GetBoundingBox()))
    for p in f.Pads():
        for k in (F, B):
            if p.IsOnLayer(k) or p.GetDrillSize().x: OB[k].append(R(p.GetBoundingBox()))
def label(s, u, v, size=.8, side=F, rots=(0, 90), reach=6, must=True, quiet=False):
    """put text s as close to (u, v) as it fits"""
    t = pcbnew.PCB_TEXT(b); t.SetText(s); t.SetTextSize(V(size, size)); t.SetTextThickness(FromMM(max(.12, size * .15))); t.SetLayer(pcbnew.F_SilkS if side == F else pcbnew.B_SilkS); t.SetMirrored(side == B); best = None
    for r in rots:
        t.SetTextAngleDegrees(r); t.SetPosition(V(O, O)); x0, y0, x1, y1 = R(t.GetBoundingBox()); m = .15
        for i in range(-int(reach / .2), int(reach / .2) + 1):
            for j in range(-int(reach / .2), int(reach / .2) + 1):
                x, y = u + i * .2, v + j * .2; q = (x + x0 - m, y + y0 - m, x + x1 + m, y + y1 + m); d = math.hypot(x - u, y - v) + (.6 if r else 0)
                if d > reach or (best and d >= best[0]) or q[0] < .4 or q[1] < .4 or q[2] > pl.W - .4 or q[3] > pl.HT - .4: continue
                if any(q[0] < e[2] and e[0] < q[2] and q[1] < e[3] and e[1] < q[3] for e in OB[side]): continue
                best = (d, x, y, r, q)
    if not best:
        if must and not quiet: print("NO ROOM for label", s)
        return False
    d, x, y, r, q = best; t.SetTextAngleDegrees(r); t.SetPosition(V(O + x, O + y)); b.Add(t); OB[side].append(q)
    if must: print(f"label {s!r} {d:.1f} mm from target, at {x:.1f},{y:.1f}, size {size}")
    return True
for a, u, v, s in ((21, 1, 0, 1), (22, -1, 0, 1)):                                                     # claw pins: name beside each pin, taken from the netlist
    f = b.FindFootprintByReference(f"J{a}")
    for p in f.Pads():
        n = netl.short(p.GetNetname()); label("-" if n == "GND" else "+" if n.startswith("+5V") else "S", ToMM(p.GetPosition().x) - O + 2.2 * u, ToMM(p.GetPosition().y) - O, 1.0, rots=(0,), reach=1.2)
def mid(ref):
    f = b.FindFootprintByReference(ref); q = [R(p.GetBoundingBox()) for p in f.Pads()] + ([BODY[ref]] if ref in BODY else []); c = (max(0, min(a[0] for a in q)), max(0, min(a[1] for a in q)), min(pl.W, max(a[2] for a in q)), min(pl.HT, max(a[3] for a in q))); return (c[0] + c[2]) / 2, (c[1] + c[3]) / 2, c
for s, ref, side, z in (("LEG 1", "J11", "r", .9), ("LEG 2", "J12", "l", .9), ("LEG 3", "J13", "r", .9), ("LEG 4", "J14", "l", .9), ("CLAW L", "J21", "r", .8), ("CLAW R", "J22", "l", .8), ("NOSE", "J23", "b", .8), ("RESET", "SW501", "b", .7), ("BOOT", "SW502", "b", .7), ("TOF1", "J41", "b", .7), ("TOF2", "J42", "b", .7),
                        ("LIGHT1", "J24", "l", .7), ("LIGHT2", "J25", "l", .7), ("USB-C POWER", "J2", "t", .8), ("USB MCU", "J3", "t", .8), ("9-20 V", "J1", "r", .9), ("LEGS OFF/ON", "SW201", "t", .7)):
    x, y, c = mid(ref); h = z * .8; ok = False
    for zz in (z, .7, .6):
        for sd in [side] + [q for q in "btlr" if q != side]:
            u, v = {"r": (c[2] + h, y), "l": (c[0] - h, y), "t": (x, c[1] - h), "b": (x, c[3] + h)}[sd]
            if label(s, u, v, zz, rots=(90,) if sd in "lr" else (0,), reach=1.6, quiet=True): ok = True; break
        if ok: break
    if not ok: print("NO ROOM for label", s)
label("CAMERA END OF PI", 9, 27, .8, rots=(0, 90), reach=12); label("PIN 1", 62.5, 6.4, .7, rots=(0,), reach=2.5); label("NANOBOT rev F", 50, 44.4, 1.0, reach=12, rots=(0,)); label("rev F 2026-12-24", 36, 53, .8, B, rots=(0,), reach=25)
for f in sorted(b.GetFootprints(), key=lambda f: f.GetReference()):                                   # chip names where there is room, for fault finding
    if f.GetReference()[0] in "UQ": x, y, c = mid(f.GetReference()); label(f.GetReference(), x, c[1] - .7, .7, f.GetLayer(), reach=3.5, must=False)
# 3.3 V: fill the unused part of the signal layer, so every 3.3 V via is tied into one wide mesh instead of long thin tracks
z = pcbnew.ZONE(b); z.SetLayer(pcbnew.In2_Cu); z.SetNet(b.FindNet(next(n for n in (p.GetNetname() for p in b.GetPads()) if netl.short(n) == "+3V3"))); z.SetAssignedPriority(0); z.SetZoneName("v33fill"); z.SetLocalClearance(FromMM(.2)); z.SetMinThickness(FromMM(.25))
z.SetPadConnection(pcbnew.ZONE_CONNECTION_FULL); z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS); z.Outline().NewOutline(); [z.Outline().Append(FromMM(O + x), FromMM(O + y)) for x, y in ((.45, .45), (pl.W - .45, .45), (pl.W - .45, pl.HT - .45), (.45, pl.HT - .45))]; b.Add(z)
# ground stitching: a coarse grid of vias where every layer has room
items = [(t, t.GetNetname()) for t in b.GetTracks()]; pads = [(p, p.GetNetname()) for p in b.GetPads()]; gnd = next(n for n in (p.GetNet() for p in b.GetPads()) if n.GetNetname() == "GND"); add = []
zs = [z for z in b.Zones() if z.GetLayer() in (F, B) and z.GetNetname() != "GND"]; pcbnew.ZONE_FILLER(b).Fill(b.Zones()); LY = (F, pcbnew.In2_Cu, B)
npth = [(ToMM(p.GetPosition().x) - O, ToMM(p.GetPosition().y) - O, max(ToMM(p.GetDrillSize().x), ToMM(p.GetDrillSize().y)) / 2) for p in b.GetPads() if p.GetDrillSize().x > 0]
def free(u, v):
    c = V(O + u, O + v); r = FromMM(.225 + .2); probe = pcbnew.SHAPE_CIRCLE(c, r)
    if not (1 < u < pl.W - 1 and 1 < v < pl.HT - 1) or any(math.hypot(u - x, v - y) < 3.2 for x, y in pl.HOLES): return False
    if any(math.dist((u, v), a) < 1.2 for a in add): return False
    if 9 < u < 27 and v < 9: return False                                                            # keep the rail plane wide on its way to LEG 1
    if any(math.hypot(u - x, v - y) < r2 + .1 + .27 for x, y, r2 in npth): return False
    for it, n in items + pads:
        bb = it.GetBoundingBox(); 
        if bb.GetLeft() - r > c.x or bb.GetRight() + r < c.x or bb.GetTop() - r > c.y or bb.GetBottom() + r < c.y: continue
        for l in LY:
            if it.IsOnLayer(l) and it.GetEffectiveShape(l).Collide(probe): return False
    return not any(z.GetFilledPolysList(z.GetLayer()).Collide(c, r) for z in zs)
for i in range(0, 36):
    for j in range(0, 28):
        u, v = 1.2 + 2 * i, 1.2 + 2 * j
        for du, dv in ((0, 0), (.4, 0), (-.4, 0), (0, .4), (0, -.4)):
            if free(u + du, v + dv):
                q = pcbnew.PCB_VIA(b); q.SetPosition(V(O + u + du, O + v + dv)); q.SetDrill(FromMM(.2)); q.SetLayerPair(F, B); q.SetWidth(F, FromMM(.45)); q.SetNet(gnd); b.Add(q); add.append((u + du, v + dv)); break
pcbnew.ZONE_FILLER(b).Fill(b.Zones()); b.GetTitleBlock().SetTitle("Nanobot rev F main board"); b.GetTitleBlock().SetDate("2026-12-24"); pcbnew.SaveBoard("rev_f.kicad_pcb", b); print("stitching vias", len(add))
