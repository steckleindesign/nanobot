#!/usr/bin/env python3
"""Rev E, 2026-12-03: turn the 3.3 V regulator U10 from the fixed AP63203 into the adjustable AP63200/AP63201
(same footprint and pinout) by adding the feedback divider R68 / R69 and the feed-forward capacitor C99 on the
underside next to U10. Reason: AP63203WU-7 was out of stock at JLCPCB and Paul did not want to wait for it.

This PATCHES the routed board instead of going through gen_pcb.py, so the proven routing is untouched:
  - U10 pad 1 moves from net +3V3 to the new net FB_3V3; the old sense track's last leg (pad 1 up to y = 101.7)
    is removed, the rest of that track stays as the +3V3 feed to the divider.
  - R68 (+3V3 - FB), C99 (across R68), R69 (FB - GND) in a row at y = 102.65; one GND via beside R69.
Run once, after gen_pdb.py (new schematic + netlist) and add_roller_holes.py, before gen_fab.py.
gen_pcb.py does NOT know about this change: do not regenerate the board without porting it there first.
"""
import math, re, sys
from pathlib import Path
import pcbnew
HERE = Path(__file__).resolve().parent
PCB = str(HERE / "pdb.kicad_pcb")
FromMM, mm, V = pcbnew.FromMM, pcbnew.ToMM, lambda x, y: pcbnew.VECTOR2I(pcbnew.FromMM(x), pcbnew.FromMM(y))
B = pcbnew.B_Cu
b = pcbnew.LoadBoard(PCB)
if b.FindFootprintByReference("R68"):
    sys.exit("already patched")

# ---- schematic link data for the new parts, from the netlist
net = (HERE / "pdb.net").read_text()
def comp(ref):
    i = net.index('(ref "%s")' % ref); blk = net[i:net.index("(comp ", i + 5) if "(comp " in net[i + 5:] else len(net)]
    val = re.search(r'\(value "([^"]*)"\)', blk).group(1)
    lib, name = re.search(r'\(footprint "([^"]+)"\)', blk).group(1).split(":")
    path = re.search(r'\(sheetpath \(names "[^"]*"\) \(tstamps "([^"]*)"\)\)', blk).group(1) + re.search(r'\n\s*\(tstamps "([^"]+)"\)', blk).group(1)
    return val, lib, name, path

def netinfo(name):
    n = b.FindNet(name)
    if n is None:
        n = pcbnew.NETINFO_ITEM(b, name); b.Add(n)
    return n
V33, GND, FB = b.FindNet("+3V3"), b.FindNet("GND"), netinfo("FB_3V3")
assert V33 and GND

# ---- U10: new value, pad 1 onto FB_3V3
u10 = b.FindFootprintByReference("U10")
val, lib, name, path = comp("U10")
u10.SetValue(val); assert str(u10.GetFPID().GetLibItemName()) == name, (name, u10.GetFPID().GetLibItemName())
p1 = [p for p in u10.Pads() if p.GetNumber() == "1"][0]
assert p1.GetNetname() == "+3V3"
p1.SetNet(FB)
P1 = (mm(p1.GetPosition().x), mm(p1.GetPosition().y))
assert abs(P1[0] - 148.54) < 0.01 and abs(P1[1] - 105.05) < 0.01, P1

# ---- remove the last leg of the old sense track: (148.54, 105.05) - (148.54, 101.70) on B.Cu
gone = 0
for t in list(b.GetTracks()):
    if t.GetClass() == "PCB_TRACK" and t.GetLayer() == B and t.GetNetname() == "+3V3":
        s, e = t.GetStart(), t.GetEnd()
        pts = sorted([(round(mm(s.x), 2), round(mm(s.y), 2)), (round(mm(e.x), 2), round(mm(e.y), 2))])
        if pts == [(148.54, 101.7), (148.54, 105.05)]:
            b.Remove(t); gone += 1
assert gone == 1, gone

# ---- new parts on the underside, standing in a row, upper pads at y = 101.825, lower pads at y = 103.475
YC, X_R68, X_C99, X_R69 = 102.65, 148.54, 150.08, 151.62
def add(ref, x, upper, lower):
    val, lib, name, path = comp(ref)
    fp = pcbnew.FootprintLoad("/usr/share/kicad/footprints/%s.pretty" % lib, name)
    fp.SetReference(ref); fp.SetValue(val); fp.Value().SetVisible(False)
    fp.SetFPID(pcbnew.LIB_ID(lib, name)); fp.SetPath(pcbnew.KIID_PATH(path))
    fp.Reference().SetTextSize(pcbnew.VECTOR2I(FromMM(0.7), FromMM(0.7))); fp.Reference().SetTextThickness(FromMM(0.1))
    fp.Reference().SetVisible(False)                      # no room for three more labels here
    fp.SetOrientationDegrees(90); fp.SetPosition(V(x, YC)); b.Add(fp)
    fp.Flip(V(x, YC), False)
    pads = sorted(fp.Pads(), key=lambda p: p.GetPosition().y)
    pads[0].SetNet(upper); pads[1].SetNet(lower)
    want = {"R68": {"+3V3": "1", "FB_3V3": "2"}, "C99": {"+3V3": "1", "FB_3V3": "2"}, "R69": {"FB_3V3": "1", "GND": "2"}}[ref]
    if any(want[p.GetNetname()] != p.GetNumber() for p in pads):      # pin numbers must match the schematic
        fp.SetOrientationDegrees(fp.GetOrientationDegrees() + 180)
        pads = sorted(fp.Pads(), key=lambda p: p.GetPosition().y)
        pads[0].SetNet(upper); pads[1].SetNet(lower)
        assert all(want[p.GetNetname()] == p.GetNumber() for p in pads), ref
    return [(mm(p.GetPosition().x), mm(p.GetPosition().y)) for p in pads]
r68u, r68l = add("R68", X_R68, V33, FB)
c99u, c99l = add("C99", X_C99, V33, FB)
r69u, r69l = add("R69", X_R69, GND, FB)

def track(a, c, w, netc):
    t = pcbnew.PCB_TRACK(b); t.SetStart(V(*a)); t.SetEnd(V(*c)); t.SetWidth(FromMM(w)); t.SetLayer(B); t.SetNet(netc); b.Add(t)
track((148.54, 101.70), r68u, 0.2, V33)        # old sense track now feeds the divider (still sensed at the inductor)
track(r68u, c99u, 0.2, V33)
track(r68l, c99l, 0.2, FB)
track(c99l, r69l, 0.2, FB)
track(r68l, P1, 0.2, FB)                       # FB node -> U10 pin 1, 1.6 mm
# GND for R69: a via into the ground plane just outboard of its upper pad
VX, VY = r69u[0] + 1.25, r69u[1]
track(r69u, (VX, VY), 0.25, GND)
v = pcbnew.PCB_VIA(b); v.SetPosition(V(VX, VY)); v.SetWidth(pcbnew.F_Cu, FromMM(0.6)) if hasattr(v, "SetWidth") else None
v.SetDrill(FromMM(0.3)); v.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu); v.SetNet(GND); b.Add(v)

pcbnew.ZONE_FILLER(b).Fill(b.Zones())
# the via must land in ground copper on an inner layer
hit = [z.GetLayerName() for z in b.Zones() if z.GetNetname() == "GND" and any(
       z.HitTestFilledArea(L, V(VX, VY)) for L in (pcbnew.In1_Cu, pcbnew.In2_Cu) if z.IsOnLayer(L))]
assert hit, "the GND via is not in a ground plane"
b.Save(PCB)
print("patched: U10 ->", val, "| R68", r68u, r68l, "| C99", c99u, c99l, "| R69", r69u, r69l, "| GND via", (VX, VY), "in", hit)
