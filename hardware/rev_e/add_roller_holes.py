#!/usr/bin/env python3
"""Add the two trash-roller bracket holes to the routed rev E board (Paul, 2026-12-02).

Run AFTER gen_pcb.py and BEFORE gen_fab.py:  python3 add_roller_holes.py
The holes go in after routing on purpose: putting them into gen_pcb.py would change the routing and
need a new seed search. The two positions were found by scanning the routed board for copper-free
circles on all layers; this script re-checks that and refuses to run if a later re-route has put
copper there. Both are 2.2 mm holes for M2 screws, on the same line across the board, 4 mm ahead of
the board centre (MCU centre is 150, 130).
"""
import math, sys
from pathlib import Path
import pcbnew
HERE = Path(__file__).resolve().parent
PCB = str(HERE / "pdb.kicad_pcb")
HOLES = [("H9", 154.0, 113.0), ("H10", 154.0, 142.5)]     # top right / bottom right of the MCU. H9 was at y = 108; Paul asked for it lower. 113 is the lowest copper-free spot (even spacing, y = 117.5, needs a re-route)
NEED = 1.95                                               # mm of free radius: M2 pan head (3.8 mm) + margin
mm = pcbnew.ToMM
b = pcbnew.LoadBoard(PCB)
if b.FindFootprintByReference("H9"):
    sys.exit("holes already present")
def dseg(px, py, x1, y1, x2, y2):
    dx, dy = x2 - x1, y2 - y1; L = dx * dx + dy * dy
    t = 0 if L == 0 else max(0, min(1, ((px - x1) * dx + (py - y1) * dy) / L))
    return math.hypot(px - x1 - t * dx, py - y1 - t * dy)
for ref, x, y in HOLES:
    d = 1e9
    for t in b.GetTracks():
        if t.GetClass() == "PCB_VIA":
            p = t.GetPosition(); d = min(d, math.hypot(x - mm(p.x), y - mm(p.y)) - mm(t.GetWidth(pcbnew.F_Cu)) / 2)
        else:
            s, e = t.GetStart(), t.GetEnd(); d = min(d, dseg(x, y, mm(s.x), mm(s.y), mm(e.x), mm(e.y)) - mm(t.GetWidth()) / 2)
    for fp in b.GetFootprints():
        r = fp.GetBoundingBox(False, False)
        d = min(d, math.hypot(max(mm(r.GetLeft()) - x, 0, x - mm(r.GetRight())), max(mm(r.GetTop()) - y, 0, y - mm(r.GetBottom()))))
    print("%s at (%.1f, %.1f): %.2f mm free radius" % (ref, x, y, d))
    assert d >= NEED, "not enough room for " + ref
    h = pcbnew.FootprintLoad("/usr/share/kicad/footprints/MountingHole.pretty", "MountingHole_2.2mm_M2")
    h.SetReference(ref); h.Reference().SetVisible(False); h.SetValue("ROLLER")
    h.Value().SetVisible(False)
    h.SetAttributes(pcbnew.FP_BOARD_ONLY | pcbnew.FP_EXCLUDE_FROM_BOM | pcbnew.FP_EXCLUDE_FROM_POS_FILES)
    h.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(x), pcbnew.FromMM(y)))
    b.Add(h)
pcbnew.ZONE_FILLER(b).Fill(b.Zones())
b.Save(PCB)
print("saved", PCB)
