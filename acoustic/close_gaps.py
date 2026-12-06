#!/usr/bin/env python3
"""Try to close each remaining open connection in acoustic_routed.kicad_pcb with one straight track.
A candidate is kept only if KiCad's DRC reports no new clearance problem for it."""
import re, subprocess, math
from pathlib import Path
import pcbnew
from pcbnew import FromMM, ToMM
HERE = Path(__file__).resolve().parent
PCBF = HERE / "acoustic_routed.kicad_pcb"

def drc():
    subprocess.run(["kicad-cli", "pcb", "drc", "--severity-all", "-o", str(HERE / "drc_routed.rpt"), str(PCBF)], capture_output=True)
    return (HERE / "drc_routed.rpt").read_text()
def opens(rpt):
    out = []
    for blk in re.findall(r"^\[unconnected_items\].*?\n(?:    .*\n)+", rpt, re.M):
        out.append(re.findall(r"@\(([\d.]+) mm, ([\d.]+) mm\): (\w+).*?\[([^\]]+)\].*? on ([A-Za-z0-9.]+)", blk))
    return out
def bad(rpt):
    return {(m[0], m[1]) for blk in re.findall(r"^\[(?:clearance|shorting_items|tracks_crossing|hole_clearance|copper_edge_clearance)\].*?\n(?:    .*\n)+", rpt, re.M)
            for m in re.findall(r"@\(([\d.]+) mm, ([\d.]+) mm\)", blk)}

rpt = drc(); base_bad = bad(rpt); todo = opens(rpt)
print("open before:", len(todo))
board = pcbnew.LoadBoard(str(PCBF))
def anchor(item, other_xy):
    x, y, kind, net, layer = float(item[0]), float(item[1]), item[2], item[3], item[4]
    if kind != "Track":
        return (x, y)
    best = None
    for t in board.GetTracks():
        if t.GetClass() == "PCB_TRACK" and t.GetNetname() == net and abs(ToMM(t.GetStart().x) - x) < 1e-3 and abs(ToMM(t.GetStart().y) - y) < 1e-3:
            for q in (t.GetStart(), t.GetEnd()):
                d = math.hypot(ToMM(q.x) - other_xy[0], ToMM(q.y) - other_xy[1])
                if best is None or d < best[0]:
                    best = (d, (ToMM(q.x), ToMM(q.y)))
    return best[1] if best else (x, y)
added = []
for pair in todo:
    if len(pair) != 2:
        continue
    a, b = pair
    la, lb = a[4], b[4]
    layers = {la, lb} - {"F.Cu"} if "Via" in (a[2], b[2]) else {la, lb}
    if a[2] == "Via": layers = {lb}
    if b[2] == "Via": layers = {la}
    if a[2] == "Via" and b[2] == "Via": layers = {"In2.Cu"}
    if len(layers) != 1:
        continue
    pa = anchor(a, (float(b[0]), float(b[1]))); pb = anchor(b, pa); pa = anchor(a, pb)
    if math.dist(pa, pb) > 8:
        continue
    t = pcbnew.PCB_TRACK(board)
    t.SetStart(pcbnew.VECTOR2I_MM(*pa)); t.SetEnd(pcbnew.VECTOR2I_MM(*pb)); t.SetLayer(board.GetLayerID(layers.pop()))
    t.SetNet(board.GetNetsByName()[a[3]]); t.SetWidth(FromMM(0.2 if a[3].startswith("+") else 0.127))
    board.Add(t); added.append(t)
for _round in range(6):
    pcbnew.ZONE_FILLER(board).Fill(board.Zones()); pcbnew.SaveBoard(str(PCBF), board)
    rpt = drc(); new_bad = bad(rpt) - base_bad
    drop = [t for t in added if any((f"{ToMM(q.x):.4f}", f"{ToMM(q.y):.4f}") in new_bad for q in (t.GetStart(), t.GetEnd(), t.GetPosition()))]
    if not drop and not new_bad:
        break
    if not drop:        # problem reported at the other item's coordinates: drop the longest candidate and retry
        drop = [max(added, key=lambda t: t.GetLength())] if added else []
    for t in drop:
        board.Remove(t); added.remove(t)
    if not added:
        pcbnew.ZONE_FILLER(board).Fill(board.Zones()); pcbnew.SaveBoard(str(PCBF), board); rpt = drc(); break
print("straight tracks kept:", len(added), "| open after:", len(opens(rpt)), "| new clearance items:", len(bad(rpt) - base_bad))
for p in opens(rpt):
    print("  ", " <-> ".join(f"{i[2]} {i[3]} {i[4]} ({i[0]},{i[1]})" for i in p))
