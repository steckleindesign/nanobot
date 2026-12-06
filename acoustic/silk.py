#!/usr/bin/env python3
"""Silkscreen for the finished board. Usage: silk.py BOARD.kicad_pcb  (changed in place; run by finish_board.py)

JLCPCB legend limits: characters at least 1.0 mm high with 0.15 mm strokes, nothing on pads or holes.
  - every reference designator is set to 1.0 / 0.15 mm and moved to a free spot beside its part; where there
    is no free spot within reach it is hidden (assembly uses the position file, not the legend)
  - function labels beside connectors, buttons and LEDs; microphone numbers on the front beside each port
  - board title on the front; part outlines that run off the board edge are removed
"""
import math
import re
import shutil
import sys
from pathlib import Path

import pcbnew
from pcbnew import FromMM, ToMM, VECTOR2I_MM as V

HERE = Path(__file__).resolve().parent
PCB = Path(sys.argv[1]).resolve()
board = pcbnew.LoadBoard(str(PCB))
F, B = pcbnew.F_Cu, pcbnew.B_Cu
SILK = {F: pcbnew.F_SilkS, B: pcbnew.B_SilkS}
CRT = {F: pcbnew.F_CrtYd, B: pcbnew.B_CrtYd}
H, T = 1.0, 0.15
CX, CY, HALF, CAMERA_R = 150.0, 150.0, 50.0, 6.5
TITLE = "ACOUSTIC ARRAY 64   REV A   2026-11"

def rect(bb, grow=0.0):
    return (ToMM(bb.GetLeft()) - grow, ToMM(bb.GetTop()) - grow, ToMM(bb.GetRight()) + grow, ToMM(bb.GetBottom()) + grow)

class Field:
    """rectangles on one side of the board, in 2 mm buckets"""
    def __init__(self):
        self.cells = {}
    def add(self, r, tag=None):
        for gx in range(int(r[0] // 2), int(r[2] // 2) + 1):
            for gy in range(int(r[1] // 2), int(r[3] // 2) + 1):
                self.cells.setdefault((gx, gy), []).append((r, tag))
    def hit(self, r, skip=None):
        for gx in range(int(r[0] // 2), int(r[2] // 2) + 1):
            for gy in range(int(r[1] // 2), int(r[3] // 2) + 1):
                for o, tag in self.cells.get((gx, gy), ()):
                    if tag is not None and tag == skip:
                        continue
                    if r[0] < o[2] and o[0] < r[2] and r[1] < o[3] and o[1] < r[3]:
                        return True
        return False

def on_board(r):
    if r[0] < CX - HALF + 0.5 or r[1] < CY - HALF + 0.5 or r[2] > CX + HALF - 0.5 or r[3] > CY + HALF - 0.5:
        return False
    nx, ny = min(max(CX, r[0]), r[2]), min(max(CY, r[1]), r[3])
    return math.hypot(nx - CX, ny - CY) > CAMERA_R + 0.5

def side_of(fp):
    return B if fp.GetLayer() == B else F

def body(fp):
    fp.BuildCourtyardCaches()
    poly = fp.GetCourtyard(CRT[side_of(fp)])
    if poly.OutlineCount():
        return rect(poly.BBox())
    xs = [rect(p.GetBoundingBox()) for p in fp.Pads()]
    return (min(r[0] for r in xs), min(r[1] for r in xs), max(r[2] for r in xs), max(r[3] for r in xs))

fps = list(board.GetFootprints())
taken = {F: Field(), B: Field()}        # pads, holes, part outlines, legend lines and texts already placed
for fp in fps:
    s = side_of(fp)
    # outlines that leave the board
    for g in list(fp.GraphicalItems()):
        if g.GetLayer() in SILK.values():
            r = rect(g.GetBoundingBox())
            if r[0] < CX - HALF + 0.35 or r[1] < CY - HALF + 0.35 or r[2] > CX + HALF - 0.35 or r[3] > CY + HALF - 0.35:
                fp.Remove(g)
    for p in fp.Pads():
        for side in (F, B):
            if p.GetDrillSize().x or p.IsOnLayer(side):
                taken[side].add(rect(p.GetBoundingBox(), 0.2))
    taken[s].add(body(fp), fp.GetReference() + "#body")
    for g in fp.GraphicalItems():
        for side in (F, B):
            if g.GetLayer() == SILK[side]:
                taken[side].add(rect(g.GetBoundingBox(), 0.15))

for t in board.GetTracks():             # via holes: a character printed across one loses a piece
    if t.GetClass() == "PCB_VIA":
        x, y = ToMM(t.GetPosition().x), ToMM(t.GetPosition().y)
        for side in (F, B):
            taken[side].add((x - 0.25, y - 0.25, x + 0.25, y + 0.25))

def spots(box, reach):
    """centre points for a text beside `box`, nearest first: each side, slid along it, at growing distance"""
    x0, y0, x1, y1 = box
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    out = []
    for gap in (0.25, 0.6, 1.0, 1.5, 2.0, 2.6, 3.2, 4.0, 5.0, 6.0):
        if gap > reach:
            break
        for slide in (0, -0.6, 0.6, -1.2, 1.2, -2.0, 2.0, -3.0, 3.0) + ((-4.5, 4.5, -6.0, 6.0, -8.0, 8.0, -11.0, 11.0) if reach > 3 else ()):
            for ang in (0, 90):
                out.append((gap + abs(slide) * 0.5, "t", cx + slide, y0 - gap, ang))
                out.append((gap + abs(slide) * 0.5, "b", cx + slide, y1 + gap, ang))
                out.append((gap + abs(slide) * 0.5, "l", x0 - gap, cy + slide, ang))
                out.append((gap + abs(slide) * 0.5, "r", x1 + gap, cy + slide, ang))
    return sorted(out, key=lambda o: o[0])

def style(t):
    t.SetTextSize(pcbnew.VECTOR2I(FromMM(H), FromMM(H)))
    t.SetTextThickness(FromMM(T))
    t.SetHorizJustify(pcbnew.GR_TEXT_H_ALIGN_CENTER)
    t.SetVertJustify(pcbnew.GR_TEXT_V_ALIGN_CENTER)

def settle(t, side, box, reach, own=None):
    """move text `t` to the nearest free spot beside `box`; False if there is none"""
    for _d, edge, x, y, ang in spots(box, reach):
        t.SetTextAngleDegrees(ang)
        t.SetPosition(V(x, y))
        r = rect(t.GetBoundingBox())
        w, h = r[2] - r[0], r[3] - r[1]
        if edge == "t": y -= h / 2
        if edge == "b": y += h / 2
        if edge == "l": x -= w / 2
        if edge == "r": x += w / 2
        t.SetPosition(V(x, y))
        r = rect(t.GetBoundingBox(), 0.15)
        if on_board(r) and not taken[side].hit(r):
            taken[side].add(r)
            return True
    return False

def label(text, side, box, reach=6.0):
    t = pcbnew.PCB_TEXT(board)
    t.SetText(text); t.SetLayer(SILK[side]); style(t)
    if side == B:
        t.SetMirrored(True)
    if settle(t, side, box, reach):
        board.Add(t)
        return True
    return False

# old labels from an earlier run of this script
for d in list(board.GetDrawings()):
    if d.GetClass() == "PCB_TEXT" and d.GetLayer() in SILK.values():
        board.Remove(d)

# ---- function labels first (they matter more than designators)
def signal(fp):
    nets = [p.GetNetname().rsplit("/", 1)[-1] for p in fp.Pads()]
    return next((n for n in nets if n and n not in ("GND", "+3V3", "+5V", "VBUS") and not n.startswith("unconnected")), "")
labels, missing = 0, []
for fp in fps:
    ref, val = fp.GetReference(), fp.GetValue()
    text = None
    if ref.startswith("SW"):
        text = val
    elif ref.startswith("J"):
        text = "USB" if "USB" in val else re.sub(r"\s+\dx\d+.*", "", val)
    elif ref.startswith("D"):
        text = "DONE" if "DONE" in val else re.sub(r"_A$", "", signal(fp)) or None
    if text:
        if label(text, side_of(fp), body(fp)):
            labels += 1
        else:
            missing.append(f"{ref}:{text}")

# ---- microphone numbers on the front, beside each port hole
mics = 0
for fp in fps:
    if fp.GetReference().startswith("MK"):
        hole = next(p for p in fp.Pads() if p.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH).GetPosition()
        x, y = ToMM(hole.x), ToMM(hole.y)
        if label(fp.GetReference()[2:], F, (x - 0.6, y - 0.6, x + 0.6, y + 0.6), reach=3.2):
            mics += 1
        else:
            missing.append(f"mic {fp.GetReference()[2:]}")

# ---- board title, front, lower left
title = label(TITLE, F, (CX - HALF + 8, CY + HALF - 4.0, CX - HALF + 8.1, CY + HALF - 3.9), reach=3.2)

# ---- reference designators: big parts first
rank = lambda fp: (0 if re.match(r"(U|J|SW|Y|L|D|FB|MK)\d", fp.GetReference()) else 1, -(body(fp)[2] - body(fp)[0]) * (body(fp)[3] - body(fp)[1]))
shown = hidden = 0
for fp in sorted(fps, key=rank):
    t = fp.Reference()
    if fp.GetReference().startswith("H"):
        t.SetVisible(False); continue
    t.SetLayer(SILK[side_of(fp)]); style(t); t.SetVisible(True)
    small = re.match(r"[RC]\d", fp.GetReference())
    if settle(t, side_of(fp), body(fp), 1.0 if small else 3.2):
        shown += 1
    else:
        t.SetVisible(False); hidden += 1
        t.SetPosition(fp.GetPosition())

pcbnew.SaveBoard(str(PCB), board)
shutil.copy(HERE / "acoustic.kicad_pro", PCB.with_suffix(".kicad_pro"))
print(f"silkscreen: {shown} designators shown, {hidden} hidden (no room); {labels} function labels; "
      f"{mics} of 64 microphone numbers on the front; title {'placed' if title else 'NOT placed'}"
      + (f"; not placed: {' '.join(missing)}" if missing else ""))
