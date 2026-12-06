#!/usr/bin/env python3
"""Generate the acoustic array board layout (acoustic.kicad_pcb). STAGE 1: PLACEMENT ONLY.

6-layer board, 100 x 100 mm. The front (F.Cu side) faces the sound: it carries the 64 port
holes and the FPGA's decoupling capacitors. Everything else is on the back.

  microphones  at the positions in mic_positions.csv (rotated as a whole so the board corners
               are as empty as possible); each footprint is shifted so its port hole, not its
               body centre, sits on the spiral position
  FPGA         top-right corner (seen from the front)
  other parts  packed by sheet around an anchor point, on a 0.5 mm grid, clear of everything

No copper is routed yet. Regenerating OVERWRITES the board file.
"""
import csv
import math
import re
import subprocess
import sys
from pathlib import Path

import pcbnew
from pcbnew import VECTOR2I_MM as V, FromMM, ToMM

HERE = Path(__file__).resolve().parent
FPDIR = Path("/usr/share/kicad/footprints")
F, B = pcbnew.F_Cu, pcbnew.B_Cu
CX, CY, HALF = 150.0, 150.0, 50.0
EDGE = 1.0                     # parts stay this far inside the board edge
CAMERA_R = 6.5

# ---------------------------------------------------------------- netlist ---
subprocess.run(["kicad-cli", "sch", "export", "netlist", "--format", "kicadsexpr", "-o", str(HERE / "acoustic.net"),
                str(HERE / "acoustic.kicad_sch")], check=True, capture_output=True)
NETTEXT = (HERE / "acoustic.net").read_text()

def sexpr_blocks(text, token):
    out, pos = [], 0
    while True:
        i = text.find(token, pos)
        if i < 0:
            return out
        depth = 0
        for k in range(i, len(text)):
            if text[k] == "(":
                depth += 1
            elif text[k] == ")":
                depth -= 1
                if depth == 0:
                    out.append(text[i:k + 1]); pos = k + 1
                    break

FPMAP, PINNET, COMPINFO, SHEET = {}, {}, {}, {}
for comp in sexpr_blocks(NETTEXT[NETTEXT.find("(components"):NETTEXT.find("(libparts")], "(comp "):
    ref = re.search(r'\(ref "([^"]+)"\)', comp).group(1)
    FPMAP[ref] = re.search(r'\(footprint "([^"]+)"\)', comp).group(1).split(":")
    sp = re.search(r'\(sheetpath \(names "([^"]*)"\) \(tstamps "([^"]*)"\)\)', comp)
    COMPINFO[ref] = (re.search(r'\(value "([^"]*)"\)', comp).group(1),
                     sp.group(2) + re.search(r'\n\s*\(tstamps "([^"]+)"', comp).group(1))
    SHEET[ref] = sp.group(1).strip("/") or "root"
for net in sexpr_blocks(NETTEXT[NETTEXT.find("(nets"):], "(net "):
    nname = re.search(r'\(name "([^"]+)"\)', net).group(1)
    for node in re.finditer(r'\(node \(ref "([^"]+)"\) \(pin "([^"]+)"\)', net):
        PINNET[(node.group(1), node.group(2))] = nname

# ------------------------------------------------------------------ board ---
PCB = HERE / "acoustic.kicad_pcb"
PCB.write_text('(kicad_pcb (version 20241229) (generator "pcbnew") (generator_version "9.0")\n)')
board = pcbnew.LoadBoard(str(PCB))
bds = board.GetDesignSettings()
bds.SetCopperLayerCount(6)
bds.m_MinClearance = FromMM(0.1)
bds.m_TrackMinWidth = FromMM(0.1)
bds.m_ViasMinSize = FromMM(0.45)
bds.m_MinThroughDrill = FromMM(0.2)
bds.m_CopperEdgeClearance = FromMM(0.3)
NETS = {}
for name in sorted(set(PINNET.values())):
    item = pcbnew.NETINFO_ITEM(board, name)
    board.Add(item)
    NETS[name] = item

REFS, BOXES = {}, []            # BOXES: (x0, y0, x1, y1, side, ref) of everything placed

def load(ref):
    lib, name = FPMAP[ref]
    fp = pcbnew.FootprintLoad(str(FPDIR / f"{lib}.pretty"), name)
    assert fp, f"footprint {lib}:{name} for {ref}"
    fp.SetReference(ref)
    value, sympath = COMPINFO[ref]
    fp.SetFPID(pcbnew.LIB_ID(lib, name))
    fp.SetValue(value)
    fp.Value().SetVisible(False)
    fp.SetPath(pcbnew.KIID_PATH(sympath))
    fp.Reference().SetTextSize(pcbnew.VECTOR2I(FromMM(0.6), FromMM(0.6)))
    fp.Reference().SetTextThickness(FromMM(0.09))
    for pad in fp.Pads():
        if (ref, pad.GetNumber()) in PINNET:
            pad.SetNet(NETS[PINNET[(ref, pad.GetNumber())]])
    return fp

def body_box(fp):
    """Courtyard box if the footprint has one, else pads + drawings."""
    fp.BuildCourtyardCaches()
    for layer in (pcbnew.F_CrtYd, pcbnew.B_CrtYd):
        poly = fp.GetCourtyard(layer)
        if poly.OutlineCount():
            bb = poly.BBox()
            return ToMM(bb.GetLeft()), ToMM(bb.GetTop()), ToMM(bb.GetRight()), ToMM(bb.GetBottom())
    bb = fp.GetBoundingBox(False)
    return ToMM(bb.GetLeft()), ToMM(bb.GetTop()), ToMM(bb.GetRight()), ToMM(bb.GetBottom())

def place(ref, x, y, rot=0, side=B, fp=None):
    fp = fp or load(ref)
    fp.SetOrientationDegrees(rot)
    fp.SetPosition(V(x, y))
    board.Add(fp)
    if side == B:
        fp.Flip(V(x, y), pcbnew.FLIP_DIRECTION_LEFT_RIGHT)
    REFS[ref] = fp
    BOXES.append(body_box(fp) + (side, ref))
    return fp

def free(box, side, gap=0.25):
    x0, y0, x1, y1 = box
    if x0 < CX - HALF + EDGE or y0 < CY - HALF + EDGE or x1 > CX + HALF - EDGE or y1 > CY + HALF - EDGE:
        return False
    # camera opening (both sides)
    nx, ny = min(max(CX, x0), x1), min(max(CY, y0), y1)
    if math.hypot(nx - CX, ny - CY) < CAMERA_R + 0.5:
        return False
    for bx0, by0, bx1, by1, bside, _r in BOXES:
        if bside != side and bside is not None:
            continue
        if x0 < bx1 + gap and bx0 < x1 + gap and y0 < by1 + gap and by0 < y1 + gap:
            return False
    return True

def pack(ref, ax, ay, side=B, rots=(0, 90), step=0.5, reach=70.0):
    """Place `ref` at the free grid point nearest to (ax, ay)."""
    best = None
    for rot in rots:
        fp = load(ref)
        fp.SetOrientationDegrees(rot); fp.SetPosition(V(0, 0))
        x0, y0, x1, y1 = body_box(fp)
        if side == B:                      # left-right mirror, as place() will do (Flip needs a board)
            x0, x1 = -x1, -x0
        n = int(reach / step)
        for iy in range(-n, n + 1):
            for ix in range(-n, n + 1):
                x, y = round((ax + ix * step) / step) * step, round((ay + iy * step) / step) * step
                d = math.hypot(x - ax, y - ay)
                if best and d >= best[0]:
                    continue
                if free((x + x0, y + y0, x + x1, y + y1), side):
                    best = (d, x, y, rot)
    assert best, f"no room for {ref}"
    return place(ref, best[1], best[2], best[3], side)

# ---- outline, camera opening
rect = pcbnew.PCB_SHAPE(board, pcbnew.SHAPE_T_RECT)
rect.SetStart(V(CX - HALF, CY - HALF)); rect.SetEnd(V(CX + HALF, CY + HALF))
rect.SetLayer(pcbnew.Edge_Cuts); rect.SetWidth(FromMM(0.1)); board.Add(rect)
circ = pcbnew.PCB_SHAPE(board, pcbnew.SHAPE_T_CIRCLE)
circ.SetCenter(V(CX, CY)); circ.SetEnd(V(CX + CAMERA_R, CY))
circ.SetLayer(pcbnew.Edge_Cuts); circ.SetWidth(FromMM(0.1)); board.Add(circ)

# ---- FPGA, top-right corner as seen from the front
FPGA_C = (CX + HALF - EDGE - 12.0, CY - HALF + EDGE + 12.0)
place("U1", *FPGA_C, 0, B)
FPGA_BOX = BOXES[-1][:4]

# ---- microphones. Rotate the whole spiral to keep the corners as clear as possible.
MICS = [(float(r["x_mm"]), float(r["y_mm"])) for r in csv.DictReader(open(HERE / "mic_positions.csv"))]
def rotated(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return [(CX + x * c - y * s, CY - (x * s + y * c)) for x, y in MICS]
def corner_clearance(pts):
    fx0, fy0, fx1, fy1 = FPGA_BOX
    d_fpga = min(math.hypot(max(fx0 - x, 0, x - fx1), max(fy0 - y, 0, y - fy1)) for x, y in pts)
    others = []
    for sx, sy in ((-1, -1), (-1, 1), (1, 1)):
        lo = HALF - EDGE - 16.0
        others.append(min(math.hypot(max(lo - sx * (x - CX), 0), max(lo - sy * (y - CY), 0)) for x, y in pts))
    return min(d_fpga * 2.0, min(others))      # the FPGA corner matters most
SPIRAL_ROT = max(range(360), key=lambda a: corner_clearance(rotated(a)))
MIC_XY = rotated(SPIRAL_ROT)

for i, (mx, my) in enumerate(MIC_XY):
    ref = f"MK{i + 1}"
    ang = math.degrees(math.atan2(my - CY, mx - CX))
    fp = place(ref, mx, my, 90 - ang, B)
    hole = [p for p in fp.Pads() if p.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH][0].GetPosition()
    dx, dy = mx - ToMM(hole.x), my - ToMM(hole.y)
    fp.SetPosition(V(mx + dx, my + dy))                     # port hole onto the spiral position
    BOXES[-1] = body_box(fp) + (B, ref)
    hole = [p for p in fp.Pads() if p.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH][0].GetPosition()
    assert abs(ToMM(hole.x) - mx) < 1e-3 and abs(ToMM(hole.y) - my) < 1e-3
    BOXES.append((mx - 0.6, my - 0.6, mx + 0.6, my + 0.6, None, ref + "-port"))   # port: keep both sides clear

# each microphone's capacitor: the one sharing its VDD pad's net and drawn next to it in the schematic
mic_caps = sorted((r for r in FPMAP if r.startswith("C") and SHEET[r] == "mics" and "C0G" in COMPINFO[r][0]),
                  key=lambda r: int(r[1:]))
mk_order = [r for r in COMPINFO if r.startswith("MK")]         # netlist order = schematic draw order
assert len(mic_caps) == 64 and len(mk_order) == 64
for cref, mref in zip(mic_caps, mk_order):
    vdd = [p for p in REFS[mref].Pads() if p.GetNumber() == "5"][0].GetPosition()
    pack(cref, ToMM(vdd.x), ToMM(vdd.y), B, rots=(0, 90), reach=8.0)

# ---- mounting holes (three corners; the FPGA has the fourth)
for i, (sx, sy) in enumerate(((-1, -1), (-1, 1), (1, 1))):
    h = pcbnew.FootprintLoad(str(FPDIR / "MountingHole.pretty"), "MountingHole_2.2mm_M2")
    h.SetReference(f"H{i + 1}"); h.Reference().SetVisible(False)
    h.SetAttributes(pcbnew.FP_BOARD_ONLY | pcbnew.FP_EXCLUDE_FROM_BOM | pcbnew.FP_EXCLUDE_FROM_POS_FILES)
    hx, hy = CX + sx * (HALF - 3.0), CY + sy * (HALF - 3.0)
    h.SetPosition(V(hx, hy)); board.Add(h)
    BOXES.append((hx - 2.3, hy - 2.3, hx + 2.3, hy + 2.3, None, f"H{i + 1}"))

# ---- everything else, largest first, around an anchor per group
def area(ref):
    fp = load(ref); x0, y0, x1, y1 = body_box(fp)
    return (x1 - x0) * (y1 - y0)

TL, BL, BR = (CX - 40, CY - 40), (CX - 40, CY + 40), (CX + 40, CY + 40)
fcx, fcy = FPGA_C
done = set(REFS)
def group(pred, anchor, side=B):
    refs = sorted((r for r in FPMAP if r not in done and pred(r)), key=lambda r: -area(r))
    for r in refs:
        pack(r, anchor[0], anchor[1], side)
        done.add(r)

SHAPES = {}
def shape(ref, rot):
    """body box and pad centres of a part at the origin, as it will sit on the back (mirrored left-right)"""
    if (ref, rot) not in SHAPES:
        fp = load(ref); fp.SetOrientationDegrees(rot); fp.SetPosition(V(0, 0))
        x0, y0, x1, y1 = body_box(fp)
        SHAPES[(ref, rot)] = ((-x1, y0, -x0, y1),
                              {p.GetNumber(): (-ToMM(p.GetPosition().x), ToMM(p.GetPosition().y)) for p in fp.Pads()})
    return SHAPES[(ref, rot)]
def pin_on(ref, net):
    return next((n for (r, n), nn in PINNET.items() if r == ref and nn == net), None)
# ---- FPGA decoupling, on the front. First every FPGA ball that needs a via gets one (stubs.py,
# phase "fpga"); only then are the capacitors placed, where no pad comes near another net's via.
# UG483: 4.7 uF and 0.47 uF "as close as possible", anywhere within two inches is acceptable, so a
# capacitor that does not fit under the FPGA goes just outside it rather than onto a via site.
I1, I2, I3, I4 = pcbnew.In1_Cu, pcbnew.In2_Cu, pcbnew.In3_Cu, pcbnew.In4_Cu
E = 0.4
core = [p.GetPosition() for p in REFS["U1"].Pads() if p.GetNetname() == "+1V0"]
IX0, IX1 = min(ToMM(q.x) for q in core) - 0.75, max(ToMM(q.x) for q in core) + 0.75
IY0, IY1 = min(ToMM(q.y) for q in core) - 0.75, max(ToMM(q.y) for q in core) + 0.75
SX0 = SX1 = SY1 = 0.0; SY0 = 1e9          # converter position is not known yet; the FPGA phase only uses the core box
STUB_PHASE = "fpga"
exec(open(HERE / "stubs.py").read())

def pads_clear(fp, x, y):
    """no pad of the capacitor within reach of a via: 0.40 mm pad edge to via centre for another net
    (0.127 copper + 0.25 hole rule, with margin), 0.33 mm for its own net (via beside the pad, not in it)"""
    for p in fp.Pads():
        bb = p.GetBoundingBox(); net = p.GetNetname()
        r = (ToMM(bb.GetLeft()) + x, ToMM(bb.GetTop()) + y, ToMM(bb.GetRight()) + x, ToMM(bb.GetBottom()) + y)
        for vx, vy, vn in VIAS:
            if abs(vx - x) < 3 and abs(vy - y) < 3:
                d = math.hypot(max(r[0] - vx, 0, vx - r[2]), max(r[1] - vy, 0, vy - r[3]))
                if d < (0.33 if vn == net else 0.40):
                    return False
    return True

def pack_decap(ref, ax, ay, step=0.25, reach=22.0):
    best = None
    for rot in (0, 90):
        fp = load(ref); fp.SetOrientationDegrees(rot); fp.SetPosition(V(0, 0))
        x0, y0, x1, y1 = body_box(fp)
        n = int(reach / step)
        for iy in range(-n, n + 1):
            for ix in range(-n, n + 1):
                x, y = round((ax + ix * step) / step) * step, round((ay + iy * step) / step) * step
                d = math.hypot(x - ax, y - ay)
                if best and d >= best[0]:
                    continue
                if free((x + x0, y + y0, x + x1, y + y1), F, gap=0.15) and pads_clear(fp, x, y):
                    best = (d, x, y, rot)
    assert best, f"no room for {ref}"
    return place(ref, best[1], best[2], best[3], F)

small_decap = lambda r: SHEET[r] == "fpga_cfg" and r.startswith("C") and COMPINFO[r][0] in ("4.7u", "470n")
decaps = sorted((r for r in FPMAP if small_decap(r)), key=lambda r: (COMPINFO[r][0] != "470n", int(r[1:])))   # 0.47 uF first
rail_of = lambda r: next(PINNET[(r, n)] for n in ("1", "2") if PINNET[(r, n)] != "GND")
for rail in sorted({rail_of(r) for r in decaps}):
    balls = sorted(((ToMM(p.GetPosition().x), ToMM(p.GetPosition().y)) for p in REFS["U1"].Pads() if p.GetNetname() == rail),
                   key=lambda q: math.atan2(q[1] - FPGA_C[1], q[0] - FPGA_C[0]))
    mine = [r for r in decaps if rail_of(r) == rail]
    for k, r in enumerate(mine):                 # spread each rail's capacitors over that rail's balls
        bx, by = balls[(k * len(balls)) // len(mine)]
        pack_decap(r, bx, by); done.add(r)
UNDER = sum(1 for r in decaps if FPGA_BOX[0] < ToMM(REFS[r].GetPosition().x) < FPGA_BOX[2] and FPGA_BOX[1] < ToMM(REFS[r].GetPosition().y) < FPGA_BOX[3])
print(f"FPGA decoupling: {UNDER} of {len(decaps)} under the FPGA, the rest beside it; farthest from its ball "
      f"{max(min(math.dist((ToMM(REFS[r].GetPosition().x), ToMM(REFS[r].GetPosition().y)), (ToMM(p.GetPosition().x), ToMM(p.GetPosition().y))) for p in REFS['U1'].Pads() if p.GetNetname() == rail_of(r)) for r in decaps):.1f} mm")
CLKR = [r for r in FPMAP if r.startswith("R") and pin_on(r, "CLK50_R")]          # oscillator's series resistor
group(lambda r: SHEET[r] == "fpga_cfg" and r not in CLKR, (fcx - 16, fcy + 2))    # bulk caps, flash, JTAG, oscillator
for r in CLKR:                 # right at the oscillator's output pin
    q = next(p.GetPosition() for ref, fp in REFS.items() if ref.startswith("Y") for p in fp.Pads() if p.GetNetname() == "CLK50_R")
    pack(r, ToMM(q.x), ToMM(q.y), B, rots=(0, 90), step=0.25, reach=10.0); done.add(r)
group(lambda r: SHEET[r] == "fpga_io", (fcx + 2, fcy + 18))
# USB connector: mouth on the bottom edge (signal pads face into the board at rotation 0)
# ---- USB: connector, protection chip and FT232H in one straight line, and the data pair drawn here, not by the
# autorouter: both lines the same shape mirrored about the centre line, so the same length, about 8 mm in all.
USB_W = 0.15
STUB_WIDTHS = {}                 # (start, end) -> width, for pre-drawn tracks that are not the standard stub width
r4 = lambda q: (round(q[0], 4), round(q[1], 4))
def usb_layout(jx):
    jy = CY + HALF - 3.9
    jp = {n: (jx + x, jy + y) for n, (x, y) in shape("J1", 0)[1].items()}
    xc = (jp["B7"][0] + jp["A6"][0]) / 2                  # the pair leaves from B7 (D-) and A6 (D+)
    y0 = jp["A6"][1]; yt = y0 - 0.725                    # pad centre, pad end
    yv, yb = yt - 0.45, yt - 0.95                        # via row; bridge between the two D+ pads
    ys = yb - 0.35                                       # the lines start to spread for the protection chip
    def oriented(ref, low, high):
        """rotation with pads `low` (two pad numbers: D-, D+) on the side facing the connector"""
        for rot in (0, 90, 180, 270):
            pads = shape(ref, rot)[1]
            (ax, ay), (bx, by) = pads[low[0]], pads[low[1]]
            if abs(ay - by) < 1e-6 and (ax - bx) * (jp["B7"][0] - jp["A6"][0]) > 0 and \
                    (ay > pads[high[0]][1] + 1 if high else ay >= max(q[1] for q in pads.values()) - 1e-6):
                return rot, pads
        raise SystemExit(f"{ref}: no rotation puts the data pins toward the connector")
    e_in, e_out = (pin_on("U6", "USB_DM_C"), pin_on("U6", "USB_DP_C")), (pin_on("U6", "USB_DM"), pin_on("U6", "USB_DP"))
    erot, ep = oriented("U6", e_in, e_out)
    spread = abs(ep[e_in[0]][0] - ep[e_in[1]][0]) / 2 - abs(jp["B7"][0] - jp["A6"][0]) / 2
    ey = ys - spread - 0.3 - 0.6625 - ep[e_in[0]][1]      # 45-degree spread, 0.3 mm straight, then the pad
    ep = {n: (xc + x, ey + y) for n, (x, y) in ep.items()}
    f_in = (pin_on("U7", "USB_DM"), pin_on("U7", "USB_DP"))
    frot, fpd = oriented("U7", f_in, None)
    yd = ep[e_out[0]][1] - 0.6625 - 0.3
    fy = yd - spread - 0.3 - 0.7375 - fpd[f_in[0]][1]
    fpd = {n: (xc + x - (fpd[f_in[0]][0] + fpd[f_in[1]][0]) / 2, fy + y) for n, (x, y) in fpd.items()}
    fx = xc - (shape("U7", frot)[1][f_in[0]][0] + shape("U7", frot)[1][f_in[1]][0]) / 2
    segs, vias = [], []
    def line(net, layer, *pts):
        for a, b in zip(pts, pts[1:]):
            segs.append((r4(a), r4(b), layer, net))
    for k, (jpad, net_c, net) in enumerate((("B7", "USB_DM_C", "USB_DM"), ("A6", "USB_DP_C", "USB_DP"))):
        jx_, ex_, fx_ = jp[jpad][0], ep[e_in[k]][0], fpd[f_in[k]][0]
        line(net_c, B, jp[jpad], (jx_, ys), (ex_, ys - abs(ex_ - jx_)), ep[e_in[k]])
        line(net, B, ep[e_out[k]], (ex_, yd), (fx_, yd - abs(ex_ - fx_)), fpd[f_in[k]])
    line("USB_DP_C", B, jp["B6"], (jp["B6"][0], yb), (jp["A6"][0], yb))          # second D+ pad: bridge on the back
    line("USB_DM_C", B, jp["A7"], (jp["A7"][0], yv))                             # second D- pad: under the bridge, on the front
    line("USB_DM_C", F, (jp["A7"][0], yv), (jp["B7"][0], yv))
    vias += [r4((jp["A7"][0], yv)) + ("USB_DM_C",), r4((jp["B7"][0], yv)) + ("USB_DM_C",)]
    return jy, (xc, ey, erot), (fx, fy, frot), segs, vias, (xc - 2.2, fy, xc + 2.2, yt)
# the FT232H must fit between the microphones on its left and the converters on the right edge
JX = CX + 33.75
jy, (ex, ey, erot), (fx, fy, frot), USB_SEGS, USB_VIAS, corridor = usb_layout(JX)
place("J1", JX, jy, 0, B); done.add("J1")
place("U6", ex, ey, erot, B); done.add("U6")
place("U7", fx, fy, frot, B); done.add("U7")
for ref, x, y, rot in (("J1", JX, jy, 0), ("U6", ex, ey, erot), ("U7", fx, fy, frot)):
    for p in REFS[ref].Pads():
        q = shape(ref, rot)[1][p.GetNumber()]
        if p.GetNetname().startswith("USB_D"):
            assert math.hypot(ToMM(p.GetPosition().x) - x - q[0], ToMM(p.GetPosition().y) - y - q[1]) < 1e-3, (ref, p.GetNumber())
BOXES.append(corridor + (B, "usb-pair"))       # nothing else is packed onto the pair
STUBS += USB_SEGS; VIAS += USB_VIAS
for a, b, _l, _n in USB_SEGS:
    STUB_WIDTHS[(a, b)] = USB_W
ulen = {}
for a, b, _l, n in USB_SEGS[:12]:
    ulen[n] = ulen.get(n, 0) + math.dist(a, b)
print("USB pair, drawn:", {n: round(v, 3) for n, v in ulen.items()})
# ---- buck converters. Each one is placed as a tight cluster: input capacitor across VIN/GND, inductor
# on the switch pin, output capacitors between the inductor and the converter's ground pin, feedback
# divider on the FB pin. The whole cluster is planned for several converter positions; the tightest wins.
def fits(box, near, gap=0.25):
    x0, y0, x1, y1 = box
    if x0 < CX - HALF + EDGE or y0 < CY - HALF + EDGE or x1 > CX + HALF - EDGE or y1 > CY + HALF - EDGE:
        return False
    return not any(x0 < b[2] + gap and b[0] < x1 + gap and y0 < b[3] + gap and b[1] < y1 + gap for b in near)
def best_spot(ref, targets, near, ax, ay, limit, reach=5.0, step=0.25):
    """targets: (pad number, (x, y), weight). Lowest weighted pad-to-target distance that fits."""
    best = None
    n = int(reach / step)
    for rot in (0, 90, 180, 270):
        box, pads = shape(ref, rot)
        for iy in range(-n, n + 1):
            for ix in range(-n, n + 1):
                x, y = ax + ix * step, ay + iy * step
                c = sum(w * math.hypot(x + pads[num][0] - tx, y + pads[num][1] - ty) for num, (tx, ty), w in targets)
                if c >= (best[0] if best else limit):
                    continue
                if fits((x + box[0], y + box[1], x + box[2], y + box[3]), near):
                    best = (c, x, y, rot)
    return best
ROOT = [r for r in FPMAP if SHEET[r] == "root"]
BUCKS = sorted((r for r in ROOT if COMPINFO[r][0].startswith("TLV62569")), key=lambda r: int(r[1:]))
CINS = sorted((r for r in ROOT if r.startswith("C") and COMPINFO[r][0] == "4.7u" and pin_on(r, "+5V")), key=lambda r: int(r[1:]))
assert len(BUCKS) == len(CINS) == 3
BUCK_PAIRS = []
BUCK_AREAS = []        # outline of each cluster: gets a ground pour on the back (see planes)
def plan_buck(u, cin, ux, uy, urot, near0, limit):
    near, plan, total = list(near0), [], 0.0
    ubox, upad = shape(u, urot)
    b = (ux + ubox[0], uy + ubox[1], ux + ubox[2], uy + ubox[3])
    if not fits(b, near):
        return None
    near.append(b); plan.append((u, ux, uy, urot))
    P = lambda n: (ux + upad[n][0], uy + upad[n][1])
    sw, fb, pg = PINNET[(u, "3")], PINNET[(u, "6")], PINNET[(u, "5")]
    ind = next(r for r in ROOT if r.startswith("L") and pin_on(r, sw))
    rail = next(PINNET[(ind, n)] for n in ("1", "2") if PINNET[(ind, n)] != sw)
    def put(ref, targets, k=1.0):
        nonlocal total
        s = best_spot(ref, targets, near, ux, uy, (limit - total) / k)
        if not s:
            return None
        c, x, y, rot = s
        box, pads = shape(ref, rot)
        near.append((x + box[0], y + box[1], x + box[2], y + box[3])); plan.append((ref, x, y, rot))
        total += c * k
        return {n: (x + px, y + py) for n, (px, py) in pads.items()}
    links = []
    q = put(cin, [(pin_on(cin, "+5V"), P("4"), 1.0), (pin_on(cin, "GND"), P("2"), 1.0)], 2.0)      # the hot loop: first, and tightest
    if not q: return None
    links.append((q[pin_on(cin, "GND")], P("2")))
    lq = put(ind, [(pin_on(ind, sw), P("3"), 1.0)], 2.0)
    if not lq: return None
    lout = lq[pin_on(ind, rail)]
    first = None
    for c in sorted((r for r in ROOT if r.startswith("C") and COMPINFO[r][0] == "10u" and pin_on(r, rail)), key=lambda r: int(r[1:])):
        q = put(c, [(pin_on(c, rail), lout, 1.0), (pin_on(c, "GND"), P("2"), 0.7)])
        if not q: return None
        links.append((q[pin_on(c, "GND")], P("2")))
        first = first or q[pin_on(c, rail)]
    for r in (r for r in ROOT if r.startswith("R") and pin_on(r, fb)):
        other = "GND" if pin_on(r, "GND") else rail
        q = put(r, [(pin_on(r, fb), P("6"), 1.0), (pin_on(r, other), P("2") if other == "GND" else first, 0.3)])
        if not q: return None
    for r in (r for r in ROOT if r.startswith("R") and pin_on(r, pg) and not pin_on(r, fb)):
        if not put(r, [(pin_on(r, pg), P("5"), 0.3)]): return None
    return total, plan, links
for (u, cin), anchor in zip(zip(BUCKS, CINS), ((CX + 44.5, CY + 13.5), (CX + 44.5, CY + 23.5), (CX + 44.5, CY + 33.5))):
    near0 = [b[:4] for b in BOXES if b[4] in (B, None) and abs((b[0] + b[2]) / 2 - anchor[0]) < 16 and abs((b[1] + b[3]) / 2 - anchor[1]) < 16]
    best = None
    for dy in (0, -1, 1, -2, 2, -3, 3):
        for dx in (0, -1, 1, -2, 2, -3, 3):
            for urot in (0, 90, 180, 270):
                got = plan_buck(u, cin, anchor[0] + dx, anchor[1] + dy, urot, near0, best[0] if best else 1e9)
                if got and (not best or got[0] < best[0]):
                    best = got
    assert best, f"no room for the converter {u}"
    for ref, x, y, rot in best[1]:
        fp = place(ref, x, y, rot, B); done.add(ref)
        for p in fp.Pads():         # the plan assumed where the pads land; make sure it was right
            ex = shape(ref, rot)[1][p.GetNumber()]
            assert math.hypot(ToMM(p.GetPosition().x) - x - ex[0], ToMM(p.GetPosition().y) - y - ex[1]) < 1e-3, ref
    bx = [REFS[r].GetBoundingBox(False) for r, *_ in best[1][:5]]      # converter, capacitors, inductor
    BUCK_AREAS.append((min(ToMM(q.GetLeft()) for q in bx) - 0.4, min(ToMM(q.GetTop()) for q in bx) - 0.4,
                       max(ToMM(q.GetRight()) for q in bx) + 0.4, max(ToMM(q.GetBottom()) for q in bx) + 0.4))
    BUCK_PAIRS.append((u, cin))
    print(f"converter {u}: cluster cost {best[0]:.1f}, parts {' '.join(r for r, *_ in best[1])}")
group(lambda r: SHEET[r] == "usb", (CX + 24, CY + 43))          # USB chip next to the connector
group(lambda r: SHEET[r] == "root", (CX + 42, CY + 30))         # power, up the right-hand edge toward the FPGA
group(lambda r: SHEET[r] == "mics" and r.startswith("J"), (CX - 30, CY - 46))
group(lambda r: SHEET[r] == "mics", TL)                         # clock buffer and its resistors
assert done == set(FPMAP), sorted(set(FPMAP) - done)

# ================================================================ planes ====
def zone(layer, net, pts, prio=0, name=""):
    z = pcbnew.ZONE(board)
    z.SetLayer(layer); z.SetNet(NETS[net]); z.SetAssignedPriority(prio); z.SetZoneName(name)
    z.SetPadConnection(pcbnew.ZONE_CONNECTION_FULL)
    z.SetMinThickness(FromMM(0.15)); z.SetLocalClearance(FromMM(0.15))
    z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
    z.Outline().NewOutline()
    for px, py in pts:
        z.Outline().Append(FromMM(px), FromMM(py))
    board.Add(z)
    return z
def rect_pts(x0, y0, x1, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
FULL = rect_pts(CX - HALF + E, CY - HALF + E, CX + HALF - E, CY + HALF - E)
zone(I1, "GND", FULL, 0, "gnd_1")
zone(I4, "+3V3", FULL, 0, "p3v3")       # stack: F sig / In1 GND / In2 sig / In3 sig / In4 power / B sig
# 1.0 V core: a small island on In3 under the core balls, fed by a wide strip on the front copper
core = [p.GetPosition() for p in REFS["U1"].Pads() if p.GetNetname() == "+1V0"]
IX0, IX1 = min(ToMM(q.x) for q in core) - 0.75, max(ToMM(q.x) for q in core) + 0.75
IY0, IY1 = min(ToMM(q.y) for q in core) - 0.75, max(ToMM(q.y) for q in core) + 0.75
src = [p.GetPosition() for r, fp in REFS.items() if SHEET[r] == "root" for p in fp.Pads() if p.GetNetname() == "+1V0"]
SX0, SX1 = min(ToMM(q.x) for q in src) - 1.5, min(max(ToMM(q.x) for q in src) + 1.5, CX + HALF - E)
SY0, SY1 = min(ToMM(q.y) for q in src) - 1.5, max(ToMM(q.y) for q in src) + 1.5
SX0, SX1 = min(SX0, IX0), max(SX1, IX1)
zone(I4, "+1V0", rect_pts(IX0, IY0, IX1, IY1), 1, "p1v0_core")
fx0, fy0, fx1, fy1 = FPGA_BOX
fx0 -= 8.0                       # also covers the bulk capacitors beside the FPGA
LANE = [(fx0, fy0), (fx1, fy0), (fx1, fy1), (IX1, fy1), (IX1, SY0), (SX1, SY0), (SX1, SY1), (SX0, SY1), (SX0, SY0), (IX0, SY0),
        (IX0, fy1), (fx0, fy1)]      # whole FPGA outline (reaches the core capacitors) plus the strip to the converter
zone(F, "+1V0", LANE, 1, "p1v0_feed")
zone(F, "+3V3_MIC", FULL, 0, "p3v3_mic")     # microphone supply: copper pour on the front
# converters: ground copper on the back around each one, so the switching current returns from the capacitors
# to the ground pin beside the chip and not only through the ground plane on the far side of the board
for i, a in enumerate(BUCK_AREAS):
    zone(B, "GND", rect_pts(max(a[0], CX - HALF + E), a[1], min(a[2], CX + HALF - E), a[3]), 0, f"gnd_buck{i + 1}")

# net classes: wider copper for the supplies that are routed as tracks
ns = bds.m_NetSettings
ns.ClearNetclassPatternAssignments()      # the project file remembers old assignments
dflt = ns.GetDefaultNetclass()
dflt.SetClearance(FromMM(0.127)); dflt.SetTrackWidth(FromMM(0.127)); dflt.SetViaDiameter(FromMM(0.45)); dflt.SetViaDrill(FromMM(0.2))
pw = pcbnew.NETCLASS("Power")
pw.SetClearance(FromMM(0.127)); pw.SetTrackWidth(FromMM(0.4)); pw.SetViaDiameter(FromMM(0.6)); pw.SetViaDrill(FromMM(0.3))
ns.SetNetclass("Power", pw)
sp = pcbnew.NETCLASS("Supply")          # supplies the router carries as tracks, thin enough to pass between balls
sp.SetClearance(FromMM(0.127)); sp.SetTrackWidth(FromMM(0.2)); sp.SetViaDiameter(FromMM(0.45)); sp.SetViaDrill(FromMM(0.2))
ns.SetNetclass("Supply", sp)
for n in NETS:
    base = n.rsplit("/", 1)[-1]
    if base in ("+5V", "VBUS") or base.startswith("SW_"):
        ns.SetNetclassPatternAssignment(n, "Power")
    elif base in ("+1V8", "+3V3_MIC", "+1V0", "+3V3", "GND"):  # noqa
        ns.SetNetclassPatternAssignment(n, "Supply")

# converters: the input capacitor's ground pad joined to the chip's ground pin by a track under the chip (between its
# two pad rows, out at the SW/VIN end), so the switching current loop closes on the surface right at the chip
allpads = [(p.GetBoundingBox(), p.GetNetname()) for fp in board.GetFootprints() for p in fp.Pads() if p.IsOnLayer(B)]
for u, cin in BUCK_PAIRS:
    pp = {p.GetNumber(): (ToMM(p.GetPosition().x), ToMM(p.GetPosition().y)) for p in REFS[u].Pads()}
    c = (ToMM(REFS[u].GetPosition().x), ToMM(REFS[u].GetPosition().y))
    e = ((pp["3"][0] + pp["4"][0]) / 2, (pp["3"][1] + pp["4"][1]) / 2)
    d = math.dist(c, e)
    out = (e[0] + (e[0] - c[0]) / d * 0.7, e[1] + (e[1] - c[1]) / d * 0.7)
    g = next((ToMM(p.GetPosition().x), ToMM(p.GetPosition().y)) for p in REFS[cin].Pads() if p.GetNetname() == "GND")
    path = [r4(q) for q in (pp["2"], c, out, g)]
    worst = 9.0
    for a, b in zip(path, path[1:]):
        k = max(2, int(math.dist(a, b) / 0.05))
        for i in range(k + 1):
            x, y = a[0] + (b[0] - a[0]) * i / k, a[1] + (b[1] - a[1]) * i / k
            for bb, net in allpads:
                if net != "GND":
                    worst = min(worst, math.hypot(max(ToMM(bb.GetLeft()) - x, 0, x - ToMM(bb.GetRight())), max(ToMM(bb.GetTop()) - y, 0, y - ToMM(bb.GetBottom()))))
    assert worst >= 0.15 + 0.15, f"{u}: ground link under the chip would come within {worst - 0.15:.2f} mm of another pad"
    for a, b in zip(path, path[1:]):
        STUBS.append((a, b, B, "GND")); STUB_WIDTHS[(a, b)] = 0.3
    print(f"converter {u}: ground link to {cin}, {sum(math.dist(a, b) for a, b in zip(path, path[1:])):.1f} mm, 0.3 mm wide, nearest other pad {worst - 0.15:.2f} mm")
STUB_PHASE = "rest"
exec(open(HERE / "stubs.py").read())

pcbnew.ZONE_FILLER(board).Fill(board.Zones())
pcbnew.SaveBoard(str(PCB), board)
exec(open(HERE / "route_export.py").read())
print(f"saved {PCB.name}: {len(REFS)} parts placed, spiral rotated {SPIRAL_ROT} deg, "
      f"{sum(1 for b in BOXES if b[4] == F)} on the front")
r = subprocess.run(["kicad-cli", "pcb", "drc", "--severity-all", "-o", str(HERE / "drc.rpt"), str(PCB)],
                   capture_output=True, text=True)
rpt = (HERE / "drc.rpt").read_text()
kinds = {}
for m in re.finditer(r"^\[(\w+)\]", rpt, re.M):
    kinds[m.group(1)] = kinds.get(m.group(1), 0) + 1
print("DRC:", {k: v for k, v in sorted(kinds.items()) if k != "unconnected_items"},
      "| unrouted connections:", len(re.findall(r"^\[unconnected_items\]", rpt, re.M)))
