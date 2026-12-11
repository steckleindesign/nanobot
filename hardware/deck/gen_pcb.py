#!/usr/bin/env python3
"""Generate the nanobot SENSOR DECK board (deck.kicad_pcb): 100 x 60 mm, 4 layers, parts on top.

The deck uses the same page coordinates as the main board (x 100..200, y 100..160), so the four
pillar holes, the ribbon and the power lead line up when one board is laid over the other.
Front of the robot = the right-hand short edge (assumed; nothing on the main board depends on it).

  left 48 mm    lidar (on three 5-6 mm spacers, so the pillar screw heads fit under it)
  x 155..185    Raspberry Pi Zero 2 W, long axis across the board, on a 2x20 socket; overhangs
                both long edges by 2.5 mm. Under it: ribbon header, 12 V input, 5 V regulator.
  right edge    jumper header, three Qwiic sockets, two camera-bracket holes

  In1.Cu GND plane, In2.Cu +5V plane. Placement and the regulator copper are explicit, the
  rest is routed by the grid router (shared with the main-board generator).

Regenerating OVERWRITES manual edits.
Verify with:  kicad-cli pcb drc --schematic-parity --severity-all deck.kicad_pcb
"""
import heapq
import math
import re
import subprocess
import sys
from pathlib import Path

import numpy as np
import pcbnew
from pcbnew import VECTOR2I_MM as V, FromMM, ToMM

HERE = Path(__file__).resolve().parent
FPDIR = Path("/usr/share/kicad/footprints")
F, I1, I2, B = pcbnew.F_Cu, pcbnew.In1_Cu, pcbnew.In2_Cu, pcbnew.B_Cu

# ---------------------------------------------------------------- netlist ---
subprocess.run(["kicad-cli", "sch", "export", "netlist", "--format", "kicadsexpr",
                "-o", str(HERE / "deck.net"), str(HERE / "deck.kicad_sch")],
               check=True, capture_output=True)
NETTEXT = (HERE / "deck.net").read_text()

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
                    out.append(text[i:k + 1])
                    pos = k + 1
                    break

FPMAP, PINNET, COMPINFO = {}, {}, {}
for comp in sexpr_blocks(NETTEXT[NETTEXT.find("(components"):NETTEXT.find("(libparts")], "(comp "):
    ref = re.search(r'\(ref "([^"]+)"\)', comp).group(1)
    FPMAP[ref] = re.search(r'\(footprint "([^"]+)"\)', comp).group(1).split(":")
    COMPINFO[ref] = (re.search(r'\(value "([^"]*)"\)', comp).group(1),
                     re.search(r'\(sheetpath \(names "[^"]*"\) \(tstamps "([^"]*)"\)\)', comp).group(1)
                     + re.search(r'\n\s*\(tstamps "([^"]+)"\)', comp).group(1))
for net in sexpr_blocks(NETTEXT[NETTEXT.find("(nets"):], "(net "):
    nname = re.search(r'\(name "([^"]+)"\)', net).group(1)
    for node in re.finditer(r'\(node \(ref "([^"]+)"\) \(pin "([^"]+)"\)', net):
        PINNET[(node.group(1), node.group(2))] = nname


# ------------------------------------------------------------------ board ---
X0, Y0, X1, Y1 = 100.0, 100.0, 200.0, 160.0
PCB = HERE / "deck.kicad_pcb"
PCB.write_text('(kicad_pcb (version 20241229) (generator "pcbnew") (generator_version "9.0")\n)')
board = pcbnew.LoadBoard(str(PCB))
bds = board.GetDesignSettings()
bds.SetCopperLayerCount(4)
bds.m_MinThroughDrill = FromMM(0.2)       # TI PowerPAD footprint thermal vias
bds.m_MinClearance = FromMM(0.127)
bds.m_TrackMinWidth = FromMM(0.15)
bds.m_ViasMinSize = FromMM(0.45)
bds.m_ViasMinAnnularWidth = FromMM(0.1)
bds.m_HoleToHoleMin = FromMM(0.25)
bds.m_CopperEdgeClearance = FromMM(0.3)
bds.m_MinSilkTextHeight = FromMM(0.6)
bds.m_MinSilkTextThickness = FromMM(0.08)
bds.m_SilkClearance = FromMM(0.0)
bds.m_SolderMaskToCopperClearance = 0
bds.m_SolderMaskMinWidth = 0
CL = 0.15            # net-to-net copper clearance used everywhere
ncls = bds.m_NetSettings.GetDefaultNetclass()
ncls.SetClearance(FromMM(CL))
ncls.SetTrackWidth(FromMM(0.2))
ncls.SetViaDiameter(FromMM(0.6))
ncls.SetViaDrill(FromMM(0.3))

NETS = {}
_base_count = {}
for name in sorted(set(PINNET.values())):
    item = pcbnew.NETINFO_ITEM(board, name)
    board.Add(item)
    NETS[name] = item
    base = name.rsplit("/", 1)[-1]
    _base_count[base] = _base_count.get(base, 0) + 1
for name in list(NETS):
    base = name.rsplit("/", 1)[-1]
    if base not in NETS and _base_count[base] == 1:
        NETS[base] = NETS[name]            # alias sheet-local nets by basename
GND = NETS["GND"]

def code(net):
    return net.GetNetCode()

REFS = {}
def place(ref, x, y, rot=0, side=None):
    """side=B: the footprint goes on the bottom, mirrored left-right about its own centre"""
    lib, name = FPMAP[ref]
    fp = pcbnew.FootprintLoad(str(FPDIR / f"{lib}.pretty"), name)
    assert fp, f"footprint {lib}:{name}"
    fp.SetReference(ref)
    value, sympath = COMPINFO[ref]
    fp.SetFPID(pcbnew.LIB_ID(lib, name))          # keep the library link for schematic parity
    fp.SetValue(value)
    fp.Value().SetVisible(False)
    fp.SetPath(pcbnew.KIID_PATH(sympath))
    fp.Reference().SetTextSize(pcbnew.VECTOR2I(FromMM(0.7), FromMM(0.7)))
    fp.Reference().SetTextThickness(FromMM(0.1))
    for pad in fp.Pads():
        num = pad.GetNumber()
        if (ref, num) in PINNET:
            pad.SetNet(NETS[PINNET[(ref, num)]])
    fp.SetOrientationDegrees(rot)
    fp.SetPosition(V(x, y))
    board.Add(fp)
    if side == B:
        fp.Flip(V(x, y), pcbnew.FLIP_DIRECTION_LEFT_RIGHT)
    REFS[ref] = fp
    return fp

def pads_of(ref, pin):
    return [p for p in REFS[ref].Pads() if p.GetNumber() == str(pin)]

def P(ref, pin):
    """pad centre in mm (first pad with that number)"""
    pos = pads_of(ref, pin)[0].GetPosition()
    return ToMM(pos.x), ToMM(pos.y)

def PB(ref, pin):
    """pad bounding box (x0, y0, x1, y1) in mm"""
    bb = pads_of(ref, pin)[0].GetBoundingBox()
    return ToMM(bb.GetLeft()), ToMM(bb.GetTop()), ToMM(bb.GetRight()), ToMM(bb.GetBottom())

def netof(ref, pin):
    return NETS[PINNET[(ref, str(pin))]]

# outline + mounting holes
# 2026-12-02 (Paul): the board grows a 2.5 mm tab on each long edge under the Pi, exactly as far as the
# Pi itself overhangs (so the robot gets no wider), to carry the Pi's four M2.5 mounting holes on
# standoffs. Before this the Pi was held by its 40-pin socket only. Pi position repeated here because
# the outline is drawn before the placement section (asserted equal to PIX, PIY there).
PI_X, PI_Y, PI_TAB = X0 + 58.5, Y0 + 30.0, 2.5
TX0, TX1 = PI_X - 3.5, PI_X + 26.5                 # Pi's short dimension: 30 mm
OUTLINE = [(X0, Y0), (TX0, Y0), (TX0, Y0 - PI_TAB), (TX1, Y0 - PI_TAB), (TX1, Y0), (X1, Y0),
           (X1, Y1), (TX1, Y1), (TX1, Y1 + PI_TAB), (TX0, Y1 + PI_TAB), (TX0, Y1), (X0, Y1)]
for (ax, ay), (bx, by) in zip(OUTLINE, OUTLINE[1:] + OUTLINE[:1]):
    seg = pcbnew.PCB_SHAPE(board, pcbnew.SHAPE_T_SEGMENT)
    seg.SetStart(V(ax, ay)); seg.SetEnd(V(bx, by))
    seg.SetLayer(pcbnew.Edge_Cuts); seg.SetWidth(FromMM(0.1))
    board.Add(seg)
# Pi Zero mounting holes: 58 x 23 mm pattern, 3.5 mm in from each edge of the 65 x 30 mm board
PI_HOLES = [(PI_X, PI_Y - 29.0), (PI_X + 23.0, PI_Y - 29.0), (PI_X, PI_Y + 29.0), (PI_X + 23.0, PI_Y + 29.0)]
# pillars: identical to PILLARS in ../rev_e/gen_pcb.py
PILLARS = [(X0 + 30.2, Y0 + 4.5), (X1 - 30.2, Y0 + 4.5), (X0 + 35.5, Y0 + 44.5), (X1 - 31.0, Y0 + 43.0)]
# lidar: two holes 46.80 mm apart, the third 31.92 mm away on their centre line (LD19 datasheet V2.5)
LIDAR_HOLES = [(X0 + 8.7, Y0 + 30.0), (X0 + 40.62, Y0 + 30.0 - 23.4), (X0 + 40.62, Y0 + 30.0 + 23.4)]
CAM_HOLES = [(X1 - 10.0, Y0 + 33.5), (X1 - 10.0, Y0 + 56.5)]
MOUNT = PILLARS + LIDAR_HOLES + CAM_HOLES + PI_HOLES
for i, (hx, hy) in enumerate(MOUNT):
    # lidar: M2 (STL-19P datasheet: 2.5 mm through holes with a 4.46 mm counterbore, so M2 screws); all others M2.5
    h = pcbnew.FootprintLoad(str(FPDIR / "MountingHole.pretty"), "MountingHole_2.2mm_M2" if (hx, hy) in LIDAR_HOLES else "MountingHole_2.7mm_M2.5")
    h.SetReference(f"H{i+1}")
    h.Reference().SetVisible(False)
    h.SetAttributes(pcbnew.FP_BOARD_ONLY | pcbnew.FP_EXCLUDE_FROM_BOM | pcbnew.FP_EXCLUDE_FROM_POS_FILES)
    h.SetPosition(V(hx, hy))
    board.Add(h)

def place_oriented(ref, x, y, rot, toward, pin="1", side=None):
    """place a two-pad part; turn it 180 degrees if `pin` is not the pad nearer to the point `toward`"""
    fp = place(ref, x, y, rot, side)
    other = [p for p in fp.Pads() if p.GetNumber() and p.GetNumber() != str(pin)][0].GetPosition()
    mine = pads_of(ref, pin)[0].GetPosition()
    d = lambda q: math.hypot(ToMM(q.x) - toward[0], ToMM(q.y) - toward[1])
    if d(mine) > d(other):
        fp.SetOrientationDegrees(fp.GetOrientationDegrees() + 180)
        fp.SetPosition(V(x, y))
    mine = pads_of(ref, pin)[0].GetPosition()
    other = [p for p in fp.Pads() if p.GetNumber() and p.GetNumber() != str(pin)][0].GetPosition()
    assert d(mine) < d(other), ref
    return fp

# ============================================================== placement ===
# Raspberry Pi Zero 2 W, face-up, header soldered underneath. Pi drawing (header along the top,
# pin 1 at the left end of the inner row) turned so the header is at x = PIX and the SD-card end
# is at the bottom edge: pin 1 lands at (PIX + 1.27, PIY + 24.13), pin 2 at (PIX - 1.27, same y).
PIX, PIY = X0 + 58.5, Y0 + 30.0
assert (PIX, PIY) == (PI_X, PI_Y)
def pi_pin(n):
    k = (n - 1) // 2
    return (round(PIX + (1.27 if n % 2 else -1.27), 4), round(PIY + 24.13 - 2.54 * k, 4))
for rot in (0, 90, 180, 270):
    fp_ = place("J2", *pi_pin(1), rot)
    if all(math.hypot(P("J2", n)[0] - pi_pin(n)[0], P("J2", n)[1] - pi_pin(n)[1]) < 0.01 for n in (1, 2, 39, 40)):
        break
    board.Remove(fp_)
else:
    raise AssertionError("socket footprint cannot match the Pi pin positions; use the mirrored footprint")

place("J4", X0 + 69.0, Y0 + 14.0, 90)        # ribbon to the main board (under the Pi)
place("J1", X0 + 64.0, Y0 + 52.0, 0)         # 12 V in (JST PH): pin 1 +12 V, pin 2 GND
RO = (X0 + 72.0, Y0 + 50.5)                  # 5 V regulator block, same arrangement as the main board's 3.3 V one
def rpt(u, v):
    return round(RO[0] + u, 4), round(RO[1] + v, 4)
for ref_, u_, v_, r_ in (("U1", 0, 0, 0), ("C1", 0, 3.0, 0), ("C4", 2.4, -3.1, 0), ("L1", 6.8, 0, 0),
                         ("C2", 11.2, 0, 270), ("C3", 13.2, 0, 270)):
    place(ref_, *rpt(u_, v_), r_)
place("C5", X0 + 63.8, Y0 + 57.6, 0)         # 47 uF next to the Pi's 5 V pins
place("J3", X0 + 51.5, Y0 + 27.75, 90)       # lidar (JST ZH), between the lidar and the Pi
place("JP1", X0 + 53.6, Y0 + 43.97, 0)       # lidar data -> Pi serial input (closed as made)
REFS["JP1"].SetAttributes(REFS["JP1"].GetAttributes() & ~pcbnew.FP_EXCLUDE_FROM_BOM)   # match the symbol; left out of the BOM by the fab script
place("J6", X0 + 93.73, Y0 + 6.0, 0)         # jumper header: odd pins (MCU side) left column
for ref_, y_ in (("J5", 38.0), ("J7", 46.5), ("J8", 55.0)):       # Qwiic sockets, mating over the right edge
    for rot in (90, 270):
        fp_ = place(ref_, X1 - 3.3, Y0 + y_, rot)
        if P(ref_, "MP")[0] > P(ref_, 1)[0]:
            break
        board.Remove(fp_)
    else:
        raise AssertionError(ref_)
place("R1", X1 - 10.5, Y0 + 7.0, 90)         # power LED
place("D1", X1 - 10.5, Y0 + 3.4, 90)

missing = sorted(set(FPMAP) - set(REFS))
assert not missing, f"unplaced: {missing}"
print(f"placed {len(REFS)} components, {len(NETS)} nets")

# ========================================================== routing grid ====
GR = 0.1
NX = int(round((X1 - X0) / GR)) + 1
NY = int(round((Y1 - Y0) / GR)) + 1
TW = 0.2                  # signal track width
VD, VH = 0.6, 0.3         # signal via
PVD, PVH = 0.8, 0.4       # power via
MARG = 0.02      # with 0.02 a track can still leave a 0.4 mm pitch pad between its neighbours
T_INF = CL + TW / 2 + MARG        # obstacle growth for a track centre line
V_INF = CL + VD / 2 + MARG        # obstacle growth for a signal-via centre
LAYERS = (F, B)
trk = {L: np.zeros((NY, NX), np.int32) for L in LAYERS}    # 0 free, n = net n only, -1 nobody
viam = {L: np.zeros((NY, NX), np.int32) for L in LAYERS}
holeblk = np.zeros((NY, NX), bool)
own = {L: np.zeros((NY, NX), np.int32) for L in LAYERS}    # copper item id
item_net = [0]
item_box = [None]
item_lay = {}       # item id -> copper layers it is on (missing = every layer)
parent = [0]

def find(a):
    while parent[a] != a:
        parent[a] = parent[parent[a]]
        a = parent[a]
    return a

def union(a, b):
    ra, rb = find(a), find(b)
    if ra != rb:
        parent[rb] = ra

def new_item(netcode, box=None):
    item_net.append(netcode)
    item_box.append(box)
    parent.append(len(parent))
    return len(parent) - 1

def _span(lo, hi, origin, n):
    a = max(0, int(math.ceil((lo - origin) / GR - 1e-6)))
    b = min(n - 1, int(math.floor((hi - origin) / GR + 1e-6)))
    return a, b

def _mark(arr, i0, i1, j0, j1, netcode, mask=None):
    if i1 < i0 or j1 < j0:
        return
    sub = arr[j0:j1 + 1, i0:i1 + 1]
    if netcode <= 0:
        new = np.full_like(sub, -1)
    else:
        new = np.where((sub == 0) | (sub == netcode), netcode, -1)
    if mask is None:
        sub[:] = new
    else:
        sub[mask] = new[mask]

def mark_rect(arr, x0, y0, x1, y1, netcode):
    i0, i1 = _span(x0, x1, X0, NX)
    j0, j1 = _span(y0, y1, Y0, NY)
    _mark(arr, i0, i1, j0, j1, netcode)

def mark_disc(arr, cx, cy, r, netcode):
    i0, i1 = _span(cx - r, cx + r, X0, NX)
    j0, j1 = _span(cy - r, cy + r, Y0, NY)
    if i1 < i0 or j1 < j0:
        return
    xs = X0 + np.arange(i0, i1 + 1) * GR
    ys = Y0 + np.arange(j0, j1 + 1) * GR
    mask = (xs[None, :] - cx) ** 2 + (ys[:, None] - cy) ** 2 <= r * r + 1e-9
    if arr.dtype == bool:
        arr[j0:j1 + 1, i0:i1 + 1] |= mask
    else:
        _mark(arr, i0, i1, j0, j1, netcode, mask)

PLANES = {}     # netcode -> (plane item id, [rects])
def in_plane(netcode, x, y):
    if netcode not in PLANES:
        return False
    return any(a <= x <= c and b <= y <= d for a, b, c, d in PLANES[netcode][1])

def claim(layer, x0, y0, x1, y1, netcode, item):
    """record copper ownership (for connectivity targets); merges with touching same-net items"""
    i0, i1 = _span(x0, x1, X0, NX)
    j0, j1 = _span(y0, y1, Y0, NY)
    if i1 < i0 or j1 < j0:
        return
    sub = own[layer][j0:j1 + 1, i0:i1 + 1]
    for other in np.unique(sub):
        if other and item_net[other] == netcode:
            union(item, int(other))
    sub[sub == 0] = item

def add_rect_copper(layers, x0, y0, x1, y1, netcode, item=None, own_box=None):
    for L in layers:
        mark_rect(trk[L], x0 - T_INF, y0 - T_INF, x1 + T_INF, y1 + T_INF, netcode)
        mark_rect(viam[L], x0 - V_INF, y0 - V_INF, x1 + V_INF, y1 + V_INF, netcode)
        if item:
            ob = own_box or (x0, y0, x1, y1)
            claim(L, *ob, netcode, item)

def add_hole(x, y, drill):
    mark_disc(holeblk, x, y, drill / 2 + 0.25 + PVH / 2 + MARG, 0)

# board edge + mounting holes
EDGE = 0.4
for L in LAYERS:
    for arr, inf in ((trk[L], TW / 2), (viam[L], VD / 2)):
        e = EDGE + inf
        mark_rect(arr, X0, Y0, X0 + e, Y1, -1); mark_rect(arr, X1 - e, Y0, X1, Y1, -1)
        mark_rect(arr, X0, Y0, X1, Y0 + e, -1); mark_rect(arr, X0, Y1 - e, X1, Y1, -1)
        for hx, hy in MOUNT:                           # screw head / spacer / pillar
            mark_disc(arr, hx, hy, 3.1 + inf, -1)

# ------------------------------------------------------- copper primitives ---
ADDED = []      # every track / via created, in order (lets a routing phase be rolled back)
def track(x1, y1, x2, y2, w, layer, net):
    t = pcbnew.PCB_TRACK(board)
    t.SetStart(V(x1, y1)); t.SetEnd(V(x2, y2))
    t.SetWidth(FromMM(w)); t.SetLayer(layer); t.SetNet(net)
    board.Add(t)
    ADDED.append(t)
    nc = code(net)
    it = new_item(nc, (min(x1, x2), min(y1, y2), max(x1, x2), max(y1, y2)))
    item_lay[it] = {layer}
    h = w / 2
    add_rect_copper((layer,), min(x1, x2) - h, min(y1, y2) - h, max(x1, x2) + h, max(y1, y2) + h,
                    nc, it, own_box=(min(x1, x2) - (h if y1 == y2 else 0) * 0, min(y1, y2),
                                     max(x1, x2), max(y1, y2)))
    # own the full width along the run (not the rounded end caps)
    if x1 == x2:
        claim(layer, x1 - h + 0.05, min(y1, y2), x1 + h - 0.05, max(y1, y2), nc, it)
    elif y1 == y2:
        claim(layer, min(x1, x2), y1 - h + 0.05, max(x1, x2), y1 + h - 0.05, nc, it)
    return it

def path(pts, w, layer, net):
    for a, b in zip(pts, pts[1:]):
        track(a[0], a[1], b[0], b[1], w, layer, net)

def bar(x0, y0, x1, y1, layer, net):
    """solid copper rectangle, drawn as one wide track (ends are rounded)"""
    w, h = x1 - x0, y1 - y0
    if w >= h:
        return track(x0 + h / 2, (y0 + y1) / 2, x1 - h / 2, (y0 + y1) / 2, h, layer, net)
    return track((x0 + x1) / 2, y0 + w / 2, (x0 + x1) / 2, y1 - w / 2, w, layer, net)

def via(x, y, net, size=VD, drill=VH):
    v = pcbnew.PCB_VIA(board)
    v.SetPosition(V(x, y))
    v.SetWidth(pcbnew.PADSTACK.ALL_LAYERS, FromMM(size)) if hasattr(pcbnew, "PADSTACK") else v.SetWidth(FromMM(size))
    v.SetDrill(FromMM(drill))
    v.SetLayerPair(F, B)
    v.SetNet(net)
    board.Add(v)
    ADDED.append(v)
    nc = code(net)
    it = new_item(nc, (x - 0.05, y - 0.05, x + 0.05, y + 0.05))
    r = size / 2
    for L in LAYERS:
        mark_disc(trk[L], x, y, r + T_INF, nc)
        mark_disc(viam[L], x, y, r + V_INF, nc)
        claim(L, x - r * 0.6, y - r * 0.6, x + r * 0.6, y + r * 0.6, nc, it)
    add_hole(x, y, drill)
    if in_plane(nc, x, y):
        union(it, PLANES[nc][0])
    return it

def zone(layer, net, pts, prio=0, name="", clearance=0.25, connect=None):
    z = pcbnew.ZONE(board)
    z.SetLayer(layer)
    z.SetNet(net)
    z.SetAssignedPriority(prio)
    z.SetZoneName(name)
    z.SetPadConnection(connect if connect is not None else pcbnew.ZONE_CONNECTION_THT_THERMAL)
    z.SetMinThickness(FromMM(0.2))
    z.SetThermalReliefGap(FromMM(0.25))
    z.SetThermalReliefSpokeWidth(FromMM(0.4))
    z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
    z.SetLocalClearance(FromMM(clearance))
    z.Outline().NewOutline()
    for px, py in pts:
        z.Outline().Append(FromMM(px), FromMM(py))
    board.Add(z)
    return z

def rect_pts(x0, y0, x1, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]

EI = 0.6     # plane inset from the board edge
# ------------------------------------------------------------- planes -------
zone(I1, GND, rect_pts(X0 + EI, Y0 + EI, X1 - EI, Y1 - EI), prio=0, name="gnd_plane")
gnd_item = new_item(code(GND))
PLANES[code(GND)] = (gnd_item, [(X0 + 1.0, Y0 + 1.0, X1 - 1.0, Y1 - 1.0)])
V5 = NETS["+5V"]
zone(I2, V5, rect_pts(X0 + EI, Y0 + EI, X1 - EI, Y1 - EI), prio=0, name="plane_+5V")
PLANES[code(V5)] = (new_item(code(V5)), [(X0 + 1.0, Y0 + 1.0, X1 - 1.0, Y1 - 1.0)])

# ------------------------------------------------- register all the pads ----
PAD_ITEM = {}
for fp in board.Footprints():
    for pad in fp.Pads():
        on = [L for L in LAYERS if pad.IsOnLayer(L)]
        bb = pad.GetBoundingBox()
        x0, y0, x1, y1 = ToMM(bb.GetLeft()), ToMM(bb.GetTop()), ToMM(bb.GetRight()), ToMM(bb.GetBottom())
        nc = pad.GetNetCode()
        if pad.HasHole():
            pos = pad.GetPosition()
            add_hole(ToMM(pos.x), ToMM(pos.y), ToMM(max(pad.GetDrillSize().x, pad.GetDrillSize().y)))
            if not on:      # NPTH: hole clearance is larger than copper clearance
                add_rect_copper(LAYERS, x0 - 0.15, y0 - 0.15, x1 + 0.15, y1 + 0.15, -1)
                continue
        if not on:
            continue
        if pad.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH:     # hole clearance is larger than copper clearance
            x0, y0, x1, y1 = x0 - 0.15, y0 - 0.15, x1 + 0.15, y1 + 0.15
        it = new_item(nc, (x0, y0, x1, y1)) if nc > 0 else None
        if it:
            item_lay[it] = set(on)
        # connectivity targets: stay inside the real pad shape (round THT pads, rounded SMD corners)
        sx = 0.16 * (x1 - x0) if pad.HasHole() else min(0.06, 0.2 * (x1 - x0))
        sy = 0.16 * (y1 - y0) if pad.HasHole() else min(0.06, 0.2 * (y1 - y0))
        add_rect_copper(on, x0, y0, x1, y1, nc if nc > 0 else -1, it,
                        own_box=(x0 + sx, y0 + sy, x1 - sx, y1 - sy))
        if it:
            PAD_ITEM[(fp.GetReference(), pad.GetNumber(), len(PAD_ITEM))] = it
            cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
            if pad.HasHole() and in_plane(nc, cx, cy):
                union(it, PLANES[nc][0])

def pad_item(ref, pin):
    for (r, p, _k), it in PAD_ITEM.items():
        if r == ref and p == str(pin):
            return it
    raise KeyError((ref, pin))

# ========================================================= power copper =====
def pvia(x, y, net):
    return via(x, y, net, PVD, PVH)

def fan(ref, pin, n=1, w=0.5):
    """drop n power vias right next to a pad (plane nets) and tie them in with a short stub"""
    net = netof(ref, pin)
    nc = code(net)
    done = 0
    for pad in pads_of(ref, pin):
        bb = pad.GetBoundingBox()
        x0, y0, x1, y1 = ToMM(bb.GetLeft()), ToMM(bb.GetTop()), ToMM(bb.GetRight()), ToMM(bb.GetBottom())
        r = PVD / 2
        cands = []
        for d in (0.2, 0.35, 0.5, 0.7, 0.9):
            off = r + d
            i0, i1 = _span(x0 - off, x1 + off, X0, NX)
            j0, j1 = _span(y0 - off, y1 + off, Y0, NY)
            for j in range(j0, j1 + 1):
                for i in range(i0, i1 + 1):
                    x, y = X0 + i * GR, Y0 + j * GR
                    dx = max(x0 - x, 0, x - x1); dy = max(y0 - y, 0, y - y1)
                    dist = math.hypot(dx, dy) if dx and dy else max(dx, dy)
                    if abs(dist - off) > 0.051:
                        continue
                    if not in_plane(nc, x, y):
                        continue
                    cands.append((d, abs(x - (x0 + x1) / 2) + abs(y - (y0 + y1) / 2), x, y, i, j))
        cands.sort()
        chosen = []
        for d, _m, x, y, i, j in cands:
            if done >= n:
                break
            if any(math.hypot(x - cx, y - cy) < PVD + 0.35 for cx, cy in chosen):
                continue
            ok = True
            for L in LAYERS:
                sub = viam[L][max(0, j - 1):j + 2, max(0, i - 1):i + 2]
                if not np.all((sub == 0) | (sub == nc)):
                    ok = False
            if not ok or holeblk[max(0, j - 1):j + 2, max(0, i - 1):i + 2].any():
                continue
            px, py = min(max(x, x0 + 0.1), x1 - 0.1), min(max(y, y0 + 0.1), y1 - 0.1)
            sw = min(w, x1 - x0, y1 - y0)
            lay = F if pad.IsOnLayer(F) else B
            t = pcbnew.PCB_TRACK(board)
            t.SetStart(V(px, py)); t.SetEnd(V(x, y)); t.SetWidth(FromMM(sw)); t.SetLayer(lay); t.SetNet(net)
            board.Add(t)
            it = new_item(nc, (min(px, x), min(py, y), max(px, x), max(py, y)))
            add_rect_copper((lay,), min(px, x) - sw / 2, min(py, y) - sw / 2,
                            max(px, x) + sw / 2, max(py, y) + sw / 2, nc)
            union(it, pad_item(ref, pin))
            union(pvia(x, y, net), it)
            chosen.append((x, y))
            done += 1
    if done < n:
        print(f"  fan {ref}.{pin}: only {done}/{n} vias")

# ========================================================= power copper =====
def reg_copper():
    vin, sw, bst = netof("U1", 3), netof("U1", 5), netof("U1", 6)
    p1, p2, p3, p4, p5, p6 = (P("U1", n) for n in range(1, 7))
    ci, cg = P("C1", 1), P("C1", 2)
    path([p3, (p3[0], ci[1]), ci], 0.4, F, vin)                      # IN -> input cap
    je = rpt(-2.4, 0)[0]
    path([p2, (je, p2[1]), (je, p3[1]), p3], TW, F, vin)             # EN tied to IN
    path([p4, (p4[0], cg[1]), cg], 0.4, F, GND)
    l1, l2 = P("L1", 1), P("L1", 2)
    track(p5[0], p5[1], l1[0], l1[1], 0.4, F, sw)                    # SW -> inductor
    b1, b2 = P("C4", 1), P("C4", 2)
    yl = rpt(0, -1.4)[1]
    track(b2[0], b2[1], b2[0], p5[1], 0.3, F, sw)                    # boot cap, SW side, down onto the SW track
    path([p6, (p6[0], b1[1]), b1], 0.25, F, bst)
    fy = rpt(0, -4.3)[1]
    path([p1, (p1[0], fy), (l2[0], fy), (l2[0], yl)], TW, F, V5)     # FB senses at the inductor
    o1, o2 = P("C2", 1), P("C3", 1)
    track(l2[0], o1[1], o2[0], o1[1], 0.6, F, V5)                    # output caps
    fan("C2", 1, 2); fan("C3", 1, 2)                                 # into the +5V plane
    fan("C1", 2, 2); fan("C2", 2, 1); fan("C3", 2, 1)
    # 12 V from the input connector to the input cap
    j = P("J1", 1)
    yv = round(ci[1] + 1.9, 4)
    path([j, (j[0], yv), (ci[0], yv), ci], 0.5, F, vin)
reg_copper()
fan("C5", 1, 2); fan("C5", 2, 2)
for n in (2, 4):                         # the Pi's 5 V pins are through-hole pads in the +5V plane already
    assert find(pad_item("J2", n)) == find(PLANES[code(V5)][0])

def reserve(ref, length):
    fp = REFS[ref]
    c = fp.GetPosition()
    cx, cy = ToMM(c.x), ToMM(c.y)
    for pad in fp.Pads():
        nc = pad.GetNetCode()
        if nc <= 0 or pad.GetNetname().startswith("unconnected-"):
            continue
        lay = F if pad.IsOnLayer(F) else B
        bb = pad.GetBoundingBox()
        x0, y0, x1, y1 = ToMM(bb.GetLeft()), ToMM(bb.GetTop()), ToMM(bb.GetRight()), ToMM(bb.GetBottom())
        px, py = (x0 + x1) / 2, (y0 + y1) / 2
        if (x1 - x0) >= (y1 - y0):
            a, b_ = (x1, x1 + length) if px > cx else (x0 - length, x0)
            box = (a, py, b_, py)
        else:
            a, b_ = (y1, y1 + length) if py > cy else (y0 - length, y0)
            box = (px, a, px, b_)
        mark_rect(trk[lay], box[0] - T_INF, box[1] - T_INF, box[2] + T_INF, box[3] + T_INF, nc)
        for L in LAYERS:
            mark_rect(viam[L], box[0] - 0.05, box[1] - V_INF, box[2] + 0.05, box[3] + V_INF, -1)
reserve("J4", 0.5)

# join hand-placed copper that physically touches (same net, touching outlines), so the
# router does not treat an off-grid corner or a via on a track as a separate island
_by_net = {}
for i in range(1, len(parent)):
    if item_box[i]:
        _by_net.setdefault(item_net[i], []).append(i)
for nc_, ids in _by_net.items():
    for a_i, ia in enumerate(ids):
        ax0, ay0, ax1, ay1 = item_box[ia]
        for ib in ids[a_i + 1:]:
            bx0, by0, bx1, by1 = item_box[ib]
            if ia in item_lay and ib in item_lay and not (item_lay[ia] & item_lay[ib]):
                continue                    # same place, different layers: not touching
            if ax0 - 0.02 <= bx1 and bx0 - 0.02 <= ax1 and ay0 - 0.02 <= by1 and by0 - 0.02 <= ay1:
                union(ia, ib)

print(f"power copper done: {len(item_net)} copper items")

import os, time
STAGE = os.environ.get("STAGE", "all")
def finish():
    pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    pcbnew.SaveBoard(str(PCB), board)
    print("saved", PCB)
if STAGE == "place":
    finish()
    sys.exit(0)
# ================================================================ router ====
DIRS = ((1, 0), (-1, 0), (0, 1), (0, -1))
TEMP_BLOCK = []
VIA_COST, TURN_COST, B_BIAS = 28, 3, 0
HW = 1.6            # heuristic weight (>1 = greedier, faster)
NODE_CAP = 600000
BIG_CAP = 4000000
fails = []

def roots_array():
    return np.array([find(i) for i in range(len(parent))], np.int32)

def route(netcode, src_root, margin, allow_copper=True, allow_plane=True, cap=None):
    net = board.FindNet(netcode)
    roots = roots_array()
    inet = np.array(item_net, np.int32)
    # window
    boxes = [item_box[i] for i in range(1, len(parent)) if roots[i] == src_root and item_box[i]]
    tboxes = [item_box[i] for i in range(1, len(parent))
              if inet[i] == netcode and roots[i] != src_root and item_box[i]]
    plane_root = find(PLANES[netcode][0]) if netcode in PLANES else None
    use_plane = allow_plane and plane_root is not None and plane_root != src_root
    use_copper = allow_copper and bool(tboxes)
    if not use_plane and not use_copper:
        return None
    sx0 = min(b[0] for b in boxes); sy0 = min(b[1] for b in boxes)
    sx1 = max(b[2] for b in boxes); sy1 = max(b[3] for b in boxes)
    wx0, wy0, wx1, wy1 = sx0, sy0, sx1, sy1
    if use_copper and not use_plane:
        tx0 = min(b[0] for b in tboxes); ty0 = min(b[1] for b in tboxes)
        tx1 = max(b[2] for b in tboxes); ty1 = max(b[3] for b in tboxes)
        # aim at the nearest target box only
        best = min(tboxes, key=lambda b: max(b[0] - sx1, sx0 - b[2], 0) + max(b[1] - sy1, sy0 - b[3], 0))
        wx0, wy0, wx1, wy1 = min(wx0, best[0]), min(wy0, best[1]), max(wx1, best[2]), max(wy1, best[3])
    i0, i1 = _span(wx0 - margin, wx1 + margin, X0, NX)
    j0, j1 = _span(wy0 - margin, wy1 + margin, Y0, NY)
    w, h = i1 - i0 + 1, j1 - j0 + 1
    sl = (slice(j0, j1 + 1), slice(i0, i1 + 1))
    ok = [((trk[L][sl] == 0) | (trk[L][sl] == netcode)) for L in LAYERS]
    vok = np.ones((h, w), bool)
    for L in LAYERS:
        vok &= (viam[L][sl] == 0) | (viam[L][sl] == netcode)
    vok &= ~holeblk[sl]
    for bx0, by0, bx1, by1 in TEMP_BLOCK:        # phase-specific keep-out
        a0, a1 = _span(bx0, bx1, X0 + i0 * GR, w)
        c0, c1 = _span(by0, by1, Y0 + j0 * GR, h)
        if a1 >= a0 and c1 >= c0:
            for o in ok:
                o[c0:c1 + 1, a0:a1 + 1] = False
            vok[c0:c1 + 1, a0:a1 + 1] = False
    src = [(roots[own[L][sl]] == src_root) & (own[L][sl] > 0) for L in LAYERS]
    tgt = [np.zeros((h, w), bool) for _ in LAYERS]
    if use_copper:
        for k, L in enumerate(LAYERS):
            o = own[L][sl]
            tgt[k] = (o > 0) & (inet[o] == netcode) & (roots[o] != src_root)
            if plane_root is not None and not use_plane:
                tgt[k] &= True
    pv = np.zeros((h, w), bool)
    if use_plane:
        xs = X0 + np.arange(i0, i1 + 1) * GR
        ys = Y0 + np.arange(j0, j1 + 1) * GR
        for a, b, c, d in PLANES[netcode][1]:
            pv |= ((xs[None, :] >= a) & (xs[None, :] <= c) & (ys[:, None] >= b) & (ys[:, None] <= d))
        pv &= vok
        # keep the via off the source copper (no via-in-pad)
        near = np.zeros((h, w), bool)
        for bx0, by0, bx1, by1 in boxes:
            a0, a1 = _span(bx0 - VD / 2 - 0.1, bx1 + VD / 2 + 0.1, X0 + i0 * GR, w)
            c0, c1 = _span(by0 - VD / 2 - 0.1, by1 + VD / 2 + 0.1, Y0 + j0 * GR, h)
            near[c0:c1 + 1, a0:a1 + 1] = True
        pv &= ~near
    okb = [o.tobytes() for o in ok]
    vokb = vok.tobytes()
    tgb = [t.tobytes() for t in tgt]
    pvb = pv.tobytes()
    # heuristic box
    if use_plane or not use_copper:
        hb = None
    else:
        hb = (int(round((best[0] - X0) / GR)) - i0, int(round((best[1] - Y0) / GR)) - j0,
              int(round((best[2] - X0) / GR)) - i0, int(round((best[3] - Y0) / GR)) - j0)
    def hfun(i, j):
        if hb is None:
            return 0
        return max(hb[0] - i, i - hb[2], 0) + max(hb[1] - j, j - hb[3], 0)
    heap = []
    best_cost = {}
    came = {}
    wh = w * h
    for k in range(2):
        js, is_ = np.nonzero(src[k] & ok[k])
        for j, i in zip(js.tolist(), is_.tolist()):
            st = ((j * w + i) * 2 + k) * 5 + 4
            best_cost[st] = 0
            came[st] = -1
            heap.append((HW * hfun(i, j), 0, st))
    if not heap:
        return None
    heapq.heapify(heap)
    goal = None
    goal_via = False
    pops = 0
    okF, okB = okb
    while heap:
        f, cst, st = heapq.heappop(heap)
        if best_cost[st] < cst:
            continue
        pops += 1
        if pops > (cap or NODE_CAP):
            break
        d = st % 5
        rest = st // 5
        k = rest & 1
        idx = rest >> 1
        if came[st] != -1 and tgb[k][idx]:
            goal = st
            break
        if pvb[idx]:
            goal = st
            goal_via = True
            break
        j, i = divmod(idx, w)
        okk = okB if k else okF
        for nd in range(4):
            if nd == 0:
                if i + 1 >= w: continue
                nidx = idx + 1; ni, nj = i + 1, j
            elif nd == 1:
                if i == 0: continue
                nidx = idx - 1; ni, nj = i - 1, j
            elif nd == 2:
                if j + 1 >= h: continue
                nidx = idx + w; ni, nj = i, j + 1
            else:
                if j == 0: continue
                nidx = idx - w; ni, nj = i, j - 1
            if not okk[nidx]:
                continue
            ncst = cst + 1 + (TURN_COST if d != 4 and d != nd else 0)
            nst = (nidx * 2 + k) * 5 + nd
            if ncst < best_cost.get(nst, 1 << 30):
                best_cost[nst] = ncst
                came[nst] = st
                heapq.heappush(heap, (ncst + HW * hfun(ni, nj), ncst, nst))
        if vokb[idx] and (okF if k else okB)[idx]:
            nst = (idx * 2 + (1 - k)) * 5 + 4
            ncst = cst + VIA_COST
            if ncst < best_cost.get(nst, 1 << 30):
                best_cost[nst] = ncst
                came[nst] = st
                heapq.heappush(heap, (ncst + HW * hfun(i, j), ncst, nst))
    if goal is None:
        return None
    # walk back
    cells = []
    st = goal
    while st != -1:
        rest = st // 5
        k = rest & 1
        j, i = divmod(rest >> 1, w)
        cells.append((k, X0 + (i + i0) * GR, Y0 + (j + j0) * GR))
        st = came[st]
    cells.reverse()
    new_items = []
    run_start = cells[0]
    prev = cells[0]
    def flush(a, b):
        if a[1] != b[1] or a[2] != b[2]:
            new_items.append(track(a[1], a[2], b[1], b[2], TW, LAYERS[a[0]], net))
    for cur in cells[1:]:
        if cur[0] != prev[0]:                       # layer change
            flush(run_start, prev)
            new_items.append(via(prev[1], prev[2], net))
            run_start = cur
        elif (cur[1] != run_start[1]) and (cur[2] != run_start[2]):   # corner
            flush(run_start, prev)
            run_start = prev
        prev = cur
    flush(run_start, prev)
    if goal_via:
        new_items.append(via(prev[1], prev[2], net))
    for it in new_items:
        union(it, src_root)
    # the run's far end touches the target copper
    if not goal_via:
        rest = goal // 5
        k = rest & 1
        j, i = divmod(rest >> 1, w)
        t_it = int(own[LAYERS[k]][j + j0, i + i0])
        if t_it:
            union(t_it, src_root)
    return True

def connect_net(netcode, prefer_plane=True, plane_margins=(2.0, 6.0, 15.0)):
    """join every copper island of a net"""
    guard = 0
    dead = set()
    while guard < 400:
        guard += 1
        roots = roots_array()
        comps = {}
        for i in range(1, len(parent)):
            if item_net[i] == netcode:
                comps.setdefault(int(roots[i]), []).append(i)
        plane_root = find(PLANES[netcode][0]) if netcode in PLANES else None
        cand = [r for r in comps if r != plane_root and r not in dead]
        if len(comps) <= 1 or not cand:
            break
        # smallest island first
        def size(r):
            return sum((item_box[i][2] - item_box[i][0] + 0.1) * (item_box[i][3] - item_box[i][1] + 0.1)
                       for i in comps[r] if item_box[i])
        src = min(cand, key=size)
        done = None
        if plane_root is not None and prefer_plane and plane_root != src:
            for margin in plane_margins:
                done = route(netcode, src, margin, allow_copper=False)
                if done:
                    break
            if not done:
                done = route(netcode, src, 8.0, allow_plane=False)
        else:
            global HW
            for margin, cap, hw in ((4.0, None, 1.6), (12.0, None, 1.6), (30.0, BIG_CAP, 1.8),
                                    (170.0, 30000000, 2.0)):       # last resort: whole board
                HW = hw
                done = route(netcode, src, margin, allow_plane=False, cap=cap)
                if done:
                    break
            HW = 1.6
        if not done:
            dead.add(src)
            name = board.FindNet(netcode).GetNetname()
            b = [item_box[i] for i in comps[src] if item_box[i]][0]
            fails.append((name, round(b[0], 1), round(b[1], 1)))
    # an island that could not reach out may still have been reached from the other side
    plane_root = find(PLANES[netcode][0]) if netcode in PLANES else None
    left = {find(i) for i in range(1, len(parent)) if item_net[i] == netcode} - {plane_root}
    if len(left) <= (0 if plane_root is not None else 1):
        name = board.FindNet(netcode).GetNetname()
        fails[:] = [f for f in fails if f[0] != name]
    else:
        print(f"  ROUTE FAIL {board.FindNet(netcode).GetNetname()}: {len(left)} islands left")

seen = set()
def run(pred, **kw):
    for name in sorted(NETS):
        nc = code(NETS[name])
        if nc in seen or not pred(name.rsplit("/", 1)[-1]):
            continue
        seen.add(nc)
        connect_net(nc, **kw)

_t0 = time.time()
def lap(msg):
    print(f"[{time.time() - _t0:6.1f}s] {msg}", flush=True)
def snapshot():
    return ({L: trk[L].copy() for L in LAYERS}, {L: viam[L].copy() for L in LAYERS},
            holeblk.copy(), {L: own[L].copy() for L in LAYERS},
            list(item_net), list(item_box), list(parent), len(ADDED), len(fails))

def restore(snap):
    t_, v_, h_, o_, inet_, ibox_, par_, nadd, nfail = snap
    for L in LAYERS:
        trk[L][:] = t_[L]; viam[L][:] = v_[L]; own[L][:] = o_[L]
    holeblk[:] = h_
    item_net[:] = inet_; item_box[:] = ibox_; parent[:] = par_
    for obj in ADDED[nadd:]:
        board.Remove(obj)
    del ADDED[nadd:]
    del fails[nfail:]

def phase(names, label, tries=10, keepout=()):
    tries = int(os.environ.get("TRIES", tries))
    """route a group of nets; if any fail, roll back and retry with the failed ones first"""
    order = []
    for n in names:
        if n in NETS and code(NETS[n]) not in seen:
            seen.add(code(NETS[n]))
            order.append(n)
    for attempt in range(tries):
        snap = snapshot()
        failed = []
        TEMP_BLOCK[:] = list(keepout)
        for name in order:
            nf = len(fails)
            connect_net(code(NETS[name]))
            if len(fails) > nf:
                failed.append(name)
        TEMP_BLOCK[:] = []
        lap(f"{label}: attempt {attempt + 1}, {len(failed)} failed {failed}")
        if not failed or attempt == tries - 1:
            return not failed
        restore(snap)
        order = failed + [n for n in order if n not in failed]
def link(ref, pin, margin=3.0):
    """join one pad to the nearest copper of its net (not to the plane)"""
    route(code(netof(ref, pin)), find(pad_item(ref, pin)), margin, allow_plane=False)

_t0 = time.time()
run(lambda n: n in ("SW", "BST", "VIN12"))
run(lambda n: n in ("+5V",), plane_margins=(2.0, 6.0, 15.0, 30.0))
lap("power routed")
SIG = [n for n in sorted(NETS) if n not in ("GND", "+5V", "SW", "BST", "VIN12") and not n.startswith("unconnected-")]
phase(SIG, "signals", tries=6)
run(lambda n: n == "GND")
run(lambda n: not n.startswith("unconnected-"))
lap(f"routing done, {len(fails)} failures")
for f_ in fails:
    print("  ROUTE FAIL", f_)

# ================================================== pours, silk, fill =======
zone(F, GND, rect_pts(X0 + EI, Y0 + EI, X1 - EI, Y1 - EI), prio=0, name="gnd_top",
     clearance=0.3, connect=pcbnew.ZONE_CONNECTION_NONE)
zone(B, GND, rect_pts(X0 + EI, Y0 + EI, X1 - EI, Y1 - EI), prio=0, name="gnd_bot",
     clearance=0.3, connect=pcbnew.ZONE_CONNECTION_NONE)

def text(s, x, y, size=1.0, layer=pcbnew.F_SilkS, rot=0):
    t = pcbnew.PCB_TEXT(board)
    t.SetText(s)
    t.SetPosition(V(x, y))
    t.SetLayer(layer)
    t.SetTextSize(pcbnew.VECTOR2I(FromMM(size), FromMM(size)))
    t.SetTextThickness(FromMM(size * 0.15))
    if rot:
        t.SetTextAngleDegrees(rot)
    board.Add(t)

def silk_line(x1, y1, x2, y2):
    s_ = pcbnew.PCB_SHAPE(board, pcbnew.SHAPE_T_SEGMENT)
    s_.SetStart(V(x1, y1)); s_.SetEnd(V(x2, y2)); s_.SetLayer(pcbnew.F_SilkS); s_.SetWidth(FromMM(0.15))
    board.Add(s_)

for ref_ in REFS:
    if ref_[0] == "J":
        REFS[ref_].Reference().SetVisible(False)
# lidar outline (54.0 x 46.3 mm with its plate) and Pi outline, clipped to the board
lx0, lx1, ly0, ly1 = X0 + 1.5, X0 + 47.8, Y0 + 3.0, Y0 + 57.0
for a_ in ((lx0, ly0, lx1, ly0), (lx1, ly0, lx1, ly1), (lx1, ly1, lx0, ly1), (lx0, ly1, lx0, ly0)):
    silk_line(*a_)
text("LIDAR", X0 + 24.0, Y0 + 30.0, 2.0)
text("on 6 mm spacers", X0 + 24.0, Y0 + 34.0, 1.0)
for x_ in (PIX - 3.5, PIX + 26.5):
    silk_line(x_, Y0 + 0.8, x_, Y1 - 0.8)      # Pi outline (its ends are the tab edges)
text("RASPBERRY PI ZERO 2 W", PIX + 14.0, Y0 + 30.0, 1.2, rot=90)
text("SD card end", PIX + 11.5, Y1 - 1.6, 0.8)
text("camera end", PIX + 11.5, Y0 + 1.6, 0.8)
text("1", PIX + 3.0, PIY + 24.13, 0.8)
text("nanobot deck rev A", X0 + 24.0, Y1 - 1.6, 0.9)
text("FRONT", X1 - 4.5, Y0 + 30.5, 0.9, rot=90)
text("12V", X0 + 65.0, Y0 + 48.9, 0.7)
text("MAIN", X0 + 69.0, Y0 + 17.6, 0.7)
text("LIDAR", X0 + 51.5, Y0 + 35.0, 0.6)
text("MCU  PI", X0 + 95.0, Y0 + 3.6, 0.7)
text("PI", X1 - 8.6, Y0 + 38.0, 0.6); text("MCU", X1 - 9.0, Y0 + 46.5, 0.6); text("MCU", X1 - 9.0, Y0 + 55.0, 0.6)
HOLE_LABELS = [(xy, "PILLAR") for xy in PILLARS] + [(xy, "LIDAR") for xy in LIDAR_HOLES] + [(xy, "CAM") for xy in CAM_HOLES]
PI_LABELS = [((hx_, hy_ + (0 if hy_ < PIY else -6.6)), "PI") for hx_, hy_ in PI_HOLES]   # label on the board side of each hole
HOLE_LABELS += PI_LABELS
for (hx_, hy_), s_ in HOLE_LABELS:           # say what each hole is for
    text(s_, hx_, hy_ + 3.3, 0.6)

pcbnew.ZONE_FILLER(board).Fill(board.Zones())
pcbnew.SaveBoard(str(PCB), board)
print("saved", PCB)
sys.exit(1 if fails else 0)
