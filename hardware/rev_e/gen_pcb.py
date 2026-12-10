#!/usr/bin/env python3
"""Generate the nanobot main-board printed-circuit-board layout (pdb.kicad_pcb).

4-layer board, 100 x 60 mm, parts on both sides, built with the pcbnew API from the
schematic netlist.

  F.Cu    most components, power copper (wide tracks), signal routing
  In1.Cu  solid GND plane
  In2.Cu  power planes: rail A (left end), rail B (right end), +3V3 (centre and top
          middle), VIN (bottom middle plus one lane up to each regulator)
  B.Cu    signal routing, GND pour, and the small parts that did not fit on top:
          buffer pull-down arrays, 3.3 V regulator, INA226, IMU, TVS, gate clamp

Floor plan (page mm; board x 100..200, y 100..160). The power section is
point-symmetric about the board centre.

  corner 1 (top-left)     J101-J103 + J113      corner 2 (top-right)    J104-J106 + J114
  corner 3 (bottom-left)  J107-J109 + J115      corner 4 (bottom-right) J110-J112 + J116
  left end      = BACK of the robot. On the back edge: USB-C, 12 V jack; behind them the
                SWD header, fuse, reverse-polarity FET, shunt, bulk capacitor; below, buffer U7
  right end     = FRONT. buffer U8, below it buck B (rail B: both right corners)
  top middle    RESET/BOOT, Qwiic; 3.3 V regulator underneath
  centre        STM32G474, crystal
  bottom middle buck A (rail A: both left corners), laid out as one strip

Placement, all high-current copper, the MCU power pins, the buffer blocks and the
3.3 V regulator are explicit. Everything else is routed by the grid router at the
bottom of this file.

Regenerating OVERWRITES any manual layout edits.
Verify with:  kicad-cli pcb drc --schematic-parity --severity-all pdb.kicad_pcb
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
import os
if not os.environ.get("NONET"):         # parallel seed searches reuse the netlist already on disk
    subprocess.run(["kicad-cli", "sch", "export", "netlist", "--format", "kicadsexpr",
                    "-o", str(HERE / "pdb.net"), str(HERE / "pdb.kicad_sch")],
                   check=True, capture_output=True)
NETTEXT = (HERE / "pdb.net").read_text()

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


# 2026-12-03: the schematic now has U10 as the adjustable AP63200 with R68 / R69 / C99. That change was made on
# the routed board by swap_u10_adjustable.py and has NOT been ported into this generator (u10_copper still wires
# FB straight to +3V3 and nothing places the three new parts). Regenerating would overwrite the ordered board.
if ("R68", "1") in PINNET and not os.environ.get("OUT"):
    sys.exit("gen_pcb.py: not updated for the adjustable U10 (see swap_u10_adjustable.py). "
             "Refusing to overwrite pdb.kicad_pcb; set OUT=<other file> to experiment.")

# ------------------------------------------------------------------ board ---
X0, Y0, X1, Y1 = 100.0, 100.0, 200.0, 160.0
PCB = Path(os.environ.get("OUT", HERE / "pdb.kicad_pcb"))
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
rect = pcbnew.PCB_SHAPE(board, pcbnew.SHAPE_T_RECT)
rect.SetStart(V(X0, Y0)); rect.SetEnd(V(X1, Y1))
rect.SetLayer(pcbnew.Edge_Cuts); rect.SetWidth(FromMM(0.1))
board.Add(rect)
HOLES = [(X0 + 4.0, Y0 + 4.0), (X1 - 4.0, Y0 + 4.0), (X0 + 4.0, Y1 - 4.0), (X1 - 4.0, Y1 - 4.0)]
for i, (hx, hy) in enumerate(HOLES):
    # Hip-servo screws. 3.0 mm, the size on the hip plate the robot uses now (Paul, 2026-11-29: "the screws
    # fit perfectly"); rev D's 2.2 mm holes were too small. HIP_KEEP is the copper-free radius around each
    # hole on every layer: 0.75 mm of bare board beyond the hole wall (rev D had 0.25 mm).
    h = pcbnew.FootprintLoad(str(FPDIR / "MountingHole.pretty"), "MountingHole_3mm")
    h.SetReference(f"H{i+1}")
    h.Reference().SetVisible(False)
    h.SetAttributes(pcbnew.FP_BOARD_ONLY | pcbnew.FP_EXCLUDE_FROM_BOM | pcbnew.FP_EXCLUDE_FROM_POS_FILES)
    h.SetPosition(V(hx, hy))
    board.Add(h)

HIP_HOLE_D, HIP_KEEP = 3.0, 2.25
for hx, hy in HOLES:                      # no pour, track or via inside HIP_KEEP, all copper layers
    ka = pcbnew.ZONE(board)
    ka.SetIsRuleArea(True)
    ka.SetDoNotAllowCopperPour(True); ka.SetDoNotAllowTracks(True); ka.SetDoNotAllowVias(True)
    ka.SetDoNotAllowPads(False); ka.SetDoNotAllowFootprints(False)
    ka.SetLayerSet(pcbnew.LSET.AllCuMask(4))
    ka.SetZoneName("hip_hole_keepout")
    ol = ka.Outline(); ol.NewOutline()
    for k in range(48):
        ol.Append(FromMM(hx + HIP_KEEP * math.cos(2 * math.pi * k / 48)), FromMM(hy + HIP_KEEP * math.sin(2 * math.pi * k / 48)))
    board.Add(ka)

# sensor-deck pillars (M2.5): the deck board uses the same four positions
PILLARS = [(X0 + 30.2, Y0 + 4.5), (X1 - 30.2, Y0 + 4.5), (X0 + 35.5, Y0 + 44.5), (X1 - 31.0, Y0 + 43.0)]
for i, (hx, hy) in enumerate(PILLARS):
    h = pcbnew.FootprintLoad(str(FPDIR / "MountingHole.pretty"), "MountingHole_2.7mm_M2.5")
    h.SetReference(f"H{i+5}")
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
class Frame:
    """local (u, v) frame: sg = +1 as drawn, sg = -1 rotated 180 degrees about the origin"""
    def __init__(self, ox, oy, sg):
        self.ox, self.oy, self.sg = ox, oy, sg
    def pt(self, u, v):
        return round(self.ox + self.sg * u, 4), round(self.oy + self.sg * v, 4)
    def x(self, u):
        return round(self.ox + self.sg * u, 4)
    def y(self, v):
        return round(self.oy + self.sg * v, 4)
    def rot(self, r):
        return (r + (180 if self.sg < 0 else 0)) % 360
    def lo(self, box, axis):          # edge of a bounding box at the low-u (axis 0) / low-v (1) side
        return box[axis] if self.sg > 0 else box[axis + 2]
    def hi(self, box, axis):
        return box[axis + 2] if self.sg > 0 else box[axis]

# ---- the four corners: three leg headers + one AUX header, 10 uF at the end of the row
CORNERS = [  # (rail, x sign, y sign, servo numbers [3 leg + 1 aux], group index)
    ("+5V_SA", +1, +1, [1, 2, 3, 13], 0),
    ("+5V_SB", -1, +1, [4, 5, 6, 14], 1),
    ("+5V_SA", +1, -1, [7, 8, 9, 15], 2),
    ("+5V_SB", -1, -1, [10, 11, 12, 16], 3),
]
HDR_D = (10.0, 15.08, 20.16, 25.24)   # header distance from the short board edge (AUX last)
HDR_E = 8.5                      # pin 1 (PWM) row distance from the long edge; +5V at 5.96, GND at 3.42
def corner_xy(xs, ys):
    return (lambda d: round(X0 + d if xs > 0 else X1 - d, 4),
            lambda e: round(Y0 + e if ys > 0 else Y1 - e, 4))
for rail, xs, ys, nums, gi in CORNERS:
    cx, cy = corner_xy(xs, ys)
    top = ys > 0
    for k, n in enumerate(nums):
        place(f"J1{n:02d}", cx(HDR_D[k]), cy(HDR_E), 180 if top else 0)
        REFS[f"J1{n:02d}"].Reference().SetVisible(False)   # the silkscreen carries the servo number
    # 10uF underneath, between the last two header columns, rail pad at the +5V row
    place_oriented(f"C7{gi+4}", cx(22.7), cy(4.69), 90, (cx(22.7), cy(5.96)), side=B)

# ---- foot-contact headers at the short edges next to each corner (pin 1 signal, pin 2 GND)
def place_hdr2(ref, p1, p2):
    for rot in (0, 90, 180, 270):
        fp = place(ref, p1[0], p1[1], rot)
        q = P(ref, 2)
        if abs(q[0] - p2[0]) < 0.01 and abs(q[1] - p2[1]) < 0.01:
            return fp
        board.Remove(fp)
    raise AssertionError(ref)
place_hdr2("J11", (X0 + 2.1, Y0 + 9.2), (X0 + 2.1, Y0 + 11.74))        # corner 1 (0.2 mm further from the 3 mm hip hole)
place_hdr2("J12", (X1 - 4.84, Y0 + 10.0), (X1 - 2.3, Y0 + 10.0))       # corner 2
place_hdr2("J13", (X0 + 4.84, Y1 - 10.0), (X0 + 2.3, Y1 - 10.0))       # corner 3
place_hdr2("J14", (X1 - 2.1, Y1 - 9.2), (X1 - 2.1, Y1 - 11.74))        # corner 4

# ---- buck converters. B sits at the right end (lower part) as one block. A is a strip along
# the bottom edge between the two lower corners (the back edge belongs to the connectors):
# polymer, 47 uF, inductor, diode, then the IC with its small parts in the same local frame as B.
BUCK_B = Frame(X1 - 30.6, Y1 - 36.0, 1)
BUCK_A = Frame(X0 + 75.0, Y0 + 70.7, -1)        # frame of buck A's IC group only (rotated 180 degrees)

def place_buck_ic(idx, f, du=0.0):
    """regulator IC, input caps, boot cap and the small-signal parts; du shifts the COMP / FB parts"""
    b = 10 * (idx + 1)
    def at(ref, u, v, rot=0):
        place(ref, *f.pt(u, v), f.rot(rot))
    at(f"U{2+idx}", 11.0, 17.0, 0)
    at(f"C{b}", 4.72, 16.36, 180)       # 10uF in, VIN pad toward the IC
    at(f"C{b+1}", 4.72, 14.2, 180)      # 100nF in
    at(f"C{b+2}", 13.6, 13.2, 0)        # boot cap
    at(f"R{b}", 4.7, 20.9, 0)           # RT
    at(f"R{b+1}", 11.6 + du, 21.0, 0)   # Rz (COMP)
    at(f"C{b+3}", 15.0 + du, 21.0, 0)   # Cz
    at(f"C{b+4}", 11.6 + du, 22.8, 0)   # Cp
    at(f"R{b+2}", 15.6 + du, 24.6, 180) # FB top (rail sense)
    at(f"R{b+3}", 11.6 + du, 24.6, 0)   # FB bottom

def place_monitor(idx, shunt_xy, reg_toward, ina_xy, cap_xy, rail_end):
    """rail current monitor, bottom side: shunt (pad 1 = regulator side), INA226, its 100 nF"""
    b = 10 * (idx + 1)
    place_oriented(f"R{b+5}", *shunt_xy, 90, reg_toward, side=B)
    for rot_ in (0, 180):               # pins 6-10 must face the shunt, pin 10 (IN+) at the servo-rail end
        fp_ = place(f"U{13+idx}", *ina_xy, rot_, B)
        p10_, p6_, p1_ = P(f"U{13+idx}", 10), P(f"U{13+idx}", 6), P(f"U{13+idx}", 1)
        sx_, sy_ = rail_end
        if abs(p10_[0] - sx_) < abs(p1_[0] - sx_) and abs(p10_[1] - sy_) < abs(p6_[1] - sy_):
            break
        board.Remove(fp_)
    else:
        raise AssertionError("INA226 orientation")
    place(f"C{b+8}", *cap_xy, 0, B)

# buck B: the original block
_f = BUCK_B
place_buck_ic(1, _f)
place("L2", *_f.pt(22.9, 7.6), _f.rot(90))
place("D12", *_f.pt(22.9, 19.95), _f.rot(270))   # catch diode, K toward the inductor
place("C27", *_f.pt(5.0, 5.8), _f.rot(270))      # 470uF polymer, + pad toward the rail bar
place("C25", *_f.pt(11.3, 2.9), _f.rot(270))     # 47uF, rail pad toward the bar
place("C26", *_f.pt(14.6, 2.9), _f.rot(270))     # 47uF
place_monitor(1, _f.pt(23.6, 4.75), _f.pt(23.6, 1.8), _f.pt(18.4, 5.6), _f.pt(18.4, 9.0), _f.pt(23.6, 7.7))

# buck A: the strip. Regulator-output pad of the inductor is at the top, switch pad at the bottom.
place_buck_ic(0, BUCK_A, du=-1.6)
A_L, A_D = (X0 + 46.45, Y0 + 51.85), (X0 + 56.4, Y0 + 53.9)
place_oriented("L1", *A_L, 90, (A_L[0], A_L[1] - 9), pin="2")            # regulator-output pad up
place_oriented("D11", *A_D, 90, (A_D[0], A_D[1] + 9), pin="1")           # cathode down, next to the switch pad
place_oriented("C17", X0 + 31.75, Y0 + 53.8, 90, (X0 + 31.75, Y0 + 40), pin="1")   # 470uF polymer, + pad up
place_oriented("C15", X0 + 38.05, Y0 + 50.4, 90, (X0 + 38.05, Y0 + 40), pin="1")   # 47uF, output pad up
place_oriented("C16", X0 + 46.6, Y0 + 46.9, 0, (X0 + 40.0, Y0 + 46.9), pin="1", side=B)   # 47uF underneath, at the vias
A_SH = (X0 + 41.9, Y0 + 50.5)                                            # rail shunt, bottom side
place_monitor(0, A_SH, (A_SH[0], A_SH[1] - 9), (X0 + 36.7, Y0 + 51.35), (X0 + 36.7, Y0 + 54.75),
              (A_SH[0], A_SH[1] + 2.95))

# ---- PWM buffers: U7 at the left end below buck A, U8 at the right end above buck B.
# Each block also holds the rail LED and the second 470 uF of that rail.
MCX, MCY = X0 + 50.0, Y0 + 30.0
BUF = [("U7", Frame(X0 + 20.0, Y1 - 17.5, -1), "C60", ("RN1", "RN2"), ("RN5", "RN6"), 0, "C72"),
       ("U8", Frame(X1 - 20.0, Y0 + 17.5, 1), "C61", ("RN3", "RN4"), ("RN7", "RN8"), 1, "C71")]
PD_U, SER_U = -9.1, 7.1             # pull-down (bottom side) / series array centres in the buffer frame
for ref, f, cref, pds, sers, bi, cfar in BUF:
    place(ref, *f.pt(0, 0), f.rot(0))
    place(pds[0], *f.pt(PD_U, -1.9), f.rot(0), B)
    place(pds[1], *f.pt(PD_U, 1.9), f.rot(0), B)
    place(sers[0], *f.pt(SER_U, -1.25), f.rot(0))
    place(sers[1], *f.pt(SER_U, 2.55), f.rot(0))
    place(cref, *f.pt(2.085, -4.5), f.rot(180))       # VCC pad straight above pin 20
    place(cfar, *f.pt(13.8, 0.0), f.rot(90))          # 470uF polymer for the corner next to the buffer
    b = 10 * (bi + 1)
    place(f"R{b+4}", *f.pt(5.0, 5.3), f.rot(180))     # rail LED resistor, LED pad toward the LED
    place(f"D{21+bi}", *f.pt(0.5, 5.3), f.rot(0))

# ---- top middle: RESET/BOOT, Qwiic, SWD, USB-C, UART -----------------------------
place("SW1", X0 + 33.6, Y0 + 17.0, 0)      # RESET
place("SW2", X0 + 39.2, Y0 + 17.0, 0)      # BOOT
place("C94", X0 + 33.0, Y0 + 20.0, 0)
place("R62", X0 + 38.6, Y0 + 20.0, 0)
place("J7", X0 + 40.5, Y0 + 3.3, 180)      # Qwiic (JST-SH), mates over the top edge
place("R64", X0 + 39.0, Y0 + 8.6, 90)      # I2C pull-ups
place("R65", X0 + 42.0, Y0 + 8.6, 90)
# back edge: USB-C and the SWD header behind it (the jack is placed with the input chain below)
USB_Y = Y0 + 19.0
place("J6", X0 + 3.675, USB_Y, 270)        # USB-C, shell flush with the back (left) edge
assert P("J6", "A6")[0] > X0 + 5.0, "USB pads must be at the inner end"
place("J5", X0 + 17.0, Y0 + 16.6, 270)     # SWD 2x5 1.27 mm, signal pins in the lower row
assert P("J5", 2)[1] > Y0 + 16.6
place_oriented("R60", X0 + 11.6, P("J6", "A5")[1] + (-2.8 if P("J6", "A5")[1] < USB_Y else 2.8), 0,
               P("J6", "A5"))                                  # CC pull-downs, CC pad toward the socket
place_oriented("R61", X0 + 11.6, P("J6", "B5")[1] + (-2.8 if P("J6", "B5")[1] < USB_Y else 2.8), 0,
               P("J6", "B5"))
place("J9", X0 + 66.2, Y0 + 18.9, 0)      # sensor-deck signals, 2x10 1.27 mm
place("R74", X0 + 61.0, Y0 + 27.0, 90, B)  # lidar PWM pull-down
place("R66", X0 + 62.6, Y0 + 27.0, 90, B)  # I2C2 pull-ups
place("R67", X0 + 64.2, Y0 + 27.0, 90, B)
place("U15", X0 + 13.8, USB_Y + 1.0, 90, B)   # USB ESD protection under the D+/D- tracks
place("J17", X0 + 61.6, Y0 + 42.0, 0)      # 12 V to the sensor deck (JST PH): pin 1 +12 V, pin 2 GND
place("F2", X0 + 69.4, Y0 + 36.8, 0, B)    # self-resetting fuse for the deck feed
# foot-contact pull-ups and series resistors, bottom side, next to their MCU pins; each pair has
# its FOOTn_IN pads at the same end, joined by a short track (see FOOT_PAIRS below)
FOOT_PAIRS = []
for (pu_, ser_), (fx_, fy_) in zip((("R70", "R75"), ("R72", "R77"), ("R71", "R76"), ("R73", "R78")),
                                  ((X0 + 33.4, Y0 + 38.0), (X0 + 36.8, Y0 + 38.0),
                                   (X0 + 60.2, Y0 + 32.5), (X0 + 63.6, Y0 + 32.5))):
    place_oriented(pu_, fx_, fy_, 90, (fx_, fy_ - 5), pin="2", side=B)          # FOOTn_IN pad up
    place_oriented(ser_, fx_ + 1.6, fy_, 90, (fx_, fy_ - 5), pin="1", side=B)
    FOOT_PAIRS.append((pu_, ser_))
place("R63", X0 + 39.0, Y0 + 13.2, 0)      # status LED
place("D30", X0 + 43.0, Y0 + 13.2, 180)

# ---- centre: MCU, crystal, VDDA filter; IMU underneath -----------------------------
place("U9", MCX, MCY, 0)
def _sgn(v):
    return (v > 1e-6) - (v < -1e-6)
def mcu_geom(pin):
    """pad centre and the outward (radial) unit vector of an MCU pin"""
    px, py = P("U9", pin)
    if abs(px - MCX) > abs(py - MCY):
        return px, py, (1 if px > MCX else -1, 0)
    return px, py, (0, 1 if py > MCY else -1)
def radial(px, py, r, dist):
    """point on a pin's centre line at a given distance from the MCU centre"""
    return (round(MCX + r[0] * dist, 4) if r[0] else px, round(MCY + r[1] * dist, 4) if r[1] else py)

# one 100 nF (0402) per VDD/VSS pair, lying radially right at the pins: the inner pad
# sits on one pin's line (shifted 0.2 mm away from the partner pin), the partner's
# track runs past it to the outer pad
DECAPS = [("C80", 12, 13, 13), ("C81", 30, 31, 31), ("C82", 46, 47, 47), ("C83", 63, 64, 64),
          ("C84", 78, 79, 78), ("C85", 94, 95, 95), ("C86", 110, 111, 111), ("C87", 127, 128, 128)]
DECAP_R = 10.6        # cap centre distance from the MCU centre
_ROT_IN = {(1, 0): 0, (-1, 0): 180, (0, 1): 270, (0, -1): 90}     # rotation that puts pad 1 inward
def decap_geom(vss, vdd, inner):
    outer = vdd if inner == vss else vss
    ix, iy, r = mcu_geom(inner)
    ox_, oy_, _ = mcu_geom(outer)
    lat = (_sgn(ix - ox_), _sgn(iy - oy_))
    return outer, (ix, iy), (ox_, oy_), r, lat
for cref, vss, vdd, inner in DECAPS:
    outer, pi_, po_, r, lat = decap_geom(vss, vdd, inner)
    c = radial(*pi_, r, DECAP_R)
    pad1_in = PINNET[("U9", str(inner))] == PINNET[(cref, "1")]
    place(cref, round(c[0] + 0.2 * lat[0], 4), round(c[1] + 0.2 * lat[1], 4),
          (_ROT_IN[r] + (0 if pad1_in else 180)) % 360)
_x44, _y44, _r44 = mcu_geom(44)
place("C89", *radial(_x44, _y44, _r44, 11.0), _ROT_IN[_r44])     # VDDA 1uF across pins 43-45
place("FB1", MCX - 1.8, MCY + 13.4, 0)     # VDDA ferrite, VDDA pad toward C89
place("C88", MCX - 10.5, MCY + 10.0, 0)    # 4.7uF bulk
place("Y1", MCX - 14.8, MCY + 1.2, 0)
place("C92", MCX - 15.9, MCY + 4.6, 270)   # HSE_IN load cap
place("C93", MCX - 13.7, MCY - 2.2, 90)    # HSE_OUT load cap
place("U11", X0 + 44.6, Y0 + 41.6, 0, B)   # IMU, bottom side, right below its MCU pins
place("C95", X0 + 41.2, Y0 + 41.6, 90, B)
place("C96", X0 + 48.0, Y0 + 41.6, 90, B)

# ---- input chain (back end, flowing left -> right from the jack on the back edge) ----
JACK_Y = Y0 + 30.55
place("J1", X0 + 12.0, JACK_Y, 270)        # barrel jack, opening on the back (left) board edge
assert P("J1", 2)[0] < P("J1", 1)[0] and abs(P("J1", 1)[0] - (X0 + 12.0)) < 0.01, "jack must open to the left"
QX, QY = X0 + 19.8, Y0 + 31.2              # FET centre; shunt, INA226 and friends keep their offsets from it
place("F1", X0 + 17.6, Y0 + 25.5, 0)       # SMD fuse: pin 1 (VIN_RAW) left, pin 2 right
place("Q1", QX, QY, 180)                   # reverse-polarity P-FET: tab (drain) left, leads right
place("R2", QX + 8.6, QY + 0.68, 270)      # 2 mOhm shunt: pad 1 (VIN_P) up at the source lead, pad 2 (VIN) down
place_oriented("C1", X0 + 26.0, Y0 + 17.7, 90, (X0 + 26.0, Y0 + 30.0), pin="1")   # 220uF bulk, + pad down
place("R6", X0 + 31.4, Y0 + 26.0, 270)     # power LED
place("D2", X0 + 31.4, Y0 + 31.0, 90)
# bottom side
place("U1", QX + 4.5, QY - 1.8, 180, B)    # INA226 under Q1: IN+/IN-/VBUS face the shunt
place("C3", QX + 8.3, QY - 4.5, 180, B)    # at the VS / GND pins
place("R4", QX - 0.4, QY - 3.9, 180, B)    # pull-ups in a column facing the logic pins (SCL, SDA, ALERT)
place("R3", QX - 0.4, QY - 2.3, 180, B)
place("R5", QX - 0.4, QY - 0.7, 180, B)
place("D1", QX + 1.0, QY + 2.6, 0, B)      # gate clamp zener
place("R1", QX + 5.4, QY + 2.6, 0, B)      # gate pull-down
place("D3", X0 + 25.5, Y0 + 23.2, 0, B)    # TVS, over the VIN plane

# ---- 3.3 V buck (bottom side, top middle of the board). Drawn in its own frame as seen
# from the top, then mirrored: x = ox - u, y = oy + v.
U10O = (X0 + 47.4, Y0 + 6.0)
def u10pt(u, v):
    return round(U10O[0] - u, 4), round(U10O[1] + v, 4)
for ref_, u_, v_, r_ in (("U10", 0, 0, 0), ("C90", 0, 3.0, 0), ("C98", 2.4, -3.1, 0), ("L6", 5.0, 0, 0),
                         ("C91", 8.6, 0, 270), ("C97", 10.6, 0, 270)):
    place(ref_, *u10pt(u_, v_), r_, B)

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
        for hx, hy in HOLES:
            mark_disc(arr, hx, hy, 3.3 + inf, -1)      # no tracks or vias under the screw head / servo ear
        for hx, hy in PILLARS:                         # pillar (top) / screw head (bottom)
            mark_disc(arr, hx, hy, (3.1 if L == F else 2.7) + inf, -1)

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

# ------------------------------------------------------------- planes -------
EI = 0.6     # plane inset from the board edge
def add_plane(net, rects, layer, name):
    """one zone from the union of rectangles (must come out as a single outline)"""
    ps = pcbnew.SHAPE_POLY_SET()
    for a, b, c, d in rects:
        one = pcbnew.SHAPE_POLY_SET()
        one.NewOutline()
        for px, py in ((a, b), (c, b), (c, d), (a, d)):
            one.Append(FromMM(px), FromMM(py))
        ps.BooleanAdd(one)
    ps.Simplify()
    assert ps.OutlineCount() == 1 and ps.HoleCount(0) == 0, (name, ps.OutlineCount())
    ol = ps.Outline(0)
    pts = [(ToMM(ol.CPoint(i).x), ToMM(ol.CPoint(i).y)) for i in range(ol.PointCount())]
    it = new_item(code(net))
    PLANES[code(net)] = (it, [(a + 0.5, b + 0.5, c - 0.5, d - 0.5) for a, b, c, d in rects])
    zone(layer, net, pts, prio=1, name=name)

zone(I1, GND, rect_pts(X0 + EI, Y0 + EI, X1 - EI, Y1 - EI), prio=0, name="gnd_plane")
gnd_item = new_item(code(GND))
PLANES[code(GND)] = (gnd_item, [(X0 + 1.0, Y0 + 1.0, X1 - 1.0, Y1 - 1.0)])


XL, XR, YT, YB = X0 + EI, X1 - EI, Y0 + EI, Y1 - EI
# rail A: the whole back end except the VIN lane, plus a strip along the bottom edge out to buck A
add_plane(NETS["+5V_SA"], [(XL, YT, X0 + 20.0, YB), (X0 + 19.4, YT, X0 + 29.6, Y0 + 11.0),
                           (X0 + 19.4, Y0 + 49.5, X0 + 30.0, YB), (X0 + 29.4, Y0 + 52.5, X0 + 44.5, YB)],
          I2, "plane_+5V_SA")
add_plane(NETS["+5V_SB"], [(X1 - 21.6, YT, XR, YB), (X1 - 29.6, YT, X1 - 21.0, Y0 + 32.0),
                           (X1 - 27.4, Y1 - 12.1, X1 - 21.0, YB)], I2, "plane_+5V_SB")
add_plane(NETS["+3V3"], [(X0 + 31.6, YT, X1 - 30.6, Y0 + 43.4), (X0 + 38.5, Y0 + 43.0, X0 + 51.5, Y0 + 45.6)],
          I2, "plane_+3V3")
# VIN: lane behind the jack (shunt output, bulk cap), strip under buck A, lane up to buck B
add_plane(NETS["VIN"], [(X0 + 20.6, Y0 + 11.6, X0 + 30.6, Y0 + 48.9), (X0 + 20.6, Y0 + 46.6, X0 + 53.0, Y0 + 51.5),
                        (X0 + 30.0, Y0 + 44.4, X0 + 37.5, Y0 + 51.5),
                        (X0 + 52.5, Y0 + 44.4, X0 + 71.6, YB),
                        (X1 - 29.6, Y0 + 33.0, X1 - 22.6, Y0 + 46.9), (X1 - 31.0, Y0 + 44.4, X1 - 22.6, Y0 + 46.9)],
          I2, "plane_VIN")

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
                m = (HIP_KEEP - HIP_HOLE_D / 2) if fp.GetReference() in ("H1", "H2", "H3", "H4") else 0.15
                add_rect_copper(LAYERS, x0 - m, y0 - m, x1 + m, y1 + m, -1)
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

VIN, VINRAW, VINF, VINP = NETS["VIN"], NETS["VIN_RAW"], NETS["VIN_F"], NETS["VIN_P"]

def box_bar(xa, ya, xb, yb, layer, net):
    return bar(min(xa, xb), min(ya, yb), max(xa, xb), max(ya, yb), layer, net)

def monitor_copper(idx, rail):
    """bottom side: INA226 Kelvin sense right at the shunt pads, then the rail vias"""
    b = 10 * (idx + 1)
    RAIL = NETS[rail]
    REG = netof(f"L{idx+1}", 2)
    rs, um = f"R{b+5}", f"U{13+idx}"
    assert code(netof(rs, 1)) == code(REG) and code(netof(rs, 2)) == code(RAIL)
    r1c, r2c = P(rs, 1), P(rs, 2)                          # regulator pad, servo-rail pad
    p8, p9, p10 = P(um, 8), P(um, 9), P(um, 10)
    assert code(netof(um, 10)) == code(RAIL) and code(netof(um, 9)) == code(REG) == code(netof(um, 8))
    dr = 1 if p10[0] > r1c[0] else -1                      # from the shunt toward the IC
    assert abs(p10[1] - r2c[1]) < abs(p9[1] - r2c[1]) < abs(p8[1] - r2c[1]), (p8, p9, p10)
    assert min(r1c[1], r2c[1]) + 0.9 < min(p8[1], p10[1]) and max(p8[1], p10[1]) < max(r1c[1], r2c[1]) - 0.9
    xs1, xs2 = round(r1c[0] + 0.9 * dr, 4), round(r1c[0] + 0.3 * dr, 4)
    path([p10, (xs1, p10[1]), (xs1, r2c[1])], TW, B, RAIL)
    path([p9, (xs2, p9[1]), (xs2, r1c[1])], TW, B, REG)
    xj = round(p8[0] - 0.95 * dr, 4)
    path([p8, (xj, p8[1]), (xj, p9[1])], TW, B, REG)
    fan(rs, 2, 4)                       # after the sense tracks, so the vias keep clear of them

def buck_ic_copper(idx, f):
    """VIN node, IC ground pin and the ground vias of the input caps (same for both bucks)"""
    b = 10 * (idx + 1)
    u = f"U{2+idx}"
    X, Y = f.x, f.y
    c1, c2, p2 = PB(f"C{b}", 1), PB(f"C{b+1}", 1), P(u, 2)
    box_bar(f.lo(c2, 0), Y(12.6), f.hi(c1, 0), f.hi(c1, 1), F, VIN)
    box_bar(X(3.3), Y(11.35), f.hi(c1, 0), Y(12.65), F, VIN)
    track((c1[0] + c1[2]) / 2, p2[1], p2[0], p2[1], 0.6, F, VIN)
    for uu in (3.95, 5.05, 6.15):
        pvia(X(uu), Y(12.0), VIN)
    p7 = P(u, 7)
    track(p7[0], p7[1], X(11.0), p7[1], 0.5, F, GND)
    fan(f"C{b}", 2, 2); fan(f"C{b+1}", 2, 1)

def buck_b_copper():
    idx, f, rail = 1, BUCK_B, "+5V_SB"
    b = 20
    u = "U3"
    X, Y = f.x, f.y
    # regulator output bar along the outer edge: polymer +, both 47uF, inductor pad 2
    REG = netof("L2", 2)
    lb = PB("L2", 2)
    box_bar(X(3.75), Y(0.6), f.hi(lb, 0), Y(3.0), F, REG)
    for uu in (17.0, 18.2, 19.4):
        for vv in (1.2, 2.4):
            pvia(X(uu), Y(vv), REG)
    # bottom side: those vias -> shunt -> servo-rail plane
    box_bar(X(16.5), Y(0.95), X(23.0), Y(2.65), B, REG)
    monitor_copper(idx, rail)
    # switch node: inductor pad 1 + diode cathode, link to pin 8
    l1, dk = PB("L2", 1), PB("D12", 1)
    sx0, sx1 = max(l1[0], dk[0]), min(l1[2], dk[2])
    SW = netof(u, 8)
    bar(sx0, min(l1[1], dk[1]), sx1, max(l1[3], dk[3]), F, SW)
    p8 = P(u, 8)
    track(p8[0], p8[1], (sx0 if f.sg > 0 else sx1) + f.sg * 0.6, p8[1], 0.6, F, SW)
    buck_ic_copper(idx, f)
    fan("C27", 2, 3); fan("C25", 2, 2); fan("C26", 2, 2)
    fan("D12", 2, 3)

def buck_a_copper():
    REG, SW = netof("L1", 2), netof("U2", 8)
    lb, ls, dk = PB("L1", 2), PB("L1", 1), PB("D11", 1)
    assert lb[1] < ls[1] and dk[1] > PB("D11", 2)[1], "inductor output pad up, diode cathode down"
    # regulator output, top side: from the inductor's upper pad left to the vias, then a narrower
    # branch down and left to the 47 uF and the polymer (ripple current only; the load current
    # goes straight down the vias to the shunt underneath)
    bx0 = X0 + 40.0
    box_bar(bx0, Y0 + 45.2, lb[0] + 0.6, Y0 + 47.6, F, REG)
    box_bar(bx0, Y0 + 45.2, bx0 + 1.4, Y0 + 49.6, F, REG)
    c7, c5 = PB("C17", 1), PB("C15", 1)
    assert c7[1] < Y0 + 49.2 < c7[3] and c5[1] < Y0 + 49.2 < c5[3], (c7, c5)
    box_bar(c7[0], Y0 + 47.9, bx0 + 1.4, Y0 + 49.6, F, REG)
    vy = Y0 + 46.4
    for vx in (40.7, 41.9, 43.1):
        pvia(X0 + vx, vy, REG)
    # bottom side: vias -> shunt pad 1 and the second 47 uF
    r1, c6 = PB("R15", 1), PB("C16", 1)
    assert r1[1] < vy + 0.9 and c6[0] > r1[2], (r1, c6)
    box_bar(X0 + 40.1, Y0 + 45.8, c6[2], Y0 + 48.1, B, REG)
    monitor_copper(0, "+5V_SA")
    # switch node: inductor's lower pad across to the diode cathode, link up to pin 8
    y0, y1 = max(ls[1], dk[1]) + 0.2, min(ls[3], dk[3]) - 0.2
    assert y1 - y0 > 1.5, (ls, dk)
    bar(ls[0], y0, dk[2], y1, F, SW)
    p8 = P("U2", 8)
    assert p8[0] > dk[2] and dk[1] - 0.6 < p8[1] < dk[3], (p8, dk)
    xl = dk[2] - 0.8
    path([p8, (xl, p8[1]), (xl, (dk[1] + dk[3]) / 2)], 0.6, F, SW)
    buck_ic_copper(0, BUCK_A)
    fan("C17", 2, 3); fan("C15", 2, 2); fan("C16", 2, 2)
    fan("D11", 2, 3)

buck_b_copper()
buck_a_copper()

for rail, xs, ys, nums, gi in CORNERS:
    fan(f"C7{gi+4}", 1, 1); fan(f"C7{gi+4}", 2, 1)
for ref, f, cref, pds, sers, bi, cfar in BUF:
    fan(cfar, 1, 2); fan(cfar, 2, 2)

# ---- 3.3 V buck (bottom layer) ----------------------------------------------------
def u10_copper():
    vin, sw, bst, v33 = netof("U10", 3), netof("U10", 5), netof("U10", 6), netof("U10", 1)
    p1, p2, p3, p4, p5, p6 = (P("U10", n) for n in range(1, 7))
    ci, cg = P("C90", 1), P("C90", 2)
    path([p3, (p3[0], ci[1]), ci], 0.4, B, vin)                      # IN -> input cap
    je = u10pt(-2.4, 0)[0]
    path([p2, (je, p2[1]), (je, p3[1]), p3], TW, B, vin)             # EN tied to IN
    path([p4, (p4[0], cg[1]), cg], 0.4, B, GND)
    l1, l2 = P("L6", 1), P("L6", 2)
    track(p5[0], p5[1], l1[0], l1[1], 0.4, B, sw)                    # SW -> inductor
    b1, b2 = P("C98", 1), P("C98", 2)
    yl = u10pt(0, -1.4)[1]
    track(b2[0], b2[1], b2[0], yl, 0.3, B, sw)                       # boot cap, SW side
    path([p6, (p6[0], b1[1]), b1], 0.25, B, bst)
    fy = u10pt(0, -4.3)[1]
    path([p1, (p1[0], fy), (l2[0], fy), (l2[0], yl)], TW, B, v33)    # FB senses at the inductor
    o1, o2 = P("C91", 1), P("C97", 1)
    track(l2[0], o1[1], o2[0], o1[1], 0.6, B, v33)                   # output caps
    # output: a via into the +3V3 plane just past the last output cap
    xo = min(o1[0], o2[0]) - 1.8
    assert in_plane(code(v33), xo, o1[1]), (xo, o1)
    track(min(o1[0], o2[0]), o1[1], xo, o1[1], 0.6, B, v33)
    pvia(xo, o1[1], v33)
    # input: a bottom-layer track from a via in the VIN lane behind the jack
    vx, vy, yr = X0 + 29.8, Y0 + 12.3, U10O[1] + 5.3
    assert in_plane(code(vin), vx, vy) and yr > PB("C90", 1)[3] + 0.5
    pvia(vx, vy, vin)
    path([(vx, vy), (vx, yr), (ci[0], yr), ci], 0.4, B, vin)
    fan("C90", 2, 2); fan("C91", 2, 1); fan("C97", 2, 1)
u10_copper()

# ---- input chain ------------------------------------------------------------
j1t, f1a, f1b = P("J1", 1), P("F1", 1), P("F1", 2)
# VIN_RAW: jack tip (under the jack body) -> up -> fuse pin 1
assert f1a[0] > j1t[0] + 2.0 and f1a[1] < j1t[1] - 3.0, (j1t, f1a)
path([(j1t[0], j1t[1] - 0.5), (j1t[0], f1a[1]), f1a], 1.8, F, VINRAW)
# VIN_F: fuse pin 2 -> Q1 drain tab
qd = PB("Q1", 2)
assert qd[0] + 1.0 < f1b[0] < qd[2] - 1.0 and f1b[1] < qd[1], (qd, f1b)
track(f1b[0], f1b[1], f1b[0], qd[1] + 1.2, 2.0, F, VINF)
# VIN_P: Q1 source lead -> shunt pad 1
qs, r2a, r2b = P("Q1", 3), P("R2", 1), P("R2", 2)
assert abs(qs[1] - r2a[1]) < 0.01 and r2a[1] < r2b[1], (qs, r2a, r2b)
track(qs[0], qs[1], r2a[0], r2a[1], 1.2, F, VINP)
# VIN: shunt pad 2 -> via row below it into the VIN lane
r2p, r2n = PB("R2", 1), PB("R2", 2)
bar(r2n[0] - 0.4, r2n[1], r2n[2] + 0.4, r2n[3] + 1.8, F, VIN)
for k in range(4):
    assert in_plane(code(VIN), round(r2n[0] + 1.1 * k, 3), r2n[3] + 1.05)
    pvia(round(r2n[0] + 1.1 * k, 3), r2n[3] + 1.05, VIN)
fan("C1", 1, 3); fan("C1", 2, 3); fan("D3", 1, 2); fan("D3", 2, 2)
for pu_, ser_ in FOOT_PAIRS:
    a_, b_ = P(pu_, 2), P(ser_, 1)
    assert abs(a_[1] - b_[1]) < 0.01 and code(netof(pu_, 2)) == code(netof(ser_, 1))
    track(a_[0], a_[1], b_[0], b_[1], TW, B, netof(pu_, 2))
# 12 V feed to the sensor deck: VIN plane -> F2 (bottom) -> J17
fan("F2", 1, 2)
_f2, _j17 = P("F2", 2), P("J17", 1)
path([_f2, (_j17[0], _f2[1]), _j17], 0.5, B, netof("J17", 1))
# Kelvin sense: a via just inside each shunt pad, down to the INA226 on the bottom side.
# The VIN sense via gets a hole in the VIN plane so it really senses at the pad.
p8, p9, p10 = P("U1", 8), P("U1", 9), P("U1", 10)
assert pads_of("U1", 10)[0].IsOnLayer(B) and p8[1] < p9[1] < p10[1] and p10[0] < r2a[0] - 1.0, (p8, p9, p10)
xk, yp, yn = r2a[0], p10[1], r2n[1] - 0.85
assert r2p[3] + 0.5 < yp < yn - 2.0, (r2p, yp, yn)
track(xk, r2p[3] - 0.2, xk, yp, TW, F, VINP); via(xk, yp, VINP)
track(xk, r2n[1] + 0.2, xk, yn, TW, F, VIN); via(xk, yn, VIN)
track(p10[0], p10[1], xk, yp, TW, B, VINP)
path([p8, (xk + 1.3, p8[1]), (xk + 1.3, yn), (xk, yn)], TW, B, VIN)
track(p9[0] + 0.6, p9[1], p9[0] + 0.6, p8[1], TW, B, VIN)
# INA226 logic pins -> pull-ups (bottom layer): SDA straight across, SCL and ALERT jog around it
V33 = NETS["+3V3"]
p4, p5, p6, p7 = (P("U1", n) for n in (4, 5, 6, 7))
assert abs(P("R3", 2)[1] - p4[1]) < 0.01 and P("R3", 2)[0] < p4[0] and P("R3", 1)[0] < P("R3", 2)[0]
jx = p5[0] - 1.15
for pin, rref in ((5, "R4"), (4, "R3"), (3, "R5")):
    a, r = P("U1", pin), P(rref, 2)
    if abs(a[1] - r[1]) < 0.01:
        track(a[0], a[1], r[0], r[1], TW, B, netof("U1", pin))
    else:
        path([a, (jx, a[1]), (jx, r[1]), r], TW, B, netof("U1", pin))
# pull-up supply bus; the router brings +3V3 to it
xs = P("R4", 1)[0]
track(xs, P("R4", 1)[1], xs, P("R5", 1)[1], 0.3, B, V33)
# VS and GND pins into the decoupling cap
c3a, c3b = P("C3", 1), P("C3", 2)
assert c3a[0] < c3b[0] and p6[0] < c3a[0] and c3a[1] < p6[1] < p7[1]
path([p6, (c3a[0], p6[1]), c3a], TW, B, V33)
path([p7, (c3b[0], p7[1]), c3b], TW, B, GND)
ka = pcbnew.ZONE(board)
ka.SetIsRuleArea(True); ka.SetDoNotAllowZoneFills(True) if hasattr(ka, "SetDoNotAllowZoneFills") else ka.SetDoNotAllowCopperPour(True)
ka.SetDoNotAllowTracks(False); ka.SetDoNotAllowVias(False); ka.SetDoNotAllowPads(False); ka.SetDoNotAllowFootprints(False)
ka.SetLayer(I2); ka.SetZoneName("kelvin_sense_void")
ka.Outline().NewOutline()
for px_, py_ in rect_pts(xk - 0.75, yn - 0.75, xk + 0.75, yn + 0.75):
    ka.Outline().Append(FromMM(px_), FromMM(py_))
board.Add(ka)

# =================================================== PWM buffer blocks ========
# Hand-wired, identical for both buffers (U7 is the same block rotated 180 degrees).
# 74HCT541 is flow-through: inputs on one side, outputs on the other, so in the
# buffer's own frame (inputs at -u, outputs at +u):
#   input pin -> via (u -4.5 / -5.3) -> bottom layer -> nested jogs -> pull-down array
#   on the bottom side (u -9.1); a short top-layer stub past the via (to u -6.6) gives
#   the router an open end to aim at
#   output pins -> nested jogs -> series arrays (u +7.1); the router takes over at the
#   far pads of the series arrays
STUBS = []
def wire_buffer(ref, f, cref, pds, sers):
    for g in range(8):
        i, half = g % 4, g // 4
        order = i if half == 0 else 3 - i          # outermost track jogs nearest the IC
        # input: pin -> via -> bottom-layer jog -> pull-down array
        pin = 2 + g
        net = netof(ref, pin)
        px, py = P(ref, pin)
        ax, ay = P(pds[half], 1 + i)
        assert code(netof(pds[half], 1 + i)) == code(net), (ref, g)
        assert pads_of(pds[half], 1 + i)[0].IsOnLayer(B)
        v_in = f.x(-4.5 if g % 2 == 0 else -5.3)
        track(px, py, v_in, py, TW, F, net)
        via(v_in, py, net)
        col = f.x(-(6.2 + 0.4 * order))
        path([(v_in, py), (col, py), (col, ay), (ax, ay)], TW, B, net)
        track(v_in, py, f.x(-6.6), py, TW, F, net)
        STUBS.append(ADDED[-1])
        # output: pin -> jog -> series array
        pin = 18 - g
        net = netof(ref, pin)
        px, py = P(ref, pin)
        ax, ay = P(sers[half], 1 + i)
        assert code(netof(sers[half], 1 + i)) == code(net), (ref, g)
        col = f.x(4.2 + 0.4 * order)
        path([(px, py), (col, py), (col, ay), (ax, ay)], TW, F, net)
    # pull-down ground bus through the outer array pads (bottom layer), a via at each end
    gx = P(pds[0], 8)[0]
    ys = [P(pd, p)[1] for pd in pds for p in (5, 6, 7, 8)]
    track(gx, min(ys) - 0.9, gx, max(ys) + 0.9, 0.3, B, GND)
    gv = round(gx + 0.9 * f.sg, 4)          # vias sit between the pad columns, clear of the top side beside the array
    for yv in (min(ys) - 0.9, max(ys) + 0.9):
        track(gx, yv, gv, yv, 0.3, B, GND)
        via(gv, yv, GND)
    # enables (1, 19) and GND (10): vias under the package body
    for pin, lu in ((1, -1.2), (10, -1.2), (19, 1.2)):
        px, py = P(ref, pin)
        track(px, py, f.x(lu), py, TW, F, GND)
        via(f.x(lu), py, GND)
    # VCC straight into the decoupling cap
    px, py = P(ref, 20)
    cx_, cy_ = P(cref, 1)
    assert abs(cx_ - px) < 0.05, (ref, cx_, px)
    track(px, py, px, cy_, 0.3, F, netof(ref, 20))

for ref, f, cref, pds, sers, bi, cfar in BUF:
    wire_buffer(ref, f, cref, pds, sers)

# ---- USB-C pad field: D+ and D- each have two interleaved pads -------------------
# D+ pads are joined under the connector body, D- pads on the board side, the two
# VBUS pads on the bottom layer; the router then only has to bring each net away.
def usb_fanout():
    xp = P("J6", "A6")[0]
    dp, dm = netof("J6", "A6"), netof("J6", "A7")
    a6, b6, a7, b7 = (P("J6", n)[1] for n in ("A6", "B6", "A7", "B7"))
    path([(xp, a6), (xp - 1.15, a6), (xp - 1.15, b6), (xp, b6)], TW, F, dp)
    track(xp, b6, xp + 1.7, b6, TW, F, dp)
    path([(xp, b7), (xp + 1.25, b7), (xp + 1.25, a7), (xp, a7)], TW, F, dm)
    vb = netof("J6", "A4")
    ya, yb = P("J6", "A4")[1], P("J6", "A9")[1]
    for y in (ya, yb):
        track(xp, y, xp + 2.3, y, TW, F, vb)
        via(xp + 2.3, y, vb)
    track(xp + 2.3, ya, xp + 2.3, yb, TW, B, vb)
usb_fanout()

# ======================================================= MCU power pins =======
def under_body_via(pin, partner=None):
    """plane via under the package: straight in from the pad, 0.2 mm sideways away from
    the partner pin so that two neighbouring power pins' vias end up 0.8 mm apart"""
    px, py, r = mcu_geom(pin)
    net = netof("U9", pin)
    a = radial(px, py, r, 6.3)
    pts = [(px, py), a]
    if partner:
        qx, qy, _ = mcu_geom(partner)
        lat = (_sgn(px - qx), _sgn(py - qy))
        pts.append((round(a[0] + 0.2 * lat[0], 4), round(a[1] + 0.2 * lat[1], 4)))
    path(pts, TW, F, net)
    via(*pts[-1], net)

for cref, vss, vdd, inner in DECAPS:
    outer, pi_, po_, r, lat = decap_geom(vss, vdd, inner)
    # inner pin straight out into the cap's inner pad
    a = radial(*pi_, r, DECAP_R - 0.48)
    track(pi_[0], pi_[1], a[0], a[1], TW, F, netof("U9", inner))
    # partner pin past the inner pad, then sideways into the outer pad
    b_ = radial(*po_, r, DECAP_R + 0.48)
    pad = (round(b_[0] + 0.6 * lat[0], 4), round(b_[1] + 0.6 * lat[1], 4))
    opin = "2" if PINNET[("U9", str(inner))] == PINNET[(cref, "1")] else "1"
    assert math.hypot(P(cref, opin)[0] - pad[0], P(cref, opin)[1] - pad[1]) < 0.02, (cref, pad, P(cref, opin))
    path([po_, b_, pad], TW, F, netof("U9", outer))
    under_body_via(vss, vdd)
    under_body_via(vdd, vss)
under_body_via(6)                   # VBAT
under_body_via(42, 43)              # VSSA
for pin in (43, 44, 45):            # VREF+, VREF+, VDDA into the 1 uF cap
    px, py, r = mcu_geom(pin)
    a = radial(px, py, r, 11.0 - 0.775)
    track(px, py, a[0], a[1], TW, F, netof("U9", pin))

# ---- pin-escape reservation: keeps a short straight exit free in front of every
# connected pad of the fine-pitch parts, and vias out of those exits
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
reserve("U9", 0.6)
reserve("U11", 0.5)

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

# ---- routing order: local analog nets first, then signals short -> long, planes last
def netcodes(pred):
    return [code(n) for name, n in sorted(NETS.items()) if "/" not in name or True if pred(name)]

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

ROUTE_SEED = int(os.environ.get("SEED", 3))     # 0 = listed order; 3 routed everything (found by a 14-seed search)
def phase(names, label, tries=10, keepout=(), shuffle=False):
    tries = int(os.environ.get("TRIES", tries))
    """route a group of nets; if any fail, roll back and retry with the failed ones first"""
    order = []
    for n in names:
        if n in NETS and code(NETS[n]) not in seen:
            seen.add(code(NETS[n]))
            order.append(n)
    if shuffle and ROUTE_SEED:              # the greedy router is order-sensitive: the seed picks the order
        import random
        random.Random(ROUTE_SEED).shuffle(order)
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
# ---- routing order ------------------------------------------------------------
if os.environ.get("DEBUGNET"):
    def _comps(nc):
        out = {}
        for i in range(1, len(parent)):
            if item_net[i] == nc:
                out.setdefault(find(i), []).append(item_box[i])
        return out
    for nm in os.environ["DEBUGNET"].split(","):
        nc = code(NETS[nm])
        print(nm, "islands before:", [(len(v), [round(c, 2) for c in v[0]]) for v in _comps(nc).values()])
        t1 = time.time()
        connect_net(nc)
        print(nm, f"islands after ({time.time() - t1:.1f}s):", [(len(v), [round(c, 2) for c in v[0]]) for v in _comps(nc).values()])
    sys.exit(0)

def link(ref, pin, margin=3.0):
    """join one pad to the nearest copper of its net (not to the plane)"""
    route(code(netof(ref, pin)), find(pad_item(ref, pin)), margin, allow_plane=False)
for idx_ in (0, 1):                     # rail monitors: supply pin, address strap and decoupling cap as one island
    um_ = f"U{13+idx_}"
    link(um_, 2 if idx_ == 0 else 1)
    link(um_, 6)
local = lambda n: n.startswith(("COMP_", "FB_", "RT_", "SW_", "BST_", "Net-", "Q1_G", "VIN_P", "VIN_F", "VIN_RAW",
                                "VDDA", "HSE_", "USB_CC", "VBUS", "VIN_DECK"))
run(local)
lap("local nets routed")
PWM = [f"PWM{n}" for n in range(1, 17)]
phase(PWM, "MCU -> buffers", tries=6)
MCU_SIG = ["USB_DP", "USB_DM", "SWDIO", "SWCLK", "SWO", "NRST", "BOOT0",
           "IMU_CS", "IMU_SCK", "IMU_MOSI", "IMU_MISO", "IMU_INT1", "IMU_INT2",
           "INA_SCL", "INA_SDA", "INA_ALERT", "QW_SCL", "QW_SDA", "LED",
           "FOOT1", "FOOT2", "FOOT3", "FOOT4", "QW2_SDA", "QW2_SCL", "LIDAR_TX", "LIDAR_PWM", "LINK_TX", "LINK_RX"]
DECK_SIG = [n for n in sorted(NETS) if n.startswith("X_")] + [f"FOOT{k}_IN" for k in (1, 2, 3, 4)]
# plane taps go before the signals: on this dense board a pad that needs a via must get its spot first
run(lambda n: n.startswith("+5V") or n in ("VIN", "+3V3"), plane_margins=(2.0, 6.0, 15.0, 30.0, 50.0))
# two ground pads in tight spots get their via before the signals crowd them in
for ref_, pin_ in (("U1", 1), ("R74", 2)):
    assert code(netof(ref_, pin_)) == code(GND)
    for m_ in (2.0, 4.0, 8.0):
        if route(code(GND), find(pad_item(ref_, pin_)), m_, allow_copper=False):
            break
    else:
        print(f"  early GND via for {ref_}.{pin_} failed")
lap("plane taps routed")
# one phase for every MCU signal, so a retry can move a walled-in short net (deck spare, foot
# contact) ahead of the long runs to the back-edge connectors (USB, SWD)
if not phase(MCU_SIG + DECK_SIG, "MCU signals, deck spares, foot contacts", tries=12, shuffle=True) \
        and os.environ.get("GIVEUP"):
    sys.exit(2)                             # seed search: do not bother finishing a failed order
run(lambda n: n == "GND")                            # every GND pad gets its own via
lap("GND vias placed")
# servo outputs: the far corners' long runs go first
phase([f"SPWM{n}" for n in (1, 2, 3, 13, 4, 5, 6, 14, 7, 8, 9, 15, 10, 11, 12, 16)], "servo outputs", tries=6)
run(lambda n: not n.startswith("unconnected-"))
lap(f"routing done, {len(fails)} failures")
for f_ in fails:
    print("  ROUTE FAIL", f_)

# buffer-input stubs: cut each one back to where the router joined it, or drop it
def trim(seg):
    """shorten seg (start = attached end) to its farthest same-net junction; False if it has none"""
    s0, e0 = seg.GetStart(), seg.GetEnd()
    best = None
    for o in board.Tracks():
        if o.GetNetCode() != seg.GetNetCode() or o.m_Uuid == seg.m_Uuid:
            continue
        pts = [o.GetPosition()] if o.GetClass() == "PCB_VIA" else \
            ([o.GetStart(), o.GetEnd()] if o.GetLayer() == seg.GetLayer() else [])
        for q in pts:
            if seg.HitTest(q, FromMM(0.02)):
                d = abs(q.x - s0.x) + abs(q.y - s0.y)
                if d > FromMM(0.05) and (best is None or d > best[0]):
                    best = (d, q)
    if best is None:
        return False
    if s0.x == e0.x:
        seg.SetEnd(pcbnew.VECTOR2I(s0.x, best[1].y))
    else:
        seg.SetEnd(pcbnew.VECTOR2I(best[1].x, s0.y))
    return True

_dropped = 0
for seg in STUBS:
    if not trim(seg):
        board.Remove(seg)
        _dropped += 1
print(f"unused buffer entry stubs removed: {_dropped}")

# ================================================== pours, silk, fill =======
zone(F, GND, rect_pts(X0 + EI, Y0 + EI, X1 - EI, Y1 - EI), prio=0, name="gnd_top",
     clearance=0.3, connect=pcbnew.ZONE_CONNECTION_NONE)
zone(B, GND, rect_pts(X0 + EI, Y0 + EI, X1 - EI, Y1 - EI), prio=0, name="gnd_bot",
     clearance=0.3, connect=pcbnew.ZONE_CONNECTION_NONE)

def text(s, x, y, size=1.0, layer=pcbnew.F_SilkS):
    t = pcbnew.PCB_TEXT(board)
    t.SetText(s)
    t.SetPosition(V(x, y))
    t.SetLayer(layer)
    t.SetTextSize(pcbnew.VECTOR2I(FromMM(size), FromMM(size)))
    t.SetTextThickness(FromMM(size * 0.15))
    board.Add(t)

for ref_ in ("SW1", "SW2", "J1", "J5", "J6", "J7", "J9", "J17", "J11", "J12", "J13", "J14", "R64", "R65"):     # labelled by function below
    REFS[ref_].Reference().SetVisible(False)
text("nanobot", X0 + 64.0, Y0 + 33.3, 0.9)
text("rev E", X0 + 64.0, Y0 + 35.0, 0.9)
text("12V IN", X0 + 17.6, Y0 + 22.4, 0.8)
text("USB", X0 + 11.6, Y0 + 19.4, 0.7)
text("I2C", X0 + 40.5, Y0 + 10.9, 0.7)
text("RST", X0 + 33.6, Y0 + 14.6, 0.7)
text("BOOT", X0 + 39.2, Y0 + 14.6, 0.6)
text("DECK", X0 + 66.2, Y0 + 10.6, 0.8)
text("DECK 12V", X0 + 62.6, Y0 + 39.2, 0.6)
text("+", X0 + 60.3, Y0 + 38.4, 0.8)
text("F1", X0 + 2.1, Y0 + 13.6, 0.7); text("F2", X1 - 3.5, Y0 + 12.2, 0.7)
text("F3", X0 + 3.5, Y1 - 12.2, 0.7); text("F4", X1 - 2.1, Y1 - 13.6, 0.7)
text("SWD", X0 + 17.0, Y0 + 11.6, 0.7)
# which way the robot faces and which leg each corner is (front = the X1 short edge)
text("FRONT -->", X0 + 55.5, Y0 + 4.0, 1.0)
text("1-3 BL   4-6 FL", X0 + 55.5, Y0 + 6.3, 0.7)
text("7-9 BR  10-12 FR", X0 + 55.5, Y0 + 8.0, 0.7)
for rail, xs, ys, nums, gi in CORNERS:
    cx, cy = corner_xy(xs, ys)
    for k, n in enumerate(nums[:3]):
        text(str(n) + "HKF"[k], cx(HDR_D[k]), cy(1.35), 0.8)        # joint on each header: Hip, Knee, Foot
    text(f"AUX{nums[3]}", cx(HDR_D[3] + 0.9), cy(1.35), 0.7)
    text("PWM", cx(6.9), cy(8.5), 0.7); text("+5V", cx(6.9), cy(5.96), 0.7); text("GND", cx(6.9), cy(3.42), 0.7)

pcbnew.ZONE_FILLER(board).Fill(board.Zones())
pcbnew.SaveBoard(str(PCB), board)
print("saved", PCB)
sys.exit(1 if fails else 0)
