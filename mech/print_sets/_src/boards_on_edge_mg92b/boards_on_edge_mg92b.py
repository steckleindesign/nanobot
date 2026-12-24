"""Printable set "boards_on_edge_mg92b" (2026-12-24): the r4_boards_on_edge concept on the shared MG92B base.
The base (../base_mg92b, imported, not changed) gives the legs, the hip pockets (its `_hip_quarter`, moved DX further out) and
the checks. The chassis is new:
  tub      pan, two well walls (frames that carry the boards on four stand-offs each), pod end walls, the base's four hip
           pockets 14.5 mm further out so the knee cradles clear the 60 mm tall boards, nose with the standard rail.
  covers   left and right: side wall + roof of a pod. One M3 x 16 goes through cover, spacer, board, stand-off and well wall
           into a nut pocketed in the well side (the basket keeps the nuts in).
  basket   sunk through the whole body between the two boards, hangs on two flanges on the pod roofs, lifts out by a bail
           that folds sideways (pivots in the end walls).
  dock     UNDER THE NOSE (as r4_sorting_bins / r4_boards_in_belly): a bar on the nose rail with two square tapered sockets
           open downwards, one per front claw; a 6 x 2 magnet above each socket holds the tool's taper.
  tools    THE SET OF 2026-12-24, six and no others (drawn by tools6.py, the same file in all three boards_on_edge sets):
           gripper_leg (the base's two front claws), basket, and
           claw-held, parked in the dock: duster (left claw) and mop_leg (right claw); wedge handle the claw closes on (no
           latch), a taper that goes up into the socket;
           on the nose rail IN PLACE OF the dock, one at a time, each locked by the one M3: gripper_chassis (one more MG92B),
           scoop, mop_chassis.
Frames: the base's (chassis X forward, Y left, z from the underside of the hip servos); tools in the shin frame of the claw.

Run: SHELL_TMP=<dir> uv run -q --with cadquery --with mitsuba --with numpy --with scipy --with pillow python boards_on_edge_mg92b.py [check | <samples> | pic <samples>]"""
import sys, os, math, json, hashlib, time
from types import SimpleNamespace as NS
import numpy as np
import cadquery as cq
from scipy.optimize import fsolve
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "base_mg92b"))
import base_mg92b as bm
from base_mg92b import box, rbox, zc, yc, xc, Tr, Rz, MIRY, tf, mv, boxed, hits
cc, lc = bm.cc, bm.lc
import tools6 as T6
NAME, PRE = "boards_on_edge_mg92b", "boe"
OUT = os.path.abspath(os.path.join(HERE, "..", "..", NAME))
log = lambda *a: print(*a, flush=True)
M3, TIB, FLOOR, EZ0, TZ, ZF0, YH = bm.M3, bm.TIB, bm.FLOOR, bm.EZ0, bm.TZ, bm.ZF0, bm.YH

# ---- boards on edge (chassis frame) ----
BL, BH, BTH = 100.0, 60.0, 1.6       # board: long edge along the robot, short edge upright
BZ0 = ZF0 + 3.0                      # lower edge of the boards
WALL, ENDW = 2.0, 2.0                # well wall, pod end wall
PODX = BL / 2 + 0.6 + ENDW           # half length of a pod
HWO = 44.0                           # outer face of the covers (the base's hip blocks are 44.3)
COVT, COMP, STAND = 2.0, 8.0, 2.5    # cover; ASSUMED room for the tallest part or plug on a board's outer face; gap behind a board
YB1 = HWO - COVT - COMP              # board: outer face
YB0 = YB1 - BTH
YWO = YB0 - STAND                    # well wall: outer and inner face
YWI = YWO - WALL
PT = BZ0 + BH + 1.0                  # top of the pod walls; the cover's roof lies on it
RT = PT + 2.0                        # top of the roof = body top
SCX = [(sx * 46.0, z) for sx in (1, -1) for z in (BZ0 + 4.0, BZ0 + 56.0)]     # board holes, 92 x 52
# ---- hips: the base's pockets, moved out so the cradles (they sweep bm.RSW from z = bm.ZT0 up) clear the pods
DX = 14.5
XH, XO, XE, NX = bm.XH + DX, bm.XO + DX, bm.XE + DX, bm.NX + DX
SH = Tr(DX, 0, 0)
# ---- basket ----
WT = 1.6                             # wall and floor
HXB, HYB = PODX - 1.1, YWI - 0.45    # outside half length, half width
ZB = ZF0 + 2.0 + 3.0                 # underside: 3 mm of lead space over the pan
FLT, FLW = 2.0, 6.0                  # flange on the roofs
RIM = RT + 0.2 + FLT
PIVZ = RIM - 6.0                     # handle pivots: in the END walls, on the centre line; the bail folds sideways
BT, BHH = 4.0, 5.0                   # bail section
X1 = HXB - WT - 0.4                  # bail's outer end faces
Y1 = HYB - WT - 0.5                  # bail reach = grip height above the pivots when up
EYE_R, EYE_T, NUT_D = 5.0, 4.5, 2.4
BRICK_ML, BRICK_G, PACK = 5.73, 2.3, 0.45
# ---- dock and claw-held tools ----
Q_D = (5.0, 8.0, 98.0)               # docked pose of the front left leg: hip, thigh, ankle
PHG = 15.0                           # finger angle on a tool's handle
PA = (-7.0, -26.0, -50.0)            # shin-frame point under the taper: beside the claw, far enough inboard for the socket block to clear the claw's head
PH_OPEN = 35.0                       # finger opening used at the dock (wider, it meets the hip block there)
CT, CONE, TAN, SLK = 6.5, 9.0, math.tan(math.radians(10.0)), 0.15    # taper: half width at the mouth, height, 10 deg a side, seated clearance a side
BS = CT + SLK + 2.0                  # half width of a socket block
MAGR, MAGH = 3.1, 2.2                # ASSUMED 6 x 2 mm disc magnets
WEB = 1.6                            # plastic between a socket's roof and its magnet
LEADS_G, MAG_G = 14.0, 0.45          # ASSUMED

def Rx(deg):
    a = math.radians(deg)
    return np.array([[1, 0, 0, 0], [0, math.cos(a), -math.sin(a), 0], [0, math.sin(a), math.cos(a), 0], [0, 0, 0, 1.0]])

def hexy(x, z, af, y0, y1):          # hexagonal prism along y
    r = af / math.sqrt(3.0)
    pts = [(r * math.cos(math.radians(60 * k)), r * math.sin(math.radians(60 * k))) for k in range(6)]
    return cq.Workplane("XZ").polyline(pts).close().extrude(-(y1 - y0)).translate((x, y0, z))

def hexx(y, z, af, x0, x1):          # hexagonal prism along x
    r = af / math.sqrt(3.0)
    pts = [(r * math.cos(math.radians(60 * k)), r * math.sin(math.radians(60 * k))) for k in range(6)]
    return cq.Workplane("YZ").polyline(pts).close().extrude(x1 - x0).translate((x0, y, z))

def frust(h0, h1, z0, z1):           # square frustum, half width h0 at z0, h1 at z1
    return cq.Workplane("XY").workplane(offset=z0).rect(2 * h0, 2 * h0).workplane(offset=z1 - z0).rect(2 * h1, 2 * h1).loft()

# ---------------------------------------------------------------- chassis
def tub():
    add, cut = bm._hip_quarter()
    add, cut = bm._four(add.translate((DX, 0, 0))), bm._four(cut.translate((DX, 0, 0)))
    t = box(-XO, XO, -YWO, YWO, ZF0, ZF0 + 2).union(box(-PODX, PODX, -(HWO - COVT), HWO - COVT, ZF0, ZF0 + 2))      # pan
    for sy in (1, -1):
        Y = lambda a, e: sorted((sy * a, sy * e))
        w = box(-PODX, PODX, *Y(YWI, YWO), ZF0, PT).cut(rbox(-38, 38, *Y(YWI - 1, YWO + 1), 5.0, 45.0, 4.0, "|Y"))      # well wall = a frame behind the board
        t = t.union(w).union(box(-XO - 0.2, -PODX + 0.1, *Y(YWI, YWO), ZF0, EZ0)).union(box(PODX - 0.1, XO + 0.2, *Y(YWI, YWO), ZF0, EZ0))   # low walls of the lead bays
        for sx in (1, -1):
            t = t.union(box(*sorted((sx * (PODX - ENDW), sx * PODX)), *Y(YWI, HWO - COVT), ZF0, PT))                 # pod end wall
    for sx in (1, -1):
        t = t.union(box(*sorted((sx * (XO - 2.5), sx * XO)), -YWO, YWO, ZF0, EZ0))                                  # end wall in front of the hip blocks
    t = t.union(add).union(box(XE - 0.5, NX, -10, 10, TZ, EZ0))                                                     # hip blocks, nose
    for sy in (1, -1):
        Y = lambda a, e: sorted((sy * a, sy * e))
        for x, z in SCX:                                                                                            # stand-offs with the nut pocket on the well side
            t = t.union(yc(x, z, 5.0, *Y(YWI, YWO + 1.5))).union(yc(x, z, 3.5, *Y(YWO + 1.4, YB0)))
            t = t.cut(yc(x, z, M3, *Y(YWI - 1, YB0 + 1))).cut(hexy(x, z, 5.8, *Y(YWI - 0.1, YWI + 2.6)))
        for x in (-22.0, 22.0):                                                                                     # leads from under the basket to the boards
            t = t.cut(box(x - 9, x + 9, *Y(YWI - 1, YWO + 1), ZF0 + 2, ZF0 + 5))
        for sx in (1, -1):                                                                                          # leads and plugs from a lead bay into a pod, below the cradles
            t = t.cut(box(*sorted((sx * (PODX - ENDW - 1), sx * (PODX + 1))), *Y(YB1 + 0.6, HWO - COVT - 1.6), 2.0, 22.0)).cut(box(*sorted((sx * (PODX - ENDW - 1), sx * (PODX + 1))), *Y(YWO + 2.0, HWO - COVT - 2.0), 30.0, 50.0))
    t = t.cut(cut)
    for sx in (1, -1):
        t = t.cut(box(*sorted((sx * (XO - 3.5), sx * (XO + 1))), -bm.WY + 0.5, bm.WY - 0.5, 0.2, 18.0))            # hip leads into the lead bay
        t = t.cut(rbox(sx * 26 - 22, sx * 26 + 22, -23, 23, ZF0 - 1, ZF0 + 3, 4.0))                                  # belly openings under the basket
        for sy in (1, -1):                                                                                          # and under each board
            for x in (8.0, 40.0):
                t = t.cut(rbox(sx * x - 12, sx * x + 12, *sorted((sy * (YWO + 2.0), sy * (HWO - COVT - 2.0))), ZF0 - 1, ZF0 + 3, 2.0))
    zl = 10.0                                                                                                       # nose rail lock, as the base
    return t.cut(xc(0, zl, M3, XE - 3, NX + 1)).cut(box(XE + 1.0, XE + 3.7, -2.95, 2.95, zl - 2.95, EZ0 + 1))

def rail_nose():
    return bm.rail_nose().translate((DX, 0, 0))

def cover():                         # left; the right one is its mirror image
    p = box(-PODX, PODX, HWO - COVT, HWO, ZF0, RT).union(box(-PODX, PODX, YWI, HWO, PT, RT))
    for x, z in SCX:
        p = p.union(yc(x, z, 3.5, YB1, HWO - COVT + 0.1))
    for x, z in SCX:
        p = p.cut(yc(x, z, M3, YB1 - 1, HWO + 1))
    for x in (-21.0, 21.0):                                                # PLACEHOLDER plug windows along the board's lower edge
        p = p.cut(rbox(x - 14, x + 14, HWO - COVT - 1, HWO + 1, BZ0 + 1.0, BZ0 + 11.0, 3.0, "|Y"))
    for i in range(11):                                                    # air slots
        x = -40 + i * 8.0
        p = p.cut(rbox(x - 2.0, x + 2.0, HWO - COVT - 1, HWO + 1, 13.0, 45.0 if abs(x) > 39 else 51.0, 1.9, "|Y"))
    return p

def board():                         # left board; its outer face carries the parts
    p = box(-BL / 2, BL / 2, YB0, YB1, BZ0, BZ0 + BH)
    for x, z in SCX:
        p = p.cut(yc(x, z, 1.6, YB0 - 1, YB1 + 1))
    return p

def board_screws():                  # left: 4 x (M3 x 16 button head + nut)
    p = None
    for x, z in SCX:
        q = yc(x, z, 2.8, HWO, HWO + 1.7).union(yc(x, z, 1.5, HWO - 16.0, HWO)).union(hexy(x, z, 5.5, YWI + 0.05, YWI + 2.45))
        p = q if p is None else p.union(q)
    return p

# ---------------------------------------------------------------- basket and bail
def basket():
    b = rbox(-HXB, HXB, -HYB, HYB, ZB, RIM, 3.0)
    for sy in (1, -1):
        b = b.union(box(-HXB + 3, HXB - 3, *sorted((sy * (HYB - 1), sy * (HYB + FLW))), RT + 0.2, RIM))
    b = b.cut(rbox(-HXB + WT, HXB - WT, -HYB + WT, HYB - WT, ZB + WT, RIM + 1, 1.4))
    for x in np.arange(-40.0, 40.1, 8.0):
        b = b.cut(rbox(x - 2.0, x + 2.0, -HYB - 1, HYB + 1, 4.0, 50.0, 1.9, "|Y")).cut(rbox(x - 2.0, x + 2.0, -19, 19, ZB - 1, ZB + WT + 1, 1.9))
    for y in (-16.0, -8.0, 0.0, 8.0, 16.0):
        b = b.cut(rbox(-HXB - 1, HXB + 1, y - 2.0, y + 2.0, 4.0, 46.0, 1.9, "|X"))
    return b.cut(xc(0, PIVZ, M3, -HXB - 1, HXB + 1))

def handle():                        # folded: lies inside the rim along the left wall
    z0, z1 = PIVZ - BHH / 2, PIVZ + BHH / 2
    h = rbox(-X1, X1, -Y1, Y1, z0, z1, 1.2).cut(box(-X1 + BT, X1 - BT, -Y1 - 1, Y1 - BT, z0 - 1, z1 + 1)).intersect(box(-X1 - 1, X1 + 1, 0, Y1 + 1, z0 - 1, z1 + 1))
    for sx in (1, -1):
        h = h.union(xc(0, PIVZ, EYE_R, *sorted((sx * (X1 - EYE_T), sx * X1))))
    h = h.cut(xc(0, PIVZ, M3, -HXB, HXB))
    for sx in (1, -1):
        h = h.cut(hexx(0, PIVZ, 5.7, *sorted((sx * (X1 - EYE_T - 0.1), sx * (X1 - EYE_T + NUT_D)))))
    return h

def pivots():                        # 2 x (M3 x 10 button head from outside + nyloc nut in the eye's pocket)
    p = None
    for sx in (1, -1):
        xn = X1 - EYE_T + NUT_D
        q = xc(0, PIVZ, 2.8, *sorted((sx * HXB, sx * (HXB + 1.7)))).union(xc(0, PIVZ, 1.45, *sorted((sx * (HXB - 10.0), sx * HXB))))
        q = q.union(hexx(0, PIVZ, 5.5, *sorted((sx * (xn - 4.0), sx * (xn - 0.05)))))
        p = q if p is None else p.union(q)
    return p

def M_handle(deg):                   # 0 folded, 90 upright
    return Tr(0, 0, PIVZ) @ Rx(deg) @ Tr(0, 0, -PIVZ)

# ---------------------------------------------------------------- dock under the nose, claw-held tools
M_D = bm.leg_mats(*Q_D)["shin"]      # docked: shin frame -> chassis, base position
M_DC = SH @ M_D                      # ... -> this chassis
A = mv(M_DC, np.array([PA]))[0]      # socket axis (x, y); A[2] = height of the shin point
ZM = A[2] + 1.0                      # socket mouth = taper's base
ZTOP = ZM + CONE + 0.5 + WEB + MAGH  # top of the socket blocks

def wedge_poly(clip=None):           # shin x-z: between the thumb pad's face and the finger pad's face at PHG
    M = bm.Rd(PHG)
    zt, zb = bm.ZPF - 0.5, bm.ZTD + 1.5
    q = [mv(M, np.array([[bm.XM, 0, z]]))[0] for z in (zb, zt)]
    P = [(bm.XM - 0.02, zt), (bm.XM - 0.02, zb), (q[0][0] + 0.02, q[0][2]), (q[1][0] + 0.02, q[1][2])]
    if clip is not None:             # only the part below z = clip
        f = lambda a, b: (a[0] + (b[0] - a[0]) * (clip - a[1]) / (b[1] - a[1]), clip)
        P = [f(P[0], P[1]), P[1], P[2], f(P[3], P[2])]
    return P

def tool_base():                     # shin frame, left claw
    Mi = np.linalg.inv(M_DC)
    p = bm.ext(wedge_poly(), -6.0, 6.0).union(bm.ext(wedge_poly(clip=-53.0), PA[1] - CT, -5.9))
    col = box(-CT, CT, -CT, CT, A[2] - 7.0, ZM).union(frust(CT, CT - CONE * TAN, ZM, ZM + CONE)).translate((A[0], A[1], 0))
    col = col.cut(zc(A[0], A[1], MAGR, ZM + CONE - MAGH, ZM + CONE + 1))                    # magnet in the taper's top
    p = p.union(tf(col, Mi))
    for phi in np.arange(PHG, 96.0, 10.0):                                                  # seat for the finger, and room for its swing
        p = p.cut(tf(bm.finger().union(bm.fpad()), bm.Rd(phi)))
    return p.cut(bm.shoe()).cut(bm.cshin())

def socket_cut():                    # chassis, left
    s = frust(CT + SLK, CT + SLK - (CONE + 0.5) * TAN, ZM, ZM + CONE + 0.5).union(frust(CT + SLK + 0.4, CT + SLK, ZM - 0.01, ZM + 1.5))
    return s.translate((A[0], A[1], 0)).union(zc(A[0], A[1], MAGR, ZTOP - MAGH, ZTOP + 1))

def dock():                          # bar on the nose rail, two sockets
    xf = NX + 10.0
    k = rbox(NX + 0.2, xf, -10, 10, -1.8, 14.0, 1.5).cut(cc.slot_x(NX, 0, -3, EZ0 + 1))
    pts = [(NX + 4.5, -10), (NX + 4.5, 10), (A[0] - BS, A[1] + BS), (A[0] + BS, A[1] + BS), (A[0] + BS, -A[1] - BS), (A[0] - BS, -A[1] - BS)]
    k = k.union(cq.Workplane("XY").polyline(pts).close().extrude(2.4).translate((0, 0, ZTOP - 2.4)))
    for sy in (1, -1):
        k = k.union(box(A[0] - BS, A[0] + BS, *sorted((sy * (A[1] - BS), sy * (A[1] + BS))), ZM, ZTOP))
        k = k.union(box(NX + 9.0, A[0] - BS + 0.1, *sorted((sy * 4.0, sy * 8.0)), ZTOP - 8.0, ZTOP))        # a rib under each prong
    k = k.cut(box(xf, A[0] + BS + 1, -3.2, 3.2, 5.5, ZTOP + 1))                                            # way for the driver to the lock screw
    k = k.cut(socket_cut()).cut(socket_cut().mirror("XZ"))
    return k.cut(xc(0, 10.0, M3, NX - 1, xf + 1))

def dock_screw():                    # M3 x 16 pan head from the front into the nut in the nose
    xf = NX + 10.0
    return xc(0, 10.0, 2.8, xf, xf + 2.0).union(xc(0, 10.0, 1.5, xf - 16.0, xf))

def dock_magnets():
    m = zc(A[0], A[1], 3.0, ZTOP - MAGH + 0.1, ZTOP - 0.1)
    return m.union(m.mirror("XZ"))

# ---------------------------------------------------------------- the 2026-12-24 tool set (tools6.py)
HEADX = 8.5                          # the nose lock's head seats this far ahead of the nose face (M3 x 16: tip 7.5 mm into the nose)
G6 = NS(NX=NX, RZ0=-1.8, RZ1=15.0, ZL=10.0, FLOOR=FLOOR, RAIL_D=cc.RAIL_D, slot=lambda z0, z1: cc.slot_x(NX, 0, z0, z1), HEADX=HEADX,
        SC_UP=0.5, SC_L=42.0, SC_WB=18.0, SC_WF=32.0, SC_H=10.0, MP_L=38.0, MP_WB=18.0, MP_WF=34.0)       # smaller than on the bigger robots: every gram counts here
GDROP = 1.0                          # the chassis gripper hangs this much lower than tools6 draws it, and its jaws are cut off 1 mm above the floor:
GG = NS(**dict(vars(G6), FLOOR=FLOOR - GDROP))     # the servo's upper end then passes under the nose lock's screw head (the lock is only 42.5 mm above the floor here)
TL = NS(X0=-14.0, X1=-0.5, Y0=PA[1] - CT, Y1=-11.0, ZA0=bm.ZTD + 1.0, ZA1=-53.0, YC=PA[1], ZT=-TIB + 0.5, XR=32.0, XP=14.0)   # ZT: a pad's underside, 0.5 mm above the sole; its top is then under the handle's arm
SOFT_G = dict(duster_soft=2.0, mop_leg_pad=1.5, mop_pad=4.0)               # ASSUMED weights of cloth and pads
GRIP_FIX_G = 2.0                     # ASSUMED: the chassis gripper's two M2 with nuts and washers, horn screw

def duster():                        # left claw (drawn), parked in the left socket
    return T6.duster(tool_base(), TL)

def mop_leg():                       # drawn left-handed; printed as its mirror image for the right claw
    return T6.mop_leg(tool_base(), TL)

def nose_screw():                    # M3 x 16 pan head from the front into the nut in the nose: locks gripper_chassis, scoop or mop_chassis
    xf = NX + HEADX
    return xc(0, 10.0, 2.8, xf, xf + 2.0).union(xc(0, 10.0, 1.5, xf - 16.0, xf))

def grip_parts():
    keep = box(-500, 500, -500, 500, FLOOR + 1.0, 500)
    return dict(grip_body=T6.gripper_body(GG).intersect(keep), grip_finger=T6.gripper_finger(GG).intersect(keep), grip_servo=T6.gripper_servo(GG), grip_lead=T6.gripper_lead(GG))

MINE = (("tub", 1, "nylon", ("tub",), "tub: pan, well frames, hip pockets, nose with rail", "pan down", "hip pockets are the base's (1.35 mm beside each M2 ear hole); 2.0 mm walls; 1.65 mm round the board nut pockets"),
        ("cover", 2, "nylon", ("cover_L", "cover_R"), "pod cover: side wall and roof", "side wall down", "2.0 mm wall and roof; 4.0 mm bars between slots"),
        ("basket", 1, "nylon", ("basket",), "TOOL basket: sunken lift-out basket", "floor down", f"{WT} mm walls and floor; 4.0 mm bars between slots"),
        ("handle", 1, "nylon", ("handle",), "basket: folding bail", "flat, as folded", f"{EYE_R - 5.7 / math.sqrt(3):.1f} mm round each nut pocket; bar {BT:.0f} x {BHH:.0f}"),
        ("dock", 1, "nylon", ("dock",), "tool dock for the nose rail, two sockets: parks the duster and the leg mop", "sockets' mouths up (upside down)", ""),
        ("duster", 1, "nylon", ("duster_L",), "TOOL duster, for the LEFT claw: wedge handle, taper, slotted tongue for a strip of microfibre", "on its side, tongue flat", ""),
        ("mop_leg", 1, "nylon", ("mop_leg_R",), "TOOL mop_leg, for the RIGHT claw: wedge handle, taper, pad plate", "taper up, pad plate on the bed", ""),
        ("grip_body", 1, "nylon", ("gripper_chassis_body",), "TOOL gripper_chassis: saddle for the nose rail, mount plate for a micro servo, fixed jaw, lead clip", "upside down (saddle top on the bed)", ""),
        ("grip_finger", 1, "nylon", ("gripper_chassis_finger",), "TOOL gripper_chassis: moving jaw on the servo's horn", "horn recess up", ""),
        ("scoop", 1, "nylon", ("scoop",), "TOOL scoop: dustpan for the nose rail", "as it stands, floor on the bed", ""),
        ("mop_chassis", 1, "nylon", ("mop_chassis",), "TOOL mop_chassis: pad plate for the nose rail (hook-and-loop pad underneath)", "as it stands, plate on the bed", ""))
PROBED = ("dock", "duster", "mop_leg", "grip_body", "grip_finger", "scoop", "mop_chassis")      # walls measured by tools6.wall_probe
BASE_NOTES = dict(coxa=("platform down", "base part: 1.35 mm beside each M2 ear hole, otherwise 1.6 or more (base README)"),
                  link=("back plate down", "base part: 1.35 mm beside each M2 ear hole, otherwise 1.6 or more"),
                  cshin=("head's bottom wall down", "base part: 1.35 mm beside each M2 ear hole; 2.0 mm head wall"),
                  finger=("root plate down", "base part: 1.54 mm at one slanted corner (base README)"), shin=("on its back, rail up", "base part: 2.5 mm bush plate"),
                  bush=("flange down", "base part: 1.6 mm flange"), shoe=("as fitted", "2.0 mm pad"), fpad=("flat", "2.0 mm thick"), boot=("tip down", "2.0 mm wall"))
CORE = ("tub", "rail_nose", "cover", "cover_R", "board", "board_R", "scr_board", "scr_board_R")
BASKET = ("basket", "handle", "pivots")
NOSE = dict(dock=("dock", "scr_dock", "dock_magnets"), gripper_chassis=("grip_body", "grip_finger", "grip_servo", "grip_lead", "scr_nose"),
            scoop=("scoop", "scr_nose"), mop_chassis=("mop_chassis", "mop_pad", "scr_nose"))
LEGTOOLS = dict(duster=("duster", "duster_soft"), mop_leg=("mop_leg", "mop_leg_pad"))
TOOLN = sum(LEGTOOLS.values(), ())
SKY, CLOTH, PAD, GREEN, PINK = "#7fb2e5", "#f4d21f", "#27a3d6", "#8bc34a", "#e667af"
COLOURS = dict(bm.COLOURS, cover="#e4e0d6", cover_R="#e4e0d6", board="#1d6a3f", board_R="#1d6a3f", scr_board=bm.STEEL, scr_board_R=bm.STEEL, basket="#f7f3e8", handle="#2c3644",
               pivots=bm.STEEL, dock="#f0b429", scr_dock=bm.STEEL, scr_nose=bm.STEEL, dock_magnets="#c9ced6", duster=SKY, mop_leg=SKY, mop_chassis=SKY, duster_soft=CLOTH, mop_leg_pad=PAD, mop_pad=PAD,
               grip_body=GREEN, grip_finger="#c5e1a5", grip_servo="#2f5fc0", scoop=PINK, b_red="#d0170f", b_yellow="#f5b50f", b_blue="#0f45c4")
MIRX = np.diag([-1.0, 1.0, 1.0, 1.0])
LEGS = (("FL", np.eye(4), bm.GROUPS_C), ("FR", MIRY, bm.GROUPS_C), ("RL", MIRX, bm.GROUPS_S), ("RR", MIRX @ MIRY, bm.GROUPS_S))
DOCKED = (("duster", M_DC), ("mop_leg", MIRY @ M_DC))                      # parked: duster left, leg mop right
SWAPPED = (("mop_leg", M_DC), ("duster", MIRY @ M_DC))                     # the mirror image, used to check the leg mop in the drawn (left) claw
HOLD = dict(FL=("duster",), FR=("mop_leg",))                              # carried in the claws

def brick():
    b = box(-15.9, 15.9, -7.9, 7.9, 0, 9.6)
    for i in range(4):
        for j in range(2):
            b = b.union(zc(-12 + 8 * i, -4 + 8 * j, 2.4, 9.6, 11.4))
    return b

def solids():
    s = bm.solids()
    for n in ("deck", "pillars", "hw_body", "board2"):
        s.pop(n)
    s.update(tub=tub(), rail_nose=rail_nose(), cover=cover(), board=board(), scr_board=board_screws(), basket=basket(), handle=handle(), pivots=pivots(),
             dock=dock(), scr_dock=dock_screw(), dock_magnets=dock_magnets(), duster=duster(), duster_soft=T6.duster_soft(TL), mop_leg=mop_leg(), mop_leg_pad=T6.mop_leg_pad(TL),
             scoop=T6.scoop(G6), mop_chassis=T6.mop_chassis(G6), mop_pad=T6.mop_chassis_pad(G6), scr_nose=nose_screw(), **grip_parts())
    for n in ("cover", "board", "scr_board"):
        s[n + "_R"] = s[n].mirror("XZ")
    return s

def _layout(nose, docked, held, poses, handle_deg, grip_phi):
    """[(solid name, key, 4 x 4 matrix)] of the whole robot in chassis coordinates."""
    out = [(n, n, np.eye(4)) for n in CORE + ("basket", "pivots")] + [("handle", "handle", M_handle(handle_deg))]
    out += [(n, n, T6.M_grip(GG, grip_phi) if n == "grip_finger" else np.eye(4)) for n in NOSE.get(nose, ())]
    out += [(n, n, M) for t, M in (docked or ()) for n in LEGTOOLS[t]]
    held = held or {}
    for k, S, G in LEGS:
        q = tuple((poses or {}).get(k, bm.WALK))
        if k in held:
            q = q[:3] + (PHG,)
        m = bm.leg_mats(*q)
        out += [(n, f"{k} {n}", S @ SH @ m[g]) for g, names in G.items() for n in names]
        out += [(n, f"{k} {n}", S @ SH @ m["shin"]) for t in held.get(k, ()) for n in LEGTOOLS[t]]
    return out

def placed(s, nose="dock", docked=DOCKED, held=None, poses=None, handle_deg=0.0, grip_phi=0.0):
    """Every solid of the robot in chassis coordinates; leg parts (and what a claw holds) prefixed with the leg."""
    return {k: (s[n] if np.allclose(M, np.eye(4)) else tf(s[n], M)) for n, k, M in _layout(nose, docked, held, poses, handle_deg, grip_phi)}

def items(nose="dock", docked=DOCKED, held=None, poses=None, handle_deg=0.0, grip_phi=0.0, dz=-FLOOR, extra=(), lead=False):
    P = Tr(0, 0, dz)
    return [(n, P @ M) for n, k, M in _layout(nose, docked, held, poses, handle_deg, grip_phi) if lead or n != "grip_lead"] + list(extra)

def isleg(k):                         # a leg's own solid (not a tool it holds)
    return k[:3] in ("FL ", "FR ", "RL ", "RR ") and k[3:] not in TOOLN

def sweep(test, start, **kw):         # bm.sweep, but a start pose that already clashes is reported instead of raised
    h = test(start)
    return [float(start), float(start), h, h] if h else bm.sweep(test, start, **kw)

def clash(New, All, skip=()):
    return hits(boxed(New), boxed(All), skip=tuple(frozenset(p) for p in skip), tol=0.3)

SK = [("board", "scr_board"), ("board_R", "scr_board_R"), ("tub", "rail_nose"), ("dock", "dock_magnets")]
def whole(A):
    """Everything that is not a leg's own solid against the legs and against each other."""
    N = {n: v for n, v in A.items() if not isleg(n)}
    return clash(N, {n: v for n, v in A.items() if isleg(n)}) + sorted(set("/".join(sorted(h.split("/"))) for h in clash(N, N, SK)))

def export(s):
    os.makedirs(OUT, exist_ok=True)
    res, dims = [], {}
    def one(fn, sol):
        p = os.path.join(OUT, f"{fn}.step")
        cq.exporters.export(sol, p)
        back = cq.importers.importStep(p)
        ns = len(back.solids().vals())
        res.append((fn, back.val().isValid() and ns == 1 and back.val().Volume() > 0 and abs(back.val().Volume() - sol.val().Volume()) < 1.0, ns, back.val().Volume()))
        bbx = back.val().BoundingBox()
        dims[fn] = sorted((bbx.xlen, bbx.ylen, bbx.zlen))
    for n, k, mat, names, _ in bm.PRINTED:
        if n in ("tub", "deck"):
            continue
        sol = s[n].union(s["rail_shin"]) if n == "shin" else s[n]
        for i, fn in enumerate(names):
            one(fn, sol if i == 0 else sol.mirror("XZ"))
    for n, k, mat, names, *_ in MINE:
        sol = s[n].union(s["rail_nose"]) if n == "tub" else s[n]
        for i, fn in enumerate(names):
            one(fn, sol.mirror("XZ") if (i == 1 or fn.endswith("_R")) else sol)
    want = {r[0] + ".step" for r in res}
    old = sorted(f for f in os.listdir(OUT) if f.endswith(".step") and f not in want)
    for f in old:                                                          # files of the earlier tool set (rake, wand)
        os.remove(os.path.join(OUT, f))
    return res, dims, old

def dock_path(n=13):
    """Front left claw with its tool: the taper's base centre kept on the socket's axis, L mm below its seat.
    -> [(L, q, tilt deg, yaw deg, sideways error of the taper mm, free play a side mm)]"""
    Mi = np.linalg.inv(M_DC)
    pT = np.append(mv(Mi, np.array([[A[0], A[1], ZM]]))[0], 1.0)
    uz, ux = Mi[:3, :3] @ np.array([0, 0, 1.0]), Mi[:3, :3] @ np.array([1.0, 0, 0])
    out, q = [], np.array(Q_D)
    for L in range(n):
        tgt = np.array([A[0], A[1], ZM - L])
        q = fsolve(lambda v: (SH @ bm.leg_mats(*v)["shin"] @ pT)[:3] - tgt, q, xtol=1e-10)
        R = bm.leg_mats(*q)["shin"][:3, :3]
        z, x = R @ uz, R @ ux
        tilt, yaw = math.degrees(math.acos(min(1.0, z[2]))), math.degrees(math.atan2(x[1], x[0]))
        hw = CT - CONE * TAN
        err = CONE * math.sin(math.radians(tilt)) + hw * math.sqrt(2) * abs(math.sin(math.radians(yaw)))
        out.append((L, [float(v) for v in q], tilt, yaw, err, SLK + min(L, CONE + 0.5) * TAN + (1e9 if L > CONE else 0.0)))
    return out

NY = {"tub", "rail_nose", "cover", "cover_R", "basket", "handle", "dock", "duster", "mop_leg", "grip_body", "grip_finger", "scoop", "mop_chassis", "coxa", "link", "shin", "rail_shin",
      "cshin", "finger", "bush_hip", "bush_knee", "bush_foot"}
CONFIGS = (("bare", "nothing on the nose, claws empty", None, (), None, 0.0),
           ("dock", "dock on the nose, duster and leg mop parked", "dock", DOCKED, None, 1.6 + 4 * MAG_G),
           ("scoop", "scoop on the nose, claws empty", "scoop", (), None, 1.6),
           ("mop_chassis", "mop_chassis on the nose, claws empty", "mop_chassis", (), None, 1.6),
           ("gripper_chassis", "gripper_chassis on the nose, claws empty", "gripper_chassis", (), None, 1.6 + GRIP_FIX_G),
           ("gripper_chassis+", "gripper_chassis on the nose, duster and leg mop in the claws", "gripper_chassis", (), HOLD, 1.6 + GRIP_FIX_G + 2 * MAG_G))


def checks(s, info, PTS):
    OUTL, FAILS = [], []
    def say(t=""):
        OUTL.append(t)
        log(t)
    def verdict(t, bad):
        bad = list(bad)
        say(f"    {'ok  ' if not bad else 'FAIL'} {t}" + (f": {', '.join(bad[:6])}" if bad else ""))
        if bad:
            FAILS.append(t)
        return not bad
    T0 = time.time()
    dens = lambda mat: bm.NYLON if mat == "nylon" else bm.TPU
    vol = lambda n: info[n][0] + (info["rail_nose"][0] if n == "tub" else info["rail_shin"][0] if n == "shin" else 0.0)
    gb = {n: k * vol(n) / 1000 * dens(mat) for n, k, mat, _, _ in bm.PRINTED if n not in ("tub", "deck")}
    w = {n: vol(n) / 1000 * dens(mat) for n, k, mat, *_ in MINE}                                    # g each
    # ---- mass and knee torque by what is fitted
    def gm(n):
        if n in NY:
            return info[n][0] / 1000 * bm.NYLON
        if n in ("shoe", "fpad", "boot"):
            return info[n][0] / 1000 * bm.TPU
        if n in ("hip", "knee", "foot", "micro", "grip_servo"):
            return bm.SERVO_G
        if n in ("board", "board_R"):
            return bm.BOARDS_G / 2
        return SOFT_G.get(n, 0.0)
    LUMP = bm.FAST_G + 8 * 1.6 + 2 * 1.3 + LEADS_G                                                  # base fasteners, board screws, pivots, leads: taken at the middle
    xfoot = float(mv(SH @ bm.leg_mats(*bm.WALK)["shin"], np.array([[bm.SOLE_X, 0, -TIB]]))[0][0])
    cap = 1000 * bm.carry_kg()
    cfg = {}
    for key, label, nose, docked, held, lump in CONFIGS:
        it = items(nose=nose, docked=docked, held=held, dz=0.0, lead=True)
        m = np.array([gm(n) for n, M in it])
        x = np.array([mv(M, info[n][3][None])[0][0] for n, M in it])
        tot = float(m.sum() + LUMP + lump)
        xcg = float((m * x).sum() / tot)
        share = 0.5 + xcg / (2 * xfoot)
        cfg[key] = dict(label=label, tot=tot, xcg=xcg, share=share, knee=bm.torque(kg=2 * share * tot / 1000), spare=cap - 2 * share * tot, plain=cap - tot)
    for c in cfg.values():
        c["add"] = c["tot"] - cfg["bare"]["tot"]
        c["bricks"] = max(0, int(c["plain"] / BRICK_G))
    tot = cfg["dock"]["tot"]
    bm.ROBOT_KG = tot / 1000.0
    heavy = max(cfg, key=lambda k: cfg[k]["knee"])
    inner = (2 * (HXB - WT), 2 * (HYB - WT), RIM - ZB - WT)
    ml = rbox(-HXB + WT, HXB - WT, -HYB + WT, HYB - WT, ZB + WT, RIM, 1.4).val().Volume() / 1000
    bricks_v = int(ml * PACK / BRICK_ML)
    lo, hi = bm.extent(PTS, items())
    lo0, hi0 = bm.extent(PTS, items(nose=None, docked=()))
    blo, bhi = bm.extent(PTS, [(n, Tr(0, 0, -FLOOR)) for n in CORE + ("basket",)])
    lens = {t: float(np.subtract(*bm.extent(PTS, items(nose=t, docked=()))[::-1])[0]) for t in ("gripper_chassis", "scoop", "mop_chassis")}
    say(f"overall standing: {hi0[0] - lo0[0]:.0f} x {hi0[1] - lo0[1]:.0f} x {hi0[2]:.0f} mm with nothing on the nose; {hi[0] - lo[0]:.0f} mm long with the dock and both tools parked, "
        + ", ".join(f"{v:.0f} with {t}" for t, v in lens.items()) + f"; chassis {bhi[0] - blo[0]:.0f} x {bhi[1] - blo[1]:.0f} mm, "
        f"body top (roofs) {RT - FLOOR:.1f}, basket rim {RIM - FLOOR:.1f}, belly {ZF0 - FLOOR:.1f} above the floor. Hip axes at +-{XH:.1f}, +-{YH:.0f} ({DX} further out than the base)")
    say(f"boards: both 100 x 60 on edge, outer faces {YB1:.1f} from the centre line with {COMP:.0f} mm of room to the cover (ASSUMED enough), {STAND} mm behind; holes 92 x 52")
    say(f"basket: inside {inner[0]:.0f} x {inner[1]:.0f} x {inner[2]:.1f} mm, {ml:.0f} ml, {bricks_v} LEGO 2x4 loose by the volume rule (x {PACK} / {BRICK_ML} ml) = {bricks_v * BRICK_G:.0f} g; "
        f"floor {ZB + WT - FLOOR:.0f} mm above the ground; lifts out by the bail, emptied by hand; {w['basket']:.1f} g + bail {w['handle']:.1f} g")
    prints_core = sum(gb.values()) + sum(k * w[n] for n, k, *_ in MINE if n in ("tub", "cover", "basket", "handle"))
    say(f"mass with nothing on the nose: {cfg['bare']['tot']:.0f} g estimated = prints {prints_core:.0f} (solid) + 14 servos {14 * bm.SERVO_G:.0f} + boards {bm.BOARDS_G:.0f} (ASSUMED) + base fasteners {bm.FAST_G:.0f} (ASSUMED) "
        f"+ board screws and pivots {8 * 1.6 + 2 * 1.3:.0f} + leads {LEADS_G:.0f} (ASSUMED); no battery")
    for n, k, mat, names, what, *_ in MINE:
        plo, phi = info[n][1], info[n][2]
        say(f"    {', '.join(names):24s} x{k} {mat:5s} {w[n]:5.1f} g each   {phi[0] - plo[0]:.0f} x {phi[1] - plo[1]:.0f} x {phi[2] - plo[2]:.0f} mm   {what}")
    say(f"WHAT IT CAN CARRY. Rule used so far (the base's): the knees are at half of the {bm.STALL} kg.cm stall (ASSUMED) when the robot weighs {cap:.0f} g in all, the four feet sharing evenly. "
        f"Second number: the claws and whatever is on the nose put the centre of mass ahead of the middle, so a FRONT foot of a trot pair carries more than half (plain lever estimate, front feet {xfoot:.0f} mm ahead of the middle):")
    for c in cfg.values():
        say(f"    {c['label']:62s} +{c['add']:4.0f} g = {c['tot']:4.0f} g: " + (f"may carry {c['plain']:.0f} g = {c['bricks']} LEGO 2x4" if c["plain"] >= 0 else f"NOTHING, {-c['plain']:.0f} g over the line empty")
            + f" by the even-share rule; centre of mass {c['xcg']:+5.1f} mm, front foot {100 * c['share']:.0f} %, front knee {c['knee']:.2f} kg.cm = {100 * c['knee'] / bm.STALL:.0f} % of stall with the basket empty")
    say(f"    the basket holds {bricks_v} bricks by volume ({bricks_v * BRICK_G:.0f} g): it must never be filled on this robot. Heaviest on the front knees: {cfg[heavy]['label']}. A battery is not drawn and would come out of the same allowance")
    say(f"ankle torque: {bm.ankle_torque(kg=2 * cfg[heavy]['share'] * cfg[heavy]['tot'] / 1000):.2f} kg.cm in the heaviest case (claw sole {bm.SOLE_X:.2f} mm off the ankle axis, shin plumb)")
    # ---- clashes, drawn stance
    bm.use(bm.GROUPS_C)
    Aall = placed(s)
    verdict("no clash, drawn stance, dock on, duster parked left and leg mop right (tub, covers, boards, screws, basket, bail, dock, tools with cloth and pad, against each other and every solid of the four legs)", whole(Aall))
    verdict("no clash, the same with the leg mop parked left and the duster right (mirror image of the robot as built, used for the leg mop's docking check)", whole(placed(s, docked=SWAPPED)))
    hb = []
    for deg in (0, 15, 30, 45, 60, 75, 90):
        hb += [f"{h} at {deg}" for h in clash(dict(handle=tf(s["handle"], M_handle(deg))), {n: v for n, v in Aall.items() if n not in ("handle", "pivots")})]
    verdict(f"bail swings 0 (folded) to 90 (up), grip {Y1 + PIVZ - FLOOR:.0f} mm above the floor when up; 15 degree steps", hb)
    # ---- fitting paths
    up = np.array([0, 0, 1.0])
    dockn = NOSE["dock"] + TOOLN
    verdict("basket with bail lifts straight out, 70 mm (dock on, both tools parked)", bm.path({n: Aall[n] for n in BASKET}, {n: v for n, v in Aall.items() if n not in BASKET}, up, 70, step=2.0))
    verdict("left cover goes on sideways over the board, 20 mm (basket out)", bm.path(dict(cover=Aall["cover"]), {n: v for n, v in Aall.items() if n not in ("cover", "scr_board") + BASKET}, np.array([0, 1.0, 0]), 20))
    verdict("left board goes onto its stand-offs sideways, 15 mm (cover off)", bm.path(dict(board=Aall["board"]), {n: v for n, v in Aall.items() if n not in ("cover", "scr_board", "board")}, np.array([0, 1.0, 0]), 15))
    verdict("dock slides down the nose rail from above, 30 mm (tools out)", bm.path(dict(dock=Aall["dock"], dock_magnets=Aall["dock_magnets"]), {n: v for n, v in Aall.items() if n not in dockn}, up, 30))
    drv = {"driver dock": xc(0, 10.0, 2.0, NX + 12.1, NX + 55.0)}
    for i, (x, z) in enumerate(SCX):
        drv[f"driver board screw {i}"] = yc(x, z, 2.0, HWO + 1.8, HWO + 45.0)
    verdict("a driver reaches the dock screw and the left side's four board screws (drawn stance, tools parked)", clash(drv, Aall))
    # ---- nose tools: gripper_chassis, scoop, mop_chassis (dock off), with the duster and the leg mop carried in the claws
    say("nose tools (one at a time on the nose rail in place of the dock; duster held in the left claw and leg mop in the right):")
    NA = {}
    for t in ("gripper_chassis", "scoop", "mop_chassis"):
        An = placed(s, nose=t, docked=(), held=HOLD)
        NA[t] = An
        verdict(f"{t}: no clash standing, against the whole robot and the held tools", whole(An))
        mov = {n: An[n] for n in NOSE[t] if n != "scr_nose"}
        verdict(f"{t}: slides down the nose rail from above, 30 mm", bm.path(mov, {n: v for n, v in An.items() if n not in NOSE[t]}, up, 30))
        verdict(f"{t}: the lock screw goes in from the front, 18 mm, and a driver reaches it", bm.path(dict(scr_nose=An["scr_nose"]), {n: v for n, v in An.items() if n not in ("scr_nose", "grip_lead")}, np.array([1.0, 0, 0]), 18)
                + clash({"driver": xc(0, 10.0, 2.0, NX + HEADX + 2.1, NX + HEADX + 47.0)}, {n: v for n, v in An.items() if n != "grip_lead"}))
    # gripper_chassis
    An = NA["gripper_chassis"]
    rest = {n: v for n, v in An.items() if n != "grip_finger"}
    openable = 0
    for phi in range(5, 95, 5):
        if clash(dict(grip_finger=tf(s["grip_finger"], T6.M_grip(GG, float(phi)))), rest):
            break
        openable = phi
    gap = T6.grip_gap(openable)
    verdict(f"gripper_chassis: the moving jaw opens {openable} deg clear of everything = {gap:.0f} mm between the jaw tips (35 needed); {T6.G_GAP} mm when parallel", [] if gap >= 35.0 else [f"only {gap:.0f} mm"])
    bx, by = T6.grip_brick_xy(GG)
    phb = T6.grip_phi_brick()
    Ab = placed(s, nose="gripper_chassis", docked=(), held=HOLD, grip_phi=phb)
    verdict(f"gripper_chassis: shut on a 2x4 brick lying on the floor, long side forward, centre {bx - NX:.0f} mm ahead of the nose (jaw at {phb:+.1f} deg): brick clear of body, jaw, servo and the robot",
            clash(dict(brick=brick().translate((bx, by, FLOOR))), Ab))
    verdict("gripper_chassis: micro servo goes up into the mount plate's window (tool on the bench), 30 mm", bm.path(dict(grip_servo=An["grip_servo"]), dict(grip_body=An["grip_body"]), np.array([0, 0, -1.0]), 30))
    verdict("gripper_chassis: moving jaw goes up onto the horn, 8 mm", bm.path(dict(grip_finger=An["grip_finger"]), dict(grip_body=An["grip_body"], grip_servo=An["grip_servo"]), np.array([0, 0, -1.0]), 8))
    XS, YS = T6.grip_xy(GG)
    YCs = YS - T6.mL / 2 + T6.mOFF
    edrv = {f"driver ear {i}": zc(XS, YCs + sy * T6.mHOLE / 2, 2.0, FLOOR - GDROP + T6.G_EAR1 + T6.G_PLT + 2.0, FLOOR - GDROP + T6.G_EAR1 + T6.G_PLT + 40.0) for i, sy in enumerate((1, -1))}
    verdict("gripper_chassis: a driver reaches both ear screws from above with the tool on the robot", clash(edrv, {n: v for n, v in An.items() if n != "grip_lead"}))
    jaw0, jaw1 = info["grip_finger"][1][2] - FLOOR, FLOOR - GDROP + T6.G_F1 - FLOOR
    say(f"    gripper_chassis hangs {GDROP} mm lower than on the other robots and its jaws are cut off at the bottom: jaws {jaw0:.1f} to {jaw1:.1f} mm above the floor in the drawn standing stance (thighs {bm.A0:.0f} deg, shins plumb)")
    # scoop on the floor
    a1 = math.degrees(math.asin(math.sin(math.radians(bm.A0)) + G6.SC_UP / bm.FEM))
    low = (bm.SPLAY, a1, 90.0 + a1, 0.0)
    verdict(f"scoop: body lowered {G6.SC_UP} mm so that the scoop's floor lies on the ground (thighs {bm.A0:.1f} -> {a1:.1f} deg, shins plumb): no clash", whole(placed(s, nose="scoop", docked=(), held=HOLD, poses=dict(FL=low, FR=low, RL=low, RR=low))))
    sc_mouth, mop_size = 2 * G6.SC_WF, (G6.MP_L, 2 * G6.MP_WB, 2 * G6.MP_WF)
    say(f"    scoop: underside {G6.SC_UP} mm above the floor in the drawn stance, lip 0.6 mm then a 45 deg ramp; mouth {sc_mouth:.0f} mm wide, {G6.SC_L:.0f} mm deep, walls {G6.SC_H:.0f} mm. "
        f"mop_chassis: plate {mop_size[0]:.0f} mm long, {mop_size[1]:.0f} to {mop_size[2]:.0f} wide, its pad (drawn {T6.SOFT_P:.0f} mm thick) on the floor in the drawn stance")
    say(f"    duster: tongue {TL.XR - TL.X0:.0f} x {TL.ZA1 - TL.ZT - T6.SOFT_D:.0f} x 2.4 mm, with its cloth it reaches {TL.XR + T6.SOFT_D - 10.0:.0f} mm beyond the shut claw's thumb; "
        f"mop_leg: pad {TL.XP - TL.X0:.0f} x {TL.Y1 - TL.Y0:.0f} mm beside the claw, its underside {TL.ZT + TIB:.0f} mm above the sole")
    # ---- the base's leg assembly on this tub
    say("assembly of a leg on THIS tub (the base's proof re-run with this tub and the left cover moved to the base's hip position):")
    back = Tr(-DX, 0, 0)
    s2 = dict(s, tub=tf(s["tub"], back), rail_nose=tf(s["rail_nose"], back), deck=tf(s["cover"], back))
    nfail = bm.assembly_proof(s2, say=say)
    if nfail:
        FAILS.append("leg assembly proof")
    say(f"assembly: {'all steps clear' if not nfail else f'{nfail} step(s) FAILED'}")
    # ---- ranges and the dock, cached on the source text
    key = hashlib.md5((open(os.path.abspath(__file__)).read().split("def picture(")[0] + open(bm.__file__).read() + open(T6.__file__).read()).encode()).hexdigest()
    cp = os.path.join(lc.TMP, f"{PRE}_ranges.json")
    R = json.load(open(cp)) if os.path.exists(cp) else {}
    if R.get("key") != key:
        R = dict(key=key)
        fixed = CORE + BASKET + NOSE["dock"]
        body = boxed({n: tf(Aall[n], back) for n in fixed})
        bodyt = boxed({n: tf(Aall[n], back) for n in fixed + TOOLN})
        oth = lambda ks, Asrc=Aall: boxed({n: tf(v, back) for n, v in Asrc.items() if n[:2] in ks})
        bm.use(bm.GROUPS_C)
        R["hip_f"] = sweep(lambda t: bm.pose_hits(s, body, t, bm.A0, bm.PSI0, others=oth(("FR", "RL"))), bm.SPLAY)
        R["hip_ft"] = sweep(lambda t: bm.pose_hits(s, bodyt, t, bm.A0, bm.PSI0, others=oth(("FR", "RL"))), bm.SPLAY)
        for t in ("gripper_chassis", "scoop", "mop_chassis"):
            An = placed(s, nose=t, docked=())
            bn = boxed({n: tf(An[n], back) for n in CORE + BASKET + NOSE[t]})
            R[f"hip_{t}"] = sweep(lambda th: bm.pose_hits(s, bn, th, bm.A0, bm.PSI0, others=oth(("FR", "RL"), An)), bm.SPLAY)
        log("  front hip done")
        R["knee_f"] = sweep(lambda x: bm.pose_hits(s, bodyt, bm.SPLAY, x, 90.0), bm.A0)
        R["ankle_f"] = sweep(lambda x: bm.pose_hits(s, bodyt, bm.SPLAY, 20.0, x), 90.0, span=235)
        log("  front knee, ankle done")
        rear = Tr(-DX, 0, 0) @ Rz(180.0)
        bodyr = boxed({n: tf(Aall[n], rear) for n in fixed})
        othr = boxed({n: tf(v, rear) for n, v in Aall.items() if n[:2] in ("RL", "FR")})
        bm.use(bm.GROUPS_S)
        R["hip_r"] = sweep(lambda t: bm.pose_hits(s, bodyr, t, bm.A0, bm.PSI0, others=othr), bm.SPLAY)
        R["knee_r"] = sweep(lambda x: bm.pose_hits(s, bodyr, bm.SPLAY, x, 90.0), bm.A0)
        R["ankle_r"] = sweep(lambda x: bm.pose_hits(s, bodyr, bm.SPLAY, 20.0, x), 90.0, span=235)
        log("  rear done")
        # dock, for each tool in the drawn (left) claw with the other one parked on the right: path, carried away, release, withdrawal
        P = dock_path()
        ot = oth(("FR", "RL"))
        for tool, other in (("duster", "mop_leg"), ("mop_leg", "duster")):
            tn, on = LEGTOOLS[tool], LEGTOOLS[other]
            parked_o = {n: tf(s[n], back @ MIRY @ M_DC) for n in on}
            parked_t = {n: tf(s[n], back @ M_DC) for n in tn}
            base_ = {n: tf(Aall[n], back) for n in fixed}
            bodyn = boxed({n: v for n, v in base_.items() if n != "dock"} | parked_o | {tool: base_["dock"]})      # the dock under the held tool's name: that pair is skipped, the taper's fit is judged by the error numbers
            bm.use(dict(bm.GROUPS_C, shin=bm.GROUPS_C["shin"] + tn))
            D = dict(path=[dict(L=L, q=q, tilt=tilt, yaw=yaw, err=err, play=play, hits=bm.pose_hits(s, bodyn, q[0], q[1], q[2], PHG, others=ot)) for L, q, tilt, yaw, err, play in P])
            qa = P[-1][1]
            bodyk = boxed(base_ | parked_o)
            D["away"] = [dict(q=[qa[0] + d, qa[1], qa[2]], hits=bm.pose_hits(s, bodyk, qa[0] + d, qa[1], qa[2], PHG, others=ot)) for d in (5.0, 10.0, 20.0, 30.0)]
            bm.use(bm.GROUPS_C)
            bodyd = boxed(base_ | parked_o | parked_t)
            D["release"] = [dict(phi=phi, hits=bm.pose_hits(s, bodyd, Q_D[0], Q_D[1], Q_D[2], phi, others=ot)) for phi in (PHG, 20.0, 25.0, 30.0, PH_OPEN)]
            D["withdraw"] = [dict(q=[Q_D[0] + d, Q_D[1], Q_D[2] - 3.0], hits=bm.pose_hits(s, bodyd, Q_D[0] + d, Q_D[1], Q_D[2] - 3.0, PH_OPEN, others=ot)) for d in (0.0, 5.0, 10.0, 15.0, 20.0, 25.0, 30.0)]
            D["low"] = float(min(mv(M_DC, PTS[n])[:, 2].min() for n in tn) - FLOOR)
            R[f"dock_{tool}"] = D
            log(f"  dock, {tool} done")
        json.dump(R, open(cp, "w"), default=float)
    st = lambda a: ", ".join(a) or "nothing"
    h0, h1, a0, a1_ = R["hip_f"]
    say(f"hip swing, front (claw leg; basket in, dock on, tools out; neighbours standing): theta {h0:+.0f} to {h1:+.0f} ({bm.SPLAY - h0:.0f} forward, {h1 - bm.SPLAY:.0f} back of the drawn {bm.SPLAY:.0f}). Stops: {st(a0)} | {st(a1_)}")
    h0, h1, a0, a1_ = R["hip_ft"]
    say(f"hip swing, front, duster and leg mop parked: theta {h0:+.0f} to {h1:+.0f} ({bm.SPLAY - h0:.0f} forward, {h1 - bm.SPLAY:.0f} back). Stops: {st(a0)} | {st(a1_)}")
    for t in ("gripper_chassis", "scoop", "mop_chassis"):
        h0, h1, a0, a1_ = R[f"hip_{t}"]
        say(f"hip swing, front, {t} on the nose (claw empty): theta {h0:+.0f} to {h1:+.0f}. Stops: {st(a0)} | {st(a1_)}")
    h0, h1, a0, a1_ = R["hip_r"]
    say(f"hip swing, rear (stock leg): {bm.SPLAY - h0:.0f} towards the tail, {h1 - bm.SPLAY:.0f} towards the middle. Stops: {st(a0)} | {st(a1_)}")
    for tag, nm in (("f", "front, claw; tools parked"), ("r", "rear")):
        k0, k1, a0, a1_ = R[f"knee_{tag}"]
        j0, j1, b0, b1 = R[f"ankle_{tag}"]
        say(f"knee range ({nm}): alpha {k0:+.0f} to {k1:+.0f}, shin square. Stops: {st(a0)} | {st(a1_)}")
        say(f"ankle range ({nm}): psi {j0:+.0f} to {j1:+.0f}, thigh at +20. Stops: {st(b0)} | {st(b1)}")
    P = R["dock_duster"]["path"]
    say(f"tool dock: sockets under a bar on the nose rail at ({A[0]:.0f}, +-{A[1]:.0f}), mouths {ZM - FLOOR:.1f} mm above the floor, open downwards; docked pose of a front leg theta {Q_D[0]:.0f}, alpha {Q_D[1]:.0f}, psi {Q_D[2]:.0f} (shin plumb). "
        "Unchanged from the earlier set: the duster and the leg mop have the same wedge handle and taper as the wand and rake had")
    say("tool swap, insertion path (taper's base centre kept on the socket axis; mm below the seat: hip / thigh / ankle, tilt, yaw, taper's sideways error vs free play a side):")
    for p in P:
        say(f"    {p['L']:2d} mm: {p['q'][0]:6.1f} {p['q'][1]:6.1f} {p['q'][2]:6.1f}   tilt {p['tilt']:4.1f}  yaw {p['yaw']:+5.1f}   error {p['err']:.2f}" + (f" vs play {p['play']:.2f} {'ok' if p['err'] <= p['play'] else 'JAMS'}" if p["L"] <= CONE else "   (taper below the socket)"))
    works = {}
    for tool, other in (("duster", "mop_leg"), ("mop_leg", "duster")):
        D = R[f"dock_{tool}"]
        fit = [p for p in D["path"] if p["L"] <= CONE and p["err"] > p["play"]]
        ph = [f"{h} at {p['L']} mm" for p in D["path"] for h in p["hits"]]
        rel = [f"{h} at phi {r['phi']:.0f}" for r in D["release"] for h in r["hits"]]
        wd = [f"{h} at theta {r['q'][0]:.0f}" for r in D["withdraw"] for h in r["hits"]]
        aw = [f"{h} at theta {r['q'][0]:.0f}" for r in D["away"] for h in r["hits"]]
        lowp = D["low"] - (len(D["path"]) - 1)
        works[tool] = not fit and not ph and not rel and not wd and not aw and lowp > 0.5
        say(f"tool swap, {tool} (in the left claw, {other} parked on the right{'' if tool == 'duster' else ': the mirror image of the robot as built'}): by itself {'yes, in geometry' if works[tool] else 'NOT SHOWN'}: "
            f"taper {'fits at every step' if not fit else 'JAMS at ' + ', '.join(str(p['L']) + ' mm' for p in fit)}; "
            f"clashes on the path (leg and held tool with its cloth or pad against everything; the taper against its own socket is judged by the error column): {ph if ph else 'none'}; "
            f"finger opening {PHG:.0f} to {PH_OPEN:.0f} at the dock: {rel if rel else 'clear'}; open claw leaving the parked tool sideways (ankle 3 deg out, then hip 0 to 30 deg outwards): {wd if wd else 'clear'}; "
            f"carrying the tool away 12 mm below its seat (hip 5 to 30 deg outwards): {aw if aw else 'clear'}; lowest point of the tool {D['low']:.1f} mm above the floor parked, {lowp:.1f} at the start of the path")
        if not works[tool]:
            FAILS.append(f"tool swap, {tool}")
    say("    not checked for the tool swap: balance on three feet, servo accuracy and backlash against the play, the magnets' pull")
    # ---- STEP, walls
    res, dims, old = export(s)
    okall = all(r[1] for r in res)
    small = [f"{fn} {d[0]:.1f} x {d[1]:.1f} x {d[2]:.1f}" for fn, d in dims.items() if d[0] < 2.0 - 1e-6 or d[2] < 10.0 - 1e-6]
    say(f"STEP: {len(res)} files, each re-imported: {'all valid single solids, volume as built' if okall else 'SOME BAD: ' + str([r for r in res if not r[1]])}" + (f"; removed from the folder: {', '.join(old)}" if old else ""))
    say(f"size rule (at least 2 x 2 x 10 mm, bounding box): {'all files pass' if not small else 'FAIL ' + '; '.join(small)}")
    if not okall or small:
        FAILS.append("STEP files")
    walls = {}
    for n in PROBED:
        wp = T6.wall_probe(s[n])
        walls[n] = wp
        say(f"    wall probe {n:12s} thinnest {wp['wall']:.2f} mm at {wp['at']}, {100 * wp['under16']:.1f} % of the surface under 1.6")
        if wp["wall"] < 1.58:
            FAILS.append(f"{n}: wall {wp['wall']:.2f}")
    say(f"checks: {'ALL PASSED' if not FAILS else 'FAILED: ' + '; '.join(FAILS)} ({time.time() - T0:.0f} s)")
    # ---- PARTS.md
    rows = []
    for n, k, mat, names, what, o, thin in MINE:
        for fn in names:
            d = dims[fn]
            rows.append(f"| `{fn}.step` | {k // len(names)} | PA12 nylon | {what} | {o} | {d[2]:.0f} x {d[1]:.0f} x {d[0]:.0f} | {w[n]:.1f} | {thin or '%.2f mm (measured, ray probe)' % walls[n]['wall']} |")
    for n, k, mat, names, note in bm.PRINTED:
        if n in ("tub", "deck"):
            continue
        o, thin = BASE_NOTES[n]
        tag = "TOOL gripper_leg: " if n in ("cshin", "finger", "shoe", "fpad") else ""
        for fn in names:
            d = dims[fn]
            rows.append(f"| `{fn}.step` | {k // len(names)} | {'PA12 nylon' if mat == 'nylon' else 'TPU'} | {tag}{note} ({n}, base) | {o} | {d[2]:.0f} x {d[1]:.0f} x {d[0]:.0f} | {gb[n] / k:.1f} | {thin} |")
    nfiles = len(res)
    npieces = sum(k for n, k, *_ in bm.PRINTED if n not in ("tub", "deck")) + sum(k for _, k, *_ in MINE)
    hipr = lambda t: f"{R[f'hip_{t}'][0]:+.0f} to {R[f'hip_{t}'][1]:+.0f} deg"
    dk = lambda t: "passed" if works[t] else "NOT SHOWN"
    c = cfg
    carry = lambda k: (f"{c[k]['plain']:.0f} g ({c[k]['bricks']} x LEGO 2x4)" if c[k]["plain"] >= 0 else f"nothing ({-c[k]['plain']:.0f} g over the line empty)")
    cfg_rows = "\n".join(f"| {v['label']} | {v['add']:.0f} | {v['tot']:.0f} | {carry(k)} | {v['xcg']:+.1f} | {100 * v['share']:.0f} % | {v['knee']:.2f} | {100 * v['knee'] / bm.STALL:.0f} % |" for k, v in c.items())
    md = f"""# boards_on_edge_mg92b: printable set (generated by `_src/boards_on_edge_mg92b/boards_on_edge_mg92b.py`, 2026-12-24)

The `r4_boards_on_edge` idea on the shared MG92B base (`_src/base_mg92b`): the two boards stand on edge in side pods, the basket
sinks through the whole body between them, and the nose rail carries either the tool dock or one chassis tool. Legs, hip pockets
and joints are the base's; the tub is new and the base's lid is not used. {nfiles} STEP files, {npieces} printed pieces.
Every number below was printed by the script's last run. Nothing here has been printed or fitted.
Checks: **{'all passed' if not FAILS else 'NOT all passed: ' + '; '.join(FAILS)}**.

## Printed parts
| file | qty | material | what | print orientation | size mm | g each | thinnest section |
|---|---|---|---|---|---|---|---|
{chr(10).join(rows)}

`_A` / `_B`, `_L` / `_R` are mirror hands. The nose rail is printed in one piece with the tub, the shin rails with the stock shins.
The duster fits the left claw only and the leg mop the right claw only (each is handed to its claw and its socket).
The `tpu_` files are soft TPU and must NOT be ordered in PA12 nylon. They are never all on the robot at once: see Tools.

## Tools (set of 2026-12-24: these six and no others)
| tool | files | where it mounts | how fitted | changed by the robot itself? | what was checked |
|---|---|---|---|---|---|
| gripper_leg | cshin_L/R, finger_L/R, tpu_shoe, tpu_fpad | both front legs: the claw IS the shin | built into the leg, one MG92B each | always on | the base's assembly proof (steps 10 to 13); finger opening at the dock |
| gripper_chassis | gripper_chassis_body, gripper_chassis_finger | nose rail | slides down the rail onto its stop, one M3 x 16 from the front into the nose's nut; one more MG92B, shaft down, on its ears (2 x M2 x 10, washers, nuts) | no: fitted by hand | jaws open {openable} deg = {gap:.0f} mm at the tips (35 needed); shut on a 2x4 brick on the floor {bx - NX:.0f} mm ahead of the nose in the drawn standing stance; servo and jaw can be put in; lock screw passes over the servo; front hips swing {hipr('gripper_chassis')} |
| scoop | scoop | nose rail | the same M3 x 16 | no: fitted by hand | standing clash-free; floor {G6.SC_UP} mm above the ground standing, on the ground with the thighs at {a1:.1f} deg instead of {bm.A0:.1f}; front hips swing {hipr('scoop')}, so a claw can sweep towards the mouth |
| basket | basket, handle | the well between the two board pods | lowered in, hangs on its flanges | no (lifted out by its bail by a person) | lifts out 70 mm with the dock on and both tools parked; bail swing |
| duster | duster_L (+ a bought strip of microfibre through its slots) | LEFT claw, which shuts on the wedge handle; parked in the dock's left socket | claw-held, no latch; a magnet pair holds it in the dock | YES, at the dock: {dk('duster')} | insertion path, carried away, release, withdrawal, each against the whole robot with the leg mop parked beside it |
| mop_chassis | mop_chassis (+ bought hook-and-loop pad) | nose rail | the same M3 x 16 | no: fitted by hand | standing clash-free with the pad drawn {T6.SOFT_P:.0f} mm thick, pad on the ground in the drawn stance; front hips swing {hipr('mop_chassis')} |
| mop_leg | mop_leg_R (+ bought hook-and-loop pad) | RIGHT claw, wedge handle; parked in the dock's right socket | claw-held, no latch; magnet pair | YES, at the dock: {dk('mop_leg')} | the same checks, run in the left claw with the duster parked on the right (the mirror image of the robot as built) |

**What shares the nose.** There is one nose rail with one M3 lock. The dock, the chassis gripper, the scoop and the chassis mop all need
the floor space ahead of it, which is also where the claws swing in to take or park a tool. So ONE of the four is fitted at a time:
- dock on: duster and leg mop parked or in the claws; the robot changes them by itself. No chassis gripper, scoop or chassis mop.
- gripper_chassis, scoop or mop_chassis on (dock off): the claws work as grippers, or carry the duster (left) and the leg mop (right),
  put in by hand (standing clash-checked with both carried). The robot cannot put them down by itself until the dock is back.

## What this robot can carry (it is at its weight limit)
Two numbers, both for standing in a trot, no battery (a battery is not drawn and would come out of the same allowance):
- "may carry": the rule used for this base so far. The knees are at half of the {bm.STALL} kg.cm stall (ASSUMED) when the robot weighs {cap:.0f} g
  in all, the four feet sharing evenly; what is left under that line may go in the basket. A LEGO 2x4 is {BRICK_G} g.
- "front knee": the claws and whatever is on the nose put the centre of mass ahead of the middle, so a front foot carries more than
  half (plain lever estimate). By this number the front knees are already past half of stall with the basket empty in every row.

| fitted | tools add g | robot g | may carry (even-share rule) | centre of mass mm | front foot's share | front knee kg.cm, basket empty | of stall |
|---|---|---|---|---|---|---|---|
{cfg_rows}

Plainly: with nothing on the nose the robot may carry {carry('bare')}; with the dock and its two tools {carry('dock')}; with the scoop {carry('scoop')};
with the chassis mop {carry('mop_chassis')}; with the chassis gripper alone {carry('gripper_chassis')}; with the chassis gripper AND both leg tools held {carry('gripper_chassis+')}.
The basket holds {bricks_v} bricks by volume ({bricks_v * BRICK_G:.0f} g) and must never be filled on this robot. Past the line the robot still stands (stall is
twice the line) but with less left for walking; this robot should be treated as a carrier of tools, not of loads.
Cloth and pads are taken as {SOFT_G['duster_soft']:.0f}, {SOFT_G['mop_leg_pad']:.1f} and {SOFT_G['mop_pad']:.0f} g, the gripper's small parts as {GRIP_FIX_G:.0f} g (ASSUMED).

## Bought parts and fasteners
| item | qty | where |
|---|---|---|
| MG92B / MG90S servo with its stock single-arm horn and horn screw | 15 | 12 leg joints + 2 claws + 1 in gripper_chassis, all PWM, one 3-wire lead each |
| M2 x 12 pan head + M2 nut | 28 | two per leg and claw servo, through the ears into nut slots |
| M2 x 10 pan head + washer + M2 nut | 2 | gripper_chassis servo: from above through the mount plate's slots, loose nuts under the ears |
| M3 x 8 pan head + M3 nut | 12 | one per joint, clamps the printed bush |
| M3 x 16 button head + M3 nut | 8 | four a side: cover, spacer, board, stand-off, well wall; nut in a hex pocket on the well side |
| M3 x 10 button head + M3 nyloc nut | 2 | bail pivots in the basket's end walls; do not clamp |
| M3 x 16 pan head + M3 nut | 1 | the nose lock: holds whatever is on the nose rail (nut dropped into the nose's slot from above) |
| 6 x 2 mm disc magnet (ASSUMED size) | 4 | glued: one above each socket of the dock, one in the taper of the duster and of the leg mop (poles to attract) |
| microfibre cloth strip, about 20 x 100 mm | 1 | threaded through the duster's slots and wrapped round its tongue (drawn {T6.SOFT_D:.0f} mm thick, ASSUMED) |
| hook-and-loop tape (hook side, self-adhesive) + microfibre pad | 2 | under mop_chassis ({G6.MP_L:.0f} mm long, {2 * G6.MP_WB:.0f} to {2 * G6.MP_WF:.0f} wide) and under mop_leg ({TL.XP - TL.X0:.0f} x {TL.Y1 - TL.Y0:.0f} mm); drawn {T6.SOFT_P:.0f} mm thick, ASSUMED |
| main board + second board 100 x 60 mm, holes 92 x 52 | 1 + 1 | on edge, one in each pod, parts facing out |

Servo count: 15 x MG92B size (hips 4, knees 4, ankles 4, claws 2, chassis gripper 1). No other servo type.
Not needed here although the base lists them: the lid's four M3 and the M2.5 board pillars.

## Assembly order
1. Boards: press four M3 nuts into the hex pockets on the well side of each well wall (tape them until the basket is in).
   Stand a board on its four stand-offs, parts outward; push the cover on sideways (its spacers press the board, its roof
   lies on the pod walls); four M3 x 16 from outside.
2. Legs, as the base (proved with solids on this tub for the front left leg, see below):
   M3 nut into the tongue's pocket, hip servo into the tub pocket, lead in the groove, two M2 from above; hip bracket slides
   on from outside; hip horn and its screw; hip bush + M3 from below; M3 nut into the knee pad, knee servo into the cradle,
   two M2; foot servo into the thigh on the bench, two M2; thigh slides onto the knee; knee horn; knee bush + M3; claw servo
   into the shin's head, two M2; finger, claw horn; shin slides up onto the ankle; ankle horn, ankle bush + M3.
   Joints: every hip, knee and ankle is held on BOTH sides (stock horn in a printed pocket on the shaft side, printed bush on
   an M3 screw in line with the shaft on the far side). The claw finger is cantilevered on its horn only.
3. Leads: hip leads run in the base's grooves into the well between the two hips and through the window into the lead bay
   (the open space between a hip block and the basket's end). Knee, foot and claw leads are clipped on their parts and drop
   into the same bay. From a bay they go through the pod end wall's window to the board's end, or under the basket (3 mm)
   and through the slots at the foot of a well wall. The free loops are not drawn.
4. Bail: nyloc nut into each eye, spring the bail into the basket, M3 x 10 through each end wall. Lower the basket into the well.
5. Dock: glue the two magnets in from above, M3 nut into the nose's slot, slide the bar down the nose rail, M3 x 16 from the front.
   Duster and leg mop: glue their magnets, cloth through the duster's slots, hook tape and pad under the leg mop's plate; push each taper up into its socket.
6. gripper_chassis, on the bench: micro servo up into the mount plate's window (shaft down), 2 x M2 x 10 with washers from above into
   nuts held under the ears; horn on the shaft, moving jaw up onto the horn, horn screw from below. Its lead goes through the
   slit in the saddle's right side, up over the nose and down into the front lead bay (drawn only as far as the slit).
7. To change what is on the nose: undo the M3, lift the dock or tool up off the rail, slide the other one down, M3 back in.

## Headline numbers and checks (script output)
```
{chr(10).join(OUTL)}
```

## Changes from the earlier set
- Tool set of 2026-12-24: the magnet wand and the rake are gone; duster, mop_leg, gripper_chassis, scoop and mop_chassis are new (`tools6.py`).
  The dock, its sockets and the tools' wedge handle and taper are unchanged.
- gripper_chassis hangs {GDROP} mm lower than `tools6.py` draws it and its jaws are cut off 1 mm above the floor (8 mm tall instead of 9): the nose
  lock is only {10.0 - FLOOR:.1f} mm above the floor on this robot and its screw head has to pass over the servo's upper end.
- Scoop and chassis mop are smaller than on the bigger robots, to save weight.

## Assumed
- From the base: horn arm height above the case (`ARM_Z0` 7 mm), lead exit at the shaft end, stall 2.5 kg.cm, boards 60 g,
  fasteners 28 g, nothing on the servo's top but the round gear casing. Print masses are solid volume.
- {COMP:.0f} mm between a board's outer face and its cover is enough for its tallest part and plugs; the plug windows in the
  covers and pod end walls are PLACEHOLDERS (no connector positions were given).
- A 10 mm boss behind each board hole is acceptable on the board's back (the base uses 7 mm posts).
- 6 x 2 mm magnets hold a {w['duster']:.0f} g tool through {WEB} mm of nylon; leads {LEADS_G:.0f} g; cloth and pads {T6.SOFT_D:.0f} mm thick; a 2x4 brick is 31.8 x 15.8 x 9.6 mm.
- The chassis gripper's horn fit (single-arm horn in a 1.8 mm recess, centre screw from below) and where its servo's lead leaves the case.

## Checked
- Every STEP re-imported: valid, one solid, volume as built; bounding box at least 2 x 2 x 10 mm. Walls of the dock and the five new tool parts
  measured by ray probe (table above).
- No clash in the drawn stance with the dock and both parked tools, and with each nose tool and both leg tools held; bail swing; basket lift-out;
  cover, board, dock and nose tool fitting paths; driver access; the base's 13-step leg assembly on this tub; joint ranges; front hip swing with
  each nose tool; for the duster and for the leg mop: the dock's insertion path, carrying away, release and withdrawal.

## Not checked, and known weak points
- Thin sections of the base parts are the base's (see `_src/base_mg92b/README.md`: 1.35 mm beside each M2 ear hole, 1.54 mm at one corner of the finger). The tub,
  covers, basket and handle of this set were not probed here: their column is from the drawing dimensions.
- No strength calculation (the well walls are open frames; the tub is long; each nose tool hangs on one M3 and the rail). No walking, no balance, no dynamics.
- The front-foot share is a plain lever estimate, not a gait simulation. Pick-to-basket was not re-checked for this size. Battery not drawn or counted.
- Both leg tools were checked in the left claw only (the right claw is its mirror image). Whether the magnets hold a tool while walking; whether cloth and pads stay on.
- How well a jaw that shuts 0.7 deg past parallel holds a brick (no pad on the chassis gripper's jaws); its lead beyond the saddle's slit.
- Walking with a tool in a claw: the leg mop's pad is {TL.ZT + TIB:.0f} mm above the sole, so the ankle must tip the shin to press it on the floor (not drawn).
  The scoop and the mop plate dragging on a real floor.
- The board nuts are loose in their pockets until the basket is in.
"""
    open(os.path.join(OUT, "PARTS.md"), "w").write(md)
    log("PARTS.md written")
    return dict(cfg=cfg, heavy=heavy, cap=cap, ml=ml, bricks_v=bricks_v, size=(hi - lo).tolist(), size0=(hi0 - lo0).tolist(), top=float(hi[2]), nfiles=nfiles, npieces=npieces, works=works, fails=FAILS,
                openable=openable, gap=gap, brick=(bx, by), a1=a1)


def picture(s, files, info, PTS, N, spp):
    """Six panels: every tool fitted and named, then every printed piece laid flat."""
    FONT = lc.font(21, True)
    bk = brick()
    for c in ("b_red", "b_yellow", "b_blue"):
        vs, ts = bk.val().tessellate(0.03, 0.15)
        files[c] = os.path.join(lc.TMP, f"{PRE}_{c}.ply")
        lc.write_flat(files[c], np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts))
        info[c] = (0.0, np.array([-15.9, -7.9, 0]), np.array([15.9, 7.9, 11.4]), np.array([0, 0, 5.0]))
    zb = ZB + WT - FLOOR
    rng = np.random.default_rng(5)
    cols = ("b_red", "b_yellow", "b_blue")
    load = [(cols[i % 3], Tr(-32 + 32 * (i % 3) + rng.uniform(-3, 3), -12 + 24 * ((i // 3) % 2) + rng.uniform(-2, 2), zb + 11.6 * (i // 6)) @ Rz(rng.uniform(-12, 12))) for i in range(6)]
    def spot(it, name, k=0, top=False):
        M = [M for n, M in it if n == name][k]
        p = mv(M, info[name][3][None])[0]
        if top:
            p[2] = mv(M, PTS[name])[:, 2].max()
        return p
    def panel(tag, it, cam_d, dist, target, labels):
        cam = bm.at(target, cam_d, dist)
        p = lc.shot(f"{PRE}_{tag}.png", files, it, cam=cam, target=target, fov=24, colours=COLOURS, floor=0.0, spp=spp)
        return T6.annotate(p, cam, target, 24, [(txt, spot(it, n, k, tp), off) for txt, n, k, tp, off in labels], FONT)
    it = items(poses=dict(FL=(bm.SPLAY, bm.A0, bm.PSI0, 55.0)), extra=load)
    r1 = panel("a", it, (0.78, 0.42, 0.50), 900, (20, 0, 32),
               [("basket", "basket", 0, True, (-40, -150)), ("gripper_leg (left claw, open)", "cshin", 0, False, (200, 90)), ("gripper_leg (right claw)", "cshin", 1, False, (-120, -120)),
                ("duster, parked", "duster_soft", 0, False, (-150, 110)), ("mop_leg, parked", "mop_leg_pad", 0, False, (120, 90)), ("dock", "dock", 0, True, (190, -10))])
    it = items(docked=(("mop_leg", MIRY @ M_DC),), held=dict(FL=("duster",)), poses=dict(FL=Q_D + (PHG,)), extra=load)
    r2 = panel("b", it, (0.88, -0.24, 0.40), 520, (A[0] - 4, 6, 24),
               [("duster in the left claw", "duster_soft", 0, False, (150, 130)), ("gripper_leg (left claw)", "cshin", 0, True, (130, -90)), ("dock", "dock", 0, True, (-60, -170)), ("mop_leg, parked", "mop_leg_pad", 0, False, (-150, 130))])
    front, tgt = (0.80, 0.46, 0.44), (NX + 6, 0, 30)
    bx, by = N["brick"]
    it = items(nose="gripper_chassis", docked=(), held=HOLD, grip_phi=35.0, extra=load + [("b_red", Tr(bx, by, 0))])
    r3 = panel("c", it, front, 560, tgt,
               [("gripper_chassis", "grip_body", 0, True, (170, -120)), ("its jaws, open 35 deg", "grip_finger", 0, False, (-60, 130)), ("duster in the left claw", "duster_soft", 0, False, (110, 100)),
                ("mop_leg in the right claw", "mop_leg_pad", 0, False, (-40, 120)), ("basket", "basket", 0, True, (-180, -60))])
    onf = [("b_red", Tr(NX + 30, 4, 2.6) @ Rz(25)), ("b_yellow", Tr(NX + 70, -12, 0) @ Rz(-35)), ("b_blue", Tr(NX + 26, -12, 2.6) @ Rz(80))]
    it = items(nose="scoop", docked=(), extra=load + onf)
    r4 = panel("d", it, front, 560, tgt,
               [("scoop", "scoop", 0, True, (190, -110)), ("gripper_leg", "cshin", 0, False, (130, 110)), ("gripper_leg", "cshin", 1, False, (-90, -150)), ("basket", "basket", 0, True, (-180, -60))])
    it = items(nose="mop_chassis", docked=(), held=HOLD, extra=load)
    r5 = panel("e", it, front, 560, tgt,
               [("mop_chassis (plate)", "mop_chassis", 0, True, (190, -110)), ("its pad", "mop_pad", 0, False, (60, 120)), ("duster in the left claw", "duster_soft", 0, False, (110, 100)),
                ("mop_leg in the right claw", "mop_leg_pad", 0, False, (-40, 110))])
    # every printed piece laid flat
    lay, x, y, rowh = [], 0.0, 0.0, 0.0
    order = [("grip_finger", ("grip_finger",)), ("duster", ("duster",)), ("mop_leg", ("mop_leg",)), ("dock", ("dock",)), ("grip_body", ("grip_body",)), ("scoop", ("scoop",)), ("mop_chassis", ("mop_chassis",)),
             ("fpad", ("fpad",)), ("fpad", ("fpad",)), ("boot", ("boot",)), ("boot", ("boot",))] + [("bush", ("bush",))] * 12 + [("shoe", ("shoe",)), ("shoe", ("shoe",)), ("handle", ("handle",)),
             ("finger", ("finger",)), ("finger", ("finger",)), ("link", ("link",)), ("link", ("link",)), ("link", ("link",)), ("link", ("link",)),
             ("coxa", ("coxa",)), ("coxa", ("coxa",)), ("coxa", ("coxa",)), ("coxa", ("coxa",)), ("shin", ("shin", "rail_shin")), ("shin", ("shin", "rail_shin")),
             ("cshin", ("cshin",)), ("cshin", ("cshin",)), ("cover", ("cover",)), ("cover", ("cover",)), ("basket", ("basket",)), ("tub", ("tub", "rail_nose"))]   # small and low parts nearest the camera, the tub last
    seen, where = {}, {}
    for n, group in order:
        plo, phi = info[n][1], info[n][2]
        mir = seen.get(n, 0) % 2 == 1 and n in ("coxa", "link", "cshin", "finger", "shin", "cover") or n == "mop_leg"
        seen[n] = seen.get(n, 0) + 1
        dx, dy = phi[0] - plo[0], phi[1] - plo[1]
        if x + dx > 330:
            x, y, rowh = 0.0, y + rowh + 12, 0.0
        M = Tr(x - plo[0], y + (phi[1] if mir else -plo[1]), -plo[2]) @ (MIRY if mir else np.eye(4))
        lay += [(g, M) for g in group]
        where.setdefault(n, mv(M, info[n][3][None])[0])
        x, rowh = x + dx + 12, max(rowh, dy)
    t = (150, (y + rowh) / 2 - 12, 0)
    cam = bm.at(t, (-0.45, -0.55, 0.70), 1480)
    r6 = lc.shot(f"{PRE}_f.png", files, lay, cam=cam, target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    T6.annotate_rows(r6, cam, t, 24, [("basket", where["basket"]), ("gripper_leg: claw shin", where["cshin"]), ("gripper_leg: finger", where["finger"]), ("gripper_chassis: body", where["grip_body"]),
                                      ("gripper_chassis: jaw", where["grip_finger"]), ("scoop", where["scoop"]), ("mop_chassis", where["mop_chassis"]), ("duster", where["duster"]), ("mop_leg", where["mop_leg"]),
                                      ("dock", where["dock"])], FONT)
    c = N["cfg"]
    spare = lambda k: f"{c[k]['plain']:.0f} g" if c[k]["plain"] >= 0 else f"nothing ({-c[k]['plain']:.0f} g over)"
    lc.sheet(os.path.join(OUT, "assembly.png"), "Boards on edge either side of a sunken basket, MG92B: the printed set with the six tools",
             [f"Standing {N['size'][0]:.0f} x {N['size'][1]:.0f} x {N['top']:.0f} mm with the dock, {c['dock']['tot']:.0f} g without battery. Basket {N['ml']:.0f} ml. {N['npieces']} printed pieces from {N['nfiles']} files. 15 x MG92B (12 legs, 2 claws, 1 chassis gripper).",
              f"The nose rail takes ONE of: dock, gripper_chassis, scoop, mop_chassis (one M3). The dock parks the duster and the leg mop; a claw takes them by itself. CAD only.",
              f"AT ITS WEIGHT LIMIT (knees at half of stall at {N['cap']:.0f} g): may carry {spare('bare')} with nothing on the nose, {spare('dock')} with dock and tools, {spare('scoop')} with the scoop, {spare('gripper_chassis')} with the chassis gripper."],
             [(r1, "1  Dock on the nose: duster and mop_leg parked, claws free (gripper_leg), basket\nThe claws change these two tools by themselves. The basket sits between the two boards."),
              (r2, f"2  Left claw shut on the duster's wedge handle, duster seated in its socket (from the front)\nIn: up 12 mm with knee and ankle, shin plumb. Out of the claw: finger opens, ankle and hip turn away."),
              (r3, f"3  gripper_chassis on the nose rail (dock off): takes a 2x4 brick from the floor\nOne more MG92B, shaft down; jaws open to {N['gap']:.0f} mm. The claws carry the duster and the leg mop."),
              (r4, f"4  scoop on the nose rail: a front claw or the walk pushes things in\nMouth {2 * G6.SC_WF:.0f} mm wide, its floor {G6.SC_UP} mm above the ground when standing."),
              (r5, "5  mop_chassis on the nose rail, its pad on the floor; duster and mop_leg in the claws\nPads (hook-and-loop) and the duster's cloth are bought parts, drawn as placeholders."),
              (r6, f"6  Every printed piece laid flat ({N['npieces']} pieces, {N['nfiles']} files)\nTools and dock in front; TPU, bushes, bail and leg parts; covers, basket and tub behind.")],
             [("tub", COLOURS["tub"]), ("covers", COLOURS["cover"]), ("basket", COLOURS["basket"]), ("boards", COLOURS["board"]), ("dock", COLOURS["dock"]), ("duster / mop_leg / mop plate", SKY), ("cloth", CLOTH), ("pads", PAD),
              ("gripper_chassis", GREEN), ("scoop", PINK), ("hip bracket", COLOURS["coxa"]), ("thigh", COLOURS["link"]), ("shin", COLOURS["shin"]), ("finger", COLOURS["finger"]), ("servos", "#2f5fc0"), ("TPU", "#141416")], cols=2)
    log("assembly.png written")


if __name__ == "__main__":
    import pickle
    spp = int(sys.argv[-1]) if sys.argv[-1].isdigit() else 0
    s = solids()
    files, info, PTS = bm.meshes(s, PRE)
    CACHE = os.path.join(lc.TMP, f"{PRE}_numbers.pkl")
    if "pic" in sys.argv:                # "pic <samples>": redraw assembly.png from the last full run's numbers; no checks, no files
        N = pickle.load(open(CACHE, "rb"))
    else:
        N = checks(s, info, PTS)
        pickle.dump(N, open(CACHE, "wb"))
    if spp:
        picture(s, files, info, PTS, N, spp)
