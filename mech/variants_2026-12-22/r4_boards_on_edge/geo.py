"""Geometry of r4_boards_on_edge: chassis with the two boards on edge in side pods, sunken basket, a dock on the left pod, two claw-held tools.
Imported by r4_boards_on_edge.py (checks, numbers, pictures) and by the free-space adapter. Importing it builds nothing.
Frames and angles are stack_leg_claw's: chassis X forward, Y left, z = 0 the underside of the hip servos, floor at z = FLOOR."""
import sys, os, math
import numpy as np
import cadquery as cq
HERE = os.path.dirname(os.path.abspath(__file__))
for p in ("..", "../stack_leg_claw", "../r4_claw_basket"):
    sys.path.insert(0, os.path.join(HERE, p))
import r4_claw_basket as b           # the reference design: stance solver, handle, object solids
import r4_common as r4
d, sk, cc, lc = b.d, b.sk, b.cc, b.lc
from stack_leg_claw import (box, rbox, zc, yc, xc, Tr, Rz, Ry_up, mv, tf, boxed, hits, W, HY, FLOOR, YH, KZ, XK, FEM, TIB, ZF0, DZ0, DZ1, RAIL_D, RAIL_F,
                            YG, SPLAY, A0, PSI0, WALK, FR_M, RL_M, RR_M, NYLON, TPU, XM, PX, PZ, SOLE_X)
c, HC, YIN = cc.c, cc.HC, sk.YIN

# ---- boards on edge ----
BL, BH, BT_ = 100.0, 60.0, 1.6       # board: long edge along the robot, short edge upright
BZ0 = ZF0 + 3.0                      # lower edge of the boards (2 mm pan + 1)
PODX = BL / 2 + 0.6 + 1.6            # half length of a side pod, end walls 1.6
HWO = 52.0                           # outer face of the side covers
COVT, COMP, STAND = 2.0, 12.0, 3.0   # cover; ASSUMED room for the tallest part or plug on the outer face; behind the board
YB1 = HWO - COVT - COMP              # board: outer face
YB0 = YB1 - BT_
WALLT = 1.6
YWO = YB0 - STAND                    # well wall: outer face, inner face
YWI = YWO - WALLT
PT = BZ0 + BH + 0.7                  # pod walls end here; the cover's roof lies on top
RT = PT + 1.6                        # top of the roof
# ---- hips: the knee cradle sweeps 32 mm round the hip axis between z = 36.5 and 65.7; a 60 mm tall board has to stay out of it
RSW = 33.5
XH = math.ceil(PODX + RSW)           # stock 67.35
XO = XH - c - W / 2                  # basket-side face of a hip pocket
XI = XO - 3.0
XE = XH + W / 2 + c + 4.0
NX = XE + 7.0
# ---- basket ----
WT = 1.6
RIM = sk.KZ + sk.W / 2               # level with the knee servos' tops
HXB, HYB = XI - 0.45, YWI - 0.45     # lower part, outside
ZB = ZF0 + 2.0 + 3.0                 # its underside: 3 mm lead space over the pan
ZC0, ZC1 = RT + 0.4, RT + 1.2        # collar: a shelf over the pods with a 2 deg fall, then upright to the rim
HXC, HYC = PODX - 0.4, 50.0
BHT = 4.5                            # handle section
# the imported modules read these from their own globals
for m in (sk, d, b):
    m.XH, m.XO, m.XI, m.XE, m.NX = XH, XO, XI, XE, NX
b.BLX = NX + 8.5

def yz(pts, x0, x1):
    return cq.Workplane("YZ").polyline(pts).close().extrude(x1 - x0).translate((x0, 0, 0))
def scallop(s, z0, z1, r=RSW):
    for sx in (1, -1):
        for sy in (1, -1):
            s = s.cut(zc(sx * XH, sy * YH, r, z0, z1))
    return s
def low_wire_solid(t, z0, z1):       # lower basket outline moved in by t
    s = scallop(box(-HXB, HXB, -HYB, HYB, 0, 1), -1, 2).edges("|Z").fillet(3.0)
    w = s.faces(">Z").val().outerWire()
    if t:
        w = w.offset2D(-t)[0]
    zf = w.Center().z
    return cq.Workplane(obj=cq.Solid.extrudeLinear(w, [], cq.Vector(0, 0, z1 - z0))).translate((0, 0, z0 - zf))
def collar(t, zlo, zhi, grow=0.0):   # the widening over the boards; t = moved in
    y0, y1 = HYB - t, HYC - t
    p = [(-y0, zlo), (-y1, zlo + ZC1 - ZC0), (-y1, zhi), (y1, zhi), (y1, zlo + ZC1 - ZC0), (y0, zlo)]
    return yz(p, -HXC + t, HXC - t).intersect(rbox(-HXC + t, HXC - t, -HYC + t, HYC - t, zlo - 1, zhi + 1, max(4.0 - t, 1.0)))
def plan(t, z0, z1):                 # outline of the mouth moved in by t
    return low_wire_solid(t, z0, z1).union(rbox(-HXC + t, HXC - t, -HYC + t, HYC - t, z0, z1, max(4.0 - t, 1.0)))
_PL = {}
def poly_in(t):
    if t not in _PL:
        w = plan(t, 0, 1).faces("<Z").val().outerWire()
        _PL[t] = np.array([[p.x, p.y] for p in (w.positionAt(u) for u in np.linspace(0, 1, 320, endpoint=False))])
    return _PL[t]
def poly_low(t):
    k = ("low", t)
    if k not in _PL:
        w = low_wire_solid(t, 0, 1).faces("<Z").val().outerWire()
        _PL[k] = np.array([[p.x, p.y] for p in (w.positionAt(u) for u in np.linspace(0, 1, 240, endpoint=False))])
    return _PL[k]
def cavity(top=RIM):
    return low_wire_solid(WT, ZB + WT, top).union(collar(WT, ZC0 + WT, top))
def basket():
    k = low_wire_solid(0, ZB, RIM).union(collar(0, ZC0, RIM)).cut(cavity(RIM + 1))
    for y in (-6.0, 0.0, 6.0):                                             # slots in the two ends, between the hip stacks
        k = k.cut(rbox(-HXB - 2, HXB + 2, y - 1.6, y + 1.6, DZ1 + 5, RIM - 9, 1.5, "|X"))
    x0, x1, y0 = NOTCH
    k = k.union(box(x0 - WT, x1 + WT, y0 - WT, HYC - 0.3, ZC1, RIM)).cut(box(x0, x1, y0, HYC + 1, ZC0 - 1, RIM + 1))
    return k.cut(yc(0, RIM - 2.9, 1.7, -HYC - 1, HYC + 1))
for k, v in dict(plan=plan, poly_in=poly_in, RIM=RIM, WT=WT, HX=HXB, HW=HYC, BAILX=HXB, PIVZ=RIM - 2.9, BT=BHT).items():
    setattr(b, k, v)

def handle():                        # b.handle with smaller eyes; folded it lies on the collar round the rear half of the mouth
    z0, z1 = RIM - 5.5, RIM - 0.5
    a = plan(WT + 0.4, z0, z1)
    r = a.cut(plan(WT + 0.4 + BHT, z0 - 1, z1 + 1)).intersect(box(-HXB, 0, -HYC, HYC, z0 - 1, z1 + 1)).union(a.intersect(box(-HXB, -HXB + 6.5, -HYC, HYC, z0 - 1, z1 + 1)))
    y1 = HYC - WT - 0.4
    for sy in (1, -1):
        r = r.union(yc(0, RIM - 2.9, 2.9, *sorted((sy * (y1 - BHT), sy * y1))))
    return r.cut(yc(0, RIM - 2.9, 1.6, -HYC, HYC))

# ---------------------------------------------------------------- chassis
SCX = [(sx * 46.0, z) for sx in (1, -1) for z in (BZ0 + 4.0, BZ0 + 56.0)]                    # board holes, 92 x 52 mm
def mirror_y(s): return s.mirror("XZ")
def tub():
    t = rbox(-XO, XO, -YWO, YWO, ZF0, HC, 4.0)
    for sy in (1, -1):                                                                        # side pods: pan, inner wall, two end walls
        y = lambda a, e: sorted((sy * a, sy * e))
        t = t.union(box(-PODX, PODX, *y(YWI, HWO - COVT), ZF0, ZF0 + 2)).union(box(-PODX, PODX, *y(YWI, YWO), ZF0, PT))
        for sx in (1, -1):
            t = t.union(box(*sorted((sx * (PODX - 1.6), sx * PODX)), *y(YWI, HWO - COVT), ZF0, PT))
    t = t.cut(box(-XI, XI, -YWI, YWI, ZF0 + 2, HC + 1))                                       # basket well
    for sx in (1.0, -1.0):
        X = lambda a, e: sorted((sx * a, sx * e))
        t = t.union(rbox(*X(XO - 1, XE), -YG, YG, -3.0, 0.0, 4.0)).union(box(*X(XE - 4, XE), -YG, YG, 0, HC))      # hip pockets, as stock
        for sy in (1.0, -1.0):
            t = t.union(box(*X(XO, XE - 4), *sorted((sy * (YIN - c - 3), sy * (YIN - c))), 0, HC))
        for x0 in (XO, XE - 11.0):                                                            # columns for the hip caps' screws
            t = t.union(box(*X(x0, x0 + 7.0), -4.4, 4.4, 0, HC))
            t = t.cut(zc(sx * (x0 + 3.5), 0, 1.7, 14, HC + 1)).cut(box(*X(x0 + 0.6, x0 + 6.4), -2.9, 9.0 if x0 == XO else 2.9, 23, 25.7))
        t = t.cut(box(*X(XI - 1, XO + 5), 10.0, 20.0, ZF0 + 2, 4.0)).cut(box(*X(XI - 1, XO + 5), -20.0, -10.0, ZF0 + 2, 4.0))   # hip leads drop under the basket
        for sy in (1.0, -1.0):                                                                # ASSUMED screws into the hip servos' cases
            for z in (8.0, 24.0):
                t = t.cut(xc(sy * (YIN + 12.0), z, 1.15, *X(XE - 5, XE + 1)))
    t = t.union(rbox(XE - 1, NX, -15, 15, -3.0, DZ1, 2.0)).union(box(NX, NX + RAIL_D, -RAIL_F / 2, RAIL_F / 2, -3.0, 0.5))
    zl = HC / 2 + 1
    t = t.cut(xc(0, zl, 1.7, XE + 1, NX + 1)).cut(box(NX - 4.7, NX - 2.0, -2.9, 2.9, zl - 2.9, HC + 4))
    for sy in (1, -1):
        for x, z in SCX:                                                                      # stand-offs; one M3 x 20 holds cover, board and wall, nut on the well side
            t = t.union(yc(x, z, 3.5, *sorted((sy * (YWO - 0.1), sy * YB0))))
            t = t.cut(yc(x, z, 1.7, *sorted((sy * (YWI - 1), sy * (YB0 + 1)))))
            n = cq.Workplane("XZ").polygon(6, 6.6).extrude(2.5).translate((x, 2.5, z))        # y 0..2.5
            t = t.cut(n.translate((0, YWI - 0.1, 0)) if sy > 0 else n.translate((0, -YWI - 2.4, 0)))
        for x in (-22.0, 22.0):                                                               # leads from under the basket to the boards
            t = t.cut(box(x - 9, x + 9, *sorted((sy * (YWI - 1), sy * (YWO + 0.5))), ZF0 + 2, ZF0 + 5))
        for sx in (1, -1):                                                                    # plugs at a board's end edge: open below the knee cradle
            t = t.cut(rbox(*sorted((sx * (PODX - 3), sx * (PODX + 1))), *sorted((sy * (YB1 + 1), sy * (HWO - COVT - 1.5))), 2.0, 28.0, 2.0, "|X"))
    return t
def rail_nose():
    return cc.rail_nose().translate((NX - cc.NX, 0, 0))
def hipcap(sx=1.0):                  # clamps two hip servos; two countersunk M3
    p = rbox(*sorted((sx * XO, sx * (XE - 1 if sx > 0 else XE))), -YG, YG, DZ0, DZ1, 3.0)
    for x in (XO + 3.5, XE - 7.5):
        p = p.cut(zc(sx * x, 0, 1.7, DZ0 - 1, DZ1 + 1)).cut(cq.Workplane("XY").circle(3.2).workplane(offset=-1.6).circle(1.7).loft().translate((sx * x, 0, DZ1 + 0.01)))
    return p
def board():                         # left board; outer face carries the parts
    p = box(-BL / 2, BL / 2, YB0, YB1, BZ0, BZ0 + BH)
    for x, z in SCX:
        p = p.cut(yc(x, z, 1.5, YB0 - 1, YB1 + 1))
    return p
def parts():                         # PLACEHOLDER parts and plugs, so the outer face can be told from the back
    p = None
    for x0, x1, z0, z1, h in ((-36, -28, 0, 9, 9), (-24, -16, 0, 9, 9), (-12, -4, 0, 9, 9), (4, 12, 0, 9, 9), (16, 24, 0, 9, 9), (28, 36, 0, 9, 9), (-10, 4, 24, 38, 1.8), (18, 34, 28, 42, 6), (-34, -20, 26, 40, 11), (-6, 30, 48, 52, 4)):
        q = box(x0, x1, YB1, YB1 + h, BZ0 + 1.5 + z0, BZ0 + 1.5 + z1)
        p = q if p is None else p.union(q)
    return p

# ---------------------------------------------------------------- claw-held tools and their dock. Tool frame = shin frame while the claw holds it.
# The claw cannot hang plumb beside the body (its housing meets the thigh at an ankle angle of 85 deg), but it can reach back over the basket.
# So the tool parks over the left pod with its handle over the mouth, and goes in and out by the HIP ALONE: the tongue is an arc round the hip axis.
AD, PSID, THD = 98.0, -104.0, 8.0    # docked: thigh, ankle, hip
PHG = 15.0                           # finger angle on a tool's handle
M_D = d.M_shin(AD, PSID)             # docked: shin frame -> leg frame
_t = mv(M_D, np.array([[-8.0, 0, -66.0]]))[0]
RC, ZC_ = -_t[0], _t[2]              # tongue: radius round the hip axis, height (chassis z)
TR, TV, TLEN = 5.0, 3.0, 14.0        # tongue: half width along the radius, half height, length past the handle
FIT, LEAD = 0.3, 2.2                 # clearance per side; flare of the slot's mouth per side
WH = 9.0                             # half width of the handle
def sector(r0, r1, y0, y1, z0, z1):  # leg frame, docked: arc round the hip axis on the side the claw reaches back to; y0..y1 = arc lengths at RC
    A = math.pi - np.linspace(y0 / RC, y1 / RC, max(3, int(abs(y1 - y0)) + 2))
    P = [(r1 * math.cos(t), r1 * math.sin(t)) for t in A] + [(r0 * math.cos(t), r0 * math.sin(t)) for t in A[::-1]]
    return cq.Workplane("XY").polyline(P).close().extrude(z1 - z0).translate((0, 0, z0))
Y_H0, Y_END = 13.9, 27.0             # dock: mouth (clear of the 13 mm jaw), end
def handle_poly():
    M = d.Rd(PHG)
    q = [mv(M, np.array([[XM - 0.05, 0, z]]))[0] for z in (-51.0, -76.0)]
    return [(XM - 0.05, q[0][2]), (XM - 0.05, -TIB - 0.3), (q[1][0] + 2.5, -TIB - 0.3), (q[1][0], q[1][2]), (q[0][0], q[0][2])]
def tool_base():
    p = cq.Workplane("XZ").polyline(handle_poly()).close().extrude(-2 * WH).translate((0, -WH, 0))
    p = p.union(rbox(-13.0, 8.0, -WH, WH, -TIB - 3.4, -TIB - 0.2, 2.0))    # shelf under the thumb's sole takes the push
    t = sector(RC - TR, RC + TR, WH - 2.0, WH + TLEN - 3.0, ZC_ - TV, ZC_ + TV).union(sector(RC - TR + 1.2, RC + TR - 1.2, WH + TLEN - 3.2, WH + TLEN, ZC_ - TV + 1.2, ZC_ + TV - 1.2))
    root = sector(RC - TR, RC + TR, 0.0, WH - 1.0, ZC_ - TV, ZC_ + TV)
    core = cq.Workplane("XZ").polyline(handle_poly()).close().extrude(-40).translate((0, -20, 0))
    p = p.union(tf(t, np.linalg.inv(M_D))).union(tf(root, np.linalg.inv(M_D)).intersect(core))
    for n in (d.finger, d.fpad):                                           # exact seat for the shut finger
        p = p.cut(tf(n(), d.Rd(PHG)))
    return p.cut(d.shoe()).cut(d.cshin())
def rake():
    p = tool_base().union(rbox(-13.0, -9.5, -28.0, WH, -TIB - 20.0, -TIB - 0.2, 1.5, "|X"))
    for y in np.arange(-24.6, 6.0, 6.4):
        p = p.cut(box(-14, -9, y, y + 3.0, -TIB - 21, -TIB - 8))
    return p
def wand():                          # for screws, pins and paper clips; the magnet is a PLACEHOLDER
    return tool_base().union(zc(-3.0, 0, 9.0, -TIB - 13.0, -TIB - 3.0))
def dock():                          # chassis frame: a slot on a mast that grows out of the left cover
    f = 2.4
    k = sector(RC - TR - FIT - f, RC + TR + FIT + f, Y_H0, Y_END, ZC_ - TV - FIT - f, ZC_ + TV + FIT + f)
    m = sector(RC - TR - FIT - f, RC + TR + FIT + f, 15.0, Y_END, 40.0, ZC_ - TV - FIT - f + 0.5)
    k = tf(k.union(m), Tr(XH, YH, 0) @ Rz(THD))
    # the mast leans back into the cover's face below the roof
    x0, x1 = XH - RC * math.cos(math.radians(THD)) - 12, XH - RC * math.cos(math.radians(THD)) + 16
    k = k.intersect(yz([(48.2, RT - 1), (48.2, 94.5), (50.7, 97.1), (54.5, 97.1), (62, 90), (58, 72), (HWO - 0.5, 48), (HWO - 0.5, RT - 1)], x0, x1))
    s = sector(RC - TR - FIT, RC + TR + FIT, Y_H0 - 1, WH + TLEN + 0.6, ZC_ - TV - FIT, ZC_ + TV + FIT)
    for i in range(4):                                                     # flared mouth
        g = FIT + LEAD * (1 - i / 4)
        s = s.union(sector(RC - TR - g, RC + TR + g, Y_H0 - 1, Y_H0 + 0.9 * (i + 1), ZC_ - TV - min(g, 2.0), ZC_ + TV + min(g, 2.0)))
    return k.cut(tf(s, Tr(XH, YH, 0) @ Rz(THD)))
NOTCH = (XH - RC * math.cos(math.radians(THD)) - 10.0, XH - RC * math.cos(math.radians(THD)) + 14.0, 47.0)    # the collar makes room for the mast
def cover(with_dock=True):           # left: side wall and roof of a pod, spacers that press the board on its stand-offs, dock
    p = rbox(-PODX, PODX, YWI, HWO, ZF0, RT, 1.0).edges("|X and >Y and >Z").fillet(3.5)
    p = p.cut(box(-PODX - 1, PODX + 1, YWI - 1, HWO - COVT, ZF0 - 1, PT))
    for x, z in SCX:
        p = p.union(yc(x, z, 3.5, YB1, HWO - 0.5)).cut(yc(x, z, 1.7, YB1 - 1, HWO + 1)).cut(yc(x, z, 3.1, HWO - 1.6, HWO + 1))
    for x in (-22.5, 22.5):                                                # PLACEHOLDER plug windows, along the lower edge
        p = p.cut(rbox(x - 16, x + 16, HWO - 3, HWO + 1, BZ0 + 1.0, BZ0 + 13.0, 3.0, "|Y"))
    for i in range(7):                                                     # air slots
        x = -30 + i * 7.0
        p = p.cut(rbox(x - 1.5, x + 1.5, HWO - 3, HWO + 1, 31.0, 47.0, 1.4, "|Y"))
    return p.union(dock()) if with_dock else p

BODY = ("tub", "rail_nose", "cap_f", "cap_r", "cover", "cover2", "board", "board2", "parts", "parts2")
BASKET = ("basket", "handle", "pivots")
sk.BODY = d.BODY = BODY
PRINTED = (("tub", 1), ("cap_f", 1), ("cap_r", 1), ("cover", 1), ("cover2", 1), ("basket", 1), ("handle", 1), ("coxa", 4), ("link", 4), ("shin", 2), ("cshin", 2), ("cap", 2), ("finger", 2))
M_DOCK = Tr(XH, YH, 0) @ Rz(THD) @ M_D                                     # a docked tool
CK = ("b_red", "b_yellow", "b_blue")

def solids():
    s = dict(hip=cc.servo_hip(), horn_hip=cc.horns()[0], coxa=sk.coxa(), knee=sk.servo_knee(), horn_knee=sk.discs_y(XK, KZ), link=sk.link(), foot=sk.servo_foot(),
             horn_foot=sk.discs_y(FEM, 0), shin=sk.shin(), rail_shin=sk.rail_shin(), boot=sk.from_cc_shin(cc.boot()), cshin=d.cshin(), cap=d.cap(), shoe=d.shoe(),
             micro=d.micro(), finger=d.finger(), fpad=d.fpad())
    s.update(tub=tub(), rail_nose=rail_nose(), cap_f=hipcap(1.0), cap_r=hipcap(-1.0), cover=cover(), board=board(), parts=parts(), basket=basket(), handle=handle(), pivots=b.pivots(), rake=rake(), wand=wand())
    for n in ("board", "parts"):
        s[n + "2"] = mirror_y(s[n])
    s["cover2"] = mirror_y(cover(False))
    s.update(blade=b.blade(), lip=b.lip())
    s.update(b.obj_solids())
    s.update({n: r4.brick() for n in CK})
    return s

def mouth_split():
    """The other layout, boards back to back along the centre line, on a 0.5 mm raster with the same walls, height and outside width.
    -> (ml of both halves, clear width of one half, hip axis X it needs)"""
    half = COMP + BT_ + STAND / 2 + WALLT                                  # parts outward on both boards, one shared 3 mm gap behind them
    xh = PODX + math.sqrt(max(RSW ** 2 - (YH - half) ** 2, 0)) if half > YH - RSW else sk.XH
    xi = xh - c - W / 2 - 3.0 - 0.45 - WT
    X, Y = np.meshgrid(np.arange(-xi, xi, 0.5), np.arange(half + 0.45 + WT, HWO - 0.45 - 2 * WT, 0.5))
    lo = np.hypot(np.abs(X) - xh, Y - YH) > RSW + WT
    return 2 * lo.sum() * 0.25 * (RIM - ZB - WT) / 1000, HWO - 0.45 - 2 * WT - half - 0.45 - WT, xh
