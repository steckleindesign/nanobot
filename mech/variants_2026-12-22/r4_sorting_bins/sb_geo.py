"""Geometry of r4_sorting_bins: widened chassis with the boards on edge, two lift-out bins side by side, a sorting flap between them, tool dock on the nose.
Imported by r4_sorting_bins.py and by the free-space adapter; importing builds nothing.
Frames and angles are stack_leg_claw's: chassis X forward, Y left, z = 0 the underside of the hip servos, floor at z = FLOOR.
Borrowed: side pods and basket collar from r4_boards_on_edge, stance (thighs 20 deg down), nose dock and tools from r4_boards_in_belly, legs unchanged."""
import sys, os, math
import numpy as np
import cadquery as cq
HERE = os.path.dirname(os.path.abspath(__file__))
for p in ("..", "../stack_leg_claw", "../r4_claw_basket", "../r4_boards_in_belly"):
    sys.path.insert(0, os.path.join(HERE, p))
import geo as bg                     # r4_boards_in_belly's geometry: sets the -20 deg stance in the shared modules
import r4_boards_in_belly as bm      # its dock path, dock error and approach functions
import r4_common as r4
b, d, sk, cc, lc = bg.b, bg.d, bg.sk, bg.cc, bg.lc
from stack_leg_claw import box, rbox, zc, yc, xc, Tr, Rz, Ry_up, mv, tf, boxed, hits, W, HY, KZ, XK, FEM, TIB, DZ0, DZ1, RAIL_D, RAIL_F, SPLAY, FR_M, RL_M, RR_M, NYLON, TPU, SOLE_X
A0, PSI0, FLOOR, WALK, RIM = bg.A0, bg.PSI0, bg.FLOOR, bg.WALK, bg.RIM
c, HC = cc.c, cc.HC

# ---- widened chassis ----
WIDE = 14.0                          # hips and pods move out by this much each side (stock hip axes at y = +-42)
YH = 42.0 + WIDE
YIN = YH - (cc.L - cc.OFF)           # inner end of a hip servo
YG = YH - 13.0
ZF0 = bg.ZP                          # belly pan, 9 mm lower than stock; the -20 deg stance lifts the body by the same 9.4 mm
# ---- boards on edge in the side pods (as r4_boards_on_edge) ----
BL, BH, BT_ = 100.0, 60.0, 1.6
BZ0 = ZF0 + 3.0
PODX = BL / 2 + 0.6 + 1.6
HWO = 52.0 + WIDE                    # outer face of the side covers
COVT, COMP, STAND = 2.0, 12.0, 3.0   # cover; ASSUMED room for the tallest part or plug; behind the board
YB1 = HWO - COVT - COMP
YB0 = YB1 - BT_
WALLT = 1.6
YWO = YB0 - STAND
YWI = YWO - WALLT
PT = BZ0 + BH + 0.7
RT = PT + 1.6                        # top of the cover's roof
RSW = 33.5                           # the knee cradle sweeps 32 mm round the hip axis above z = 36.5
XH = math.ceil(PODX + RSW)
XO = XH - c - W / 2
XI = XO - 3.0
XE = XH + W / 2 + c + 4.0
NX = XE + 7.0
# ---- bins ----
WT = 1.6
GAPY = 1.5                           # inner wall of a bin: outer face this far from the centre line
HXB, HYB = XI - 0.45, YWI - 0.45
ZB = ZF0 + 2.0 + 3.0                 # underside: 3 mm lead space over the pan
ZC0, ZC1 = RT + 0.4, RT + 1.2        # collar over the pods
HXC, HYC = PODX - 0.4, HWO - 2.0
PIVZ = RIM - 2.9                     # handle pivots, x = 0
BHT = 4.5
# ---- sorting flap: hinge along the centre line, leans over the left or the right bin ----
FL, FLEAN, FT = 38.0, 50.0, 1.8      # blade length from the hinge, lean from upright, thickness
ZPIV = RIM - FL * math.cos(math.radians(FLEAN)) - 1.4
FX0, FX1 = 9.5, HXB - WT - 1.0       # hinge ear in front of the handles' pivots, front end inside the bins' front walls
RTUBE = 2.8
FINT = 1.0                           # half thickness of the chassis' centre web
JX, JY = FX0 - 4.4, 5.0              # ahead of JX the bins' inner walls step out to JY, so a bin lifts straight up past the hinge
ZWF = ZPIV - 4.0                     # the bins' inner walls stop here where the flap turns; full height behind
ZFIN = ZPIV - RTUBE - 0.5
for m in (sk, d, b, bg, bm):
    m.XH, m.YH, m.XO, m.XI, m.XE, m.NX, m.YG = XH, YH, XO, XI, XE, NX, YG
sk.YIN = bg.YIN = YIN
BODY = ("tub", "rail_nose", "cap_f", "cap_r", "cover", "cover2", "board", "board2", "parts", "parts2", "fservo")
DOCK = ("bar", "wand", "magtip", "brush", "bristle")
BINS = ("bin_l", "bin_r", "hand_l", "hand_r", "piv_l", "piv_r")
for m in (sk, d, b, bg):
    m.BODY = BODY
b.PRE = "sb"
sgn = lambda s, *a: sorted(s * v for v in a)
def mirror_y(s): return s.mirror("XZ")
def yz(pts, x0, x1):
    return cq.Workplane("YZ").polyline(pts).close().extrude(x1 - x0).translate((x0, 0, 0))

# ---------------------------------------------------------------- bins
def low_wire_solid(t, z0, z1):       # full-depth outline of both bins together, moved in by t
    s = box(-HXB, HXB, -HYB, HYB, 0, 1)
    for sx in (1, -1):
        for sy in (1, -1):
            s = s.cut(zc(sx * XH, sy * YH, RSW, -1, 2))
    w = s.edges("|Z").fillet(3.0).faces(">Z").val().outerWire()
    if t:
        w = w.offset2D(-t)[0]
    return cq.Workplane(obj=cq.Solid.extrudeLinear(w, [], cq.Vector(0, 0, z1 - z0))).translate((0, 0, z0 - w.Center().z))
def collar(t, zlo, zhi):
    y0, y1 = HYB - t, HYC - t
    p = [(-y0, zlo), (-y1, zlo + ZC1 - ZC0), (-y1, zhi), (y1, zhi), (y1, zlo + ZC1 - ZC0), (y0, zlo)]
    return yz(p, -HXC + t, HXC - t).intersect(rbox(-HXC + t, HXC - t, -HYC + t, HYC - t, zlo - 1, zhi + 1, max(4.0 - t, 1.0)))
def half(s, y): return s.intersect(box(-200, 200, y, 200, -200, 300))
def cavity(top=RIM):                 # inside of the left bin
    k = half(low_wire_solid(WT, ZB + WT, top).union(collar(WT, ZC0 + WT, top)), GAPY + WT)
    return k.cut(box(JX - WT, 200, 0, JY + WT, ZB, top + 1))
def bin_():
    k = half(low_wire_solid(0, ZB, RIM).union(collar(0, ZC0, RIM)), GAPY).cut(box(JX, 200, 0, JY, ZB - 1, RIM + 1)).cut(cavity(RIM + 1))
    k = k.cut(box(JX, HXB + 1, JY - 1, JY + WT + 0.05, ZWF, RIM + 1))              # room for the flap's hinge
    k = k.cut(box(FX1 - 1, HXB + 1, JY - 1, 7.5, ZPIV - 6.5, ZPIV + 8.0))                    # and for its hub, through the front wall
    for y in (10.0, 15.0, 20.0):                                                                # slots in the back wall
        k = k.cut(rbox(-HXB - 2, -HXB + 3, y - 1.4, y + 1.4, DZ1 + 5, RIM - 9, 1.3, "|X"))
    return k.cut(yc(0, PIVZ, 1.7, -1, HYC + 1))
def mouth_wire(t):                   # inside mouth outline of the left bin moved in by t
    w = half(low_wire_solid(WT, 0, 1).union(rbox(-HXC + WT, HXC - WT, -HYC + WT, HYC - WT, 0, 1, 2.4)), GAPY + WT).clean().faces("<Z").val().outerWire()
    return w.offset2D(-t)[0] if t else w
def mouth(t, z0, z1):
    w = mouth_wire(t)
    return cq.Workplane(obj=cq.Solid.extrudeLinear(w, [], cq.Vector(0, 0, z1 - z0))).translate((0, 0, z0 - w.Center().z))
def handle():                        # folds onto the rear half of the mouth
    z0, z1 = RIM - 5.5, RIM - 0.5
    a = mouth(0.4, z0, z1)
    r = a.cut(mouth(0.4 + BHT, z0 - 1, z1 + 1)).intersect(box(-200, 0, 0, 200, z0 - 1, z1 + 1)).union(a.intersect(box(-HXB, -HXB + 7.5, 0, 200, z0 - 1, z1 + 1)))
    ya, yb = GAPY + WT + 0.4, HYC - WT - 0.4
    for y0, y1 in ((ya, ya + BHT), (yb - BHT, yb)):
        r = r.union(yc(0, PIVZ, 2.9, y0, y1))
    return r.cut(yc(0, PIVZ, 1.6, 0, 200))
def pivots():                        # two M3: outside a button head; inside a countersunk one, flush
    ya, yb = GAPY + WT + 0.4 + BHT, HYC - WT - 0.4 - BHT
    return yc(0, PIVZ, 1.45, GAPY, ya + 2).union(yc(0, PIVZ, 1.45, yb - 2, HYC)).union(yc(0, PIVZ, 2.8, HYC, HYC + 1.7)).union(yc(0, PIVZ, 2.7, ya + 0.1, ya + 2)).union(yc(0, PIVZ, 2.7, yb - 2, yb - 0.1))
def M_handle(deg):
    return Tr(0, 0, PIVZ) @ Ry_up(-deg) @ Tr(0, 0, -PIVZ)

# ---------------------------------------------------------------- flap, its servo
def flap():                          # upright; hinge tube, blade, two ribs, stub in the web's ear, hub on the micro servo's horn
    f = xc(0, ZPIV, RTUBE, FX0, FX1).union(rbox(FX0, FX1, -FT / 2, FT / 2, ZPIV, ZPIV + FL, 6.0, "|Y").cut(box(FX0 - 1, FX1 + 1, -3, 3, ZPIV - 9, ZPIV)))
    f = f.union(yz([(-RTUBE, ZPIV), (RTUBE, ZPIV), (FT / 2, ZPIV + 16), (-FT / 2, ZPIV + 16)], FX0, FX1))     # faired, so nothing catches on the tube
    f = f.cut(cq.Workplane('XZ').polyline([(FX1 + 1, ZPIV + 29), (FX1 - 7.5, ZPIV + FL + 0.5), (FX1 + 1, ZPIV + FL + 0.5)]).close().extrude(-10).translate((0, -5, 0)))   # clears the scallop round the hip
    f = f.union(xc(0, ZPIV, 1.45, FX0 - 3.0, FX0 + 1))
    return f.union(xc(0, ZPIV, 4.6, FX1 - 0.5, XO - 4.4)).cut(xc(0, ZPIV, 1.1, XO - 9, XO))
def M_flap(deg):                     # + leans over the LEFT bin (so what lands on it slides into the RIGHT one)
    a = -math.radians(deg)
    R = np.eye(4)
    R[1:3, 1:3] = [[math.cos(a), math.sin(a)], [-math.sin(a), math.cos(a)]]
    R[1, 2], R[2, 1] = math.sin(math.radians(deg)), -math.sin(math.radians(deg))
    return Tr(0, 0, ZPIV) @ R @ Tr(0, 0, -ZPIV)
MX0 = XO + 1.0                       # micro servo lies with its shaft along X, pointing back at the flap: flat case top here
def fservo():                        # PLACEHOLDER shape as d.micro, measured MG92B size
    x0, z1 = MX0, ZPIV + d.mOFF
    s = box(x0, x0 + d.mH, -d.mW / 2, d.mW / 2, z1 - d.mL, z1)
    s = s.union(box(x0 + d.mED, x0 + d.mED + d.mET, -d.mW / 2, d.mW / 2, z1 - d.mL - d.mEO, z1 + d.mEO))
    return s.union(xc(0, ZPIV, 5.9, x0 - 3.6, x0)).union(xc(0, ZPIV, 2.4, x0 - 5.2, x0 - 3.6))

# ---------------------------------------------------------------- chassis
SCX = [(sx * 46.0, z) for sx in (1, -1) for z in (BZ0 + 4.0, BZ0 + 56.0)]
CAPY = 13.5                          # hip cap screws sit beside the flap servo
CAPS_ = lambda sx: ((sx * (XO + 3.5), CAPY), (sx * (XO + 3.5), -CAPY), (sx * (XE - 7.5), CAPY), (sx * (XE - 7.5), -CAPY))
def tub():
    t = rbox(-XO, XO, -YWO, YWO, ZF0, HC, 4.0)
    for sx in (1, -1):                                                                          # nothing of the tub may stand in the hip brackets' way
        t = t.cut(box(*sgn(sx, PODX, XO + 1), YG, 200, -100, 100)).cut(box(*sgn(sx, PODX, XO + 1), -200, -YG, -100, 100))
    t = t.union(box(-PODX, PODX, -YWO, YWO, ZF0, HC))
    for sy in (1, -1):
        t = t.union(box(-PODX, PODX, *sgn(sy, YWI, HWO - COVT), ZF0, ZF0 + 2)).union(box(-PODX, PODX, *sgn(sy, YWI, YWO), ZF0, PT))
        for sx in (1, -1):
            t = t.union(box(*sgn(sx, PODX - 1.6, PODX), *sgn(sy, YWI, HWO - COVT), ZF0, PT))
    t = t.cut(low_wire_solid(-0.45, ZF0 + 2, HC + 1)).cut(box(-XI, XI, -YG + 2.5, YG - 2.5, ZF0 + 2, HC + 1))   # one well for both bins
    t = t.union(box(-XI - 0.5, XI + 0.5, -FINT, FINT, ZF0 + 1, HC - 0.5)).union(box(-20, FX1 - 2, -FINT, FINT, ZF0 + 1, ZFIN))   # centre web
    t = t.union(box(FX0 - 3.8, FX0 - 0.4, -2.9, 2.9, ZF0 + 1, ZPIV)).union(xc(0, ZPIV, 2.9, FX0 - 3.8, FX0 - 0.4)).cut(xc(0, ZPIV, 1.6, FX0 - 5, FX0))             # ear for the flap's stub
    for sx in (1.0, -1.0):
        t = t.union(rbox(*sgn(sx, XO - 1, XE), -YG, YG, -3.0, 0.0, 4.0)).union(box(*sgn(sx, XE - 4, XE), -YG, YG, 0, HC)).union(box(*sgn(sx, XI, XO), -YG, YG, ZF0, HC))
        for sy in (1.0, -1.0):
            t = t.union(box(*sgn(sx, XO, XE - 4), *sgn(sy, YIN - c - 3, YIN - c), 0, HC))
        for x, y in CAPS_(sx):
            s = math.copysign(1, y)
            t = t.union(box(x - 3.5, x + 3.5, *sgn(s, CAPY - 4.2, YIN - c - 1), 0, HC)).cut(zc(x, y, 1.7, 14, HC + 1)).cut(box(x - 2.9, x + 2.9, *sgn(s, CAPY - 5, CAPY + 2.9), 23, 25.7))
        for sy in (1, -1):
            t = t.cut(box(*sgn(sx, XI - 1, XO + 1), *sgn(sy, 2.0, 8.5), 1.0, 8.0))   # hip leads
            for z in (8.0, 24.0):
                t = t.cut(xc(sy * (YIN + 12.0), z, 1.15, *sgn(sx, XE - 5, XE + 1)))
    t = t.cut(box(XO - 0.2, MX0 + d.mED + d.mET + 0.4, -d.mW / 2 - 0.4, d.mW / 2 + 0.4, ZPIV + d.mOFF - d.mL - d.mEO - 0.5, HC + 1))                         # flap servo's lower ear
    t = t.cut(box(XO - 0.2, MX0 + d.mH + 0.4, -d.mW / 2 - 0.4, d.mW / 2 + 0.4, ZPIV + d.mOFF - d.mL - 0.5, HC + 1))
    t = t.cut(xc(0, ZPIV, 6.4, XI - 1, XO + 1.5))
    t = t.union(rbox(XE - 1, NX, -15, 15, -3.0, DZ1, 2.0)).union(box(NX, NX + RAIL_D, -RAIL_F / 2, RAIL_F / 2, -3.0, 0.5))
    zl = HC / 2 + 1
    t = t.cut(xc(0, zl, 1.7, XE + 1, NX + 1)).cut(box(NX - 4.7, NX - 2.0, -2.9, 2.9, zl - 2.9, HC + 4))
    for sy in (1, -1):
        for x, z in SCX:
            t = t.union(yc(x, z, 3.5, *sgn(sy, YWO - 0.1, YB0))).cut(yc(x, z, 1.7, *sgn(sy, YWI - 1, YB0 + 1)))
            n = cq.Workplane("XZ").polygon(6, 6.6).extrude(2.5).translate((x, 2.5, z))
            t = t.cut(n.translate((0, YWI - 0.1, 0)) if sy > 0 else n.translate((0, -YWI - 2.4, 0)))
        for x in (-22.0, 22.0):
            t = t.cut(box(x - 9, x + 9, *sgn(sy, YWI - 1, YWO + 0.5), ZF0 + 2, ZF0 + 5))
        for sx in (1, -1):
            t = t.cut(rbox(*sgn(sx, PODX - 3, PODX + 1), *sgn(sy, YB1 + 1, HWO - COVT - 1.5), 0.0, 26.0, 2.0, "|X"))
    return t
def rail_nose():
    return cc.rail_nose().translate((NX - cc.NX, 0, 0))
def hipcap(sx=1.0):                  # clamps two hip servos; the front one also holds the flap servo under a hood
    p = rbox(*sgn(sx, XO, XE - 1 if sx > 0 else XE), -YG, YG, DZ0, DZ1, 3.0)
    for x, y in CAPS_(sx):
        p = p.cut(zc(x, y, 1.7, DZ0 - 1, DZ1 + 1)).cut(cq.Workplane("XY").circle(3.2).workplane(offset=-1.6).circle(1.7).loft().translate((x, y, DZ1 + 0.01)))
    if sx > 0:
        zt = ZPIV + d.mOFF + d.mEO + 0.4
        p = p.union(rbox(XO, MX0 + d.mH + 2.2, -d.mW / 2 - 2.2, d.mW / 2 + 2.2, DZ0, zt + 1.6, 2.0))
        p = p.cut(box(MX0 - 0.3, MX0 + d.mH + 0.3, -d.mW / 2 - 0.3, d.mW / 2 + 0.3, DZ0 - 1, ZPIV + d.mOFF + 0.4)).cut(box(MX0 + d.mED - 0.3, MX0 + d.mED + d.mET + 0.3, -d.mW / 2 - 0.3, d.mW / 2 + 0.3, DZ0 - 1, zt))
        p = p.cut(xc(0, ZPIV, 6.4, XO - 1, MX0)).cut(box(XO - 1, MX0, -6.4, 6.4, DZ0 - 1, ZPIV))
    return p
def board():
    p = box(-BL / 2, BL / 2, YB0, YB1, BZ0, BZ0 + BH)
    for x, z in SCX:
        p = p.cut(yc(x, z, 1.5, YB0 - 1, YB1 + 1))
    return p
def parts():                         # PLACEHOLDER parts and plugs
    p = None
    for x0, x1, z0, z1, h in ((-36, -28, 0, 9, 9), (-24, -16, 0, 9, 9), (-12, -4, 0, 9, 9), (4, 12, 0, 9, 9), (16, 24, 0, 9, 9), (28, 36, 0, 9, 9), (-10, 4, 24, 38, 1.8), (18, 34, 28, 42, 6), (-34, -20, 26, 40, 11), (-6, 30, 48, 52, 4)):
        q = box(x0, x1, YB1, YB1 + h, BZ0 + 1.5 + z0, BZ0 + 1.5 + z1)
        p = q if p is None else p.union(q)
    return p
def cover():
    p = rbox(-PODX, PODX, YWI, HWO, ZF0, RT, 1.0).edges("|X and >Y and >Z").fillet(3.5)
    p = p.cut(box(-PODX - 1, PODX + 1, YWI - 1, HWO - COVT, ZF0 - 1, PT))
    for x, z in SCX:
        p = p.union(yc(x, z, 3.5, YB1, HWO - 0.5)).cut(yc(x, z, 1.7, YB1 - 1, HWO + 1)).cut(yc(x, z, 3.1, HWO - 1.6, HWO + 1))
    for x in (-22.5, 22.5):                                                                     # PLACEHOLDER plug windows
        p = p.cut(rbox(x - 16, x + 16, HWO - 3, HWO + 1, BZ0 + 1.0, BZ0 + 13.0, 3.0, "|Y"))
    for i in range(7):
        x = -30 + i * 7.0
        p = p.cut(rbox(x - 1.5, x + 1.5, HWO - 3, HWO + 1, ZF0 + 34.0, ZF0 + 50.0, 1.4, "|Y"))
    return p

PRINTED = (("tub", 1), ("cap_f", 1), ("cap_r", 1), ("cover", 2), ("bin_l", 2), ("hand_l", 2), ("flap", 1), ("coxa", 4), ("link", 4), ("shin", 2), ("cshin", 2), ("cap", 2), ("finger", 2))
def solids():
    d.use(d.GROUPS_C)
    s = dict(hip=cc.servo_hip(), horn_hip=cc.horns()[0], coxa=sk.coxa(), knee=sk.servo_knee(), horn_knee=sk.discs_y(XK, KZ), link=sk.link(), foot=sk.servo_foot(),
             horn_foot=sk.discs_y(FEM, 0), shin=sk.shin(), rail_shin=sk.rail_shin(), boot=sk.from_cc_shin(cc.boot()), cshin=d.cshin(), cap=d.cap(), shoe=d.shoe(), micro=d.micro(), finger=d.finger(), fpad=d.fpad())
    s.update(tub=tub(), rail_nose=rail_nose(), cap_f=hipcap(1.0), cap_r=hipcap(-1.0), cover=cover(), board=board(), parts=parts(), fservo=fservo(), flap=flap(),
             bin_l=bin_(), hand_l=handle(), piv_l=pivots(), bar=bg.bar(), wand=bg.tool_body(), magtip=bg.magtip(), brush=bg.tool_body(-1), bristle=bg.bristle())
    for n in ("cover", "board", "parts"):
        s[n + "2"] = mirror_y(s[n])
    for n in ("bin", "hand", "piv"):
        s[n + "_r"] = mirror_y(s[n + "_l"])
    s.update(b.obj_solids())
    return s
def tool_items(out=()):              # docked tools
    return [(n, M) for n, M in (("bar", np.eye(4)), ("wand", bg.M_TOOL(1)), ("magtip", bg.M_TOOL(1)), ("brush", bg.M_TOOL(-1)), ("bristle", bg.M_TOOL(-1))) if n not in out]
