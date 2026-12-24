"""Round-4 design "r4_mini" (2026-12-23): a small stacked-knee robot on Feetech STS3032 bus servos. CONCEPT FOR REVIEW ONLY,
nothing is fitted or ordered.

The idea: the stock layout (hip servo flat, knee servo on its side on top of it) redrawn round a 20 g servo. The 100 x 60 mm
boards stay as they are and set the size. Both front shins are claws: thumb inboard (the robot walks on it), one finger
OUTBOARD, so that when the leg swings over the top to the basket the finger is underneath and the brick simply falls out.
The claw also carries tools: each tool has a wedge handle for the jaws and a curved tongue. The holster slot on the
chassis side is an arc round the hip axis, so docking is the turn of ONE servo and needs no straight-line motion.

SERVO: Feetech STS3032-C036 (double shaft). Published:
  32 x 12 x 27.5 mm, 20.6 +-1 g      https://rcdrone.top/products/feetech-sts3032-c036-servo-motor (seen as a search extract; page refused a fetch)
  32 x 12 x 27.5 mm, 20 g, stall 4.5 kg.cm at 6 V, RATED 1.5 kg.cm at 6 V, 4.8-6 V, 1.2 A stall, 25T spline, TTL serial bus
  38400 bps - 1 Mbps                 https://evelta.com/st-3032-c001-6v-4-5kg-cm-1-205-360deg-metal-gear-single-axis-ttl-serial-bus-servo-motor/ (read; single-shaft C001)
  23.2 x 12.1 x 28.5 mm, 20 g        RobotShop / Switch Science listings of the plain STS3032 (search extract)
READ AS (assumed): 23.2 is the case length and 32 is over the mounting ears. ASSUMED: case 23.0 between the two shaft
faces, shaft 6.0 from the near end, ears 2 mm thick at 16.5-18.5 above the idler face, ear holes 28 apart, 14 mm discs
2 mm thick 1 mm off the case, and that the rear shaft of the C036 takes a disc that carries load.

Frames and angles as sprawl_stacked_knee.py: leg x outward, z up, hip axis = z axis, z = 0 underside of the hip servo; chassis X
forward, Y left; theta hip (0 ahead, 45 drawn), alpha thigh above level, psi shin from the thigh's line; lean = alpha + 90 - psi.
phi: finger opening, 0 = shut. Leads are not drawn. No battery (as the briefs' 1.1 kg robot, which has none listed).
Run: SHELL_TMP=<dir> uv run -q --with cadquery --with mitsuba --with numpy --with scipy --with pillow python r4_mini.py [check | spp]"""
import sys, os, math, json, hashlib
import numpy as np
import cadquery as cq
from scipy.spatial import ConvexHull
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(0, os.path.join(HERE, "..", "sprawl_stacked_knee"))
import r4_common as r4
import sprawl_stacked_knee as sk     # helpers and searches; its layout constants are replaced below, after the stock robot is captured
from sprawl_stacked_knee import cc, lc, box, rbox, zc, yc, xc, Rz, Ry_up, Tr, mv, vol, bb, boxed, hits, sweep, extent, hull_plate
TMP = lc.TMP
SLUG = "r4_mini"

# ---- servo ----
L, W, HC, OFF = 23.2, 12.0, 23.0, 6.0
EAR, EZ0, EZ1, EH = 4.4, 16.5, 18.5, 2.4         # ear overhang, its underside and top above the idler face, hole from the case end
HG, HT, HR = 1.0, 2.0, 7.0
SERVO_G, STALL, RATED_CONT = 20.6, 4.5, 1.5
HY, ARM0, T, c = HC / 2, HG + HT, 2.5, 0.3
IN = L - OFF + EAR                                # shaft to the inner ear's tip, 21.6
# ---- leg ----
XK, FEM, TIB = 9.0, 40.0, 68.0
ZT0, ZT1, ZB0, ZB1 = HC + ARM0, HC + ARM0 + T, -ARM0 - T, -ARM0
KZ = ZT1 + c + W / 2
XW0, XW1, WEB = 12.8, 15.3, 7.0                   # the hip servo's outer ear sweeps 12.0
PW, TAILX, ZW = HY + c + 2.0, XK - IN - c - 2.0, KZ + 4.0
PY0, PY1, RR = HY + ARM0, HY + ARM0 + T, 8.0      # side plates; ring radius
U0, UE = 13.0, FEM - 9.5
A0, SPLAY = -5.0, 45.0
PSI0 = 90.0 + A0
BAR0, BAR1 = 12.6, 15.1                           # shin cross bar (the foot servo's outer ear sweeps 12.0)
ZA0, XA0 = KZ + FEM * math.sin(math.radians(A0)), XK + FEM * math.cos(math.radians(A0))
FLOOR = ZA0 - TIB
# ---- claw, shin frame: thumb inboard (x < 0), finger outboard (x > 0), servo standing on end in the shin, shaft down ----
PZ = -(BAR1 + c + IN)                             # finger pivot (0, PZ)
HX, HZ0 = 8.3, PZ - OFF - EAR - c - 1.5           # head half width, underside
JW, TIPZ, TOE = 8.0, -65.3, 25.0                  # half jaw width; finger tip shut; finger face leans out so it is parallel to the thumb at brick width
SX = -4.2                                         # middle of the sole
# ---- tools ----
PHI_T = 14.0                                      # finger angle when it holds a tool handle
HT0, HT1 = -65.0, -57.8                           # handle and tongue band
AD, THD = 25.0, 148.0                             # docking pose: thigh angle, hip angle (shin plumb)
TON0, TON1, TONT = 8.3, 19.0, 3.0                 # tongue from / to, thickness
FIT, LEAD, MOUTH = 0.5, 2.5, 3.5                  # slot clearance per side, extra opening per side at the mouth, depth of the mouth
# ---- chassis ----
XI, YB, XO, YW = 50.5, 30.5, 52.5, 32.5
XH, YH = 62.0, 34.0
XE = XH + W / 2 + c + 2.5
NX = XE + 4.5
YG = YH - 9.5
BZ, PILLAR = -3.0, 22.0
B2Z = BZ + 1.6 + PILLAR
ZF0, FLR = -8.2, 2.0
DZ0, DZ1 = HC, HC + 2.5
POSTS = [(sx * 46.0, sy * 26.0) for sx in (1, -1) for sy in (1, -1)]
TOPS = [(XH, 0.0), (-XH, 0.0), (-4.0, YW + 3.0), (-4.0, -YW - 3.0)]
# ---- basket ----
BL, BWI, BD, BT = 78.0, 62.0, 30.0, 1.5
BR = 17.0                            # basket corner radius inside: big, so a thigh can pass the corner
#          # inside length, width, depth, wall
NYLON, TPU = 1.01, 1.21
FAST_G, WIRE_G = 25.0, 20.0                       # ASSUMED: screws, nuts, magnets; leads

STOCK = dict(overall=(279, 229, 102), stance=(229, 179), chassis=(179, 106, 43.5), belly=28.1, bodytop=71.6, legtop=102.1, crouch=79.1, tall=51.3, folded=(185, 133, 128),
             printed=(309, 14), hip=(51, 115), knee=(-36, 112), ankle=(-119, 119), torque=3.0)

def tf(sol, M):                      # rigid move; a mirrored placement mirrors the solid first (sk.tf cannot)
    M = np.asarray(M, float)
    if np.linalg.det(M[:3, :3]) < 0:
        return sk.tf(sol.mirror("XZ"), M @ np.diag([1.0, -1.0, 1.0, 1.0]))
    return sk.tf(sol, M)

def patch():                         # the stock module's searches read its own globals: give them this robot's
    for k in ("XK", "KZ", "FEM", "TIB", "XH", "YH", "NX", "XE", "DZ1", "ZF0", "OFF", "SPLAY", "A0", "PSI0", "FLOOR"):
        setattr(sk, k, globals()[k])
    sk.GROUPS, sk.BODY, sk.RATED = GF, BODY, STALL

def hexnut(x, y, z, af, h):
    return cq.Workplane("XY").polygon(6, af / math.cos(math.pi / 6)).extrude(h).translate((x, y, z))

# ---------------------------------------------------------------- servo
def servo():                         # hip orientation: lying flat, shaft along z at the origin, output up
    s = box(-(L - OFF), OFF, -W / 2, W / 2, 0, HC).edges("|Z").fillet(0.8)
    s = s.union(box(-IN, OFF + EAR, -W / 2, W / 2, EZ0, EZ1))
    for x in (-(L - OFF) - EH, OFF + EH):
        s = s.cut(zc(x, 0, 1.1, EZ0 - 1, EZ1 + 1))
    return s.union(zc(0, 0, 3.0, HC, HC + HG)).union(zc(0, 0, 3.0, -HG, 0))

def discs():
    return zc(0, 0, HR, HC + HG, HC + ARM0).union(zc(0, 0, HR, -ARM0, -HG))

def on_side(sol, x, z):              # shaft along y, body towards -x, output at +y
    return sol.translate((0, 0, -HY)).rotate((0, 0, 0), (1, 0, 0), -90).translate((x, 0, z))

def on_end(sol):                     # claw: shaft along y at (0, PZ), body up
    return sol.translate((0, 0, -HY)).rotate((0, 0, 0), (1, 0, 0), -90).rotate((0, 0, 0), (0, 1, 0), 90).translate((0, 0, PZ))

def holes_y(p, x, z):
    p = p.cut(yc(x, z, 3.2, -PY1 - 2, PY1 + 2))
    for j in range(4):
        a = math.radians(45 + 90 * j)
        p = p.cut(yc(x + 5 * math.cos(a), z + 5 * math.sin(a), 0.9, -PY1 - 2, PY1 + 2))
    return p

# ---------------------------------------------------------------- leg parts
def coxa():
    p = rbox(TAILX, XW1, -PW, PW, ZT0, ZT1, 2.5)
    p = p.union(zc(0, 0, 8.5, ZB0, ZB1)).union(rbox(0, XW1, -WEB, WEB, ZB0, ZB1, 1.0, ">X and |Z")).union(box(XW0, XW1, -WEB, WEB, ZB0, ZT0 + 0.5))
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * (HY + c), sy * PW))
        p = p.union(box(TAILX, XK - 9.0, y0, y1, ZT1, ZW))
    p = p.union(box(TAILX, TAILX + 2.0, -PW, PW, ZT1, ZW)).union(box(TAILX, XK - (L - OFF) - c, 0.5, EZ0 - HY - c, ZT1, ZW))   # end wall, lug behind the inner ear
    p = p.cut(yc(XK - (L - OFF) - EH, KZ, 1.1, 0, 6)).cut(box(TAILX - 1, TAILX + 3, -8, -1, KZ - 2, ZW + 1))                        # ear screw; lead notch
    for z0, z1 in ((ZT0 - 1, ZT1 + 1), (ZB0 - 1, ZB1 + 1)):
        p = p.cut(zc(0, 0, 3.2, z0, z1))
        for k in range(4):
            a = math.radians(45 + 90 * k)
            p = p.cut(zc(5 * math.cos(a), 5 * math.sin(a), 0.9, z0, z1))
    for sy in (1.0, -1.0):                                                  # room for the knee discs
        p = p.cut(yc(XK, KZ, HR + 0.4, *sorted((sy * (HY + 0.8), sy * (PW + 1)))))
    for x in (XK - 13.0,):
        p = p.cut(yc(x, KZ, 1.1, -PW - 1, -HY)).cut(yc(x, KZ, 1.1, HY, PW + 1))                                                  # ASSUMED case screws
    return p

def link():
    k = box(U0, U0 + 2.6, -PY1, PY1, -2.5, W / 2)
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * PY0, sy * PY1))
        k = k.union(hull_plate([(UE, -5.5), (UE, 5.5)], 0, 0, RR, y0, y1))
        y0, y1 = sorted((sy * (HY + c), sy * (PY0 + 0.1)))
        k = k.union(box(U0, UE, y0, y1, -5.0, 5.0))
    k = holes_y(k, 0, 0)
    for u in (FEM - 14.0,):
        k = k.cut(yc(u, 0, 1.1, -PY1 - 1, -HY)).cut(yc(u, 0, 1.1, HY, PY1 + 1))                                                  # ASSUMED case screws
    return k

def fork():                          # rings on the foot servo's discs and the cross bar under them
    s = box(-5.5, 5.5, -PY1, PY1, -BAR1, -BAR0)
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * PY0, sy * PY1))
        s = s.union(yc(0, 0, RR, y0, y1)).union(box(-5.5, 5.5, y0, y1, -BAR1, 0))
    return s

def shin():                          # rear legs
    s = fork().union(cq.Workplane("XY").workplane(offset=-32.0).rect(9, 9).workplane(offset=32.0 - BAR1 + 0.2).rect(11, 2 * PY1).loft()
                     .cut(cq.Workplane("YZ").polyline([(-11.5, -BAR1 - 2.0), (11.5, -BAR1 - 2.0), (0, -27.5)]).close().extrude(20).translate((-10, 0, 0))))
    s = s.union(box(-4.5, 4.5, -4.5, 4.5, -TIB + 14, -31.5)).union(zc(0, 0, 4.0, -TIB + 5, -TIB + 14.5))
    s = s.union(cc.dovetail_x(4.5, 0, -TIB + 15, -TIB + 34))
    z = -TIB + 24.5
    s = s.cut(xc(0, z, 1.7, -2.5, 10)).cut(box(-0.5, 2.2, -2.9, 6, z - 2.9, z + 2.9))
    return holes_y(s, 0, 0)

def boot():
    return zc(0, 0, 6.5, -TIB + 6.5, -TIB + 13.5).union(cq.Workplane("XY").sphere(6.5).translate((0, 0, -TIB + 6.5))).cut(zc(0, 0, 4.1, -TIB + 5, -TIB + 14))

def ext(poly, y0, y1):
    return cq.Workplane("XZ").polyline([tuple(map(float, p)) for p in poly]).close().extrude(-(y1 - y0)).translate((0, y0, 0))

def circ(x, z, r, n=32):
    return [(x + r * math.cos(t), z + r * math.sin(t)) for t in np.linspace(0, 2 * math.pi, n, endpoint=False)]

def hull(*P):
    P = np.vstack([np.array(p, float) for p in P])
    return P[ConvexHull(P).vertices]

def cshin():                         # front legs: fork, open-sided frame round the claw servo, thumb
    s = fork().union(ext(hull(circ(-HX + 2, -BAR0 - 2, 2), circ(HX - 2, -BAR0 - 2, 2), circ(HX - 5.8, HZ0 + 5.8, 5.8), circ(-HX + 2.0, HZ0 + 2.0, 2.0)), -HY, HY))
    s = s.union(ext([(-7.1, HZ0 + 4), (-1.2, HZ0 + 4), (-1.2, -64.0), (-2.5, -65.5), (-5.5, -65.5), (-7.1, -64.0)], -JW + 1.0, JW - 1.0))   # thumb core
    s = s.cut(box(-W / 2 - c, W / 2 + c, -HY - 1, HY + 1, PZ - OFF - c, PZ + L - OFF + c))
    s = s.cut(box(-W / 2 - c, W / 2 + c, EZ0 - HY - c, HY + 1, PZ - OFF - EAR - c, PZ + IN + c))
    for z in (PZ - OFF - EH, PZ + L - OFF + EH):
        s = s.cut(yc(0, z, 1.1, -HY - 1, HY)).cut(yc(0, z, 2.35, -HY - 1, -HY + 1.8))                                              # ear screws, nut recess on the far face
    return holes_y(s, 0, 0)

def shoe():                          # TPU: sole and grip face, rounded, with a groove for the tools' rib
    p = [(0, HZ0 - 0.4), (0, -TIB + 1.5), (-1.5, -TIB), (-6.0, -TIB), (-8.3, -TIB + 2.3), (-8.3, HZ0 - 0.4)]
    s = ext(p, -JW, JW).cut(ext([(-7.1, HZ0 + 4), (-1.2, HZ0 + 4), (-1.2, -64.0), (-2.5, -65.5), (-5.5, -65.5), (-7.1, -64.0)], -JW + 1.0, JW - 1.0))
    return s.cut(yc(0.4, (HT0 + HT1) / 2, 1.5, -JW - 1, JW + 1))

def face(s, off=0.0):                # a point on the shut finger's grip face, s mm up from the tip
    a = math.radians(TOE)
    return (s * math.sin(a) + off * math.cos(a), TIPZ + s * math.cos(a) - off * math.sin(a))

def finger():                        # shut; a yoke on BOTH shafts of the claw servo
    f = ext([face(0.5, 1.2), face(12.5, 1.2), face(12.5, 4.6), face(2.0, 4.6)], -JW, JW)
    root = [(4.2, HZ0 - 1.4), (10.0, HZ0 - 1.4), (10.3, HZ0 - 5.6), (5.2, HZ0 - 5.6)]
    f = f.union(ext(root, -PY1, PY1))
    for y0, y1 in ((PY0, PY1), (-PY1, -PY0)):
        f = f.union(ext(hull(circ(0, PZ, RR), root), y0, y1))
    p = f.cut(yc(0, PZ, 3.2, -PY1 - 1, PY1 + 1))
    for j in range(4):
        a = math.radians(45 + 90 * j)
        p = p.cut(yc(5 * math.cos(a), PZ + 5 * math.sin(a), 0.9, -PY1 - 1, PY1 + 1))
    return p

def fpad():
    return ext([face(0), face(10.5), face(10.5, 1.2), face(0.5, 1.2)], -JW + 0.4, JW - 0.4)

# ---------------------------------------------------------------- tools (shin frame, as held)
def Rd(phi):                         # finger opens outboard and up
    return Tr(0, 0, PZ) @ Ry_up(phi) @ Tr(0, 0, -PZ)

RA_D = XK + FEM * math.cos(math.radians(AD))      # hip axis to ankle axis at the dock
TX = 3.4                                          # the tongue's centre line crosses the claw's middle here
RT = RA_D + TX                                    # radius of the tongue round the hip axis

def arc_band(half, y0, y1, z0, z1):  # curved bar round the hip axis (which stands at x = -RA_D in this frame)
    return zc(-RA_D, 0, RT + half, z0, z1).cut(zc(-RA_D, 0, RT - half, z0 - 1, z1 + 1)).intersect(box(0 - 30, 30, y0, y1, z0, z1))

def handle():
    P = np.array([(*face(s), 0.0) for s in (0.0, 12.5)])
    a, b = [(Rd(PHI_T) @ np.array([p[0], 0, p[1], 1.0]))[[0, 2]] for p in P]
    xf = lambda z: a[0] + (z - a[1]) * (b[0] - a[0]) / (b[1] - a[1]) - 0.05
    h = ext([(0.05, HT0), (xf(HT0), HT0), (xf(HT1), HT1), (0.05, HT1)], -JW - 0.2, JW + 0.2)
    h = h.union(yc(0.3, (HT0 + HT1) / 2, 1.2, -JW - 0.2, JW + 0.2))                 # rib: sits in the thumb's groove, sets height and tilt
    for y0, y1 in ((JW + 0.3, JW + 2.3), (-JW - 2.3, -JW - 0.3)):                   # cheeks either side of the jaws
        h = h.union(box(-1.5, xf(HT1) + 0.5, y0, y1, HT0, HT1))
    h = h.union(box(0.05, xf(HT0), JW, JW + 0.5, HT0, HT1)).union(box(0.05, xf(HT0), -JW - 0.5, -JW, HT0, HT1))
    return h.union(arc_band(TONT / 2, TON0, TON1, HT0 + 0.6, HT1 - 0.6))

def brush():
    h = handle().union(rbox(-1.0, 8.0, -JW - 20.0, -JW - 1.5, -62.0, HT1 + 1.5, 1.5))
    return h

def bristles():
    b = None
    for i in range(6):
        for x in (1.0, 4.0, 7.0):
            t = zc(x - 0.5, -JW - 18.0 + 2.9 * i, 1.15, -TIB + 0.4, -61.8)
            b = t if b is None else b.union(t)
    return b

def hook():
    J = cq.Workplane("XZ").polyline([(0.5, HT1), (6.5, HT1), (6.5, -63.0), (13.0, -63.0), (13.0, -57.5), (16.5, -57.5), (16.5, -67.0), (3.5, -67.0), (0.5, -64.0)]).close().extrude(5.0)
    return handle().union(J.translate((0, -JW - 5.0, 0))).union(box(0.5, 6.5, -JW - 8, -JW - 1, HT0 + 1, HT1))

def dock_local():                    # holster block and its slot, shin frame at the docking pose
    y0, y1 = JW + 3.0, 40.0
    blk = rbox(-14.0, TX + 5.0, y0, y1, HT0 - 2.0, HT1 + 1.3, 2.0, "|Y")
    slot = arc_band(TONT / 2 + FIT, y0 - 1, TON1 + 1.0, HT0 + 0.6 - FIT, HT1 - 0.6 + FIT)
    xm = lambda y: -RA_D + math.sqrt(RT ** 2 - y ** 2)
    zm, hz, hx = (HT0 + HT1) / 2, (HT1 - HT0) / 2 - 0.6 + FIT, TONT / 2 + FIT
    lead = (cq.Workplane("XZ").center(xm(y0), zm).rect(2 * (hx + LEAD), 2 * (hz + LEAD)).workplane(offset=-MOUTH).center(xm(y0 + MOUTH) - xm(y0), 0).rect(2 * hx, 2 * hz).loft().translate((0, y0 - 0.01, 0)))
    return blk, slot, lead

# ---------------------------------------------------------------- chassis
def M_shin(alpha, psi):
    return Tr(XK, 0, KZ) @ Ry_up(alpha) @ Tr(FEM, 0, 0) @ Ry_up(90.0 - psi)

def M_dock():
    return Tr(XH, YH, 0) @ Rz(THD) @ M_shin(AD, 90.0 + AD)

def holster_solids():
    blk, slot, lead = dock_local()
    k = tf(slot, M_dock()).union(tf(lead, M_dock()))
    return tf(blk, M_dock()).intersect(box(-40, 60, YW, 90, -60, 40)), k

def mounts():                        # both holsters and the nose rail: printed in one piece with the tub, a solid of its own only for the picture
    b, k = holster_solids()
    b = b.cut(k)
    n = cc.dovetail_x(NX, 0, 0.5, DZ1).union(box(NX, NX + 4.0, -7, 7, -2.2, 0.5)).cut(xc(0, 13.0, 1.7, NX - 1, NX + 6))
    return cq.Workplane(obj=cq.Compound.makeCompound(b.vals() + b.mirror("XZ").vals() + n.vals()))

def tub():
    t = rbox(-XO, XO, -YW, YW, ZF0, HC, 5.0)
    b, k = holster_solids()
    for sy in ("", "XZ"):
        t = t.cut(k.mirror(sy) if sy else k)
    wx = -30.0
    for sx in (1.0, -1.0):
        x0, x1 = sorted((sx * (XO - 1), sx * XE))
        t = t.union(rbox(x0, x1, -YG, YG, -2.2, 0, 3.0))
        x0, x1 = sorted((sx * (XE - 2.5), sx * XE))
        t = t.union(box(x0, x1, -YG, YG, -1, HC))
        x0, x1 = sorted((sx * (XO - 0.5), sx * (XH - W / 2 - c)))
        t = t.union(box(x0, x1, -YG, YG, -1, HC))
        x0, x1 = sorted((sx * (XO + 1), sx * (XE - 1)))
        for sy in (1.0, -1.0):                                              # end stop and ledge under the inner ear
            y0, y1 = sorted((sy * (YH - IN - 0.6), sy * (YH - (L - OFF) - c)))
            t = t.union(box(x0, x1, y0, y1, -1, EZ0 - 0.1))
            t = t.cut(zc(sx * XH, sy * (YH - (L - OFF) - EH), 1.1, 5, HC + 1)).cut(box(*sorted((sx * XH - 2.1, sx * XH + 2.1)), *sorted((sy * (YH - IN - 2), sy * (YH - (L - OFF) - EH + 2.1))), 9.0, 11.0))
        t = t.union(box(*sorted((sx * XH - 4, sx * XH + 4)), -4, 4, -1, HC))
    t = t.union(rbox(XE - 1, NX, -11, 11, -2.2, DZ1, 1.5))
    for sy in (1.0, -1.0):
        t = t.union(box(TOPS[2][0] - 4, TOPS[2][0] + 4, *sorted((sy * (YW - 0.5), sy * (YW + 6))), 10, HC))
    t = t.cut(box(-XI, XI, -YB, YB, ZF0 + FLR, HC + 1))
    for x, y in POSTS:
        t = t.union(zc(x, y, 3.2, ZF0 + FLR - 0.1, BZ)).cut(zc(x, y, 1.7, ZF0 - 1, BZ + 1)).cut(hexnut(x, y, ZF0 - 0.01, 5.7, 2.2))
    for x, y in TOPS:
        t = t.cut(zc(x, y, 1.7, 10, HC + 1)).cut(box(x - 2.9, x + 6, y - 2.9, y + 2.9, 16.5, 19.1))
    for sx in (1.0, -1.0):
        t = t.cut(box(*sorted((sx * (XI - 1), sx * (XH - W / 2))), -9.5, 9.5, 3, 18))   # hip leads
        t = t.cut(rbox(sx * 25 - 16, sx * 25 + 16, -20, 20, ZF0 - 1, ZF0 + FLR + 1, 4.0))       # belly openings: lighter, air
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * (YB - 1), sy * (YW + 1)))
        t = t.cut(rbox(wx - 14, wx + 14, y0, y1, 2.0, 17.0, 3.0, "|Y")).cut(rbox(12, 44, y0, y1, 10.5, 18.5, 3.0, "|Y"))   # connector windows
    z = 13.0
    return t.cut(xc(0, z, 1.7, NX - 4, NX + 6)).cut(box(NX - 3.6, NX - 1.0, -2.9, 2.9, z - 2.9, DZ1 + 1))

WIN = (31.0, 21.0)                   # half window in the lid; the basket's plug drops into it
def deck():
    d = rbox(-XO, XO, -YW, YW, DZ0, DZ1, 5.0).union(rbox(-XE, XE - 1.2, -YG, YG, DZ0, DZ1, 3.0)).union(rbox(TOPS[2][0] - 4, TOPS[2][0] + 4, -YW - 6, YW + 6, DZ0, DZ1, 2.0))
    d = d.cut(rbox(-WIN[0], WIN[0], -WIN[1], WIN[1], DZ0 - 1, DZ1 + 1, 5.0))
    for x, y in TOPS:
        d = d.cut(zc(x, y, 1.7, DZ0 - 1, DZ1 + 1)).cut(cq.Workplane("XY").circle(3.2).workplane(offset=-1.6).circle(1.7).loft().translate((x, y, DZ1 + 0.01)))
    return d

def basket():                        # chassis frame; slots are narrower than a brick, so the load shows from the side
    x, y = BL / 2 + BT, BWI / 2 + BT
    b = rbox(-x, x, -y, y, DZ1, DZ1 + BT + BD, BR + BT)
    b = b.cut(rbox(-BL / 2, BL / 2, -BWI / 2, BWI / 2, DZ1 + BT, DZ1 + BT + BD + 1, BR))
    for i in range(-2, 3):
        b = b.cut(box(i * 7.6 - 2.2, i * 7.6 + 2.2, -y - 1, y + 1, DZ1 + 5, DZ1 + BT + BD - 6))
    for i in range(-1, 2):
        b = b.cut(box(-x - 1, x + 1, i * 7.6 - 2.2, i * 7.6 + 2.2, DZ1 + 5, DZ1 + BT + BD - 6))
    rim = rbox(-x - 1.2, x + 1.2, -y - 1.2, y + 1.2, DZ1 + BT + BD - 3, DZ1 + BT + BD, BR + BT + 1.2).cut(rbox(-BL / 2, BL / 2, -BWI / 2, BWI / 2, DZ1, DZ1 + BT + BD + 1, BR))
    g = 0.4
    plug = rbox(-WIN[0] + g, WIN[0] - g, -WIN[1] + g, WIN[1] - g, DZ1 - 2.0, DZ1 + 0.1, 4.6).cut(rbox(-WIN[0] + g + 1.6, WIN[0] - g - 1.6, -WIN[1] + g + 1.6, WIN[1] - g - 1.6, DZ1 - 3, DZ1 + 0.1, 3.2))
    return b.union(rim).union(plug)

def pillars():
    p = None
    for x, y in POSTS:
        k = hexnut(x, y, BZ + 1.6, 5.2, PILLAR)
        p = k if p is None else p.union(k)
    return p

# ---------------------------------------------------------------- groups, assembly
GR = dict(fixed=("hip", "d_hip"), coxa=("coxa", "knee", "d_knee"), thigh=("link", "foot", "d_foot"), shin=("shin", "boot"))
GF = dict(GR, shin=("cshin", "shoe", "cservo", "d_claw", "finger", "fpad"))
FIXC, MOVC = ("cshin", "shoe", "cservo", "d_claw"), ("finger", "fpad")
BODY = ("tub", "mounts", "deck", "board", "board2", "pillars", "basket")
SIDES = dict(FL=(1.0, 1.0), FR=(1.0, -1.0), RL=(-1.0, 1.0), RR=(-1.0, -1.0))
DARK, DISC = "#24272c", "#c4c7cb"
COL = dict(tub="#cfcbc2", deck="#b3aea3", board="#1d4a31", board2="#3f7d58", pillars="#8d9095", hip=DARK, knee=DARK, foot=DARK, cservo="#2f5fc0", d_hip=DISC, d_knee=DISC, d_foot=DISC,
           d_claw=DISC, coxa="#e8891f", link="#1f9488", shin="#8a63cf", cshin="#8a63cf", boot="#141416", shoe="#141416", fpad="#141416", finger="#e9e4d8", basket="#7fb2e5",
           mounts="#f2c230", brush="#d8407f", bristles="#3a2d22", hook="#d8407f", capobj="#cc1410", brick_r="#cc1410", brick_y="#f2b80d", brick_b="#0f40bf", small_r="#cc1410", small_b="#0f40bf", stock="#c9c6bf")
lc.ROUGH.update({k: 0.15 for k in ("d_hip", "d_knee", "d_foot", "d_claw", "pillars")}, board2=0.3, shoe=0.5, fpad=0.5, brick_r=0.2, brick_y=0.2, brick_b=0.2, small_r=0.2, small_b=0.2)

def leg_items(side, pose, S0=np.eye(4), phi=0.0, held=()):
    sx, sy = SIDES[side]
    S = S0 @ np.diag([sx, sy, 1.0, 1.0])
    m = sk.leg_mats(*pose)
    if side[0] == "R":
        return [(n, S @ m[g]) for g, ns in GR.items() for n in ns]
    it = [(n, S @ m[g]) for g in ("fixed", "coxa", "thigh") for n in GF[g]] + [(n, S @ m["shin"]) for n in FIXC]
    return it + [(n, S @ m["shin"] @ Rd(phi)) for n in MOVC] + [(n, S @ m["shin"] @ M) for n, M in held]

def ik(side, foot, sgn=1.0):         # foot (sole middle) in chassis coordinates -> joint angles
    sx, sy = SIDES[side]
    x, y = sx * foot[0] - XH, sy * foot[1] - YH
    s = SX if side[0] == "F" else 0.0
    r, z = math.hypot(x, y) - XK, foot[2] - KZ
    l2, d = math.hypot(s, TIB), math.hypot(r, z)
    a = math.atan2(z, r) + sgn * math.acos((FEM ** 2 + d ** 2 - l2 ** 2) / (2 * FEM * d))
    v = math.atan2(z - FEM * math.sin(a), r - FEM * math.cos(a))
    lean = math.degrees(v - math.atan2(-TIB, s))
    al = math.degrees(a)
    return math.degrees(math.atan2(y, x)), al, al + 90.0 - lean

def sole(side, pose):                # joint angles -> sole middle, chassis coordinates
    sx, sy = SIDES[side]
    p = sk.leg_mats(*pose)["shin"] @ np.array([SX if side[0] == "F" else 0.0, 0, -TIB, 1.0])
    return np.array([sx * p[0], sy * p[1], p[2]])

DRAWN = (SPLAY, A0, PSI0)
def stand(shift=(0.0, 0.0)):         # poses of all legs with the body moved by `shift` over fixed feet
    return {k: ik(k, sole(k, DRAWN) - np.array([shift[0], shift[1], 0.0])) for k in SIDES}

def load():                          # bricks lying in the basket (pictures; each one clash-checked in `check`), chassis frame
    rng, out = np.random.default_rng(5), []
    for lay, names in enumerate((("brick_r", "brick_y", "brick_b", "brick_y", "brick_r", "small_b"), ("brick_b", "brick_r", "small_r", "brick_y"))):
        done = []
        for n in names:
            hx, hy = (8.0 if "small" in n else 16.0) + 0.15, 8.05
            for _ in range(20000):
                x, y, a = rng.uniform(-33, 33), rng.uniform(-25, 25), rng.uniform(0, 180)
                u = np.array([[math.cos(math.radians(a)), math.sin(math.radians(a))], [-math.sin(math.radians(a)), math.cos(math.radians(a))]])
                C = np.array([[x, y] + sx * hx * u[0] + sy * hy * u[1] for sx, sy in ((1, 1), (-1, 1), (-1, -1), (1, -1))])
                q = np.abs(C) - [BL / 2 - BR, BWI / 2 - BR]                  # inside the rounded rectangle, 0.5 mm off the wall
                if (np.hypot(*np.maximum(q, 0).T) > BR - 0.5).any():
                    continue
                if any(all(np.ptp(np.r_[C @ v, D @ v]) < np.ptp(C @ v) + np.ptp(D @ v) for v in np.vstack([u, w])) for D, w in done):
                    continue                                                # overlaps an earlier brick (separating axes)
                done.append((C, u))
                out.append((n, Tr(x, y, DZ1 + BT + 0.1 + 11.6 * lay) @ Rz(a)))
                break
    return out

MDK = lambda s: (np.eye(4) if s == "FL" else np.diag([1.0, -1.0, 1.0, 1.0])) @ M_dock()
def tools_docked(skip=()):
    it = []
    if "FL" not in skip:
        it += [("brush", MDK("FL")), ("bristles", MDK("FL"))]
    return it + ([("hook", MDK("FR"))] if "FR" not in skip else [])

def robot(shift=(0.0, 0.0), poses=None, phi=None, held=None, docked=True, bricks=True, skip=(), S0=None):
    S = S0 if S0 is not None else Tr(shift[0], shift[1], -FLOOR)
    ps = dict(stand(shift), **(poses or {}))
    it = [(n, S) for n in BODY]
    for k in SIDES:
        it += leg_items(k, ps[k], S, (phi or {}).get(k, 0.0), (held or {}).get(k, ()))
    if docked:
        it += [(n, S @ M) for n, M in tools_docked(skip)]
    return it + ([(n, S @ M) for n, M in load()] if bricks else [])

def solids():
    sv, dv = servo(), discs()
    s = dict(hip=sv, d_hip=dv, coxa=coxa(), knee=on_side(sv, XK, KZ), d_knee=on_side(dv, XK, KZ), link=link(), foot=on_side(sv, FEM, 0), d_foot=on_side(dv, FEM, 0), shin=shin(), boot=boot(),
             cshin=cshin(), shoe=shoe(), cservo=on_end(sv), d_claw=on_end(dv), finger=finger(), fpad=fpad(), tub=tub(), mounts=mounts(), deck=deck(), basket=basket(), pillars=pillars(),
             board=cc.board().translate((0, 0, BZ - cc.BZ)), board2=cc.board().translate((0, 0, B2Z - cc.BZ)), brush=brush(), bristles=bristles(), hook=hook())
    for n in ("brick_r", "brick_y", "brick_b"):
        s[n] = r4.brick()
    s["small_r"] = s["small_b"] = r4.small_brick()
    s["capobj"] = r4.cap()
    return s

def mesh(s):
    files, info, pts = {}, {}, {}
    for n, sol in s.items():
        vs, ts = sol.val().tessellate(0.03, 0.15)
        V, F = np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts)
        files[n] = os.path.join(TMP, f"r4m_{n}.ply")
        lc.write_flat(files[n], V, F)
        cen = cq.Shape.centerOfMass(sol.val()) if len(sol.vals()) == 1 else sol.val().Center()
        info[n] = (sum(v.Volume() for v in sol.vals()), V.min(0), V.max(0), np.array([cen.x, cen.y, cen.z]))
        pts[n] = V[ConvexHull(V).vertices]
    return files, info, pts

GRAMS = {}
def grams(info):
    for n, v in info.items():
        rho = TPU if n in ("shoe", "fpad", "boot") else NYLON
        GRAMS[n] = v[0] / 1000 * rho
    for n in ("hip", "knee", "foot", "cservo"):
        GRAMS[n] = SERVO_G                                                  # one disc comes with the servo's mass; the second is in FAST_G
    for n in ("d_hip", "d_knee", "d_foot", "d_claw"):
        GRAMS[n] = 0.0
    GRAMS["tub"] += GRAMS["mounts"]; GRAMS["mounts"] = 0.0
    GRAMS.update(board=r4.BOARDS_G / 2, board2=r4.BOARDS_G / 2, pillars=2.0, bristles=1.0, brick_r=2.3, brick_y=2.3, brick_b=2.3, small_r=1.2, small_b=1.2)

def mass(items, info, extra=()):     # -> grams, centre of mass; fasteners and leads spread at the chassis middle
    L_ = [(GRAMS[n], mv(M, info[n][3][None])[0]) for n, M in items] + [(FAST_G + WIRE_G, (items[0][1] @ np.array([0, 0, 15.0, 1.0]))[:3])] + list(extra)
    return r4.com(L_)

def reactions(cxy, feet):            # three feet: vertical shares
    A = np.vstack([np.array(feet)[:, 0], np.array(feet)[:, 1], np.ones(3)])
    return np.linalg.solve(A, np.array([cxy[0], cxy[1], 1.0]))

GRIP = {}
def held_at(name, s, z=-TIB + 0.3):  # object against the thumb, long side across the leg; finger closed on it (bisected on solids)
    o, hw = {"brick": (s["brick_r"], 8.0), "small brick": (s["small_r"], 8.0), "cap": (r4.cap(), 15.1), "wrapper": (r4.wrapper(), 17.6), "capsule": (cq.Workplane("XY").box(31, 22, 24, centered=(True, True, False)).edges().fillet(8.0), 11.1)}[name]
    M = Tr(hw, 0, z) @ Rz(90.0)
    P = tf(o, M)
    lo, hi = 0.0, 85.0
    f = lambda q: vol(tf(s["fpad"], Rd(q)), P) + vol(tf(s["finger"], Rd(q)), P) > 0.05
    if f(hi):
        return None
    for _ in range(12):
        m = (lo + hi) / 2
        lo, hi = (m, hi) if f(m) else (lo, m)
    return M, hi, vol(tf(s["cshin"], np.eye(4)), P) + vol(s["shoe"], P)

PICK = [(45.0, A0, PSI0), (45.0, 25.0, 80.0), (42.0, 60.0, 60.0), (38.0, 85.0, 30.0), (35.0, 92.0, 0.0), (33.0, 91.0, -35.0), (33.0, 90.0, -65.0), (33.0, 90.0, -85.0)]
DROP = PICK[-1]
SHIFT = (-15.0, -21.0)

if __name__ == "__main__":
    chk = "check" in sys.argv
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 24
    if not chk:                                                             # the stock robot, captured with its own constants
        _, SF, _, SP = sk.build()
        SITEMS = sk.robot_items()
    patch()
    s = solids()
    files, info, PTS = mesh(s)
    grams(info)
    for n, sol in s.items():
        if len(sol.solids().vals()) > 1 and n not in ("bristles", "pillars", "mounts", "d_hip", "d_knee", "d_foot", "d_claw"):
            print(f"WARNING: {n} is in {len(sol.solids().vals())} loose pieces")
    base = robot(bricks=False, docked=True)
    empty_g, _ = mass(base, info)
    sk.ROBOT_KG = empty_g / 1000
    body = boxed({n: s[n] for n in BODY})
    dockd = {f"{n}_docked": tf(s[n], M) for n, M in tools_docked()}
    bodyt = dict(body, **boxed(dockd))
    key = hashlib.md5(open(os.path.abspath(__file__)).read().split("if __name__")[0].encode()).hexdigest()
    cache = os.path.join(TMP, "r4m_analysis.json")
    R = json.load(open(cache)) if os.path.exists(cache) else {}
    fresh = R.get("key") != key
    if fresh:
        R = dict(key=key)

    def placed(items):               # placed solids with boxes, names made unique
        d = {}
        for i, (n, M) in enumerate(items):
            d[f"{n}#{i}"] = tf(s[n], M)
        return boxed(d)
    short = lambda hs: sorted(set("/".join(sorted(q.split("#")[0] for q in h.split("/"))) for h in hs))

    lo, hi = extent(PTS, robot(bricks=False, docked=False))
    blo, bhi = extent(PTS, [(n, Tr(0, 0, -FLOOR)) for n in BODY if n != "basket"])
    lt = max(info[n][2][2] for n in GF["coxa"]) - FLOOR
    ft = {k: sole(k, DRAWN) for k in SIDES}
    print(f"servo: Feetech STS3032-C036: {L} x {W} mm case, 32 over the ears, 27.5 tall (published); {HC} between shaft faces ASSUMED; {SERVO_G} g; stall {STALL}, rated {RATED_CONT} kg.cm at 6 V; 4.8-6 V; TTL half-duplex bus")
    print(f"overall standing: {hi[0]-lo[0]:.0f} x {hi[1]-lo[1]:.0f} x {hi[2]:.0f} mm with the basket on ({lt:.0f} without), no tools; stock 279 x 229 x 102")
    lt2, ht2 = extent(PTS, robot(bricks=False))
    print(f"    with both tools in their holsters {ht2[0]-lt2[0]:.0f} x {ht2[1]-lt2[1]:.0f} x {ht2[2]:.0f}")
    print(f"chassis: {bhi[0]-blo[0]:.0f} x {2*(YH+OFF):.0f} x {DZ1-ZF0:.1f} mm (width over the hip servo cases; {bhi[1]-blo[1]:.0f} over the holsters; holsters reach {-(blo[2]+FLOOR)+ZF0:.1f} below the belly)")
    print(f"stance: {ft['FL'][0]-ft['RL'][0]:.0f} x {ft['FL'][1]-ft['FR'][1]:.0f} mm")
    print(f"belly: {ZF0-FLOOR:.1f} mm (holsters {blo[2]:.1f})")
    print(f"body top: {DZ1-FLOOR:.1f} mm lid, {DZ1+BT+BD-FLOOR:.1f} basket rim")
    print(f"leg top: {lt:.1f} mm (knee servo discs)")
    M0 = dict(coxa=np.eye(4), thigh=sk.M_thigh(A0), shin=sk.M_shin(A0, PSI0))
    a, b = extent(PTS, [(n, M0[g]) for g in M0 for n in GF[g]])
    print(f"leg height: {b[2]-a[2]:.1f} mm")
    counts = dict(tub=1, deck=1, basket=1, coxa=4, link=4, shin=2, cshin=2, finger=2, brush=1, hook=1)
    tot = sum(GRAMS[n] * k for n, k in counts.items())
    for n, k in counts.items():
        d = info[n][2] - info[n][1]
        print(f"    {n:7s} {GRAMS[n]:5.1f} g x{k}  {d[0]:.0f} x {d[1]:.0f} x {d[2]:.0f}")
    print(f"printed: {tot:.0f} g solid nylon in {sum(counts.values())} pieces with basket and two tools, plus TPU {2*(GRAMS['shoe']+GRAMS['fpad']+GRAMS['boot']):.0f} g in 6")
    pf, pr = GRAMS["coxa"] + GRAMS["link"] + GRAMS["cshin"] + GRAMS["finger"], GRAMS["coxa"] + GRAMS["link"] + GRAMS["shin"]
    print(f"per leg: front {pf:.0f} g in 4 pieces, 4 servos, no loose pins; rear {pr:.0f} g in 3 pieces, 3 servos; about 8 disc screws per joint, case screws assumed")
    bn = r4.basket_numbers(BL, BWI, BD, BL * BWI * BD / 1000 - (4 - math.pi) * BR ** 2 * BD / 1000)
    full_g = empty_g + bn["bricks"] * r4.MASS["brick"]
    print(f"mass: {empty_g:.0f} g with an empty basket and both tools: 14 servos {14*SERVO_G:.0f}, boards {r4.BOARDS_G:.0f} (assumed), prints and TPU {tot+2*(GRAMS['shoe']+GRAMS['fpad']+GRAMS['boot']):.0f}, "
          f"screws/nuts/second discs {FAST_G:.0f} and leads {WIRE_G:.0f} (assumed); no battery. Loaded with {bn['bricks']} bricks {full_g:.0f} g")
    print(f"servos: 14, all STS3032-C036 (12 legs + 2 claws), none is a Hiwonder; one 6 V TTL bus, different protocol and voltage from the Hiwonder bus (needs its own rail and driver code)")
    tq = lambda g: g / 2000 * FEM * math.cos(math.radians(A0)) / 10
    print(f"knee torque: trot {tq(empty_g):.2f} kg.cm empty, {tq(full_g):.2f} with a full basket, against {RATED_CONT} rated and {STALL} stall ({100*tq(full_g)/RATED_CONT:.0f} % of rated, {100*tq(full_g)/STALL:.0f} % of stall)")
    print(f"    room for a battery: {2000*RATED_CONT*10/(FEM*math.cos(math.radians(A0)))-full_g:.0f} g more until the trot reaches the rated torque")
    pl = (STALL / 2 - SERVO_G / 1000 * (FEM - 5) / 10 - (GRAMS["cshin"] + SERVO_G + GRAMS["finger"] + 8) / 1000 * (FEM + 35) / 10) / ((FEM + TIB) / 10)
    print(f"payload: {1000*pl:.0f} g at the claw tip, leg stretched level, knee at half stall ({STALL/2} kg.cm), after the leg's own weight; {1000*(RATED_CONT*1.0-(STALL/2-pl*(FEM+TIB)/10))/((FEM+TIB)/10):.0f} g at rated torque")
    print(f"basket: {BL:.0f} x {BWI:.0f} x {BD:.0f} mm inside, {bn['ml']} ml, {bn['bricks']} bricks loose (volume x 0.45 / 5.73 ml), lifts off by hand, rim {DZ1+BT+BD-FLOOR:.0f} above the floor")

    # ---- drawn pose
    if fresh or chk:
        g0 = sk.leg_placed(s, *DRAWN)
        flat = {n: v for g in g0.values() for n, v in g.items()}
        same = [{n} for n in flat] + [{"cshin", "shoe"}, {"finger", "fpad"}]
        bad = hits(flat, flat, skip=same)
        sk.GROUPS = GR
        r0 = {n: v for g in sk.leg_placed(s, *DRAWN).values() for n, v in g.items()}
        bad += [h + " (rear)" for h in hits(r0, r0, skip=[{n} for n in r0] + [{"shin", "boot"}])]
        sk.GROUPS = GF
        bad += hits(flat, bodyt) + hits(bodyt, bodyt, skip=[{n} for n in bodyt] + [{"brush_docked", "bristles_docked"}])
        lb = placed(load())
        bad += hits(lb, body) + [h for h in hits(lb, lb) if h.split("/")[0] != h.split("/")[1]]
        R["drawn"] = short(bad)
        fr = {f"FR {n}": v[0].mirror("XZ") for n, v in flat.items()}
        rl = {f"RL {n}": v[0].mirror("YZ") for n, v in r0.items()}
        oth = boxed(dict(fr, **rl))
        nd = {k: v for k, v in bodyt.items() if k not in ("brush_docked", "bristles_docked")}
        R["hip"] = sweep(lambda t: sk.pose_hits(s, nd, t, A0, PSI0, oth), SPLAY)
        R["hipt"] = sweep(lambda t: sk.pose_hits(s, bodyt, t, A0, PSI0, oth), SPLAY)
        R["knee"] = sweep(lambda x: sk.pose_hits(s, body, SPLAY, x, 90.0), A0)
        R["ankle"] = sweep(lambda x: sk.pose_hits(s, body, SPLAY, 20.0, x, only=(("thigh", "shin"),)), PSI0, span=235)
        sk.GROUPS = GR
        R["anklr"] = sweep(lambda x: sk.pose_hits(s, body, SPLAY, 20.0, x, only=(("thigh", "shin"),)), PSI0, span=235)
        sk.GROUPS = GF
        json.dump(R, open(cache, "w"), default=float)
    print("clashes, drawn pose (front leg, rear leg, body, holstered tools, bricks in the basket):", R["drawn"] or "none")
    print(f"hip swing: {SPLAY-R['hip'][0]:.0f} forward / {R['hip'][1]-SPLAY:.0f} backward (stops: {R['hip'][2]} / {R['hip'][3]}); with the brush in its holster {R['hipt'][1]-SPLAY:.0f} backward ({R['hipt'][3]})")
    print(f"knee range: {R['knee'][0]:+.0f} to {R['knee'][1]:+.0f} (stops: {R['knee'][2]} / {R['knee'][3]})")
    print(f"ankle range: front {R['ankle'][0]:+.0f} to {R['ankle'][1]:+.0f} (stops: {R['ankle'][2]} / {R['ankle'][3]}); rear {R['anklr'][0]:+.0f} to {R['anklr'][1]:+.0f}")

    # ---- finger
    if "phi" not in R:
        m = sk.leg_mats(*DRAWN)
        own = boxed({n: tf(s[n], np.linalg.inv(m["shin"]) @ m[g]) for g in ("coxa", "thigh") for n in GF[g]} | {n: s[n] for n in FIXC})
        R["phi"] = sweep(lambda q: hits(boxed({n: tf(s[n], Rd(q)) for n in MOVC}), own) if q > 0.5 else [], 5.0, span=150)
        json.dump(R, open(cache, "w"), default=float)
    print(f"claw: opens to {R['phi'][1]:.0f} deg in the drawn pose (stop {R['phi'][3]}), gap at the tip {(PZ-TIPZ)*math.sin(math.radians(min(90, R['phi'][1]))):.0f} mm; "
          f"pinch at the tip {STALL/((PZ-TIPZ)/10)*9.81/3:.1f} N at a third of stall")
    for o in ("brick", "small brick", "cap", "wrapper", "capsule"):
        GRIP[o] = g = held_at(o, s)
        print(f"    grip {o}: " + ("does not fit between the open jaws" if not g else f"does not fit under the claw's head ({g[2]:.0f} mm3 overlap)" if g[2] > 0.5 else
              f"finger at {g[1]:.1f} deg, its pad {abs(TOE-g[1]):.0f} deg from parallel to the thumb"))
    Mb, phb = GRIP["brick"][:2]

    # ---- pick to basket
    st = stand(SHIFT)
    S1 = Tr(SHIFT[0], SHIFT[1], 0)
    stay = ("FR", "RL", "RR")
    feet = [(sole(k, st[k])[0], sole(k, st[k])[1]) for k in stay]
    if "pick" not in R or chk:
        others = placed([(n, M) for k in stay for n, M in leg_items(k, st[k])])
        res, seq = [], []
        for p, q in zip(PICK, PICK[1:]):
            seq += [tuple(np.array(p) + (np.array(q) - np.array(p)) * t) for t in (0.0, 0.5)]
        seq.append(PICK[-1])
        lb = placed(load())
        for i, p in enumerate(seq):
            leg = leg_items("FL", p, phi=phb, held=[("brick_r", Mb)])
            if i == 0:
                leg = leg_items("FL", p, phi=phb, held=[("brick_r", Mb @ Tr(0, 0, 0))])
            P_ = placed(leg)
            mov = {n: v for n, v in P_.items() if n.split("#")[0] not in ("hip", "d_hip")}
            g = sk.pose_hits(s, bodyt, *p)
            g = [h for h in g if "finger" not in h and "fpad" not in h]     # the finger is open: checked from the placed solids below
            h = hits(mov, bodyt) + hits(mov, others) + hits(mov, lb) + g
            thigh = {n: v for n, v in mov.items() if n.split("#")[0] in GF["thigh"] + GF["coxa"]}
            claw = {n: v for n, v in mov.items() if n.split("#")[0] in MOVC + ("brick_r",)}
            h += hits(claw, thigh) + hits({n: v for n, v in claw.items() if "brick" in n}, {n: v for n, v in mov.items() if n.split("#")[0] in FIXC})
            items = [(n, np.eye(4)) for n in BODY] + leg + [q for k in stay for q in leg_items(k, st[k])] + tools_docked()
            row = dict(pose=[float(v) for v in p], bad=short(h))
            for tag, ld in (("empty", []), ("full", [(bn["bricks"] * 2.3, (0, 0, DZ1 + BT + BD / 2))])):
                g_, cm = mass(items, info, ld)
                rr = reactions(cm, feet)
                kt = [g_ / 1000 * w * abs(math.hypot(abs(f[0]) - XH, abs(f[1]) - YH) - XK) / 10 for w, f in zip(rr, feet)]
                row[tag] = dict(margin=r4.balance_margin(cm, feet), knee=max(kt), top=0)
            res.append(row)
        Mc, phc = GRIP["cap"][:2]
        capbad = []
        for p in seq:
            P_ = placed(leg_items("FL", p, phi=phc, held=[("capobj", Mc)]))
            mov = {n: v for n, v in P_.items() if n.split("#")[0] in MOVC + ("capobj",)}
            rest = {n: v for n, v in P_.items() if n.split("#")[0] in GF["coxa"] + GF["thigh"]}
            capbad += hits(mov, bodyt) + hits(mov, others) + hits(mov, lb) + hits(mov, rest)
        # opening over the basket: the finger swings down until it frees the brick, then the brick falls straight down
        m = sk.leg_mats(*DROP)["shin"]
        op = 0
        for q in range(int(phb) + 2, 90, 2):
            f = placed([(n, m @ Rd(q)) for n in MOVC])
            if hits(f, bodyt):
                break
            op = q
        fall, fb = [], []
        B0 = tf(s["brick_r"], m @ Mb)
        lob, hib = bb(B0)
        cen = (lob + hib) / 2
        inside = abs(cen[0]) + (hib[0] - lob[0]) / 2 < BL / 2 and abs(cen[1]) + (hib[1] - lob[1]) / 2 < BWI / 2
        solid_open = placed([(n, m) for n in FIXC] + [(n, m @ Rd(op)) for n in MOVC])
        for dz in range(2, 60, 3):
            b_ = boxed({"brick": B0.translate((0, 0, -dz))})
            if b_["brick"][1][2] < DZ1 + BT:
                break
            fb += hits(b_, solid_open) + hits(b_, body)
        R["pick"] = dict(res=res, cap=short(capbad), open=op, fall=short(fb), inside=bool(inside), at=[float(v) for v in cen], low=float(lob[2] - DZ1 - BT))
        json.dump(R, open(cache, "w"), default=float)
    pk = R["pick"]
    nb = [r_ for r_ in pk["res"] if r_["bad"]]
    print(f"pick to basket: front left claw (front right is the mirror image), brick and small brick; body shift {abs(SHIFT[0]):.0f} back and {abs(SHIFT[1]):.0f} sideways = {math.hypot(*SHIFT):.0f} mm; {len(pk['res'])} poses floor to basket, clashes: {[(r_['pose'], r_['bad']) for r_ in nb] or 'none'}")
    for tag in ("empty", "full"):
        print(f"    {tag} basket: balance margin {min(r_[tag]['margin'] for r_ in pk['res']):.1f} to {max(r_[tag]['margin'] for r_ in pk['res']):.1f} mm; worst knee of the three standing legs {max(r_[tag]['knee'] for r_ in pk['res']):.2f} kg.cm")
    print(f"    drop: finger opens to {pk['open']} deg above the basket; brick centre at ({pk['at'][0]:.0f}, {pk['at'][1]:.0f}), {pk['low']:.0f} mm above the basket floor, whole brick inside the rim: {pk['inside']}; falling brick touches: {pk['fall'] or 'nothing'}")
    print(f"    bottle cap on the same 15 poses: clashes {pk['cap'] or 'none'} (its fall was not checked)")
    print(f"    shifted stance joint angles {({k: tuple(round(float(v)) for v in st[k]) for k in stay})}")

    # ---- tool swap: the hip turns the held tool into the holster
    if "dock" not in R or chk:
        pose = lambda t: (t, AD, 90.0 + AD)
        tl = [("brush", np.eye(4)), ("bristles", np.eye(4))]
        stp = math.degrees(1.0 / RT)
        nb_ = {k: v for k, v in bodyt.items() if "docked" not in k or "hook" in k}
        oth = placed([(n, M) for k in stay for n, M in leg_items(k, st[k])])
        marg = []
        rows, near = [], []
        def test(p, phi, tool, bodyset, tset=None):
            it = leg_items("FL", p, phi=phi, held=tl if tool else [])
            P_ = placed(it)
            mov = {n: v for n, v in P_.items() if n.split("#")[0] not in ("hip", "d_hip")}
            g_, cm = mass([(n, np.eye(4)) for n in BODY] + it + [q for k in stay for q in leg_items(k, st[k])], info)
            marg.append(r4.balance_margin(cm, feet))
            h = hits(mov, oth) + hits(mov, bodyset) + [x for x in sk.pose_hits(s, body, *p) if "finger" not in x and "fpad" not in x]
            fing = {n: v for n, v in mov.items() if n.split("#")[0] in MOVC}
            h += hits(fing, {n: v for n, v in mov.items() if n.split("#")[0] in GF["thigh"] + GF["coxa"] + FIXC})
            return short(h)
        for mm in range(15, -1, -1):
            rows.append((mm, test(pose(THD - mm * stp), PHI_T, True, nb_)))
        tool_in_claw = {}
        g = {n: s[n] for n in FIXC}
        tool_in_claw = short(hits(boxed(g), boxed({"brush": s["brush"]})) + hits(boxed({n: tf(s[n], Rd(PHI_T)) for n in MOVC}), boxed({"brush": s["brush"]})))
        # swing in from the drawn stance: 5 poses before the last 15 mm
        appr = []
        for t in np.linspace(0, 1, 7)[:-1]:
            p = tuple(np.array((60.0, AD, 90.0 + AD)) * (1 - t) + np.array(pose(THD - 15 * stp)) * t)
            appr.append(([round(float(v)) for v in p], test(p, PHI_T, True, nb_)))
        # let go: open the finger, move the thumb inboard off the rib, then lift straight up out of the way
        leave = []
        a0 = np.array([XK + FEM * math.cos(math.radians(AD)), KZ + FEM * math.sin(math.radians(AD))])
        for phi, dr, dz, dth in ((30, 0, 0, 0), (55, 0, 0, 0), (75, -1.5, 0, 0), (75, -3.0, 0, 0), (75, -4.5, 0, 0), (75, -4.5, 0, 8), (75, -4.5, 0, 16), (75, -4.5, 0, 26), (75, -4.5, 0, 40), (75, -4.5, 0, 60)):
            tg = a0 + [dr, dz - TIB]
            # sole-line point kept under the ankle: solve with the plain two-link inverse
            r, z = tg[0] - XK, tg[1] - KZ
            d = math.hypot(r, z)
            al = math.atan2(z, r) + math.acos((FEM ** 2 + d ** 2 - TIB ** 2) / (2 * FEM * d))
            v = math.atan2(z - FEM * math.sin(al), r - FEM * math.cos(al))
            al = math.degrees(al)
            p = (THD - dth, al, al + 90.0 - (math.degrees(v) + 90.0))
            leave.append(([float(q) for q in p], [phi, dr, dth], test(p, phi, False, dict(nb_, **{k: v for k, v in bodyt.items() if "docked" in k}))))
        # joint error +-1 deg at the hip-fixed joints: where the tongue's leading edge ends up at the mouth
        errs = []
        for ea in (-1, 0, 1):
            for ep in (-1, 0, 1):
                D = np.linalg.inv(M_shin(AD, 90.0 + AD)) @ M_shin(AD + ea, 90.0 + AD + ep)
                for z in (HT0 + 0.6, HT1 - 0.6):
                    q = D @ np.array([TX, TON1, z, 1.0]) - np.array([TX, TON1, z, 1.0])
                    errs.append((abs(q[0]), abs(q[2]), abs(ea - ep)))
        straight = r4.insertion([M_dock_t @ np.eye(4) for M_dock_t in [Tr(XH, YH, 0) @ Rz(THD - mm * stp) @ M_shin(AD, 90 + AD) @ Tr(TX, 0, 0) @ np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0], [0, 0, 0, 1.0]]) for mm in range(15, -1, -1)]],
                                Tr(XH, YH, 0) @ Rz(THD) @ M_shin(AD, 90 + AD) @ Tr(TX, 0, 0) @ np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0], [0, 0, 0, 1.0]]))
        R["dock"] = dict(marg=min(marg), rows=rows, tic=tool_in_claw, appr=appr, leave=leave, ex=max(e[0] for e in errs), ez=max(e[1] for e in errs), et=max(e[2] for e in errs), straight=[float(max(r_[1] for r_ in straight)), float(max(max(r_[2], abs(r_[3])) for r_ in straight))])
        json.dump(R, open(cache, "w"), default=float)
    dk = R["dock"]
    ok = not (dk["tic"] or any(r_[1] for r_ in dk["rows"]) or any(r_[1] for r_ in dk["appr"]) or any(r_[2] for r_ in dk["leave"]))
    print(f"tool swap: {'yes' if ok else 'partly'}, by itself: hip turns the held tool into an arc slot (radius {RT:.0f} mm round the hip axis) at hip {THD:.0f}, thigh {AD:.0f}, shin plumb; claw opens to 75 deg, thumb backs off 4.5 mm inboard, hip swings forward again")
    print(f"    last 15 mm in 1 mm steps, solids: {[r_ for r_ in dk['rows'] if r_[1]] or 'no clash'}; approach {[r_ for r_ in dk['appr'] if r_[1]] or 'clear'}; leaving {[r_ for r_ in dk['leave'] if r_[2]] or 'clear'}; tool against jaws {dk['tic'] or 'none'}")
    print(f"    alignment: 0 mm / 0 deg against the arc slot with perfect joints (a straight slot would see {dk['straight'][0]:.1f} mm and {dk['straight'][1]:.0f} deg). With knee and ankle each 1 deg off (assumed): up to {dk['ex']:.1f} mm in and out, "
          f"{dk['ez']:.1f} mm up and down, {dk['et']:.0f} deg tilt; mouth takes {LEAD+FIT:.1f} mm, slot itself +-{FIT}: {'inside the lead-in' if max(dk['ex'], dk['ez']) < LEAD + FIT else 'OUTSIDE the lead-in'}, the rest is taken up by the TPU jaws (not computed)")
    print(f"    same body shift as the pick, other three feet down: balance margin at least {dk['marg']:.1f} mm, shifted legs included in the clash check; picking a tool up is the same path backwards. Time, a guess: about 6 s to put one away, 12 s to change (not simulated); a claw has only its own tool, so a change of tool is a change of claw")
    print("tools carried: 2, one holster on each side of the chassis: brush (left), hook (right); each claw reaches only the holster on its own side")
    print("tool mount: claw jaws (wedge handle, rib in the thumb's groove, held by the finger servo); standard dovetail rail on the nose (25 mm) and on each rear shin (19 mm), one M3 each; one tool per leg")
    print("    a held tool ends at or above the sole, so the thumb can still touch down with it (walking with a tool not simulated)")

    # ---- stances, fold, reach
    if "crouch" not in R:
        P2 = dict(PTS, shin=np.vstack([PTS[n] for n in ("cshin", "finger", "fpad", "cservo")]), rail_shin=PTS["cshin"], boot=PTS["shoe"])
        kr, ar = R["knee"][:2], R["ankle"][:2]
        ra = (max(ar[0], R["anklr"][0]), min(ar[1], R["anklr"][1]))
        R["crouch"] = sk.stance_search(s, bodyt, P2, info, kr, ra, "crouch")
        sk.RATED = 2 * RATED_CONT
        R["tall"] = sk.stance_search(s, bodyt, P2, info, kr, ra, "tall")
        sk.RATED = STALL
        nb0 = {k: v for k, v in body.items() if k != "basket"}
        P3 = {g: np.vstack([PTS[n] for n in GF[g]]) for g in ("coxa", "thigh", "shin")}
        cands, wd0 = [], info["mounts"][2][1]
        for al in np.arange(-40, kr[1] + 1, 6.0):
            for ps in np.arange(ra[0], ra[1] + 1, 6.0):
                Q = np.vstack([P3["coxa"], mv(sk.M_thigh(al), P3["thigh"]), mv(sk.M_shin(al, ps), P3["shin"])])
                if Q[:, 2].min() < info["mounts"][1][2]:
                    continue
                for th in np.arange(-24, 143, 6.0):
                    X = mv(Tr(XH, YH, 0) @ Rz(th), Q)
                    if X[:, 0].min() < 1 or X[:, 1].min() < 1:
                        continue
                    ln, wd, h = 2 * max(NX + 4, X[:, 0].max()), 2 * max(wd0, X[:, 1].max()), max(DZ1, X[:, 2].max()) - info["mounts"][1][2]
                    cands.append((ln * wd * (1 + h / 400), len(cands), dict(theta=float(th), alpha=float(al), psi=float(ps), length=float(ln), width=float(wd), h=float(h))))
        cands.sort()
        R["fold"] = [r_ for _, _, r_ in cands[:400:2] if not sk.pose_hits(s, nb0, r_["theta"], r_["alpha"], r_["psi"])][:1]
        json.dump(R, open(cache, "w"), default=float)
    cr, tl_, fo = R["crouch"], R["tall"], R["fold"] or [dict(length=0, width=0, h=0, theta=0, alpha=0, psi=0)]
    print(f"lowest crouch: {cr['h']:.1f} mm with the basket ({cr['h']-(DZ1+BT+BD)+(lt+FLOOR):.1f} to the knee servos), thigh {cr['alpha']:+.0f}, shin {cr['psi']:.1f}, knee {cr['tq']:.1f} kg.cm; 5 mm under the holsters; grid search 1 x 0.5 deg, winner checked with solids")
    print(f"tallest stand: belly {tl_['belly']+0:.1f} mm under the holsters' underside, {tl_['belly']+(ZF0-min(info[n][1][2] for n in BODY)):.1f} under the belly pan, knee {tl_['tq']:.2f} kg.cm (limit here the RATED {RATED_CONT}, tighter than half stall)")
    print(f"folded: {fo[-1]['length']:.0f} x {fo[-1]['width']:.0f} mm, {fo[-1]['h']:.0f} high, basket lifted off, resting on the holsters; grid 6 x 6 x 6 deg, winner checked with solids; hips {fo[-1]['theta']:.0f} thighs {fo[-1]['alpha']:.0f} shins {fo[-1]['psi']:.0f}")
    top_r = max(KZ + FEM * math.sin(math.radians(x)) + TIB * math.cos(math.radians(x + 90 - y)) * -1 for x in np.arange(R["knee"][0], R["knee"][1] + 1, 2) for y in np.arange(R["ankle"][0], R["ankle"][1] + 1, 2))
    print(f"reach: {XK+FEM+TIB:.0f} mm from the hip axis to the claw tip; highest touch {top_r-FLOOR:.0f} mm above the floor (geometry)")
    rs = math.hypot(TAILX, PW)
    print(f"lid space: {2*(XH-rs):.0f} x {2*YW:.0f} mm between the knee stacks' sweeps, {lt+FLOOR-DZ1:.1f} mm to the leg top; the basket stands {DZ1+BT+BD-(lt+FLOOR):.0f} mm above the leg top. Stock's lid is longer (see the free-space plan)")
    dx, dy = XH - rs - 0.5, YH - (IN + 1.0)
    print(f"size without the 100 x 60 boards (number only, estimate): hips could close up to {2*(XH-dx):.0f} x {2*(YH-dy):.0f} mm (knee stacks just missing each other, hip servos end to end): chassis {2*(XE-dx):.0f} x {2*(YH-dy+OFF):.0f} mm, "
          f"standing about {hi[0]-lo[0]-2*dx:.0f} x {hi[1]-lo[1]-2*dy:.0f} mm with the same legs; needs a new board of about 50 x 40 mm, and the basket would have to stand above the knee stacks")
    print("against stock, better: overall, stance, height without basket, mass, printed weight, folds smaller, carries a basket and two holstered tools; worse: weaker (knee near rated torque), small jaws, second servo family, lead space under the board 3 mm")
    if chk:
        raise SystemExit

    # ---------------------------------------------------------------- sheet
    os.makedirs(os.path.join(HERE, "step"), exist_ok=True)
    for n in list(counts) + ["shoe", "fpad", "boot"]:
        cq.exporters.export(s["tub"].union(cq.Workplane(obj=s["mounts"].val())) if n == "tub" else s[n], os.path.join(HERE, "step", f"{SLUG}_{n}.step"))
    from PIL import Image, ImageDraw
    def at(t, d, dist):
        d = np.asarray(d, float)
        return tuple(np.asarray(t, float) + dist * d / np.linalg.norm(d))
    def paste(name, size, parts):
        im = Image.new("RGB", size, "#f6f4f0")
        for p, (x, y, w, h) in parts:
            im.paste(Image.open(p).convert("RGB").resize((w, h)), (x, y))
        q = os.path.join(TMP, name)
        im.save(q)
        return q
    F = lambda *a, **k: lc.shot(*a, colours=COL, floor=0.0, spp=spp, **k)
    H = [("hook", np.eye(4))]
    loose = [("brick_r", Tr(150, 20, 0) @ Rz(30)), ("brick_y", Tr(135, -45, 0) @ Rz(-50)), ("small_b", Tr(165, -14, 0) @ Rz(10))]
    # 1 hero: hook in the right claw, brush in its holster
    t = (6, 0, 40)
    r1 = F("r4m_1.png", files, robot(phi=dict(FR=PHI_T), held=dict(FR=H), skip=("FR",)) + loose, cam=at(t, (0.80, 0.52, 0.52), 760), target=t, fov=24)
    # 2 pick: floor, over the basket
    ghost_feet = []
    A = robot(SHIFT, poses=dict(FL=PICK[0]), phi=dict(FL=phb), held=dict(FL=[("brick_r", Mb)]))
    B = robot(SHIFT, poses=dict(FL=PICK[4]), phi=dict(FL=phb), held=dict(FL=[("brick_r", Mb)]))
    m = sk.leg_mats(*DROP)["shin"]
    C = robot(SHIFT, poses=dict(FL=DROP), phi=dict(FL=pk["open"])) + [("brick_r", Tr(SHIFT[0], SHIFT[1], -FLOOR) @ Tr(0, 0, -8) @ m @ Mb)]
    t = (8, 14, 76)
    k = dict(cam=at(t, (0.16, 1.0, 0.36), 610), target=t)
    pa = F("r4m_2a.png", files, A, size=(440, 390), fov=22, **k)
    pb = F("r4m_2b.png", files, B, size=(440, 390), fov=22, **k)
    t = (14, 10, 62)
    pc = F("r4m_2c.png", files, C, size=(596, 780), fov=26, cam=at(t, (0.62, -0.86, 0.72), 500), target=t)
    r2 = paste("r4m_2.png", (1040, 780), [(pa, (0, 0, 440, 388)), (pb, (0, 392, 440, 388)), (pc, (444, 0, 596, 780))])
    # 3 swap: turning in, let go
    stp = math.degrees(1.0 / RT)
    HB = [("brush", np.eye(4)), ("bristles", np.eye(4))]
    A = robot(SHIFT, poses=dict(FL=(THD - 24 * stp, AD, 90 + AD)), phi=dict(FL=PHI_T), held=dict(FL=HB), skip=("FL",))
    lv = dk["leave"][-4]
    B = robot(SHIFT, poses=dict(FL=tuple(lv[0])), phi=dict(FL=lv[1][0]))
    t = (22, 45, 44)
    k = dict(cam=at(t, (-0.42, 1.0, 0.42), 350), target=t)
    pa = F("r4m_3a.png", files, A, size=(518, 780), fov=21, **k)
    pb = F("r4m_3b.png", files, B, size=(518, 780), fov=21, **k)
    r3 = paste("r4m_3.png", (1040, 780), [(pa, (0, 0, 518, 780)), (pb, (522, 0, 518, 780))])
    # 4 apart, and next to the stock robot
    P = Tr(0, 0, -FLOOR)
    m = sk.leg_mats(*DRAWN)
    S = np.diag([1.0, -1.0, 1.0, 1.0])
    out = lambda g, dx, dz: P @ S @ m["coxa"] @ Tr(dx, 0, dz) @ M0[g]
    ap = [("tub", P), ("mounts", P), ("board", P @ Tr(0, 0, 32)), ("pillars", P @ Tr(0, 0, 32)), ("board2", P @ Tr(0, 0, 40)), ("deck", P @ Tr(0, 0, 64)), ("basket", P @ Tr(0, 0, 84))]
    ap += [(n, P @ np.diag([sx, sy, 1.0, 1.0]) @ m["fixed"]) for sx, sy in SIDES.values() for n in GF["fixed"]]
    ap += [("coxa", out("coxa", 34, 0)), ("knee", out("coxa", 34, 24)), ("d_knee", out("coxa", 34, 24)), ("link", out("thigh", 68, 18)), ("foot", out("thigh", 68, 42)), ("d_foot", out("thigh", 68, 42)),
           ("cshin", out("shin", 92, 6)), ("shoe", out("shin", 92, -6 + 6)), ("cservo", out("shin", 92, 6) @ Tr(0, 0, 50)), ("d_claw", out("shin", 92, 6) @ Tr(0, 0, 50)), ("finger", out("shin", 122, 6)), ("fpad", out("shin", 122, 6))]
    Q = Tr(20, 118, 68.2)
    ap += [("brush", Q), ("bristles", Q), ("hook", Tr(-32, 118, 68.2))]
    t = (34, -22, 84)
    pa = F("r4m_4a.png", files, ap, size=(1040, 470), fov=32, cam=at(t, (0.72, 0.60, 0.46), 860), target=t)
    f2 = dict(files, **{f"st_{n}": q for n, q in SF.items()})
    C2 = dict(COL, **{f"st_{n}": COL["stock"] for n in SF})
    two = robot(S0=Tr(-128, 0, -FLOOR)) + [(f"st_{n}", Tr(158, 0, 0) @ M) for n, M in SITEMS]
    t = (18, 0, 44)
    pb = lc.shot("r4m_4b.png", f2, two, colours=C2, floor=0.0, spp=spp, size=(1040, 306), fov=30, cam=at(t, (0.0, -1.0, 0.24), 1180), target=t)
    r4p = paste("r4m_4.png", (1040, 780), [(pa, (0, 0, 1040, 470)), (pb, (0, 474, 1040, 306))])
    mg = min(r_["full"]["margin"] for r_ in pk["res"])
    lc.sheet(os.path.join(HERE, f"{SLUG}.png"), "Mini Nanobot: the same boards on 20 g servos, picking up bricks and changing its own tools",
             [f"{hi[0]-lo[0]:.0f} x {hi[1]-lo[1]:.0f} x {hi[2]:.0f} mm with the basket (stock 279 x 229 x 102 without one). {empty_g:.0f} g against 1100. Basket {bn['ml']} ml, about {bn['bricks']} loose 2x4 bricks. 14 Feetech STS3032 bus servos.",
              f"Knee in a trot with a full basket: {tq(full_g):.2f} kg.cm of {RATED_CONT} rated, {STALL} stall. Smallest balance margin while picking: {mg:.0f} mm.",
              "Parts of the servo size, every screw hole and the lead paths are assumed; leads and a battery are not drawn. For bricks and similar small, light things only."],
             [(r1, "Carrying: bricks in the basket, hook in the right claw, brush in its holster\nThe claws' thumbs are the front feet; a held tool ends above the sole."),
              (r2, f"Pick: grip on the floor (top left), up and over (below left), drop into the basket (right)\nBody shifted {math.hypot(*SHIFT):.0f} mm away from the lifted leg. The finger is underneath at the top, so the brick falls free."),
              (r3, "Swap: the hip turns the brush into its yellow holster (left); the claw opens and leaves (right)\nThe slot is an arc round the hip axis, so one servo does the docking."),
              (r4p, "Pulled apart: chassis, boards, lid, basket, one claw leg, both tools\nBelow: next to the stock robot (pale), same scale.")],
             [("tub", COL["tub"]), ("lid", COL["deck"]), ("basket", COL["basket"]), ("hip bracket", COL["coxa"]), ("thigh", COL["link"]), ("shins", COL["shin"]), ("finger", COL["finger"]),
              ("rubber", COL["shoe"]), ("holsters, nose rail", COL["mounts"]), ("tools", COL["brush"]), ("leg servos", DARK), ("claw servo (same type)", COL["cservo"]), ("boards", COL["board"]), ("stock robot", COL["stock"])], cols=2)
    print("sheet written")
