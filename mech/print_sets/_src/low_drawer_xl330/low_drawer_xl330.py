"""Print set "low_drawer_xl330" (2026-12-23): the round-4 "low drawer" (a dustpan on legs) redrawn round the Dynamixel XL330 / XC330 case.

Idea kept from ../../variants_2026-12-22/r4_low_drawer: every servo lies flat, the robot sits on its belly with the drawer's lip on the floor,
the front left leg wipes bricks in with a blade that is also the drawer's door, and the leg takes that blade by itself (down onto a dovetail).

SERVO GEOMETRY. Read from the ROBOTIS drawing "X330" (28-May-20, XL,XC-330.pdf, linked from emanual.robotis.com/docs/en/dxl/x/xl330-m077/#drawings)
and measured in the ROBOTIS STEP model XL,XC-330.stp from the same page:
  case 20 x 34 x 23 mm; shaft centred in the 20, 9.5 from the nearer short end; horn dia 16, 3 proud of the front face (26 over horn);
  optional idler (X330 IDLER) dia 16, 3 proud of the back face, same axis (29 over both); horn and idler: 4 x dia 1.6 holes, 3.0 deep max,
  P.C.D. 12, M2 tapping screws (e-manual: M2 x 6 through a 3 mm frame is right, M2 x 8 hits the case);
  case: four through holes on a 16 x 30 pattern (2 mm from each short end), dia 2.0 for 3.5 from the front face and for 4.5 from the back face,
  dia 1.6 between: M2 tapping screws from either face;
  two JST EH 3-pin headers (B3B-EH-A) on the BACK face, one at each long edge, 4 to 14 mm from the shaft axis towards the long end, their
  mating faces 3.1 mm below the back face (STEP); plugs go in along the shaft axis. Idler fixed with an M2.6 x 6 tapping screw (e-manual).
ASSUMED (not in the drawing): a plugged lead needs no more than 3.0 mm above the back face (LEADH); thread engagement of the case screws;
  that the idler set is bought for all twelve servos; mass 18 g (XL330) and 23 g (strong knee servo); stall 2.2 and 5.0 kg.cm.

Frames: chassis X forward, Y left, z = 0 = THE FLOOR WHEN THE ROBOT SITS ON ITS BELLY (underside of pan and drawer). Leg frame: hip axis = z,
x outward. theta hip (0 = straight ahead, 90 = straight out, negative = across the front), alpha thigh above level, beta shin leaning out
from vertical. Parts are modelled at alpha = beta = 0.
Run: SHELL_TMP=<dir> uv run -q --with cadquery --with mitsuba --with numpy --with scipy --with pillow python low_drawer_xl330.py check | export | <spp>"""
import sys, os, math
import numpy as np
import cadquery as cq
from scipy.spatial import ConvexHull
from OCP.gp import gp_Trsf
HERE = os.path.dirname(os.path.abspath(__file__))
MECH = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
OUT = os.path.join(MECH, "print_sets", "low_drawer_xl330")
sys.path.insert(0, os.path.join(MECH, "chassis_concept")); sys.path.insert(0, os.path.join(MECH, "variants_2026-12-22"))
import chassis_concept as cc         # helpers and picture tools only; importing builds nothing
import r4_common as r4               # bricks, basket numbers, insertion measure
from chassis_concept import box, rbox, zc, yc, xc
lc = cc.lc
TMP = lc.TMP
sys.path.insert(0, HERE)
import types
import elec                          # Pi Zero 2 W, AI Camera, ribbons, view tests (ELECTRONICS CHANGE 2026-12-24)
import tools6 as t6                  # the six tools of 2026-12-24 (same file in the three low_drawer sets)

# ---- servo: Dynamixel XL330 / XC330 (drawing + STEP, see above) ----
SA, SB, SD = 20.0, 34.0, 23.0        # case: across, along, depth (along the shaft)
SOFF = 9.5                           # shaft from the nearer short end
HR, HT, PCD = 8.0, 3.0, 12.0         # horn / idler radius, height above the case face, hole circle
MH = (8.0, 7.5, -22.5)               # case holes: +-8 across; 7.5 beyond the shaft and 22.5 behind it
CON = (6.1, 9.9, -14.0, -4.0, 3.1)   # header: across from..to, along from..to, depth of its face below the back face
LEADH = 3.0                          # ASSUMED: plug and lead stay within this of the back face
STALL_HIP, STALL_KNEE = 2.2, 5.0     # kg.cm: XL330-M077 (0.215 N.m at 5 V, e-manual); knee "about 5-9", the low end taken
G_SERVO, G_KNEE = 18.0, 23.0
G_MAIN, G_PI, G_CAM, G_RIB, G_LEAD = 30.0, 10.0, 6.0, 2.0, 1.0      # g, ASSUMED as in the other XL330 sets: main board with parts, Pi Zero 2 W, AI Camera, ribbon, Pi lead
G_BOARDS = G_MAIN + 2 * (G_PI + G_CAM + G_RIB + G_LEAD)
NYLON, TPU = 1.01, 1.20
c = 0.3                              # printed part to servo case
# ---- hip stack (horn DOWN, connectors UP) ----
ARM = 3.3                            # bracket arms and disc plates: 1.6 under a sunk M2 head + 1.7 head recess
ZB0 = 0.8                            # underside of the hip bracket above the belly plane
ZB1 = ZB0 + ARM                      # = outer face of the hip horn
ZH0 = ZB1 + HT; ZH1 = ZH0 + SD       # hip servo case: front (lower) face, back (upper) face
ZT0 = ZH1 + HT; ZT1 = ZT0 + ARM      # top arm on the idler
# ---- leg ----
XW0 = 14.4; XW1 = XW0 + 2.0          # bracket back wall (hip case corner sweeps 13.8)
COXA = XW1 + c + (SB - SOFF)         # hip axis -> knee axis
KZ = 18.6                            # knee axis height
HYS = SD / 2                         # lying servo: half depth, centred on the leg's middle plane
YS, VS = HYS + c + 2.4, SA / 2 + c + 2.0             # sleeve / cradle outer half width and half height
XS1 = COXA - 14.5                    # sleeve ends here: the headers (4..14 from the axis) stay open
FEM = 42.0                           # knee axis -> ankle axis
PY0, PY1 = HYS + HT, HYS + HT + ARM  # plates on the discs
UC0, UC1 = FEM - (SB - SOFF) - c - 2.0, FEM - 14.5   # thigh cradle
TIB = 50.0                           # ankle axis -> floor, shin vertical
BR0, BR1 = 14.3, 17.3                # shin bridge below the ankle axis
DR = 9.8                             # disc bosses: 1.6 round a sunk head
SX = 8.1                             # shin half width along the leg (flats on the disc bosses: prints lying on its back)
XA0, ZA0 = COXA + FEM, KZ
FZ = ZA0 - TIB
# ---- chassis ----
XH, YH = 79.0, 63.8                  # hip axes
WALL = 2.0
BYI = 51.5; BYO = BYI + WALL         # board / drawer bay: inner and outer half width
XR, XC0, XC1, XF = -65.0, -1.0, 1.0, 65.0            # rear face, cross wall, mouth
FLT = 2.0                            # floor under the boards
ZBD1 = 6.0; ZBD2 = ZBD1 + 1.6 + 22.0 # undersides of the two boards
TOPCLR = 5.0                         # ASSUMED: room above the second board
ZL0 = ZBD2 + 1.6 + TOPCLR; ZL1 = ZL0 + 2.0           # lid
XBD = (XR + WALL + XC0) / 2
POSTS = [(XBD + sx * 26.0, sy * 46.0) for sx in (1, -1) for sy in (1, -1)]
PX0 = XH - (SB - SOFF) - c           # pod: tail end of the hip pocket
PXE = XH - 12.5                      # pod: shelf and walls stop here, the bracket turns beyond
PYO = YH + SA / 2 + c                # pod: inside of the outer wall
BOSSX, BOSSY, ZBOSS = (PX0 - 2 - 9.2, PX0 - 2), (PYO + 2 - 10.0, PYO + 2), 33.2
M3X, M3Y = (BOSSX[0] + BOSSX[1]) / 2, PYO + 2 - 4.6      # 1.6 mm of lid outside the 6 mm head recess (was 4.0 -> 1.0)
GUT = PX0 - 2 - 9.2                  # lead gutter runs between the pods, |x| < GUT
# ---- drawer ----
DFL, DWALL = 1.6, 1.6
LIPS = 2.0                           # TPU door lip thickness (was 1.2): TPU rule and the 2 x 2 x 10 minimum
LIP_T = 1.0                          # front edge of the dustpan lip (was 0.6); under the 1.6 rule on purpose, see PARTS.md
DX0 = XC1 + 0.5; DXI = DX0 + DWALL
DWLO, DWHI = BYI - 2.5, BYI - 0.4    # outer half width below / above the ledge
DYI = DWLO - DWALL
ZLEDGE, RIM, HDZ = 24.0, ZL0 - 1.0, 28.0
ZDF = DFL
# ---- sweeper (drawn parked = door closed) ----
TH_P, AL_P, BE_W = -75.0, -6.0, 90.0
BX0, BX1 = XF - 2.4, XF - 0.4
BY0, BY1 = -(DYI - 1.9), DYI - 1.9      # the far corner swings 1.2 mm outwards on its way in
BZB, BZT = ZDF + 0.3, HDZ - 0.3
UA = COXA + FEM * math.cos(math.radians(AL_P)); ZA = KZ + FEM * math.sin(math.radians(AL_P))
SK0 = -PY1; SK1 = SK0 - 7.5
TNG, TAP, GAP, YLEAD = 13.0, 0.14, 0.25, 1.5
FLANK = GAP - 2.5 * GAP / (4.1 + GAP)
ZT_TOP = ZA + 3.0
LIFT, DOWN = 15.0, 1.45
SOCK_UP = 5.1                        # socket top above the tongue's top: leaves 1.65 over the sunk heads of the upper two disc screws (wall probe, was 5.0 -> 1.56)
SIDE = {"front left": (1, 1), "front right": (1, -1), "rear left": (-1, 1), "rear right": (-1, -1)}

# ---------------------------------------------------------------- small tools
def Tr(x, y, z):
    M = np.eye(4); M[:3, 3] = (x, y, z); return M
def Rz(deg):
    a = math.radians(deg); M = np.eye(4); M[0, 0] = M[1, 1] = math.cos(a); M[0, 1] = -math.sin(a); M[1, 0] = math.sin(a); return M
def raise_about(x0, z0, deg):        # turn in the x-z plane about (x0, z0); + lifts the outer end
    a = math.radians(deg); M = np.eye(4); M[0, 0] = M[2, 2] = math.cos(a); M[0, 2] = -math.sin(a); M[2, 0] = math.sin(a)
    return Tr(x0, 0, z0) @ M @ Tr(-x0, 0, -z0)
def mv(M, P): return (np.asarray(M) @ np.c_[P, np.ones(len(P))].T).T[:, :3]
def tf(sol, M):
    t = gp_Trsf(); t.SetValues(*[float(v) for v in np.asarray(M)[:3].ravel()])
    return cq.Workplane("XY").newObject([sol.val().moved(cq.Location(t))])
def bb(p):
    b = p.val().BoundingBox(); return np.array([b.xmin, b.ymin, b.zmin]), np.array([b.xmax, b.ymax, b.zmax])
def vol(a, b):
    try: return a.intersect(b).val().Volume()
    except Exception: return 0.0
def boxed(parts): return [(n, p) + bb(p) for n, p in parts]
def hits(moving, static, tol=0.2):
    out = []
    for na, a in moving:
        lo, hi = bb(a)
        for nb, b, blo, bhi in static:
            if np.all(lo < bhi) and np.all(blo < hi) and vol(a, b) > tol: out.append(f"{na}/{nb}")
    return out
def prism(plane, pts, x0, length):   # "YZ": points (y, z), grows along +x from x0; "XZ": points (x, z), grows along +y from x0
    if plane == "YZ": return cq.Workplane("YZ").polyline(pts).close().extrude(length).translate((x0, 0, 0))
    return cq.Workplane("XZ").polyline(pts).close().extrude(-length).translate((0, x0, 0))
def four(f):                         # a front-left feature at all four corners
    p = f
    for m in ("XZ", "YZ"): p = p.union(p.mirror(m))
    return p
def two(f): return f.union(f.mirror("XZ"))

# ---------------------------------------------------------------- the servo, as drawn by ROBOTIS
def servo_raw():                     # servo frame: x across, y along (shaft at 0, long end at -y), z = shaft, horn at +z
    s = box(-SA / 2, SA / 2, -(SB - SOFF), SOFF, -19.5, 3.5)
    for sx in (1.0, -1.0):
        s = s.cut(box(*sorted((sx * CON[0], sx * (SA / 2 + 0.1))), CON[2], CON[3], -19.6, -19.5 + CON[4]))
    return s
def horns_raw(): return zc(0, 0, HR, 3.5, 3.5 + HT).union(zc(0, 0, HR, -19.5 - HT, -19.5))
def plugs_raw():                     # keep-out for the two plugs and their leads (the corner under the idler is left out, as in the drawing)
    p = None
    for sx in (1.0, -1.0):
        k = box(*sorted((sx * (CON[0] + 0.2), sx * (CON[1] - 0.2))), CON[2] + 0.2, -5.8, -19.5 - LEADH + 0.1, -19.5 + CON[4]); p = k if p is None else p.union(k)
    return p
M_HIPS = np.array([[0, 1, 0, 0], [1, 0, 0, 0], [0, 0, -1, ZH0 + 3.5], [0, 0, 0, 1.0]])        # pod frame: horn down, long end towards -x
def M_FLAT(xa, za): return np.array([[0, 1, 0, xa], [0, 0, 1, 8.0], [1, 0, 0, za], [0, 0, 0, 1.0]])   # on its side, horn at +y, long end towards -x

def disc_holes(p, axis, a0, a1, at=(0.0, 0.0), head="hi", turn=0.0):
    """Four M2 clearance holes on the 12 mm circle through a plate lying between a0 and a1 on `axis` ('z' or 'y'), heads sunk 1.7 into the
    face named by `head`, and a 4 mm hole over the horn's own screw."""
    cyl = (lambda u, v, r, b0, b1: zc(at[0] + u, at[1] + v, r, b0, b1)) if axis == "z" else (lambda u, v, r, b0, b1: yc(at[0] + u, at[1] + v, r, b0, b1))
    p = p.cut(cyl(0, 0, 2.0, a0 - 1, a1 + 1))
    for k in range(4):
        a = math.radians(turn + 90 * k); u, v = PCD / 2 * math.cos(a), PCD / 2 * math.sin(a)
        p = p.cut(cyl(u, v, 1.15, a0 - 1, a1 + 1)).cut(cyl(u, v, 2.2, a1 - 1.7, a1 + 0.01) if head == "hi" else cyl(u, v, 2.2, a0 - 0.01, a0 + 1.7))
    return p
def clip_x(x0, z0):                  # lead clip: a low arch on a roof at z0, leads run along x under it
    return box(x0, x0 + 3.0, -4.1, 4.1, z0 - 0.1, z0 + 4.0).cut(box(x0 - 1, x0 + 4, -2.5, 2.5, z0, z0 + 2.4))

# ---------------------------------------------------------------- printed leg parts (leg frame)
def coxa():
    lo = zc(0, 0, DR, ZB0, ZB1).union(box(0, XW1, -DR, DR, ZB0, ZB1))
    hi = zc(0, 0, DR, ZT0, ZT1).union(box(0, XW1, -DR, DR, ZT0, ZT1))
    wall = box(XW0, XW1, -YS, YS, ZB0, ZT1)
    sleeve = rbox(XW0, XS1, -YS, YS, KZ - VS, KZ + VS, 2.0, "|X").cut(box(XW1, XS1 + 1, -HYS - c, HYS + c, KZ - SA / 2 - c, KZ + SA / 2 + c))
    p = lo.union(hi).union(wall).union(sleeve).union(clip_x(XW1 + 2.5, KZ + VS))
    p = disc_holes(p, "z", ZB0, ZB1, head="lo"); p = disc_holes(p, "z", ZT0, ZT1, head="hi")
    for z in (KZ - MH[0], KZ + MH[0]):                                    # M2 tapping screws into the knee servo's two tail holes, both faces
        p = p.cut(yc(COXA + MH[2], z, 1.15, -YS - 1, YS + 1))
    for sy in (1.0, -1.0):                                                # back corners cut at 45 deg: more hip swing
        tri = [(XW0 - 1, sy * (XW0 - 1 - 2.3)), (XW0 - 1, sy * (YS + 1)), (YS + 1 + 2.3, sy * (YS + 1))]
        p = p.cut(cq.Workplane("XY").polyline(tri).close().extrude(ZT1 - ZB0 + 2).translate((0, 0, ZB0 - 1)))
    return p

def thigh():
    """Frame of this function: u from the knee axis along the thigh, v up; moved to the leg at the end."""
    k = rbox(UC0, UC1, -PY1, PY1, -VS, VS, 2.5, "|X").cut(box(UC0 + 2.0, UC1 + 1, -PY0, PY0, -SA / 2 - c, SA / 2 + c))
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * PY0, sy * PY1))
        k = k.union(yc(0, 0, DR, y0, y1)).union(box(0, UC0 + 2, y0, y1, -DR, DR))                 # plate on a knee disc
        k = k.union(box(UC0 + 1.8, UC0 + 8.2, *sorted((sy * (HYS + c), sy * (PY0 + 0.1))), -SA / 2 - c - 0.1, SA / 2 + c + 0.1))   # pad: locates the case, takes the screws
    k = k.union(clip_x(UC0 + 3.8, VS))
    for sy, hd in ((1.0, "hi"), (-1.0, "lo")):
        y0, y1 = sorted((sy * PY0, sy * PY1))
        k = disc_holes(k, "y", y0, y1, head=hd)
        for v in (-MH[0], MH[0]):                                         # M2 tapping screws into the ankle servo's tail holes; head sunk 3.5
            u = FEM + MH[2]
            k = k.cut(yc(u, v, 1.15, *sorted((sy * (HYS - 1), sy * (PY1 + 1))))).cut(yc(u, v, 2.2, *sorted((sy * (PY1 - 3.5), sy * (PY1 + 0.01)))))
    return k.translate((COXA, 0, KZ))

def shin():
    """Modelled vertical, outer face towards +x. Frame of this function: ankle axis at the origin."""
    s = box(-SX, SX, -PY1, PY1, -BR1, -BR0)
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * PY0, sy * PY1))
        s = s.union(yc(0, 0, DR, y0, y1).intersect(box(-SX, SX, y0, y1, -10, 10))).union(box(-SX, SX, y0, y1, -BR1, 0))
    taper = cq.Workplane("XY").workplane(offset=-BR1 - 6.0).rect(2 * SX, 14.0).workplane(offset=6.0).rect(2 * SX, 2 * PY1).loft()
    s = s.union(taper).union(box(-SX, SX, -7, 7, -(TIB - 9.0), -BR1 - 5.9)).union(zc(0, 0, 4.5, -(TIB - 3.0), -(TIB - 9.1)))
    zr0, zr1 = -(TIB - 10.5), -BR1 - 7.5
    s = s.union(cc.dovetail_x(SX - 0.05, 0, zr0, zr1))                    # standard tool rail (9 / 14 / 4), integral
    zl = (zr0 + zr1) / 2
    s = s.cut(xc(0, zl, 1.7, 1.0, SX + 5)).cut(box(2.4, 5.2, -7.1, 2.9, zl - 2.9, zl + 2.9))     # tool lock: M3, nut slides in from the side
    for sy, hd in ((1.0, "hi"), (-1.0, "lo")):
        s = disc_holes(s, "y", *sorted((sy * PY0, sy * PY1)), head=hd, turn=45.0)
    return s.translate((XA0, 0, ZA0))

def boot():                          # TPU tip, pushed (glued) on the shin's stub
    b = zc(0, 0, 6.5, -TIB, -(TIB - 9.5)).faces("<Z").edges().fillet(3.0).cut(zc(0, 0, 4.5, -(TIB - 3.0), -(TIB - 12.0)))
    return b.translate((XA0, 0, ZA0))

def tongue(g=0.0, extra=0.0):
    """Dovetail pointing up, leg frame, seated: narrow at the socket's mouth face, wide inside; both flanks taper towards the top."""
    def sec(k):
        t = TAP * (k - TNG)
        return [(UA - 4.5 - t - g, SK1 - 0.5), (UA - 7.0 - t - g, SK1 + 3.6 + g), (UA + 7.0 + t + g, SK1 + 3.6 + g), (UA + 4.5 + t + g, SK1 - 0.5)]
    p = cq.Workplane("XY", origin=(0, 0, ZT_TOP - TNG - extra)).polyline(sec(TNG + extra)).close().workplane(offset=TNG + extra + g).polyline(sec(-g)).close().loft(ruled=True)
    if g: return p
    yi, zb = SK1 + 3.6, ZT_TOP - TNG
    return p.cut(cq.Workplane("YZ").polyline([(yi, zb), (yi + 3, zb), (yi + 3, ZT_TOP + 1), (yi - YLEAD, ZT_TOP + 1), (yi - YLEAD, ZT_TOP)]).close().extrude(60).translate((UA - 30, 0, 0)))

def socket():                        # leg frame, parked pose; held by the four idler-disc screws of the front left ankle (M2 x 8 instead of M2 x 4)
    s = rbox(UA - 11.5, UA + 11.5, SK1, SK0, ZT_TOP - TNG, ZT_TOP + SOCK_UP, 2.0, "|Y").cut(tongue(GAP, 2.0))
    s = s.cut(yc(UA, ZA, 2.0, SK0 - 1.0, SK0 + 1))
    for k in range(4):
        a = math.radians(45 + 90 * k); x, z = UA + PCD / 2 * math.cos(a), ZA + PCD / 2 * math.sin(a)
        s = s.cut(yc(x, z, 1.15, SK1 - 1, SK0 + 1)).cut(yc(x, z, 2.2, SK1 - 1, SK0 - 2.0))
    return s

# ---------------------------------------------------------------- chassis
def pan():
    p = box(XR, XC1, -BYO, BYO, 0, ZL0).edges("|Z and <X").fillet(4.0).cut(box(XR + WALL, XC0, -BYI, BYI, FLT, ZL0 + 1))
    side = box(XC1 - 0.1, XF, BYI, BYO, 0, ZL0)
    side = side.union(prism("YZ", [(BYI + 0.1, ZLEDGE - 4.5), (BYI - 2.2, ZLEDGE - 2.2), (BYI - 2.2, ZLEDGE), (BYI + 0.1, ZLEDGE)], XC1, XF - 1 - XC1))   # ledge the drawer hangs on
    side = side.union(box(50.0, 53.0, BYI - 2.2, BYI + 0.1, ZLEDGE - 0.1, ZLEDGE + 0.6))             # detent bump: the drawer drops over it
    side = side.union(prism("YZ", [(BYO - 0.1, 21.5), (60.0, 28.0), (60.0, ZL0), (58.4, ZL0), (58.4, 29.6), (BYO - 0.1, 29.6)], -GUT - 0.1, 2 * GUT + 0.2))   # lead gutter
    side = side.cut(box(-30.0, -18.0, BYI - 1, BYO + 1, 30.5, ZL0 + 1))                              # leads: gutter -> board bay, above the second board
    p = p.union(two(side))
    pod = box(PX0, PXE, BYO - 0.1, PYO, 0, ZH0)                                                      # shelf: the hip servo's front face lies on it
    pod = pod.union(box(PX0 - 2, PX0, BYO - 0.1, PYO + 2, 0, ZH1)).union(box(PX0 - 2, PXE, PYO, PYO + 2, 0, ZH1))
    pod = pod.union(box(BOSSX[0], BOSSX[1] + 0.1, BOSSY[0], BOSSY[1], 0, ZBOSS))                     # lid screw boss
    for sy in (1.0, -1.0):                                                                           # M2 tapping screws from below into the two tail holes
        pod = pod.cut(zc(XH + MH[2], YH + sy * MH[0], 1.15, -1, ZH0 + 1)).cut(zc(XH + MH[2], YH + sy * MH[0], 2.2, -0.01, ZH0 - 2.5))
    pod = pod.cut(zc(M3X, M3Y, 1.7, 25.6, ZBOSS + 1)).cut(box(M3X - 2.9, M3X + 2.9, M3Y - 3.2, BOSSY[1] + 0.1, 27.6, 30.4))   # M3 + captive nut, slot open outwards
    p = p.union(four(pod))
    p = p.cut(four(box(XH + MH[2] - 4.1, XH + MH[2] + 4.1, BYI - 0.1, BYO, ZH1 - 0.3, ZL0 + 1)))      # ends at the wall's own outer face: BYO + 0.1 left a 0.2 mm sliver on the pod wall                # notch for the lid's inner post
    for x, y in POSTS:                                                                               # board posts: M2.5 from below into the 22 mm standoff
        p = p.union(zc(x, y, 3.5, FLT - 0.1, ZBD1)).cut(zc(x, y, 1.45, -1, ZBD1 + 1)).cut(zc(x, y, 2.7, -0.01, FLT))
    p = p.union(cc.dovetail_x(XR + 0.05, 0, 4.0, 32.0, sgn=-1.0)).cut(xc(0, 18.0, 1.7, XR - 5, XR - 1.0))   # tail tool rail; dimple for the tool's lock screw
    return p.cut(box(XR - 1, XR + WALL + 1, 14.0, 30.0, 9.0, 20.0))                                  # PLACEHOLDER cable window (tether)

# ---------------------------------------------------------------- electronics (2026-12-24): one main board, two Pi Zero 2 W, two AI Cameras
# The second board is gone. The two Pis hang under the lid above the main board, one over the other and turned half a turn to each other
# (the hole pattern is symmetric), on four posts of the lid: M2.5 x 16 from below through Pi, printed spacer, Pi and post into a nut dropped
# into the lid's top. Both cameras stand on the lid too, so lid + Pis + cameras + ribbons come off as one piece and no ribbon crosses a joint.
PI_XC, PI_YC = XBD, -4.0             # centre of the Pi stack
PI_POST, PI_SPC = 5.0, 7.0           # lid post under the lid; spacer between the Pis (4.0 of parts on the lower Pi + 3.0)
PI1_Z = ZL0 - PI_POST                # top face of the upper Pi (tooling), camera connector towards -y (the right)
PI2_Z = PI1_Z - elec.PI_T - PI_SPC   # top face of the lower Pi (navigation), camera connector towards +y (the left)
M_PI_UP = np.array([[0, 1, 0, PI_XC - 15.0], [-1, 0, 0, PI_YC + 32.5], [0, 0, 1, PI1_Z], [0, 0, 0, 1.0]])
M_PI_LO = np.array([[0, -1, 0, PI_XC + 15.0], [1, 0, 0, PI_YC - 32.5], [0, 0, 1, PI2_Z], [0, 0, 0, 1.0]])
PI_POSTS = [(PI_XC + sx * 11.5, PI_YC + sy * 29.0) for sx in (1, -1) for sy in (1, -1)]
POST_R, POST_H, POST_F = 3.1, 1.35, 2.95   # post radius, its M2.5 hole (2.7 mm), and a flat towards the Pi's middle that clears the camera connector: 1.6 of wall there
def post(x, y, z0, z1):
    sx = 1.0 if x > PI_XC else -1.0
    return zc(x, y, POST_R, z0, z1).cut(box(*sorted((x - sx * POST_F, x - sx * 4.0)), y - 4.0, y + 4.0, z0 - 1, z1 + 1))
# navigation camera: behind the drawer, level, looking forward over it; its board hangs through the lid into the bay (cable edge down)
NAV_O = (-9.65, 36.0, 42.7)          # as high as the tooling camera's top allows: less of the view is the robot's own deck         # board front face on the lens axis
M_NAV = elec.M_cam(NAV_O, 0.0)
# tooling camera: on the lid's front strip, looking 45 deg below level over the nose edge
TOOL_PITCH = 45.0                   # steeper is lower (60 deg: 1.3 mm) but then the chassis gripper's jaws are outside the view
TOOL_O = (62.4, -22.0, 46.2)         # 22 mm right of the centre line: it looks past the chassis gripper's servo at the brick in its jaws
M_TOOL = elec.M_cam(TOOL_O, TOOL_PITCH)
OPEN_X1, OPEN_Y1 = 38.0, -36.5       # the lid's opening over the drawer now ends here: front strip for the tooling camera and its ribbon, right land for the ribbon
LANE_Y, LANE_X = -43.25, 45.5        # tooling ribbon: along the front strip at this x, then back along the right land at this y
RIB_Z = ZL1 + 0.4                    # centre of a ribbon lying on the lid
CAM_Z1 = 3.6                         # bars end this far above the lens axis (the two holes at the lens's height hold the camera)

def cam_bar_cuts(k, M):
    """M2 clearance and a nut slot (open to the outer side) at the camera's two holes at the height of the lens; reliefs so that the bar bears on the board round the holes only."""
    for sy in (1, -1):
        y, z = sy * 10.5, -0.1
        ya, yb = sorted((sy * 8.4, sy * (elec.BAR_Y1 + 1.0)))
        k = k.cut(tf(xc(y, z, elec.M2, -1, elec.BAR + 1).union(box(1.7, 3.5, ya, yb, z - 2.05, z + 2.05)), M))
    return k
def nav_bars():
    k = None
    for sy in (1, -1):
        y0, y1 = sorted((sy * elec.BAR_Y0, sy * elec.BAR_Y1))
        q = box(0, elec.BAR, y0, y1, ZL1 - 0.1 - NAV_O[2], CAM_Z1)
        k = q if k is None else k.union(q)
    return cam_bar_cuts(tf(k, M_NAV), M_NAV)
def tool_bars():
    """Two cheeks under the tooling camera: each the hull, seen from the side, of the bar in front of the board and of its foot on the lid's front strip."""
    p = math.radians(TOOL_PITCH); a = np.array([math.cos(p), -math.sin(p)]); u = np.array([math.sin(p), math.cos(p)]); o = np.array([TOOL_O[0], TOOL_O[2]])
    pts = [o + xcam * a + zcam * u for xcam, zcam in ((0.0, -elec.C_DN), (elec.BAR, -elec.C_DN), (elec.BAR, CAM_Z1), (0.0, CAM_Z1))]
    pts = [q for q in pts if q[1] > ZL1 - 0.1] + [np.array([o[0] - (o[1] - ZL1 + 0.1) * a[1] / a[0] + 0.3 / a[0], ZL1 - 0.1]), np.array([XF - 0.5, ZL1 - 0.1])]   # the foot starts where the board's front plane meets the lid
    P = np.array(pts); hull = P[ConvexHull(P).vertices]
    k = None
    for sy in (1, -1):
        y0, y1 = sorted((sy * elec.BAR_Y0, sy * elec.BAR_Y1))
        q = cq.Workplane("XZ").polyline([tuple(v) for v in hull]).close().extrude(-(y1 - y0)).translate((0, y0 + TOOL_O[1], 0))
        k = q if k is None else k.union(q)
    k = k.cut(tf(box(-3.0, 0.0, -20, 20, -30, 30), M_TOOL))                                           # nothing behind the board's front face
    return cam_bar_cuts(k, M_TOOL)
def pi_spacer():
    """Printed: four tubes between the two Pis, tied by a 2 x 2 frame under the upper Pi."""
    z0, z1 = PI2_Z, PI1_Z - elec.PI_T
    k = None
    for x, y in PI_POSTS:
        q = post(x, y, z0, z1); k = q if k is None else k.union(q)
    for sx in (1, -1): k = k.union(box(PI_XC + sx * 11.5 - 1.0, PI_XC + sx * 11.5 + 1.0, PI_YC - 29.0, PI_YC + 29.0, z1 - 2.0, z1))
    for sy in (1, -1): k = k.union(box(PI_XC - 11.5, PI_XC + 11.5, PI_YC + sy * 29.0 - 1.0, PI_YC + sy * 29.0 + 1.0, z1 - 2.0, z1))
    for x, y in PI_POSTS: k = k.cut(zc(x, y, POST_H, z0 - 1, z1 + 1))
    return k
def ribbons():
    """Both camera ribbons as strips from the camera's connector to the Pi's, with their lengths."""
    S = elec.Strip
    # navigation: down from the camera into the bay, back under the lid's level, one flat fold, into the lower Pi
    zc_lo = PI2_Z + 0.65
    n = S((NAV_O[0] - 2.4, NAV_O[1], NAV_O[2] - elec.C_DN - 0.05), (0, 0, -1), (-1, 0, 0))
    n.go(NAV_O[2] - elec.C_DN - 0.05 - elec.RIB_R - zc_lo).bend((-1, 0, 0)).to(0, PI_XC).fold((0, -1, 0)).to(1, PI_YC + 32.5 + 0.6)
    # tooling: down the back of the camera onto the front strip, fold to the right, fold back along the right land, fold, down through the lid into the upper Pi
    p = math.radians(TOOL_PITCH); a = np.array([math.cos(p), 0, -math.sin(p)]); u = np.array([math.sin(p), 0, math.cos(p)])
    st = np.array(TOOL_O) - 2.4 * a - (elec.C_DN + 0.05) * u
    t = S(st, -u, -a)
    t.go((st[2] - RIB_Z - elec.RIB_R * (1 - math.cos(math.pi / 2 - p))) / math.cos(p)).bend(-a, deg=90.0 - TOOL_PITCH)
    t.to(0, LANE_X).fold((0, -1, 0)).to(1, LANE_Y).fold((-1, 0, 0)).to(0, PI_XC).fold((0, 1, 0))
    zc_up = PI1_Z + 0.65
    t.bend((0, 0, -1)).go(RIB_Z - 2 * elec.RIB_R - zc_up).bend((0, 1, 0)).to(1, PI_YC - 32.5 - 0.6)
    return n, t
def pi_leads():
    """ASSUMED 4-wire lead (5 V, ground, serial both ways) from each Pi's header pads straight down to the main board: 8 x 1.5 mm, drawn as a flat strip with a tab on the Pi."""
    zb = ZBD1 + 1.6
    up = box(PI_XC + 17.0, PI_XC + 18.5, PI_YC + 8.0, PI_YC + 16.0, zb, PI1_Z + 1.5).union(box(PI_XC + 11.0, PI_XC + 18.5, PI_YC + 8.0, PI_YC + 16.0, PI1_Z + 0.02, PI1_Z + 1.5))
    lo = box(PI_XC - 18.5, PI_XC - 17.0, PI_YC - 16.0, PI_YC - 8.0, zb, PI2_Z + 1.5).union(box(PI_XC - 18.5, PI_XC - 11.0, PI_YC - 16.0, PI_YC - 8.0, PI2_Z + 0.02, PI2_Z + 1.5))
    return up, lo

def lid():
    f = box(XR, XF, -BYO, BYO, ZL0, ZL1).edges("|Z and <X").fillet(4.0)
    f = f.union(two(box(-GUT - 0.1, GUT + 0.1, BYO - 0.1, 60.0, ZL0, ZL1)))
    tab = box(BOSSX[0], XH - 14.5, BYO - 0.1, PYO + 2, ZL0, ZL1)
    for sy in (1.0, -1.0): tab = tab.union(zc(XH + MH[2], YH + sy * MH[0], 3.8, ZH1, ZL0 + 0.1))   # posts down on the hip servo's back face
    tab = tab.cut(box(PX0 - 10, PXE, BYI - 3, BYI + 0.3, ZH1 - 1, ZL0))                            # the inner post stands in a notch of the bay wall
    tab = tab.union(box(BOSSX[0], BOSSX[1], BOSSY[0], BOSSY[1], ZBOSS, ZL0 + 0.1))                 # pad on the lid screw boss
    tab = tab.union(box(PX0 + 0.2, XH - 14.5, PYO + 0.4, PYO + 2, ZH1 + 0.2, ZL0 + 0.1))            # skirt: hides the leads
    for sy in (1.0, -1.0): tab = tab.cut(zc(XH + MH[2], YH + sy * MH[0], 1.15, ZH1 - 1, ZL1 + 1)).cut(zc(XH + MH[2], YH + sy * MH[0], 2.2, ZH1 + 2.5, ZL1 + 0.01))
    tab = tab.cut(zc(M3X, M3Y, 1.7, ZBOSS - 1, ZL1 + 1)).cut(zc(M3X, M3Y, 3.0, ZL1 - 2.2, ZL1 + 0.01))
    f = f.union(four(tab))
    f = f.cut(rbox(XC1 + 3.0, OPEN_X1, OPEN_Y1, DYI - 1, ZL0 - 1, ZL1 + 1, 5.0))                    # open over the drawer (smaller since 2026-12-24: front strip and right land carry the tooling ribbon)
    for k in range(7): f = f.cut(rbox(XBD - 6.5, XBD + 6.5, -31.5 + 10 * k, -28.5 + 10 * k, ZL0 - 1, ZL1 + 1, 1.4))
    # ---- electronics on the lid
    for x, y in PI_POSTS: f = f.union(post(x, y, PI1_Z, ZL0 + 0.1))                            # posts the Pi stack hangs from
    for x, y in PI_POSTS:
        f = f.cut(zc(x, y, POST_H, PI1_Z - 1, ZL1 + 1)).cut(cq.Workplane("XY").polygon(6, 5.9).extrude(ZL1 - ZL0 + 0.02).translate((x, y, ZL0)))   # M2.5 nut dropped in from above, on the post
    f = f.union(nav_bars()).union(tool_bars())
    f = f.cut(box(NAV_O[0] - 4.6, NAV_O[0], NAV_O[1] - 13.2, NAV_O[1] + 13.2, ZL0 - 1, ZL1 + 0.01))     # the navigation camera's board and connector hang through
    f = f.cut(box(NAV_O[0], XC1 + 8.0, NAV_O[1] - 6.6, NAV_O[1] + 6.6, ZL0 - 1, ZL1 + 0.01))                  # ... and its lens looks out over the drawer
    f = f.cut(box(PI_XC - 6.5, PI_XC + 6.5, LANE_Y - 1.0, PI_YC - 32.0, ZL0 - 1, ZL1 + 1))                    # the tooling ribbon goes down to the upper Pi here
    return f

def drawer():
    d = box(DX0, XF, -DWLO, DWLO, 0, ZLEDGE + 0.4).union(box(DX0, XF, -DWHI, DWHI, ZLEDGE + 0.3, RIM))
    d = d.cut(box(DXI, XF + 1, -DYI, DYI, ZDF, RIM + 1))
    d = d.union(box(XF - 6.0, XF, -DYI - 0.5, DYI + 0.5, HDZ, RIM))                                 # header: ties the front, holds the door down, is the handle
    d = d.cut(prism("XZ", [(XF - 7.0, ZDF), (XF + 0.1, ZDF), (XF + 0.1, LIP_T)], -DYI, 2 * DYI))      # dustpan bevel
    for sy in (1.0, -1.0): d = d.cut(box(49.6, 53.4, *sorted((sy * DWLO, sy * (DWHI + 0.1))), ZLEDGE + 0.29, ZLEDGE + 1.2))   # notch for the detent bump
    return t6.nose_lock(d, CFG)                                                                     # nose mount: boss, M3 hole and nut pocket in the header

def sweeper():                       # chassis frame, parked = door closed
    b = box(BX0, BX1, BY0, BY1, BZB, BZT)
    wing = [(BX1, BY0), (BX1, BY0 + 1.7), (BX0 - 15.0, BY0 + 6.7), (BX0 - 15.0, BY0 + 5.0)]              # 1.7 across = 1.63 square to the slanted faces              # far end only, slanted inwards: it follows the arc into the drawer
    b = b.union(cq.Workplane("XY").polyline(wing).close().extrude(12.0).translate((0, 0, BZB)))
    b = b.union(box(BX1 - 0.5, BX1 + 2.5, BY0 + 2, 38.0, 8.0, 10.5))                                 # stiffening rib in front
    for k in range(4): b = b.cut(rbox(BX0 - 1, BX1 + 1, -33.75 + 18.5 * k, -21.75 + 18.5 * k, 15.0, 23.0, 3.0, "|X"))   # windows: see the load; 8 mm high
    plate = tf(rbox(UA - 9.5, UA + 9.5, SK1 - 3.3, SK1 - 0.3, BZB, ZT_TOP, 2.0, "|Y").union(tongue()), M_PARK)
    arm = box(BX1 - 0.5, XH + 5.0, -31.0, -16.0, BZB, ZT_TOP).cut(tf(box(UA - 40, UA + 40, SK1 - 0.4, SK1 + 60, -30, 60), M_PARK))
    return b.union(arm).union(plate)

def lipstrip():                      # TPU edge on the pushing face of the blade, glued
    return box(BX0 - LIPS, BX0, BY0 + 3.0, BY1 - 3.0, BZB, BZB + 5.0)       # 2.0 thick: TPU rule and the 2 x 2 x 10 minimum (was 1.2)
def board(z):
    b = box(XBD - 30, XBD + 30, -50, 50, z, z + 1.6)
    for x, y in POSTS: b = b.cut(zc(x, y, 1.5, z - 1, z + 3))
    return b
def pillars():
    p = None
    for x, y in POSTS:
        k = cq.Workplane("XY").polygon(6, 5.6).extrude(22.0).translate((x, y, ZBD1 + 1.6)); p = k if p is None else p.union(k)
    return p
M_PARK = Tr(XH, YH, 0) @ Rz(TH_P)    # leg frame -> chassis, door closed
# ---- the six tools (tools6.py). Leg tools are drawn in the parked leg frame, like tongue() and socket().
MOPB = 8.0                           # belly height of the mop stance: a crouch a little above the lowest one, found below with the mop's mass on
CFG = types.SimpleNamespace(name="low_drawer_xl330", tongue=tongue(), XS0=UA - 11.5, XS1=UA + 11.5, SK1=SK1, SK0=SK0, ZST=ZT_TOP + SOCK_UP, ZT0=ZT_TOP - TNG, ZT1=ZT_TOP, ZFL=0.0,
                            TIP=UA + TIB, TPT=3.0, YE1=SK0 - 0.6, XG=UA + TIB - 18.0, XA=UA,
                            XF=XF, HDZ=HDZ, HTOP=RIM, YL=0.0, XLK=XF - 5.0, ZF=0.0, ZB=0.0, LIPX=0.0, LIPZ=0.0, MOPB=MOPB, MY=DYI - 2.4, BOSS=(XF - 10.0, XF - 5.9, HDZ), TZ=HDZ, LOCKLEN=10.0)

# ---------------------------------------------------------------- assembly
ELEC = ("pi_up", "pi_lo", "pi_spacer", "cam_nav", "cam_tool", "rib_nav", "rib_tool", "lead_up", "lead_lo")
LIDSET = ("lid",) + ELEC             # comes off in one piece
BODY = ("pan", "lid", "board", "drawer") + ELEC
G_FIX, G_COXA, G_LINK, G_FOOT = ("hip", "horn_hip", "plug_hip"), ("coxa", "knee", "horn_knee", "plug_knee"), ("link", "foot", "horn_foot", "plug_foot"), ("shin", "boot")
TOOL = ("sweeper", "lipstrip")
NOSHOW = ("plug_hip", "plug_knee", "plug_foot")
PRINTED = (("pan", 1, "pan"), ("lid", 1, "lid"), ("drawer", 1, "drawer"), ("coxa", 4, "coxa"), ("link", 4, "thigh"), ("shin", 4, "shin"), ("socket", 1, "door_socket"),
           ("sweeper", 1, "drawer_door"), ("boot", 4, "tpu_foot_tip"), ("lipstrip", 1, "tpu_door_lip"), ("pi_spacer", 1, "pi_spacer")) + tuple((n, q, n) for n, q in t6.NEW)
COL = dict(pan="#cfcbc2", lid="#b3aea3", drawer="#93c572", sweeper="#f0609a", lipstrip="#1a1a1c", socket="#f2c230", coxa="#e8891f", link="#1f9488", shin="#8a63cf", boot="#141416",
           hip="#24272c", knee="#24272c", foot="#24272c", horn_hip="#c4c7cb", horn_knee="#c4c7cb", horn_foot="#c4c7cb", board="#1d4a31", pi_up="#1565c0", pi_lo="#1565c0", pi_spacer="#f5f0e6", cam_nav="#e53935", cam_tool="#e53935", rib_nav="#d4ff00", rib_tool="#d4ff00", lead_up="#ff8f00", lead_lo="#ff8f00",
           brick_r="#cc140f", brick_y="#f2b80d", brick_b="#0f40bf")
COL.update({n: t6.COL[n] for n, _ in t6.NEW})
lc.ROUGH.update(lipstrip=0.5, drawer=0.35, horn_hip=0.15, horn_knee=0.15, horn_foot=0.15)

def chain(alpha, beta):
    K = raise_about(COXA, KZ, alpha)
    ax, _, az, _ = K @ np.array([XA0, 0, ZA0, 1.0])
    return K, raise_about(ax, az, beta - alpha) @ K
S_SOCK = np.linalg.inv(chain(AL_P, BE_W)[1])

def build():
    raw, hr, pl = servo_raw(), horns_raw(), plugs_raw()
    s = dict(hip=tf(raw, M_HIPS), horn_hip=tf(hr, M_HIPS), plug_hip=tf(pl, M_HIPS), knee=tf(raw, M_FLAT(COXA, KZ)), horn_knee=tf(hr, M_FLAT(COXA, KZ)), plug_knee=tf(pl, M_FLAT(COXA, KZ)),
             foot=tf(raw, M_FLAT(XA0, ZA0)), horn_foot=tf(hr, M_FLAT(XA0, ZA0)), plug_foot=tf(pl, M_FLAT(XA0, ZA0)), coxa=coxa(), link=thigh(), shin=shin(), boot=boot(),
             socket=tf(socket(), S_SOCK), pan=pan(), lid=lid(), drawer=drawer(), sweeper=sweeper(), lipstrip=lipstrip(), board=board(ZBD1),
             brick_r=r4.brick(), brick_y=r4.brick(), brick_b=r4.brick())
    rn, rt = ribbons(); lu, ll = pi_leads(); pis = elec.pi_solid(); global RIB_LEN; RIB_LEN = (rn.len, rt.len)
    s.update(pi_up=tf(pis, M_PI_UP), pi_lo=tf(pis, M_PI_LO), pi_spacer=pi_spacer(), cam_nav=tf(elec.cam_solid(), M_NAV), cam_tool=tf(elec.cam_solid(), M_TOOL), rib_nav=rn.sol, rib_tool=rt.sol, lead_up=lu, lead_lo=ll)
    global TOOLS
    TOOLS = t6.build(CFG, r4.brick()); s.update({n: TOOLS[n] for n, _ in t6.NEW})
    files, info, pts = {}, {}, {}
    for n, sol in s.items():
        vs, ts = sol.val().tessellate(0.03, 0.15)
        V, F = np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts)
        files[n] = os.path.join(TMP, f"ldx_{n}.ply"); lc.write_flat(files[n], V, F)
        cen = sol.val().Center()
        info[n] = (sol.val().Volume(), V.min(0), V.max(0), np.array([cen.x, cen.y, cen.z])); pts[n] = V[ConvexHull(V).vertices]
    return s, files, info, pts

def M_leg(name, theta):
    sx, sy = SIDE[name]
    return Tr(sx * XH, sy * YH, 0) @ np.diag([sx, sy, 1.0, 1.0]) @ Rz(theta)
def tool_M(theta, al, be=BE_W):      # parked chassis coordinates -> chassis, tool held by the front left leg in this pose
    return M_leg("front left", theta) @ chain(al, be)[1] @ np.linalg.inv(chain(AL_P, BE_W)[1]) @ np.linalg.inv(M_PARK)
def leg_groups(name):
    return dict(fix=G_FIX, coxa=G_COXA, link=G_LINK, foot=G_FOOT + (("socket",) if name == "front left" else ()))
def leg_mats(name, pose):
    th, al, be = pose; sx, sy = SIDE[name]; M = M_leg(name, th); K, FB = chain(al, be)
    return dict(fix=Tr(sx * XH, sy * YH, 0) @ np.diag([sx, sy, 1.0, 1.0]), coxa=M, link=M @ K, foot=M @ FB)
def items(legs, tool=None, at=(0, 0, 0), body=BODY, skip=()):
    P = Tr(*at); out = [(n, P) for n in body]
    out += [(n, P @ (np.eye(4) if tool is None else tool)) for n in TOOL if n not in skip]
    for name, pose in legs.items():
        m = leg_mats(name, pose)
        for g, names in leg_groups(name).items(): out += [(q, P @ m[g]) for q in names if q not in skip]
    return out
def placed(s, name, pose, groups=("fix", "coxa", "link", "foot")):
    """Leg solids on the chassis (mirrored legs by mirroring the solid)."""
    sx, sy = SIDE[name]; th, al, be = pose; K, FB = chain(al, be); M = Tr(XH, YH, 0) @ Rz(th)
    mm = dict(fix=Tr(XH, YH, 0), coxa=M, link=M @ K, foot=M @ FB); out = []
    for g in groups:
        for q in leg_groups(name)[g]:
            t = tf(s[q], mm[g])
            if sx < 0: t = t.mirror("YZ")
            if sy < 0: t = t.mirror("XZ")
            out.append((f"{name[0]}{name.split()[1][0]}:{q}", t))
    return out
TOUCH = ({"shin", "boot"},)
def pose_check(s, legs, tool=None, objs=(), body=BODY):
    """Every leg against the body, the tool, the objects and the other legs; the tool against the body; and all pairs inside each leg."""
    bad = []; T = np.eye(4) if tool is None else tool
    bd = boxed([(n, s[n]) for n in body]); tl = [(n, tf(s[n], T)) for n in TOOL]
    sets = {n: placed(s, n, p) for n, p in legs.items()}
    bad += hits(tl, bd) + hits(objs, bd) + hits(objs, boxed(tl))
    names = list(sets)
    for i, n in enumerate(names):
        bad += hits(sets[n], bd + boxed(tl) + boxed(objs))
        for k in names[i + 1:]: bad += hits(sets[n], boxed(sets[k]))
        for a in range(len(sets[n])):
            for b in range(a + 1, len(sets[n])):
                if {sets[n][a][0].split(":")[1], sets[n][b][0].split(":")[1]} in TOUCH: continue
                bad += hits([sets[n][a]], boxed([sets[n][b]]))
    return sorted(set(bad))

class Hts:
    def __init__(self, pts, info):
        self.pts = pts; self.link = np.vstack([pts[n] for n in G_LINK]); self.shin = pts["shin"]; self.sock = pts["socket"]
        self.body = max(info[n][2][2] for n in BODY); self.still = max(self.body, max(info[n][2][2] for n in G_COXA))
        self.clo = min(info[n][1][2] for n in G_COXA)
    def at(self, al, be, sock=False):
        K, FB = chain(al, be); zl, zs, B = mv(K, self.link)[:, 2], mv(FB, self.shin)[:, 2], mv(FB, self.pts["boot"])
        if sock: zs = np.r_[zs, mv(FB, self.sock)[:, 2]]
        f = B[:, 2].min(); fx = B[B[:, 2] < f + 0.05, 0].mean(); ax = (K @ np.array([XA0, 0, ZA0, 1.0]))[0]
        top = max(zl.max(), zs.max(), B[:, 2].max())
        return dict(al=al, be=be, ga=90 - be + al, floor=f, foot=fx, belly=-f, coxa=self.clo - f, link=zl.min() - f, shin=zs.min() - f, legtop=top, h=max(self.still, top) - f,
                    knee=abs(fx - COXA), ankle=abs(fx - ax))
def grid(H, kr, ar, be0=-20, be1=131, sock=True):
    for al in np.arange(kr[0], kr[1] + .1, 1.0):
        for be in np.arange(be0, be1, 1.0):
            if ar[0] <= 90 - be + al <= ar[1]: yield H.at(al, be, sock)
def scan(at, start, step, lim):
    a, stop = start, []
    while abs(a - lim) > 0.1:
        stop = at(a + step)
        if stop: break
        a += step
    return a, sorted(set(h.split(":")[-1] for h in stop))

def al_sweep(th):                    # the leg lowers the blade by DOWN once it is clear of the drawer's lip
    k = min(1.0, max(0.0, (th - TH_P - 6.0) / 9.0))
    return math.degrees(math.asin((ZA - DOWN * k - KZ) / FEM))
def al_lift(d): return math.degrees(math.asin((ZA + d - KZ) / FEM))
def obj_on_blade(y, th, size, long_across=True):
    """Object lying against the blade's pushing face (parked coordinates: against the lip strip, centred at y), carried with the blade in plan."""
    dx, dy = size; T = tool_M(th, al_sweep(th))
    q = T @ np.array([BX0 - LIPS - 0.3 - dx / 2, y, 0, 1.0]); M = Tr(q[0], q[1], 0) @ Rz(th - TH_P + (90 if long_across else 0))
    e = [(M @ np.array([ex, ey, 0, 1]))[0] for ex in ((-dy / 2, dy / 2) if long_across else (-dx / 2, dx / 2)) for ey in ((-dx / 2, dx / 2) if long_across else (-dy / 2, dy / 2))]
    M[2, 3] = (ZDF if min(e) < XF else 0.0) + 0.02
    return M
def bricks_in_drawer(n, rng=np.random.default_rng(4)):
    out = []; cols = ("brick_r", "brick_y", "brick_b")
    for iz in range(2):
        for ix in range(3):
            for iy in range(2):
                if len(out) >= n: break
                out.append((cols[(ix + iy + iz) % 3], Tr(DXI + 10.5 + 18.5 * ix, -22.0 + 44.0 * iy + rng.uniform(-3, 3), ZDF + 11.6 * iz + 0.1) @ Rz(90 + rng.uniform(-6, 6))))
    return out

def step_check(path):
    w = cq.importers.importStep(path); sol = w.solids().vals()
    return len(sol), all(x.isValid() for x in sol), sum(x.Volume() for x in sol)

def checks(s, info, PTS, write=None):
    """All numbers and clash checks. Returns (lines, numbers)."""
    L = []; N = {}
    def P(*a):
        t = " ".join(str(x) for x in a); L.append(t); print(t, flush=True)
    H = Hts(PTS, info)
    ext = lambda its: (lambda Q: (Q.min(0), Q.max(0)))(np.vstack([mv(np.asarray(M), PTS[n]) for n, M in its]))
    hipset = [q for n in SIDE for q in placed(s, n, (45, 0, 0), ("fix",))]
    body = boxed([(n, s[n]) for n in BODY] + hipset)
    P(f"servo: case {SA:.0f} x {SB:.0f} x {SD:.0f}, shaft {SOFF} from the short end, horn and idler dia {2*HR:.0f} x {HT:.0f}, 4 x M2 tapping on P.C.D. {PCD:.0f}; case holes 16 x 30, through, M2 tapping (ROBOTIS drawing X330 + STEP)")
    P(f"layout: hip axes X +-{XH:.0f}, Y +-{YH:.1f}; hip -> knee {COXA:.1f}, knee -> ankle {FEM:.0f}, ankle -> floor {TIB:.0f}; knee axis {KZ} above the belly plane")
    # ---- joint ranges (drawn stand: hip 45, thigh 0, shin 25)
    ALs, BEs = 0.0, 25.0
    own = boxed([(n, s[n]) for n in BODY] + hipset)
    door = boxed([(n, s[n]) for n in TOOL])
    fl = lambda st_: (lambda th: hits(placed(s, "front left", (th, ALs, BEs), ("coxa", "link", "foot")), st_))
    def other(name):
        return lambda th: hits(placed(s, name, (th, ALs, BEs), ("coxa", "link", "foot")), own + door)
    for lab, f in (("front left, door closed", fl(own + door)), ("front left, door off", fl(own)), ("front right, door closed", other("front right")), ("rear left", other("rear left"))):
        a, wa = scan(f, 45.0, -3, -111); b, wb = scan(f, 45.0, 3, 141); P(f"hip swing: {lab}: {45-a:.0f} forward / {b-45:.0f} backward of 45 (clear {a:.0f} to {b:.0f}); stops {wa} / {wb}")
        if lab.endswith("door off"): N["hip"] = (a, b)
    MR = Tr(XH, YH, 0) @ Rz(45); stl = own + boxed([(n, tf(s[n], MR)) for n in G_COXA])
    kf = lambda al: hits([(n, tf(s[n], MR @ chain(al, 0)[0])) for n in G_LINK], stl)
    k0, w0 = scan(kf, ALs, -3, -120); k1, w1 = scan(kf, ALs, 3, 120); P(f"knee range: {k0:+.0f} to {k1:+.0f} from level (shin left out); stops {w0} / {w1}")
    K = MR @ chain(ALs, 0)[0]; sa = stl + boxed([(n, tf(s[n], K)) for n in G_LINK])
    af = lambda ga: hits([(n, tf(s[n], MR @ chain(ALs, 90 + ALs - ga)[1])) for n in G_FOOT + ("socket",)], sa)
    a0, w0 = scan(af, 65.0, -3, -133); a1, w1 = scan(af, 65.0, 3, 137); P(f"ankle range: {a0:+.0f} to {a1:+.0f} (0 = shin in line with the thigh), socket on; stops {w0} / {w1}")
    kr, ar = (max(k0, -60), min(k1, 80)), (a0, a1); N.update(knee=(k0, k1), ankle=(a0, a1))
    # ---- mass
    its0 = items({n: (45.0, ALs, BEs) for n in SIDE})
    def mass_items(its):
        out = []
        for n, M in its:
            ce = mv(np.asarray(M), info[n][3][None])[0]; v = info[n][0] / 1000
            if n in ("hip", "foot"): out.append((G_SERVO, ce))
            elif n == "knee": out.append((G_KNEE, ce))
            elif n == "board": out.append((G_MAIN, ce))
            elif n in ("pi_up", "pi_lo"): out.append((G_PI, ce))
            elif n in ("cam_nav", "cam_tool"): out.append((G_CAM, ce))
            elif n in ("rib_nav", "rib_tool"): out.append((G_RIB, ce))
            elif n in ("lead_up", "lead_lo"): out.append((G_LEAD, ce))
            elif n in ("boot", "lipstrip"): out.append((v * TPU, ce))
            elif n in ("pan", "lid", "drawer", "coxa", "link", "shin", "socket", "sweeper", "pi_spacer"): out.append((v * NYLON, ce))
        return out
    g = 0; pc = 0; rows = []; gt = 0
    for n, k, fn in PRINTED:
        v = info[n][0] / 1000 * (TPU if fn.startswith("tpu_") else NYLON); pc += k
        if (n, k) in t6.NEW: gt += k * v
        else: g += k * v
        rows.append((fn, k, v, info[n][2] - info[n][1])); P(f"    {fn:15s} x{k} {v:5.1f} g  {' x '.join('%.0f' % q for q in info[n][2]-info[n][1])}")
    EXTRA = 45.0                     # ASSUMED: screws, nuts, standoffs, 12 idlers, leads
    m, cm = r4.com(mass_items(its0)); m += EXTRA; MK = m / 1000
    P(f"printed: {g:.0f} g on the robot + {gt:.0f} g for the six new tool pieces (one nose tool and one leg tool are on at a time), {pc} pieces ({len(PRINTED)} different)")
    P(f"mass: {m:.0f} g = prints {g:.0f} + 8 servos x {G_SERVO:.0f} + 4 knee servos x {G_KNEE:.0f} + main board {G_MAIN:.0f}, 2 Pi x {G_PI:.0f}, 2 cameras x {G_CAM:.0f}, ribbons and leads {2*(G_RIB+G_LEAD):.0f} + {EXTRA:.0f} for screws, idlers, standoffs and leads (ASSUMED); empty drawer, no battery")
    N.update(rows=rows, grams=g, pieces=pc, mass=m, tools_g=gt)
    kq = lambda r, load=0.0: (MK + load) / 2 * r["knee"] / 10; aq = lambda r, load=0.0: (MK + load) / 2 * r["ankle"] / 10
    # ---- poses
    st = H.at(ALs, BEs, True); STAND = {n: (45.0, ALs, BEs) for n in SIDE}
    ok = lambda r: kq(r) <= STALL_KNEE / 2 and aq(r) <= STALL_HIP / 2
    cr = min((r for r in grid(H, kr, ar) if r["belly"] >= 5 and r["coxa"] >= 3 and r["link"] >= 3 and r["shin"] >= 1.5 and ok(r)), key=lambda r: (round(r["h"], 1), r["knee"]))
    ta = max((r for r in grid(H, kr, ar, 0, 91) if ok(r) and r["link"] >= 3 and r["shin"] >= 1.5), key=lambda r: r["belly"])
    se = min((r for r in grid(H, kr, ar, 0, 121) if r["floor"] >= 0.3 and r["link"] - r["belly"] >= 1.0 and r["shin"] - r["belly"] >= 1.0), key=lambda r: (round(max(r["legtop"], ZL1), 1), round(r["floor"], 1)))      # ZL1: the deck, not the cameras, so that the folded legs stay as low as before
    CROUCH = {n: (45.0, cr["al"], cr["be"]) for n in SIDE}; TALL = {n: (45.0, ta["al"], ta["be"]) for n in SIDE}
    SEAT = {n: (45.0, se["al"], se["be"]) for n in SIDE}; SEAT["front right"] = (90.0, se["al"], se["be"])
    work = lambda th, al: dict(SEAT, **{"front left": (th, al, BE_W)})
    fz = -st["floor"]; lo, hi = ext(items(STAND)); d = st["foot"] * math.sqrt(.5)
    P(f"overall standing: {hi[0]-lo[0]:.0f} x {hi[1]-lo[1]:.0f} x {hi[2]+fz:.1f} mm, door closed, drawn stand (hip 45, thigh {ALs:+.0f}, shin {BEs:+.0f})")
    clo, chi = ext([(n, np.eye(4)) for n in BODY]); P(f"chassis: {chi[0]-clo[0]:.0f} x {chi[1]-clo[1]:.0f} x {chi[2]-clo[2]:.1f} mm (pan with pods and tail rail, lid, drawer)")
    P(f"stance: {2*(XH+d):.0f} x {2*(YH+d):.0f} mm between the feet; belly: {st['belly']:.1f} mm; body top: {H.body+fz:.1f}; leg top: {max(st['legtop'], ZT1)+fz:.1f} mm")
    wk = [work(th, al_sweep(th)) for th in (25, -20, TH_P)] + [work(TH_P, al_lift(LIFT))]
    wtop = max(ext(items(w, body=()))[1][2] for w in wk[:3]); dtop = ext(items(wk[3], body=()))[1][2]
    P(f"working height (sitting on its belly, sweeping): {max(wtop, H.still):.1f} mm = lid top {ZL1:.1f}; hip bracket top {ZT1:.1f}, legs while sweeping {wtop:.1f}; while docking (leg {LIFT:.0f} up) {dtop:.1f}")
    P(f"    what sets it: the two cameras on the lid (deck = lid top {ZL1:.1f}; under it floor {FLT:.0f} + posts {ZBD1-FLT:.0f} + main board 1.6 + 12 of parts + the two Pis);"
      f" the hip stack is {ZT1:.1f} = {ZB0} + arm {ARM} + horn {HT:.0f} + case {SD:.0f} + idler {HT:.0f} + arm {ARM} (screw heads sunk); drawer rim {RIM:.1f}")
    P(f"    seat pose for the other legs: thigh {se['al']:+.0f}, shin {se['be']:+.0f}: feet {se['floor']:.1f} above the floor, leg top {se['legtop']:.1f}")
    P(f"lowest crouch: {cr['h']:.1f} mm on its feet (belly {cr['belly']:.1f}, brackets {cr['coxa']:.1f}, thighs {cr['link']:.1f}, shins {cr['shin']:.1f}; thigh {cr['al']:+.0f}, shin {cr['be']:+.0f}; knee {kq(cr):.2f}, ankle {aq(cr):.2f} kg.cm)")
    P(f"tallest stand: {ta['h']:.1f} mm overall, belly {ta['belly']:.1f} (thigh {ta['al']:+.0f}, shin {ta['be']:+.0f}; knee {kq(ta):.2f}, ankle {aq(ta):.2f} kg.cm; limit = half of stall)")
    P(f"standing as drawn: {st['h']:.1f} mm overall, belly {st['belly']:.1f}")
    full = 0.0023 * N.get("bricks", 12)
    P(f"knee torque: {kq(st):.2f} kg.cm standing in a trot (2 feet, {MK:.2f} kg, foot {st['knee']:.0f} mm out from the knee axis) against {STALL_KNEE:.1f} stall = {100*kq(st)/STALL_KNEE:.0f} %; with a full drawer {kq(st, full):.2f}")
    P(f"ankle torque: {aq(st):.2f} kg.cm in a trot (foot {st['ankle']:.0f} mm out from the ankle axis) against {STALL_HIP:.1f} stall = {100*aq(st)/STALL_HIP:.0f} %")
    # ---- mop stance: belly MOPB up, the mop's mass on, lowest joint load
    mk2 = MK + 0.017; cand = [r for r in grid(H, kr, ar) if abs(r["belly"] - MOPB) <= 0.5 and r["coxa"] >= 3 and r["link"] >= 3 and r["shin"] >= 1.5]
    load = lambda r: max(mk2 / 2 * r["knee"] / 10 / (STALL_KNEE / 2), mk2 / 2 * r["ankle"] / 10 / (STALL_HIP / 2))
    mo = min((r for r in cand if load(r) <= 0.9), key=lambda r: (round(r["h"], 1), load(r)))      # the lowest one with both joints under 90 % of half of stall
    MOPL = {n: (45.0, mo["al"], mo["be"]) for n in SIDE}
    bad = pose_check(s, MOPL)
    P(f"mop stance: belly {mo['belly']:.1f} mm, {mo['h']:.1f} mm overall (thigh {mo['al']:+.0f}, shin {mo['be']:+.0f}); clashes, door closed: {bad or 'none'}")
    N.update(mo=mo, MOPL=MOPL, mop_bad=len(bad))
    N.update(st=st, cr=cr, ta=ta, se=se, work=max(wtop, H.still), dock=dtop, kq=kq(st), aq=aq(st), size=(hi[0] - lo[0], hi[1] - lo[1], hi[2] + fz), stance=(2 * (XH + d), 2 * (YH + d)),
             STAND=STAND, SEAT=SEAT, CROUCH=CROUCH, work_f=work, MK=MK)
    # ---- basket
    Lx, Wy = BX0 - DXI, 2 * DYI; b = r4.basket_numbers(Lx, Wy, HDZ - ZDF); b2 = r4.basket_numbers(Lx, Wy, RIM - ZDF)
    P(f"basket: {Lx:.0f} x {Wy:.0f} x {HDZ-ZDF:.0f} mm to the top of the door, {b['ml']} ml, {b['bricks']} bricks loose (volume x 0.45 / 5.73 ml); {RIM-ZDF:.0f} deep to the rim: {b2['ml']} ml, {b2['bricks']}; emptied by hand (drawer lifts 0.6 over its detent and slides out forwards)")
    N.update(basket=(Lx, Wy, HDZ - ZDF, b["ml"], b["bricks"], b2["ml"], b2["bricks"]))
    # ---- clashes
    nb = N["mop_bad"]; bad = []
    for i, a in enumerate(body):
        for bq in body[i + 1:]:
            if np.all(a[2] < bq[3]) and np.all(bq[2] < a[3]) and vol(a[1], bq[1]) > 0.2: bad.append(f"{a[0]}/{bq[0]}")
    bad += hits([(n, s[n]) for n in TOOL], body)
    P("clashes, chassis parts, boards, hip servos, parked door (all pairs):", bad or "none"); nb += len(bad)
    for lab, legs in (("standing", STAND), ("crouch", CROUCH), ("tallest", TALL), ("sitting", SEAT)):
        bad = pose_check(s, legs); nb += len(bad); P(f"clashes {lab}, door closed, all four legs:", bad or "none")
    out = []
    for dx in range(0, 71, 5):
        out += [f"{dx}:{h}" for h in hits([(n, tf(s[n], Tr(dx, 0, 0.7))) for n in ("drawer",) + TOOL], boxed([(n, s[n]) for n in BODY if n != "drawer"] + hipset + [q for n in STAND for q in placed(s, n, STAND[n])]))]
    P("drawer lifted 0.7 and pulled 0..70 mm forward with its door, standing, legs at 45:", out or "clear"); nb += len(out)
    # ---- sweep
    worst = []
    for th in (25, 10, -5, -20, -35, -50, -58, -62, -66, -70, int(TH_P)):
        al = al_sweep(th); T = tool_M(th, al); Mb = obj_on_blade(-15, th, (15.8, 31.8))
        bad = pose_check(s, work(th, al), T, objs=[("brick", tf(s["brick_r"], Mb))], body=BODY); nb += len(bad)
        lowest = min(mv(T, PTS[n])[:, 2].min() for n in TOOL)
        P(f"  sweep hip {th:+4.0f} thigh {al:+.2f}: brick at X {Mb[0,3]:.0f} Y {Mb[1,3]:.0f}, blade {lowest:.2f} above the floor; clashes {bad or 'none'}"); worst.append(lowest)
    N["sweep"] = min(worst)
    for nm, sz, sol, la in (("small brick", (15.8, 15.8), r4.small_brick(), True), ("cap", (30, 30), r4.cap(), True), ("wrapper", (35, 50), r4.wrapper(), True)):
        bad = []
        for th in (10, -20, -50, -62, -66, -70, TH_P):
            M = obj_on_blade(10, th, sz, la); T = tool_M(th, al_sweep(th)); o = [("obj", tf(sol, M))]
            bad += hits(o, boxed([(n, tf(s[n], T)) for n in TOOL]) + body) + hits(placed(s, "front left", (th, al_sweep(th), BE_W), ("coxa", "link", "foot")), boxed(o))
        P(f"  {nm}: {sorted(set(bad)) or 'clear at 7 poses'}"); nb += len(set(bad))
    bad = []
    for k in np.arange(0, 30.1, 0.5):
        th = TH_P + k; T = tool_M(th, al_sweep(th)); bad += [f"{k}:{h}" for h in hits([(n, tf(s[n], T)) for n in TOOL], body)]
    P("door swung out / in, every 0.5 deg over 30 deg, against the drawer, pan, lid and hip servos:", bad or "clear"); nb += len(bad)
    # ---- dock
    o = np.array([UA, (SK1 + SK0) / 2, ZT_TOP - TNG]); seat = Tr(*o); F0 = np.linalg.inv(chain(AL_P, BE_W)[1])
    path = [chain(al_lift(dd), BE_W)[1] @ F0 @ seat for dd in range(15, -1, -1)]; okd = True; wd = 0.0
    for row, dd in zip(r4.insertion(path, seat), range(15, -1, -1)):
        tol = FLANK + TAP * dd if dd < TNG else None
        bad = pose_check(s, work(TH_P, al_lift(dd))); okd &= not bad and (tol is None or row[1] <= tol); nb += len(bad)
        if tol is not None: wd = max(wd, row[1] / tol)
        P(f"  dock {dd:2d} mm to go: sideways {row[1]:.2f}, tilt {row[2]:.2f}; lead-in {'not engaged yet' if tol is None else '%.2f' % tol}; clashes {bad or 'none'}")
    up = tool_M(TH_P, al_lift(1.0)); held = hits([("sweeper", tf(s["sweeper"], up))], boxed([("drawer", s["drawer"])]), 0.05)
    P("held down? door raised 1 mm with the leg, against the drawer header:", held or "NOT held")
    bad = []
    for k in range(0, 13): bad += pose_check(s, {"front left": (TH_P + 10 * k, al_lift(LIFT), BE_W), "front right": SEAT["front right"]})
    P(f"empty leg arriving {LIFT:.0f} mm above the door, hip 45 to {TH_P:.0f} in 10 deg steps:", sorted(set(bad)) or "clear"); nb += len(set(bad))
    P(f"tool swap: {'OK' if okd and held else 'FAILS'}: worst sideways error is {100*wd:.0f} % of the lead-in; one 0.088 deg servo step at the coupling = {math.radians(.088)*UA:.2f} mm")
    N.update(dockok=bool(okd and held), dockworst=wd)
    # ---- assembly: every servo goes into its pocket, every bracket onto its discs, along a straight path
    def slide(lab, moving, static, vec, dist, step=2.0):
        st_ = boxed(static); bad = []
        for dd in np.arange(0, dist + .1, step): bad += [f"{dd:.0f}:{h}" for h in hits([(n, p.translate(tuple(dd * np.array(vec)))) for n, p in moving], st_)]
        P(f"  assembly, {lab}: {bad or 'clear'}"); return len(bad)
    g_ = lambda *names: [(n, s[n]) for n in names]
    hipM = lambda *names: [(n, tf(s[n], Tr(XH, YH, 0))) for n in names]
    legM = lambda *names: [(n, tf(s[n], Tr(XH, YH, 0) @ Rz(45))) for n in names]
    nb += slide("coxa onto the hip servo's two discs, sideways from the shaft end, 0..30", g_("coxa"), g_("hip", "horn_hip", "plug_hip"), (1, 0, 0), 30)
    nb += slide("knee servo with discs and plugs out of the coxa sleeve along the leg, 0..30", g_("knee", "horn_knee", "plug_knee"), g_("coxa", "hip", "horn_hip"), (1, 0, 0), 30)
    nb += slide("thigh off the knee discs along the leg, 0..30", g_("link"), g_("coxa", "knee", "horn_knee", "plug_knee"), (1, 0, 0), 30)
    nb += slide("ankle servo with discs and plugs out of the thigh cradle, 0..30", g_("foot", "horn_foot", "plug_foot"), g_("link", "knee", "horn_knee"), (1, 0, 0), 30)
    nb += slide("shin fork off the ankle discs, downwards, 0..30", g_("shin"), g_("link", "foot", "horn_foot", "plug_foot"), (0, 0, -1), 30)
    nb += slide("hip servo + bracket + knee servo lifted out of the pan pocket (lid off), 0..40", hipM("hip", "horn_hip", "plug_hip") + legM("coxa", "knee", "horn_knee"), [(n, s[n]) for n in ("pan", "board", "drawer")], (0, 0, 1), 40)
    nb += slide("lid lifted off with both Pis, both cameras and the ribbons on it (leads unplugged), legs standing, 0..20", [(n, s[n]) for n in LIDSET if not n.startswith("lead")], [(n, s[n]) for n in BODY if n not in LIDSET] + hipset + [q for n in STAND for q in placed(s, n, STAND[n], ("coxa", "link", "foot"))], (0, 0, 1), 20)
    nb += slide("socket off the shin sideways, 0..12", [("socket", tf(s["socket"], np.linalg.inv(S_SOCK)))], [(n, tf(s[n], chain(AL_P, BE_W)[1])) for n in G_FOOT] + [(n, tf(s[n], chain(AL_P, BE_W)[0])) for n in G_LINK], (0, -1, 0), 12)
    # ---- driver paths: a 4.4 mm cylinder, 60 long, from every screw head outwards, against the whole standing robot
    world = boxed([(n, s[n]) for n in BODY + TOOL] + hipset + [q for n in STAND for q in placed(s, n, STAND[n], ("coxa", "link", "foot"))])
    MS = Tr(XH, YH, 0) @ Rz(45); Kc, Fc = chain(ALs, BEs); drv = []
    def D(lab, M, p, v):
        p = np.array(p, float); v = np.array(v, float); cyl = cq.Workplane("XY").circle(2.2).extrude(60.0)
        zax = np.array([0, 0, 1.0]); ax = np.cross(zax, v)
        if np.linalg.norm(ax) > 1e-9: cyl = cyl.rotate((0, 0, 0), tuple(ax), math.degrees(math.acos(np.clip(v @ zax, -1, 1))))
        elif v[2] < 0: cyl = cyl.rotate((0, 0, 0), (1, 0, 0), 180)
        drv.append((lab, tf(cyl.translate(tuple(p + 0.05 * v)), M)))
    for k in range(4):
        a = math.radians(90 * k); u, v = 6 * math.cos(a), 6 * math.sin(a); b_ = math.radians(45 + 90 * k); ub, vb = 6 * math.cos(b_), 6 * math.sin(b_)
        D("hip horn", MS, (u, v, ZB0), (0, 0, -1)); D("hip idler", MS, (u, v, ZT1), (0, 0, 1))
        for sy in (1, -1):
            D("knee disc", MS @ Kc, (COXA + u, sy * PY1, KZ + v), (0, sy, 0))
            if sy > 0: D("ankle disc", MS @ Fc, (XA0 + ub, sy * PY1, ZA0 + vb), (0, sy, 0))
            else: D("socket", MS @ Fc @ S_SOCK, (UA + ub, SK1, ZA + vb), (0, -1, 0))
    for sy in (1, -1):
        for z in (-8, 8):
            D("knee case", MS, (COXA + MH[2], sy * (YS + 1.6), KZ + z), (0, sy, 0)); D("ankle case", MS @ Kc, (COXA + FEM + MH[2], sy * PY1, KZ + z), (0, sy, 0))
        D("hip case, below", Tr(XH, YH, 0), (MH[2], sy * 8, 0), (0, 0, -1)); D("hip case, lid", Tr(XH, YH, 0), (MH[2], sy * 8, ZL1), (0, 0, 1))
    D("lid M3", np.eye(4), (M3X, M3Y, ZL1), (0, 0, 1))
    for x, y in POSTS[:2]: D("board post", np.eye(4), (x, y, 0), (0, 0, -1))
    bad = sorted(set(hits(drv, world, 0.05)))
    P(f"driver paths, {len(drv)} screws of the front left leg, its pod, lid and board posts (4.4 mm x 60 mm cylinders), robot standing:", bad or "all clear"); nb += len(bad)
    P(f"TOTAL clash findings: {nb}"); N["nb"] = nb
    return L, N

class Host:
    """What tools6 needs to know about this robot."""
    FL = "front left"; FEM = FEM; AL_P = AL_P; C_DRAWER = COL["drawer"]; XM = XF; DIST = 860
    def __init__(self, s, info, N):
        self.s, self.info, self.N, self.cfg = s, info, N, CFG
        self.SIT, self.MOP, self.STAND, self.work = N["SEAT"], N["MOPL"], N["STAND"], N["work_f"]
        self.work_h, self.mop_h = N["work"], N["mo"]["h"]
        self.mop_note = (f"belly {N['mo']['belly']:.1f} mm up (thigh {N['mo']['al']:+.0f}, shin {N['mo']['be']:+.0f}), {N['mo']['h']:.1f} mm overall: the lowest pose at that belly height with knee and ankle under 90 % of half of stall with the mop on; "
                         f"the lowest crouch ({N['cr']['h']:.1f} mm, belly {N['cr']['belly']:.1f}) is already at the ankle servo's half-stall limit without it.")
        self.hipset = [q for n in SIDE for q in placed(s, n, (45, 0, 0), ("fix",))]
        self.P_BASKET = (XF - 30.0, -20.0, RIM); self.P_LIP = (XF, -30.0, 2.0)
    def body(self): return [(n, self.s[n]) for n in BODY] + self.hipset
    def door(self): return [(n, self.s[n]) for n in TOOL]
    def legs(self, poses): return [q for n, p in poses.items() for q in placed(self.s, n, p, ("coxa", "link", "foot"))]
    def al_lift(self, d): return al_lift(d)
    def tool_M(self, th, al): return M_leg("front left", th) @ chain(al, BE_W)[1] @ np.linalg.inv(chain(AL_P, BE_W)[1])
    def _tq(self, r, extra):
        kg = self.N["MK"] + extra / 1000; full = 0.0023 * self.N["basket"][4]
        return dict(kg=kg, knee=kg / 2 * r["knee"] / 10, ankle=kg / 2 * r["ankle"] / 10, knee_full=(kg + full) / 2 * r["knee"] / 10, stall_knee=STALL_KNEE, stall_ankle=STALL_HIP)
    def torque(self, extra): return self._tq(self.N["st"], extra)
    def mop_torque(self, extra): return self._tq(self.N["mo"], extra)
    def scene(self, legs, door=None, at=(0, 0, 0)):
        return [(n, self.s[n], M, COL[n]) for n, M in items(legs, at=at, skip=() if door else TOOL) if n not in NOSHOW]
    def scene_sweep(self):
        th = -22.0; al = al_sweep(th); T = tool_M(th, al); N = self.N
        its = [(n, M) for n, M in items(N["work_f"](th, al), T) if n not in NOSHOW] + bricks_in_drawer(5)
        its += [("brick_r", Tr(*(T @ np.array([BX0 - 10.5, 5.0, 0, 1.0]))[:2], 0.02) @ Rz(th - TH_P + 90)), ("brick_y", Tr(185, 30, 0.02) @ Rz(35)), ("brick_b", Tr(170, -75, 0.02) @ Rz(-20)),
                ("brick_y", Tr(*(T @ np.array([BX0 - 10.5, 30.0, 0, 1.0]))[:2], 0.02) @ Rz(th - TH_P + 80))]
        dc = (T @ np.array([BX0, 0.0, BZT, 1.0]))[:3]
        lab = [("basket (drawer)", self.P_BASKET, (-250, -60)), ("scoop: tray", self.P_LIP, (-270, 110)), ("drawer door", dc, (170, -60)),
               ("front leg sweeping", (T @ np.array([BX0 + 14.0, -20.0, ZT_TOP + 12.0, 1.0]))[:3], (190, 40)), ("navigation camera", (NAV_O[0], NAV_O[1], NAV_O[2] + 10), (-200, -170)), ("tooling camera", (TOOL_O[0], TOOL_O[1], TOOL_O[2] + 5), (90, -230))]
        return [(n, self.s[n], M, COL[n]) for n, M in its], lab
    FLAT_T = (60, -20, 0); FLAT_D = 1500
    FLAT_CAP = "Every printed file laid flat (legs: all four of each)\nFront row: the six tool files (finger twice). Behind: the robot's own parts."
    extra_legend = [("cameras", COL["cam_nav"]), ("Pi Zero 2 W", COL["pi_up"]), ("camera ribbons", COL["rib_nav"]), ("Pi leads", COL["lead_up"]), ("main board", COL["board"])]
    def scene_flat(self, T):
        info = self.info; lay = []
        def put(n, x, y, R=np.eye(4)):
            Q = mv(R, np.array([[a_, b_, c_] for a_ in (info[n][1][0], info[n][2][0]) for b_ in (info[n][1][1], info[n][2][1]) for c_ in (info[n][1][2], info[n][2][2])]))
            lo, hi = Q.min(0), Q.max(0); lay.append((n, self.s[n], Tr(x - (lo[0] + hi[0]) / 2, y - (lo[1] + hi[1]) / 2, -lo[2]) @ R, COL[n]))
        flat = raise_about(0, 0, -90.0)
        put("pan", -60, 60); put("lid", -60, 225, np.diag([1.0, -1.0, -1.0, 1.0])); put("drawer", 80, 60)
        put("sweeper", 80, 170, Rz(90)); put("lipstrip", 80, 200, Rz(90)); put("pi_spacer", 150, 225); put("socket", 140, 170, np.linalg.inv(S_SOCK))
        for k in range(4):
            put("coxa", 170, 20 + 48 * k); put("link", 220, 20 + 48 * k); put("shin", 280, 20 + 48 * k, flat); put("boot", 325, 20 + 48 * k)
        its, lab = t6.flat_tools(T, -170.0, -95.0, 42.0)
        lab += [("basket + scoop", (80, 60, 35), (0, -70)), ("drawer door", (80, 170, 10), (0, -70)), ("pi_spacer", (150, 225, 8), (60, -70)), ("lid (posts, camera bars)", (-60, 225, 10), (-40, -150))]
        return lay + its, lab

def export(s):
    os.makedirs(OUT, exist_ok=True); res = []
    for n, k, fn in PRINTED:
        path = os.path.join(OUT, fn + ".step"); cq.exporters.export(s[n], path)
        cnt, valid, v = step_check(path); res.append((fn, cnt, valid, v))
        print(f"  {fn}.step: {cnt} solid, valid {valid}, {v/1000:.2f} cm3", flush=True)
    return res

if __name__ == "__main__":
    mode = sys.argv[1] if len(sys.argv) > 1 else "check"
    s, files, info, PTS = build()
    if mode == "quick":
        for n in ("pan", "lid", "drawer", "coxa", "link", "shin", "socket", "sweeper", "boot", "lipstrip"):
            print(n, len(s[n].solids().vals()), s[n].val().isValid(), round(info[n][0] / 1000, 2), (info[n][2] - info[n][1]).round(1))
        raise SystemExit
    import pickle
    QF = os.path.join(TMP, "ldx_q.pkl")
    if mode == "pic":                # pictures only, from the numbers of the last full run
        N, NT, RE, SW = pickle.load(open(QF, "rb")); N["work_f"] = lambda th, al: dict(N["SEAT"], **{"front left": (th, al, BE_W)})
        import picture, ld_elec
        H = Host(s, info, N); H.extra_panels = ld_elec.panels(sys.modules[__name__], H, TOOLS, N, RE)
        picture.render(sys.modules[__name__], H, TOOLS, N, NT, int(sys.argv[2]) if len(sys.argv) > 2 else 8); raise SystemExit
    L, N = checks(s, info, PTS)
    H = Host(s, info, N)
    L2 = []
    def P2(*a):
        t = " ".join(str(x) for x in a); L2.append(t); print(t, flush=True)
    NT = t6.check(H, TOOLS, P2)
    import ld_elec
    L3, RE = ld_elec.check(sys.modules[__name__], s, N, H, TOOLS); L2 += L3
    P2("LEG SWEEP PROOF (2026-12-24): the front left leg with the door as its blade, robot sitting on its belly"); SW = ld_elec.sweep_in(sys.modules[__name__], s, N, P2)
    P2(f"leg sweep: {SW['ok']} of {SW['tot']} bricks end inside the drawer; failed: {SW['fails'] or 'none'}"); P2(f"ELECTRONICS + SWEEP findings: {RE['nb'] + SW['nb'] + len(SW['fails'])}")
    ELEC_MD = ld_elec.md(sys.modules[__name__], N, RE, SW); H.extra_panels = ld_elec.panels(sys.modules[__name__], H, TOOLS, N, RE)
    pickle.dump(({k: v for k, v in N.items() if k != "work_f"}, NT, RE, SW), open(QF, "wb"))
    if mode == "check": raise SystemExit
    for f in os.listdir(OUT):
        if f.endswith(".step"): os.remove(os.path.join(OUT, f))
    res = export(s)
    import parts_md
    parts_md.write(sys.modules[__name__], L, N, res, H, NT, L2)
    if mode.isdigit():
        import picture
        picture.render(sys.modules[__name__], H, TOOLS, N, NT, int(mode))
