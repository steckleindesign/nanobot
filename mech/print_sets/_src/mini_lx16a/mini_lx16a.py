"""Print set "mini_lx16a" (2026-12-23): the r4_mini idea rebuilt round the Hiwonder LX-16A / HX-20L bus servo.

r4_mini was drawn for a 20 g Feetech servo; this is a redesign, not a rescale. Kept: the smallest body that takes both
100 x 60 mm boards between the hip pockets, knee servo on its side on the hip, claw front legs with the thumb inboard
and the finger outboard (over the basket the finger is underneath, so a brick falls free), tool holsters whose slot is
an arc round the hip axis (one hip servo does the docking), and a lift-off basket.

Frames. Chassis: X forward, Y left, z = 0 the underside of the hip servos. Leg: x outward, hip axis = z.
Thigh: knee axis at the origin, u (= x) along the thigh, v (= z) up. Shin: ankle axis at the origin, shin along -z,
x outward when the shin is plumb (thumb at x < 0, finger at x > 0).
Angles: theta hip (0 = straight ahead, 90 = straight out), alpha thigh above level, psi shin from the thigh's line
(90 = square under it), phi finger opening.
Run: SHELL_TMP=<dir> uv run -q --with cadquery --with mitsuba --with numpy --with scipy --with pillow python mini_lx16a.py [check | spp]
  check: numbers and every check, no STEP, no picture.   spp: checks (cached), STEP files, PARTS.md, assembly.png."""
import sys, os, math, json, hashlib
import numpy as np
import cadquery as cq
from scipy.spatial import ConvexHull
from OCP.gp import gp_Trsf
HERE = os.path.dirname(os.path.abspath(__file__))
MECH = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
OUT = os.path.join(MECH, "print_sets", "mini_lx16a")
sys.path.insert(0, os.path.join(MECH, "chassis_concept"))
sys.path.insert(0, os.path.join(MECH, "variants_2026-12-22"))
import chassis_concept as cc         # only for the picture helpers (cc.lc); importing builds nothing
import r4_common as r4               # test objects, balance margin
sys.path.insert(0, HERE)
import nose_tools as nt             # the three nose-rail tools, shared by the three mini sets
lc = cc.lc
TMP, PRE = lc.TMP, "pml"

# ================================================================ PARAMETERS
# ---- leg servo: Hiwonder LX-16A / HX-20L. Catalogue: 45.2 x 24.7 x 36.3 mm, 52-54 g, 17 kg.cm at 6 V ----
L, W = 45.2, 24.7                    # case length, width (catalogue)
HC = 32.0                            # ASSUMED: case height between the two disc faces
OFF = 11.0                           # ASSUMED: shaft centre from the nearer short end
HG, HT, HR = 1.5, 3.0, 10.0          # ASSUMED: gap case -> disc, disc thickness, disc radius (output and idler alike)
DISC_PCD, DISC_N = 7.0, 4            # ASSUMED: disc screw circle radius, number of screws (M2)
CASE_DX = (18.0, 28.0)               # ASSUMED: case screw positions, from the shaft towards the tail, on the centre line of a face
SERVO_G, STALL = 54.0, 17.0          # g; kg.cm at 6 V
# ---- claw servo: MG92B / MG90S, measured by the owner (leg_concept.py, BRIEF.md) ----
mL, mW, mH = 22.5, 12.0, 25.0        # length, width, bottom to the flat case top
mEO, mET, mED = 4.25, 2.0, 2.5       # ear overhang, thickness, ear top below the case top
mOFF, mHOLE = 5.0, 28.0              # shaft from the nearer end; ear hole spacing
mTOW, mSPL = 4.0, 9.0                # round casing and spline tip above the case top (measured)
mARM0 = 7.0                          # ASSUMED (leg_concept.py): horn arm's near face above the case top
HORN_HUB, HORN_LEN, HORN_ROOT, HORN_TIP, HORN_T, HUB_T = 7.0, 16.5, 6.0, 3.5, 2.0, 5.0   # single-arm horn, measured (femur_plate)
MICRO_G, MTQ = 13.4, 2.0
# ---- fits ----
c = 0.3                              # printed part to a servo case
M2, M25, M3 = 2.4, 2.9, 3.4          # clearance holes
NUT2, NUT2_T, NUT3, NUT3_T = 4.0, 1.6, 5.5, 2.4
# ---- hip bracket (leg frame) ----
ARM0 = HG + HT
T = 4.0                              # hip bracket arms
HY = HC / 2
ZT0, ZT1, ZB0, ZB1 = HC + ARM0, HC + ARM0 + T, -ARM0 - T, -ARM0
XK = 12.0                            # knee axis outboard of the hip axis
XW0, XW1, WEB = 18.0, 22.0, 10.0     # web outside the hip servo's swept corner (16.5); half width
KZ = ZT1 + c + W / 2                 # knee axis height
PW = HY + c + 2.5                    # half width of platform and cradle
TAILX = XK - (L - OFF) - c - 2.5     # inner end of the cradle
ZW = KZ + 6.0                        # cradle side walls
ZS0, ZS1, STRAP = KZ + W / 2 + c, KZ + W / 2 + c + 2.0, 6.0   # strap over the knee servo's tail
# ---- thigh ----
FEM = 54.0                           # knee axis -> ankle axis (the knee servo's end sweeps 16.5, then 2 mm wall, then the foot servo)
TP = 3.0                             # side plate thickness
PY0, PY1 = HY + ARM0, HY + ARM0 + TP
UE = FEM - 12.0                      # plates and pads stop here: the shin's rings (r 11) turn beyond
US0 = FEM - (L - OFF) - c - 2.0      # sleeve end wall
UWALL = 30.0                         # top and bottom sleeve walls and the full-height pads stop here (the claw's head swings past)
TV = W / 2 + c + 2.0                 # half height of the sleeve
# ---- shin ----
TIB = 74.5                           # ankle axis -> sole
NECK, BAR0, BAR1 = 6.0, 17.5, 21.5   # fork legs half width; cross bar below the ankle axis (the foot servo's end sweeps 16.5)
A0, SPLAY = -5.0, 45.0               # stance
PSI0 = 90.0 + A0
# ---- claw (shin frame) ----
PZ = -BAR1 - c - (mL - mOFF) - mEO - 0.45            # finger pivot = claw servo shaft; servo stands on end, shaft at the lower end
YT = 11.5                            # claw servo case top (shaft side) at y = +YT
HXH = mW / 2 + c + 2.4               # head half width
HYT = YT - mED - mET                 # head's +y face = the ledge the ears sit on
HYB = YT - mH - c - 4.5              # head's back face (4.5 mm back wall with the pivot nut)
HZ0 = PZ - mOFF - mEO - c - 2.95     # head underside
JW = 10.0                            # half width of the jaws over the rubber
TFX = -1.5                           # thumb grip face (rubber)
TOE = 30.0                           # finger face leans out this much when shut: parallel to the thumb at about brick width
F0 = (-1.2, -TIB + 3.0)              # finger pad face, lower end, shut
SX = -5.85                           # middle of the sole
YA0, YA1 = YT + mTOW + 0.5, YT + mARM0               # finger's horn-side plate: clear of the casing, up to the horn arm
YC1 = YA1 + 3.8                      # cover over the horn arm
YF0, YF1 = HYB - 0.4 - 3.0, HYB - 0.4                # finger's far arm, on the M3 pivot screw
WX0, WX1, WZ0, WZ1 = HXH + 0.6, HXH + 4.3, -62.0, -57.5   # finger's cross wall, outboard of the head
CAPS = (12.5, -16.2)                 # cover screw, from the pivot (beyond the horn's tip)
ZRIB = -TIB + 5.5                    # tool rib / thumb groove height
# ---- tools and holsters ----
PHI_T = 16.0                         # finger angle on a tool handle
HT0, HT1 = -TIB + 2.5, -TIB + 8.5    # handle and tongue band (shin frame)
AD, THD = 25.0, 150.0                # docking pose: thigh angle, hip angle (shin plumb)
TX, TONT, TON1 = 3.0, 4.0, 26.0      # tongue: radial position in the claw, thickness, reach from the claw's middle
FIT, LEAD, MOUTH = 0.3, 1.5, 3.0     # slot clearance per side; lead-in per side and its depth
DROP = 1.0                           # the tool is lowered this much (+ FIT) over the sill at the slot mouth: gravity latch, no spring
BLK0 = 13.0                          # holster mouth, from the claw's middle
SILL = (16.5, 18.5)
# ---- chassis ----
XI, YB, WALL = 50.5, 30.5, 2.5       # half board bay; walls
XO, YW = XI + WALL, YB + WALL
XH = XO + c + W / 2                  # hip axes at +-XH: the hip pockets start at the bay's end walls
YH = 36.0                            # hip axes from the centre line: the two servos' tails are 3.6 mm apart
XE = XH + W / 2 + c + WALL
YG = YH - 13.0                       # pockets end here: the bracket arms (r 12) turn outside
YIN = YH - (L - OFF)
ZF0, FLR = -4.0, 1.6                 # bay floor: above the hip brackets' bottom arms, which sweep under its corners
BZ = ZF0 + FLR + 3.5                 # underside of the main board
PILLAR = 22.0
B2Z = BZ + 1.6 + PILLAR
DZ0, DZ1 = HC, HC + 2.5              # lid
WIN = (31.0, 21.0)                   # half window in the lid over the second board; the basket's plug drops into it
POSTS = [(sx * 46.0, sy * 26.0) for sx in (1, -1) for sy in (1, -1)]
TOPS = [(XE + 3.5, 0.0), (-XE - 3.5, 0.0), (-30.0, YW + 3.5), (-30.0, -YW - 3.5)]   # lid screws (M3, captive nuts in tub bosses)
LEADH = (41.0, 20.0)                 # knee / claw lead holes in the lid, one under each knee servo's tail
# ---- basket ----
RSW = 39.0                           # scallop round each hip axis (knee cradle sweeps 31.3; a raised thigh's plates need the rest)
HXB, HWB, WT = 38.0, 40.0, 1.6
RIM = KZ + W / 2                     # rim level with the knee servos' tops
# ---- materials, masses ----
NYLON, TPU = 1.01, 1.21
BOARDS_G, PILLARS_G, FAST_G, WIRE_G = 60.0, 8.0, 30.0, 25.0   # ASSUMED: boards with parts; four standoffs; screws and nuts; leads
BRICK_G = 2.3
CLOTH_G, PADL_G, PADC_G = 1.5, 1.5, 4.0           # ASSUMED: duster strip, leg mop pad, chassis mop pad (bought soft parts)

# ================================================================ HELPERS
def box(x0, x1, y0, y1, z0, z1):
    x0, x1 = sorted((x0, x1)); y0, y1 = sorted((y0, y1)); z0, z1 = sorted((z0, z1))
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))

def rbox(x0, x1, y0, y1, z0, z1, r, axis="|Z"):
    return box(x0, x1, y0, y1, z0, z1).edges(axis).fillet(r)

def zc(x, y, r, z0, z1):
    return cq.Workplane("XY").circle(r).extrude(z1 - z0).translate((x, y, z0))

def yc(x, z, r, y0, y1):
    return cq.Workplane("XZ").circle(r).extrude(-(y1 - y0)).translate((x, y0, z))

def xc(y, z, r, x0, x1):
    return cq.Workplane("YZ").circle(r).extrude(x1 - x0).translate((x0, y, z))

def hex_z(x, y, af, z0, z1):
    return cq.Workplane("XY").polygon(6, af / math.cos(math.pi / 6)).extrude(z1 - z0).translate((x, y, z0))

def hex_y(x, z, af, y0, y1):
    return cq.Workplane("XZ").polygon(6, af / math.cos(math.pi / 6)).extrude(-(y1 - y0)).translate((x, y0, z))

def ext(poly, y0, y1):               # polygon in the x-z plane, from y0 to y1
    return cq.Workplane("XZ").polyline([tuple(map(float, p)) for p in poly]).close().extrude(-(y1 - y0)).translate((0, y0, 0))

def extz(poly, z0, z1):              # polygon in the x-y plane, from z0 to z1
    return cq.Workplane("XY").polyline([tuple(map(float, p)) for p in poly]).close().extrude(z1 - z0).translate((0, 0, z0))

def circ(x, z, r, n=40):
    return [(x + r * math.cos(t), z + r * math.sin(t)) for t in np.linspace(0, 2 * math.pi, n, endpoint=False)]

def hull(*P):
    P = np.vstack([np.array(p, float).reshape(-1, 2) for p in P])
    return P[ConvexHull(P).vertices]

def Rz(deg):
    a = math.radians(deg)
    return np.array([[math.cos(a), -math.sin(a), 0, 0], [math.sin(a), math.cos(a), 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.0]])

def Ry_up(deg):                      # turn about y so that +x rises towards +z
    a = math.radians(deg)
    return np.array([[math.cos(a), 0, -math.sin(a), 0], [0, 1, 0, 0], [math.sin(a), 0, math.cos(a), 0], [0, 0, 0, 1.0]])

def Tr(x, y, z):
    M = np.eye(4)
    M[:3, 3] = (x, y, z)
    return M

FLIP = np.diag([1.0, -1.0, 1.0, 1.0])
ROT_Y = np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0], [0, 0, 0, 1.0]]) @ Tr(0, 0, -HY)   # canonical servo -> shaft along y, centred
KM = Tr(XK, 0, KZ) @ ROT_Y           # knee servo in the hip bracket's frame
FM = Tr(FEM, 0, 0) @ ROT_Y           # foot servo in the thigh frame

def M_thigh(alpha):
    return Tr(XK, 0, KZ) @ Ry_up(alpha)

def M_shin(alpha, psi):
    return M_thigh(alpha) @ Tr(FEM, 0, 0) @ Ry_up(90.0 - psi)

def Rd(phi):                         # finger opens outboard and up, about the claw servo's shaft
    return Tr(0, 0, PZ) @ Ry_up(phi) @ Tr(0, 0, -PZ)

def mv(M, P):
    return np.asarray(P, float) @ M[:3, :3].T + M[:3, 3]

def tf(sol, M):                      # rigid move; a mirrored placement mirrors the solid first
    M = np.asarray(M, float)
    if np.linalg.det(M[:3, :3]) < 0:
        sol, M = sol.mirror("XZ"), M @ FLIP
    t = gp_Trsf()
    t.SetValues(*[float(v) for v in M[:3].ravel()])
    return cq.Workplane(obj=sol.val().moved(cq.Location(t)))

def vol(a, b):
    try:
        return sum(s.Volume() for s in a.intersect(b).solids().vals())
    except Exception:
        return 0.0

def bb(sol):
    b = sol.val().BoundingBox()
    return np.array([b.xmin, b.ymin, b.zmin]), np.array([b.xmax, b.ymax, b.zmax])

def disc_holes_z(p, z0, z1, cb_from=None, cb_to=None):
    p = p.cut(zc(0, 0, 4.0, z0, z1))
    for k in range(DISC_N):
        a = math.radians(45 + 360 / DISC_N * k)
        x, y = DISC_PCD * math.cos(a), DISC_PCD * math.sin(a)
        p = p.cut(zc(x, y, M2 / 2, z0, z1))
        if cb_from is not None:
            p = p.cut(zc(x, y, 2.2, min(cb_from, cb_to), max(cb_from, cb_to)))
    return p

def disc_holes_y(p, x, z, y0, y1):
    p = p.cut(yc(x, z, 4.0, y0, y1))
    for k in range(DISC_N):
        a = math.radians(45 + 360 / DISC_N * k)
        p = p.cut(yc(x + DISC_PCD * math.cos(a), z + DISC_PCD * math.sin(a), M2 / 2, y0, y1))
    return p

def staple(x0, x1, yc_, half, z0, h, axis="z"):
    """A lead tunnel standing on a face at z0: 8.2 x 3.4 mm inside (a servo plug passes), 1.6 mm walls."""
    return box(x0, x1, yc_ - half - 1.6, yc_ + half + 1.6, z0, z0 + h + 1.6).cut(box(x0 - 1, x1 + 1, yc_ - half, yc_ + half, z0, z0 + h))

# ================================================================ BOUGHT PARTS (for the checks and the picture)
def lx():                            # canonical: shaft along z at the origin, body towards -x, output disc at the top
    return box(-(L - OFF), OFF, -W / 2, W / 2, 0, HC).union(zc(0, 0, 6.0, HC, HC + HG)).union(zc(0, 0, 6.0, -HG, 0))

def lxd():
    return zc(0, 0, HR, HC + HG, HC + ARM0).union(zc(0, 0, HR, -ARM0, -HG))

def mg():                            # shin frame: standing on end, shaft along +y at (0, PZ)
    s = box(-mW / 2, mW / 2, YT - mH, YT, PZ - mOFF, PZ - mOFF + mL)
    s = s.union(box(-mW / 2, mW / 2, HYT, HYT + mET, PZ - mOFF - mEO, PZ - mOFF + mL + mEO))
    s = s.union(yc(0, PZ, 5.9, YT, YT + mTOW)).union(yc(0, PZ + 7.0, 3.5, YT, YT + mTOW))    # casing and the gear bump beside it (bump ASSUMED)
    return s.union(yc(0, PZ, 2.4, YT + mTOW, YT + mSPL))

HD = np.array(CAPS) / math.hypot(*CAPS)                                    # the horn points down the finger's arm
def horn_poly(g=0.0):
    n = np.array([-HD[1], HD[0]])
    a, b = np.array([0.0, PZ]) + HD * 1.0, np.array([0.0, PZ]) + HD * (HORN_LEN - HORN_TIP / 2)
    return hull([a + n * (HORN_ROOT / 2 + g), a - n * (HORN_ROOT / 2 + g)], circ(b[0], b[1], HORN_TIP / 2 + g, 16))

def horn():                          # shin frame, finger shut
    return yc(0, PZ, HORN_HUB / 2, YA1 - 2.5, YA1 - 2.5 + HUB_T).union(ext(horn_poly(), YA1, YA1 + HORN_T))

def board(z):
    b = box(-50, 50, -30, 30, z, z + 1.6)
    for x, y in POSTS:
        b = b.cut(zc(x, y, 1.6, z - 1, z + 3))
    return b

def pillars():
    p = None
    for x, y in POSTS:
        k = hex_z(x, y, 5.5, BZ + 1.6, B2Z)
        p = k if p is None else p.union(k)
    return p

# ================================================================ PRINTED: LEGS
def coxa():                          # hip bracket, leg frame. One part for all four legs (symmetric).
    p = rbox(TAILX, XW1, -PW, PW, ZT0, ZT1, 3.0)                           # top arm = platform under the knee servo
    p = p.union(zc(0, 0, 12.0, ZB0, ZB1)).union(box(0, XW1, -WEB, WEB, ZB0, ZB1))   # bottom arm on the idler
    p = p.union(box(XW0, XW1, -WEB, WEB, ZB0, ZT0 + 0.5))                  # web
    for sy in (1.0, -1.0):
        p = p.union(box(TAILX, XK - HR - 1.0, sy * (HY + c), sy * PW, ZT1 - 0.5, ZW))        # cradle side walls
        p = p.union(box(TAILX, TAILX + STRAP, sy * (HY + c), sy * PW, ZT1, ZS1))             # posts up to the strap
    p = p.union(box(TAILX, TAILX + 2.5, -PW, PW, ZT1 - 0.5, ZS1))          # end wall
    p = p.union(box(TAILX, TAILX + STRAP, -PW, PW, ZS0, ZS1))              # strap over the servo's tail
    p = p.cut(box(TAILX - 1, TAILX + 3.5, -7.0, 7.0, KZ - 5.0, KZ + 7.0))  # lead window in the end wall (socket position ASSUMED)
    p = disc_holes_z(p, ZT0 - 1, ZT1 + 1, ZT1 - 1.8, ZT1 + 1)             # heads sunk: the knee servo lies on top
    p = disc_holes_z(p, ZB0 - 1, ZB1 + 1, ZB0 - 1, ZB0 + 1.8)
    for dx in CASE_DX:                                                     # ASSUMED: M2 into the knee servo's case
        p = p.cut(yc(XK - dx, KZ, M2 / 2, -PW - 1, PW + 1))
    return p

def hull_plate(corners, cx, cz, r, y0, y1):
    return ext(hull(corners, circ(cx, cz, r, 48)), y0, y1)

def thigh():                         # thigh frame. One part for all four legs (symmetric).
    k = box(US0, US0 + 2.0, -PY0, PY0, -TV, TV)                            # sleeve end wall
    for sy in (1.0, -1.0):
        k = k.union(hull_plate([(UE, -8.0), (UE, 8.0)], 0, 0, 11.0, *sorted((sy * PY0, sy * PY1))))    # side plate on the knee disc
        k = k.union(box(US0, UWALL, sy * (HY + c), sy * (PY0 + 0.1), -TV, TV)).union(box(US0, UE, sy * (HY + c), sy * (PY0 + 0.1), -8.0, 8.0))   # pads against the foot servo's case
        k = k.union(box(US0, UWALL, -PY0, PY0, sy * (W / 2 + c), sy * TV))                            # sleeve top / bottom wall
    k = k.union(staple(22.0, 27.0, 0.0, 4.1, TV - 0.1, 3.5))             # lead tunnel on top
    k = k.cut(box(US0 - 1, US0 + 3, -7.0, 7.0, -6.0, 6.0))                 # lead window (socket position ASSUMED)
    k = disc_holes_y(k, 0, 0, -PY1 - 1, PY1 + 1)
    for dx in CASE_DX:                                                     # ASSUMED: M2 into the foot servo's case
        k = k.cut(yc(FEM - dx, 0, M2 / 2, -PY1 - 1, -HY)).cut(yc(FEM - dx, 0, M2 / 2, HY, PY1 + 1))
    return k

def fork():                          # shin frame: rings on the foot servo's discs and the cross bar under them
    s = box(-NECK, NECK, -PY1, PY1, -BAR1, -BAR0)
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * PY0, sy * PY1))
        s = s.union(yc(0, 0, 11.0, y0, y1)).union(box(-NECK, NECK, y0, y1, -BAR1, 0))
    return s

STK = 6.0                            # half width of the rear shin's stick
def shin():                          # rear legs
    vee = (cq.Workplane("XY").workplane(offset=-40.0).rect(2 * STK, 2 * STK).workplane(offset=40.0 - BAR1 + 0.3).rect(2 * NECK, 2 * PY1).loft())
    s = fork().union(vee).union(box(-STK, STK, -STK, STK, -TIB + 15.0, -39.5)).union(zc(0, 0, 4.5, -TIB + 5.0, -TIB + 15.5))
    s = s.cut(zc(0, 0, 6.0, -TIB + 9.0, -TIB + 11.0).cut(zc(0, 0, 3.7, -TIB + 8.0, -TIB + 12.0)))     # groove that the boot's bead snaps into
    return disc_holes_y(s, 0, 0, -PY1 - 1, PY1 + 1)

def boot():                          # TPU push-on tip
    b = zc(0, 0, 7.5, -TIB + 7.5, -TIB + 15.0).union(cq.Workplane("XY").sphere(7.5).translate((0, 0, -TIB + 7.5)))
    b = b.cut(zc(0, 0, 4.6, -TIB + 5.0, -TIB + 16.0))
    return b.union(zc(0, 0, 4.7, -TIB + 9.2, -TIB + 10.8).cut(zc(0, 0, 3.9, -TIB + 9.0, -TIB + 11.0)))

CORE = [(-HXH, HZ0 + 1.0), (-3.0, HZ0 + 1.0), (-3.0, -TIB + 3.5), (-4.5, -TIB + 2.0), (-HXH + 1.5, -TIB + 2.0), (-HXH, -TIB + 3.5)]
EARZ = (PZ - mOFF + mL / 2 - mHOLE / 2, PZ - mOFF + mL / 2 + mHOLE / 2)   # claw servo ear holes
def cshin():                         # front legs: fork, head round the claw servo, thumb. The SAME part on both sides.
    s = fork().union(rbox(-HXH, HXH, HYB, HYT, HZ0, -BAR1 + 1.0, 2.0, "|Y"))
    s = s.union(ext(CORE, -8.5, 8.5))
    s = s.union(box(-HXH - 5.0, -HXH + 0.1, -11.4, 0.0, -30.0, -25.0).cut(box(-HXH - 3.4, -HXH, -9.8, -1.6, -31.0, -24.0)))   # lead tunnel, inboard face
    s = s.cut(box(-mW / 2 - c, mW / 2 + c, YT - mH - c, HYT + 1, PZ - mOFF - c, PZ - mOFF + mL + c))                       # servo pocket, open on the ledge face
    for z, zs in ((EARZ[0], (EARZ[0] - 2.15, PZ - mOFF - c + 0.1)), (EARZ[1], (PZ - mOFF + mL + c - 0.1, EARZ[1] + 2.15))):
        s = s.cut(yc(0, z, M2 / 2, HYT - 9.0, HYT + 1))                    # ear screw
        s = s.cut(box(-HXH - 1, 2.2, HYT - 4.6, HYT - 2.7, *zs))           # nut slot from the inboard face, joined to the pocket
    s = s.cut(hex_y(0, PZ, NUT3 + 0.2, YT - mH - c - 2.6, YT - mH - c + 0.1)).cut(yc(0, PZ, M3 / 2, HYB - 1, YT - mH))    # pivot nut (inside the pocket) and screw
    for z0 in (PZ - mOFF - c, PZ - mOFF + mL + c - 8.4):                   # lead windows, inboard wall, at both ends of the pocket (exit end ASSUMED)
        s = s.cut(box(-HXH - 1, -mW / 2, YT - mH - c, YT - mH - c + 3.6, z0, z0 + 8.4))
    s = s.cut(yc(-3.0, ZRIB, 1.5, -9, 9))                                  # groove for a tool's rib
    for sy in (1.0, -1.0):                                                 # grooves for the shoe's beads
        s = s.cut(box(-HXH + 1.5, -4.5, sy * 7.9, sy * 9.0, -61.0, -59.0))
    return disc_holes_y(s, 0, 0, -PY1 - 1, PY1 + 1)

SHOE = [(-HXH - 1.5, HZ0 - 0.5), (TFX, HZ0 - 0.5), (TFX, -TIB + 1.5), (-3.0, -TIB), (-HXH, -TIB), (-HXH - 1.5, -TIB + 1.5)]
def shoe():                          # TPU sock on the thumb: sole and grip face
    s = ext(SHOE, -JW, JW).cut(ext(CORE, -8.6, 8.6))
    s = s.cut(box(-HXH - 0.1, -2.9, -8.6, 8.6, -TIB + 3.4, HZ0 + 1.0))     # (the core's cavity, 0.1 fit)
    s = s.cut(box(-3.1, TFX + 0.1, -8.0, 8.0, ZRIB - 1.6, ZRIB + 1.6))     # window: a tool's rib reaches the core's groove
    for sy in (1.0, -1.0):
        s = s.union(box(-HXH + 1.8, -4.8, sy * 8.1, sy * 8.7, -60.8, -59.2))                 # beads
    return s

def face(s, off=0.0):                # a point on the shut finger's pad face, s mm up from its lower end, off mm behind it
    a = math.radians(TOE)
    return (F0[0] + s * math.sin(a) + off * math.cos(a), F0[1] + s * math.cos(a) - off * math.sin(a))

WALLR = [(WX0, WZ0), (WX1, WZ0), (WX1, WZ1), (WX0, WZ1)]
CAPX, CAPZ = CAPS[0], PZ + CAPS[1]
def finger():                        # shin frame, shut. A yoke: horn-side plate (+y), far arm on the pivot screw (-y), cross wall, blade.
    f = ext([face(1.6, 1.5), face(13.0, 1.5), face(13.0, 4.5), face(1.6, 4.5)], -8.5, 8.5)                 # blade (the pad pushes on)
    f = f.union(ext(hull([face(13.0, 1.5), face(13.0, 4.5), face(11.6, 1.5), face(11.6, 4.5)], WALLR), -8.5, 8.5))            # blade root
    f = f.union(ext(WALLR, YF0, YA1))                                                                      # cross wall
    f = f.union(ext(hull(circ(0, PZ, 6.5), WALLR, circ(CAPX, CAPZ, 4.2)), YA0, YA1))                       # horn-side plate
    f = f.union(yc(CAPX, CAPZ, 4.0, YA0 - 1.7, YA0 + 0.6))                                                 # boss for the cover screw's nut
    f = f.union(ext(hull(circ(0, PZ, 6.5), WALLR), YF0, YF1))                                              # far arm
    f = f.cut(yc(0, PZ, HORN_HUB / 2 + 0.2, YA0 - 1, YA1 + 1)).cut(box(-9.0, 0.0, YA0 - 1, YA1 + 1, PZ - HORN_HUB / 2 - 0.2, PZ + HORN_HUB / 2 + 0.2))   # U slot: slides past the spline
    f = f.cut(yc(CAPX, CAPZ, M2 / 2, YA0 - 3, YA1 + 1)).cut(hex_y(CAPX, CAPZ, NUT2 + 0.1, YA0 - 1.8, YA0 - 1.7 + NUT2_T + 0.1))
    return f.cut(yc(0, PZ, M3 / 2, YF0 - 1, YF1 + 1))

def fcap():                          # cover over the horn arm: carries the finger's torque from the horn
    k = ext(hull(circ(0, PZ, 6.5), circ(CAPX, CAPZ, 4.2)), YA1, YC1)
    k = k.cut(ext(horn_poly(0.3), YA1 - 0.1, YA1 + HORN_T + 0.15)).cut(yc(0, PZ, HORN_HUB / 2 + 0.2, YA1 - 1, YC1 + 1))
    return k.cut(yc(CAPX, CAPZ, M2 / 2, YA1 - 1, YC1 + 1))

def fpad():                          # TPU sock on the blade
    s = ext([face(0.0, 0.0), face(11.0, 0.0), face(11.0, 6.0), face(0.0, 6.0)], -JW, JW)
    return s.cut(ext([face(1.5, 1.4), face(11.2, 1.4), face(11.2, 4.6), face(1.5, 4.6)], -8.6, 8.6))

# ================================================================ TOOLS (shin frame, as held by the LEFT claw; the right one is the mirror image)
RA_D = XK + FEM * math.cos(math.radians(AD))      # hip axis to ankle axis at the dock
RT = RA_D + TX                                    # the tongue's radius round the hip axis
SLZ0, SLZ1 = HT0 - DROP - FIT, HT1 + FIT          # slot floor and roof (shin frame at the dock)

def arc_band(half, y0, y1, z0, z1):  # a curved bar round the hip axis, which stands at x = -RA_D in the shin frame at the dock
    return zc(-RA_D, 0, RT + half, z0, z1).cut(zc(-RA_D, 0, RT - half, z0 - 1, z1 + 1)).intersect(box(-40, 40, y0, y1, z0, z1))

def handle():
    a, b = [(Rd(PHI_T) @ np.array([p[0], 0, p[1], 1.0]))[[0, 2]] for p in (face(0.0), face(11.0))]
    xf = lambda z: a[0] + (z - a[1]) * (b[0] - a[0]) / (b[1] - a[1]) - 0.05
    h = ext([(TFX + 0.05, HT0), (xf(HT0), HT0), (xf(HT1), HT1), (TFX + 0.05, HT1)], -JW - 0.3, JW + 0.3)       # wedge between the jaws
    h = h.union(box(-3.0, TFX + 0.1, -7.5, 7.5, ZRIB - 1.2, ZRIB + 1.2)).union(yc(-3.0, ZRIB, 1.2, -7.5, 7.5))                                    # rib into the thumb's groove: height and tilt
    for sy in (1.0, -1.0):                                                                                 # cheeks either side of the thumb
        h = h.union(box(-4.5, 2.0, sy * (JW + 0.4), sy * (JW + 2.4), HT0, HT1)).union(box(TFX + 0.05, 2.0, sy * JW, sy * (JW + 0.5), HT0, HT1))
    t = arc_band(TONT / 2, JW, TON1, HT0, HT1)
    t = t.cut(arc_band(TONT / 2 + 1, SILL[0] - 0.6, SILL[1] + 0.6, HT0 - 1, HT0 + DROP + FIT + 0.3))         # notch that drops over the sill
    return h.union(t)

BRX = (TFX + 0.05, 14.0)
# ---- tool set of 2026-12-24: duster (left claw / left holster) and leg mop (right claw / right holster), both on the wedge handle
PAD_T = 3.0                                       # ASSUMED: hook tape plus microfibre pad, pressed
def neck(z0=HT0):                    # low bar under the finger's far arm and its pivot screw
    return box(BRX[0], 8.0, -JW - 18.0, -JW - 0.4, z0, HT1)

DU0, DU1 = -JW - 52.0, -JW - 14.0                 # duster paddle, beyond the finger's far arm (which ends at y = -21.7, screw head about -24.5)
def duster():                        # flat paddle with three slots: a microfibre strip is woven through them (or a chenille sleeve pulled over it)
    bl = rbox(BRX[0], 14.0, DU0, DU1, HT0 + 0.5, HT0 + 3.3, 3.0)
    for y in (DU0 + 7.0, (DU0 + DU1) / 2, DU1 - 7.0):
        bl = bl.cut(box(1.2, 11.7, y - 1.3, y + 1.3, HT0 - 5, HT0 + 9))
    return handle().union(neck()).union(bl)

def cloth():                         # bought soft part, picture only: the strip on the paddle, its tail beyond the tip
    return box(1.7, 11.2, DU0 - 24.0, DU1 - 4.0, HT0 - 0.4, HT0 + 4.2).cut(box(-3, 15, DU0 - 0.2, DU1, HT0 + 0.4, HT0 + 3.4))

MPY0, MPY1 = -JW - 44.0, -JW - 14.0               # leg mop plate
def mop_leg():                       # drawn as a LEFT tool (exported mirrored): pad plate beside the sole, its pad on the floor with the foot
    return handle().union(neck(-TIB + PAD_T)).union(rbox(-10.0, 14.0, MPY0, MPY1, -TIB + PAD_T, -TIB + PAD_T + 2.4, 3.0))

def mlpad():                         # bought, picture only
    return box(-10.0, 14.0, MPY0, MPY1, -TIB, -TIB + PAD_T)

def M_dock():                        # left claw's shin frame at the dock, chassis coordinates
    return Tr(XH, YH, 0) @ Rz(THD) @ M_shin(AD, 90.0 + AD)

REST = Tr(0, 0, -(DROP + FIT))       # a docked tool rests this much lower than it is carried
ZAD = KZ + FEM * math.sin(math.radians(AD))

EAR = {}
def ear_left():                      # holster: grows out of the tub's left wall; -> (solid to add, solid to cut)
    half = TONT / 2 + FIT + 2.5
    y1 = TON1 + 0.6 + 2.0
    M = M_dock()
    P = []
    for y in np.linspace(BLK0, y1, 7):
        for r in (RT - half, RT + half):
            P.append((M @ np.array([-RA_D + math.sqrt(r * r - y * y), y, 0, 1.0]))[:2])
    P = np.array(P)
    xa, xb, ym = P[:, 0].min() - 2.0, P[:, 0].max() + 2.0, P[:, 1].max() + 0.5
    plan = hull(P, [(xa, YW - 0.5), (xb, YW - 0.5)])
    z1 = ZAD + SLZ1 + 2.5
    side = tf(box(-200, 200, BLK0, 300, -300, 300), M)                     # nothing on the claw's side of the mouth plane
    e = extz(plan, ZF0, z1).intersect(side)                                # down to the tub's underside: prints on the bed with it
    EAR.update(x=(float(xa), float(xb)), y=float(ym), z=(ZF0, float(z1)))
    slot = arc_band(TONT / 2 + FIT, BLK0 - 1, TON1 + 0.6, SLZ0, SLZ1).cut(arc_band(TONT / 2 + FIT + 0.5, SILL[0], SILL[1], SLZ0 - 1, SLZ0 + DROP))
    xm = lambda y: -RA_D + math.sqrt(RT ** 2 - y ** 2)
    hx, zm, hz = TONT / 2 + FIT, (SLZ0 + SLZ1) / 2, (SLZ1 - SLZ0) / 2
    rect = lambda y, e_, zlo: [(xm(y) - hx - e_, y, zlo), (xm(y) + hx + e_, y, zlo), (xm(y) + hx + e_, y, zm + hz + e_), (xm(y) - hx - e_, y, zm + hz + e_)]
    w0 = cq.Wire.makePolygon([cq.Vector(*p) for p in rect(BLK0 - 0.01, LEAD, SLZ0 + DROP)], close=True)
    w1 = cq.Wire.makePolygon([cq.Vector(*p) for p in rect(BLK0 + MOUTH, 0.0, SLZ0 + DROP)], close=True)
    lead = cq.Workplane(obj=cq.Solid.makeLoft([w0, w1], True))
    return e, tf(slot.union(lead), M)

# ================================================================ PRINTED: CHASSIS
def boss(x0, x1, y0, y1, zt, drop, out):
    """A block for a lid screw's nut, with a 45 degree underside. out = (dx, dy): the way it sticks out of the wall."""
    b = box(x0, x1, y0, y1, zt - drop, zt)
    if out[0]:
        xw, xo = (x0, x1) if out[0] > 0 else (x1, x0)
        w = cq.Workplane("XZ").polyline([(xw, zt - drop), (xo, zt - drop), (xw, zt - drop - abs(x1 - x0))]).close().extrude(-(y1 - y0)).translate((0, y0, 0))
    else:
        yw, yo = (y0, y1) if out[1] > 0 else (y1, y0)
        w = cq.Workplane("YZ").polyline([(yw, zt - drop), (yo, zt - drop), (yw, zt - drop - abs(y1 - y0))]).close().extrude(x1 - x0).translate((x0, 0, 0))
    return b.union(w)

def tub():
    t = rbox(-XO, XO, -YW, YW, ZF0, HC, 4.0)
    for sx in (1.0, -1.0):
        t = t.union(rbox(sx * (XO - 1.0), sx * XE, -YG, YG, -2.5, 0, 3.0))                   # pocket floor
        t = t.union(box(sx * (XE - WALL), sx * XE, -YG, YG, -2.5, HC))                       # outer pocket wall
        t = t.union(box(sx * (XO - 0.5), sx * (XE - WALL + 0.5), -1.5, 1.5, -2.5, HC))       # stop between the two servos' tails
        x0, x1 = sorted((sx * (XE - 0.5), sx * (XE + 7.0)))
        t = t.union(boss(x0, x1, -4.5, 4.5, HC, 12.0, (sx, 0)))
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * (YW - 0.5), sy * (YW + 7.0)))
        t = t.union(boss(TOPS[2][0] - 4.5, TOPS[2][0] + 4.5, y0, y1, HC, 12.0, (0, sy)))
    e, k = ear_left()
    t = t.union(e).union(e.mirror("XZ"))
    t = t.cut(box(-XI, XI, -YB, YB, ZF0 + FLR, HC + 1))                                     # board bay
    for x, y in POSTS:
        t = t.union(zc(x, y, 3.5, ZF0 + FLR - 0.1, BZ))
    for x, y in POSTS:                                                                      # M3 from below into the metal standoff
        t = t.cut(zc(x, y, M3 / 2, ZF0 - 1, BZ + 1))
    t = t.cut(k).cut(k.mirror("XZ"))
    for x, y in TOPS:                                                                       # lid screws: hole and a nut slot open to the outside
        t = t.cut(zc(x, y, M3 / 2, HC - 11.0, HC + 1))
        if y == 0:
            sx = 1.0 if x > 0 else -1.0
            t = t.cut(box(x - sx * 2.9, x + sx * 6, -2.9, 2.9, HC - 8.5, HC - 5.8))
        else:
            sy = 1.0 if y > 0 else -1.0
            t = t.cut(box(x - 2.9, x + 2.9, y - sy * 2.9, y + sy * 6, HC - 8.5, HC - 5.8))
    for sx in (1.0, -1.0):
        t = t.cut(box(sx * (XI - 1), sx * (XO + 1), -10.0, 10.0, 4.0, 20.0))                # hip leads into the bay (socket position ASSUMED)
        t = t.cut(rbox(sx * 25 - 15, sx * 25 + 15, -18, 18, ZF0 - 1, ZF0 + FLR + 1, 4.0))   # belly openings: lighter, air
        for sy in (1.0, -1.0):                                                              # ASSUMED: M2 into the hip servo's case, two per wall
            for z in (8.0, 24.0):
                t = t.cut(xc(sy * (YIN + 12.0), z, M2 / 2, *sorted((sx * (XI - 1), sx * (XE + 1)))))
    # nose tool rail (added 2026-12-24): a pad under the nose lid-screw boss carries the house dovetail; M3 lock, its nut slid in from the left
    t = t.union(box(XE - 0.5, XE + RPAD, -6.0, 6.0, RZ0, RZ0 + NTP.RL)).union(tf(NTP.rail(), M_NOSE))
    zl = RZ0 + NTP.ZL
    t = t.cut(xc(0, zl, M3 / 2, XE + 2.4, XE + RPAD + 5)).cut(box(XE + 2.9, XE + 2.9 + NUT3_T + 0.2, -NUT3 / 2 - 0.15, 7.0, zl - NUT3 / 2 - 0.15, zl + NUT3 / 2 + 0.15))
    for sy in (1.0, -1.0):                                                                  # PLACEHOLDER connector window, rear of each side
        y0, y1 = sorted((sy * (YB - 1), sy * (YW + 1)))
        t = t.cut(rbox(-22.0, -8.0, y0, y1, 3.0, 17.0, 3.0, "|Y"))
        t = t.cut(rbox(28.0, 46.0, y0, y1, 3.0, 20.0, 3.0, "|Y"))
    return t

def deck():
    d = rbox(-XO, XO, -YW, YW, DZ0, DZ1, 4.0).union(rbox(-XE, XE, -YG, YG, DZ0, DZ1, 3.0))
    d = d.union(rbox(-XE - 7.0, XE + 7.0, -4.5, 4.5, DZ0, DZ1, 2.0)).union(rbox(TOPS[2][0] - 4.5, TOPS[2][0] + 4.5, -YW - 7.0, YW + 7.0, DZ0, DZ1, 2.0))
    d = d.cut(rbox(-WIN[0], WIN[0], -WIN[1], WIN[1], DZ0 - 1, DZ1 + 1, 5.0))
    for sx in (1.0, -1.0):
        for sy in (1.0, -1.0):                                                              # knee and claw leads down into the bay
            d = d.cut(rbox(sx * LEADH[0] - 5, sx * LEADH[0] + 5, sy * LEADH[1] - 6, sy * LEADH[1] + 6, DZ0 - 1, DZ1 + 1, 2.5))
    d = d.cut(rbox(40.0, 48.0, 2.0, 10.0, DZ0 - 1, DZ1 + 1, 2.0))                           # nose gripper's lead: over the nose and the lid's middle strip, down here
    for x, y in TOPS:                                                                       # countersunk M3: nothing may stand above the lid
        d = d.cut(zc(x, y, M3 / 2, DZ0 - 1, DZ1 + 1)).cut(cq.Workplane("XY").circle(3.2).workplane(offset=-1.5).circle(1.7).loft().translate((x, y, DZ1 + 0.01)))
    return d

def basket_outline():
    o = box(-HXB, HXB, -HWB, HWB, 0, 1)
    for sx in (1, -1):
        for sy in (1, -1):
            o = o.cut(zc(sx * XH, sy * YH, RSW, -1, 2))
    d, tin = np.array([math.cos(math.radians(THD)), math.sin(math.radians(THD))]), np.array([-math.sin(math.radians(THD)), math.cos(math.radians(THD))])
    p0 = np.array([XH, YH]) + tin * (PY1 + 2.5)                              # a docking leg's thigh and shin pass here (2.5 mm spare)
    tri = [p0 - d * 200, p0 + d * 200, p0 + d * 200 - tin * 200, p0 - d * 200 - tin * 200]
    for mx in ((1, 1), (-1, 1), (1, -1), (-1, -1)):
        o = o.cut(extz([(mx[0] * x, mx[1] * y) for x, y in tri], -1, 2))
    try:
        return o.edges("|Z").fillet(3.0)
    except Exception:
        return o

_BW = {}
def plan(t, z0, z1):                 # the basket's outline moved in by t, extruded
    if "w" not in _BW:
        _BW["w"] = basket_outline().faces(">Z").val().outerWire()
    w = _BW["w"] if not t else _BW["w"].offset2D(-t)[0]
    return cq.Workplane(obj=cq.Solid.extrudeLinear(cq.Face.makeFromWires(w), cq.Vector(0, 0, z1 - z0))).translate((0, 0, z0 - 1.0))

def basket():
    b = plan(0, DZ1, RIM).cut(plan(WT, DZ1 + WT, RIM + 1))
    for i in range(-2, 3):                                                                  # slots narrower than a brick: the load shows from the side
        b = b.cut(box(i * 8.0 - 2.2, i * 8.0 + 2.2, -HWB - 1, HWB + 1, DZ1 + 7.0, RIM - 6.0))
    g = 0.4
    plug = rbox(-WIN[0] + g, WIN[0] - g, -WIN[1] + g, WIN[1] - g, DZ1 - 2.0, DZ1 + 0.1, 4.6).cut(rbox(-WIN[0] + g + 1.6, WIN[0] - g - 1.6, -WIN[1] + g + 1.6, WIN[1] - g - 1.6, DZ1 - 3, DZ1 + 0.1, 3.0))
    return b.union(plug)

# ================================================================ ASSEMBLY
SIDES = dict(FL=(1.0, 1.0), FR=(1.0, -1.0), RL=(-1.0, 1.0), RR=(-1.0, -1.0))
DRAWN = (SPLAY, A0, PSI0)
FLOOR = KZ + FEM * math.sin(math.radians(A0)) - TIB

def leg_items(side, pose=DRAWN, phi=0.0, held=()):
    """-> [(solid name, matrix, group)] for one leg; groups: fixed, coxa, thigh, shin, finger, tool."""
    sx, sy = SIDES[side]
    S = np.diag([sx, sy, 1.0, 1.0])
    th, al, ps = pose
    H = Tr(XH, YH, 0)
    Mc = H @ Rz(th)
    Mt, Ms = Mc @ M_thigh(al), Mc @ M_shin(al, ps)
    it = [("lx", S @ H @ Rz(90.0), "fixed"), ("lxd", S @ H @ Rz(90.0), "fixed"), ("coxa", S @ Mc, "coxa"), ("lx", S @ Mc @ KM, "coxa"), ("lxd", S @ Mc @ KM, "coxa"),
          ("thigh", S @ Mt, "thigh"), ("lx", S @ Mt @ FM, "thigh"), ("lxd", S @ Mt @ FM, "thigh")]
    if side[0] == "F":
        G = S @ Ms @ (FLIP if sy < 0 else np.eye(4))                       # the same claw on both sides: never a mirror image
        it += [(n, G, "shin") for n in ("cshin", "shoe", "mg")] + [(n, G @ Rd(phi), "finger") for n in ("finger", "fcap", "horn", "fpad")]
        it += [(n, S @ Ms @ M, "tool") for n, M in held]                   # tools are mirror images left / right
    else:
        it += [("shin", S @ Ms, "shin"), ("boot", S @ Ms, "shin")]
    return it

BODY = ("tub", "deck", "board", "board2", "pillars", "basket")
MIR = np.diag([1.0, -1.0, 1.0, 1.0])
def docked(skip=()):
    it = []
    if "L" not in skip:
        it += [("duster", M_dock() @ REST, "dockL")]
    if "R" not in skip:
        it += [("mop_leg", MIR @ M_dock() @ REST, "dockR")]
    return it

# ---- nose rail (this set had none; added for the 2026-12-24 tools): on a 7.5 mm pad on the nose wall, under the lid-screw boss
RPAD, RZ0 = 7.5, -2.5
NTP = nt.NT(RL=14.5, ZL=9.0, H=RZ0 - FLOOR, SQ=10.0, NUTX=RPAD - 2.9)   # lock screw 9 up: its driver passes over the nose gripper's finger cap
M_NOSE = Tr(XE + RPAD, 0, RZ0)
NOSE = dict(gripper=("gripper_body", "gservo", "gs_fix", "lockscrew"), scoop=("scoop", "lockscrew"), mop=("mop_chassis", "lockscrew"))
GFING = ("gripper_finger", "gripper_cap", "ghorn", "gs_mov")
def M_gf(ang):                       # the nose gripper's finger group at an opening angle
    return M_NOSE @ Tr(NTP.PX, nt.PY, 0) @ Rz(ang) @ Tr(-NTP.PX, -nt.PY, 0)

def nose_items(tool, ang=0.0):       # each solid is its own group, so the clash check also looks inside the tool
    if not tool:
        return []
    return [(n, M_NOSE, "nose:" + n) for n in NOSE[tool]] + ([(n, M_gf(ang), "nose:" + n) for n in GFING] if tool == "gripper" else [])

def squat_poses(dz):                 # body lowered by dz, feet where they stand
    return {k: ik(k, sole(k) + np.array([0.0, 0.0, dz])) for k in SIDES}

def robot(poses=None, phi=None, held=None, skip=(), body=BODY, nose=None, ang=0.0):
    it = [(n, np.eye(4), "body") for n in body] + nose_items(nose, ang)
    for k in SIDES:
        it += [(n, M, f"{k}:{g}") for n, M, g in leg_items(k, (poses or {}).get(k, DRAWN), (phi or {}).get(k, 0.0), (held or {}).get(k, ()))]
    return it + docked(skip)

def solids():
    s = dict(lx=lx(), lxd=lxd(), mg=mg(), horn=horn(), board=board(BZ), board2=board(B2Z), pillars=pillars(),
             coxa=coxa(), thigh=thigh(), shin=shin(), boot=boot(), cshin=cshin(), shoe=shoe(), finger=finger(), fcap=fcap(), fpad=fpad(),
             duster=duster(), mop_leg=mop_leg(), cloth=cloth(), mlpad=mlpad(), tub=tub(), deck=deck(), basket=basket())
    gf, gm = NTP.gripper_screws()
    s.update(gripper_body=NTP.gripper_body(), gripper_finger=NTP.gripper_finger(), gripper_cap=NTP.gripper_cap(), gservo=NTP.servo(), ghorn=NTP.horn(), gs_fix=gf, gs_mov=gm,
             lockscrew=NTP.lock_screw(), lockrod=NTP.lock_rod(), scoop=NTP.scoop(), mop_chassis=NTP.mop(), mop_pad=NTP.mop_pad(), gbrick=NTP.brick_at(r4.brick()))
    for n in ("brick_r", "brick_y", "brick_b"):
        s[n] = r4.brick()
    return s

# file name -> (solid name, quantity, material, what, print orientation, mirrored for export)
PARTS = [
    ("tub", "tub", 1, "nylon", "chassis lower half: board bay, four hip pockets, both tool holsters, lid-screw bosses, nose tool rail on its pad", "as it stands, floor on the bed; no support (the holsters stand on the bed with the floor, the lid-screw bosses have 45 degree undersides)", False),
    ("lid", "deck", 1, "nylon", "clamps the four hip servos, closes the bay; window for the basket's plug, four lead holes", "flat, top face down", False),
    ("basket", "basket", 1, "nylon", "lift-off basket; its plug drops into the lid's window", "as it stands; the 2 mm plug under the floor needs a brim or 2 mm of support", False),
    ("hip_bracket", "coxa", 4, "nylon", "on the hip servo's two discs; cradle and strap for the knee servo", "on its side (a cradle wall on the bed); support under the far wall and strap", False),
    ("thigh", "thigh", 4, "nylon", "on the knee servo's two discs; sleeve round the foot servo", "open end of the sleeve down; the top and bottom walls start 5 mm up (short support)", False),
    ("shin_rear", "shin", 2, "nylon", "rear shin: fork on the foot servo's discs, stick, peg for the rubber tip", "upside down, fork rings... on its side (one ring face on the bed), support under the other ring", False),
    ("shin_claw", "cshin", 2, "nylon", "front shin, SAME part both sides: fork, pocket for the MG92B, thumb", "back face (pivot-nut wall) on the bed, pocket opening up; support under the fork ring that overhangs", False),
    ("finger", "finger", 2, "nylon", "claw finger, SAME part both sides: yoke on the MG92B's horn and on an M3 pivot screw", "far arm on the bed; support under the horn-side plate", False),
    ("finger_cap", "fcap", 2, "nylon", "cover over the horn arm (carries the finger's torque), one M2", "flat, outer face down", False),
    ("tool_duster_L", "duster", 1, "nylon", "DUSTER (leg): wedge handle and tongue, flat slotted paddle for a microfibre strip; left claw, parks in the left holster", "paddle flat on the bed", False),
    ("tool_mop_leg_R", "mop_leg", 1, "nylon", "MOP_LEG: wedge handle and tongue (mirror-handed), pad plate beside the sole; right claw, parks in the right holster", "plate down", True),
    ("tool_gripper_chassis", "gripper_body", 1, "nylon", "GRIPPER_CHASSIS body: rail shoe, frame for one MG92B (shaft down), fixed jaw", "as fitted, rail slot upright; support under the servo frame", False),
    ("tool_gripper_chassis_finger", "gripper_finger", 1, "nylon", "GRIPPER_CHASSIS moving jaw: plate with the horn pocket, jaw", "plate down (turned over), jaw up", False),
    ("tool_gripper_chassis_cap", "gripper_cap", 1, "nylon", "GRIPPER_CHASSIS cap: clamps the servo horn into the finger's pocket", "flat", False),
    ("tool_scoop", "scoop", 1, "nylon", "SCOOP (chassis): dustpan on the nose rail, floor tilted 10 deg", "as fitted, rail slot upright; support under the floor", False),
    ("tool_mop_chassis", "mop_chassis", 1, "nylon", "MOP_CHASSIS: pad plate on the nose rail, ski tip; hook tape and microfibre pad underneath", "as fitted, plate down", False),
    ("tpu_boot", "boot", 2, "TPU 95A", "rear foot tip, pushes on the peg and snaps in its groove", "open end up", False),
    ("tpu_shoe", "shoe", 2, "TPU 95A", "thumb sock: walking sole and fixed grip face", "open end up (sole on the bed)", False),
    ("tpu_fpad", "fpad", 2, "TPU 95A", "finger sock: moving grip face", "open end up", False),
]
PARTS[5] = ("shin_rear", "shin", 2, "nylon", "rear shin: fork on the foot servo's discs, stick, peg for the rubber tip", "on its side (one ring face on the bed); support under the other ring", False)

GRAMS, CEN = {}, {}
def weigh(s):
    for n, sol in s.items():
        v = sum(k.Volume() for k in sol.solids().vals())
        cn = cq.Shape.centerOfMass(sol.val()) if len(sol.solids().vals()) == 1 else sol.val().Center()
        CEN[n] = np.array([cn.x, cn.y, cn.z])
        GRAMS[n] = v / 1000 * (TPU if n in ("boot", "shoe", "fpad") else NYLON)
    GRAMS.update(lx=SERVO_G, lxd=0.0, mg=MICRO_G, horn=0.0, board=BOARDS_G / 2, board2=BOARDS_G / 2, pillars=PILLARS_G, brick_r=BRICK_G, brick_y=BRICK_G, brick_b=BRICK_G,
                 gservo=MICRO_G, ghorn=0.0, gs_fix=0.0, gs_mov=0.0, lockscrew=0.0, lockrod=0.0, gbrick=BRICK_G, cloth=CLOTH_G, mlpad=PADL_G, mop_pad=PADC_G)

def mass(items, extra=()):
    L_ = [(GRAMS[n], mv(M, CEN[n][None])[0]) for n, M, _ in items] + [(FAST_G + WIRE_G, (0.0, 0.0, 15.0))] + list(extra)
    return r4.com(L_)

def place(s, items):                 # -> [(label, group, solid, lo, hi)]
    out = []
    for i, (n, M, g) in enumerate(items):
        p = tf(s[n], M)
        out.append((f"{g}/{n}", g, p) + bb(p))
    return out

OK_PAIRS = ({"mg", "horn"}, {"gs_fix", "gservo"}, {"ghorn", "gservo"}, {"lockscrew", "lockrod"})         # the spline is inside the horn's hub; the nose gripper's ear screws pass through its servo's (undrilled) ears
def clash(A, B=None, tol=0.5):
    """Volumes shared between placed solids. One list: every pair in different groups. Two lists: every A against every B."""
    bad = []
    pairs = [(a, b) for i, a in enumerate(A) for b in A[i + 1:] if a[1] != b[1]] if B is None else [(a, b) for a in A for b in B]
    for a, b in pairs:
        if {a[0].split("/")[1], b[0].split("/")[1]} in OK_PAIRS:
            continue
        if (a[3] > b[4] - 0.05).any() or (b[3] > a[4] - 0.05).any():
            continue
        v = vol(a[2], b[2])
        if v > tol:
            bad.append((a[0], b[0], round(v, 1)))
    return bad

def sole(side, pose=DRAWN):          # sole middle, chassis coordinates
    sx, sy = SIDES[side]
    p = Tr(XH, YH, 0) @ Rz(pose[0]) @ M_shin(pose[1], pose[2]) @ np.array([SX if side[0] == "F" else 0.0, 0, -TIB, 1.0])
    return np.array([sx * p[0], sy * p[1], p[2]])

def ik(side, foot):                  # sole middle in chassis coordinates -> joint angles (knee above the line hip-foot)
    sx, sy = SIDES[side]
    x, y = sx * foot[0] - XH, sy * foot[1] - YH
    s_ = SX if side[0] == "F" else 0.0
    r, z = math.hypot(x, y) - XK, foot[2] - KZ
    l2, d = math.hypot(s_, TIB), math.hypot(r, z)
    a = math.atan2(z, r) + math.acos((FEM ** 2 + d ** 2 - l2 ** 2) / (2 * FEM * d))
    v = math.atan2(z - FEM * math.sin(a), r - FEM * math.cos(a))
    lean = math.degrees(v - math.atan2(-TIB, s_))
    al = math.degrees(a)
    return math.degrees(math.atan2(y, x)), al, al + 90.0 - lean

# ================================================================ CHECKS
def leg_clear(s, static, pose, phi=0.0, held=(), side="FL", extra=()):
    """One leg in a pose: its groups against each other and against `static` (placed solids)."""
    leg = place(s, [(n, M, g) for n, M, g in leg_items(side, pose, phi, held)] + list(extra))
    bad = []
    for i, a in enumerate(leg):
        for b in leg[i + 1:]:
            if a[1] == b[1]:
                continue
            bad += clash([a], [b])
    return bad + clash(leg, static)

def sweep_range(s, static, base, idx, step, lim, phi=0.0):
    """From the stance, move one joint until something touches; -> (last clear low, last clear high, first clash each way)."""
    res, why = [], []
    for sgn in (-1, 1):
        last, w = base[idx], "limit of the search"
        v = base[idx]
        while abs(v + sgn * step - base[idx]) <= lim:
            v += sgn * step
            p = list(base); p[idx] = v
            bad = leg_clear(s, static, tuple(p), phi)
            if bad:
                w = f"{bad[0][0]} / {bad[0][1]}"
                break
            last = v
        res.append(last); why.append(w)
    return res[0], res[1], why

def slide(s, moving, fixed, direction, travel=45.0, step=3.0):
    """Assembly proof: `moving` (placed solids, in their fitted position) drawn back along `direction`, step by step. -> worst shared volume"""
    d = np.asarray(direction, float) / np.linalg.norm(direction)
    worst = 0.0
    for t in np.arange(0.0, travel + 0.01, step):
        for m in moving:
            p = m.translate(tuple(d * t))
            for f in fixed:
                worst = max(worst, vol(p, f))
    return worst

def driver(M, p, d, against, length=60.0, r=2.0, start=0.3):
    """A screwdriver's path: a cylinder from a screw's head (point p, outward direction d, in the frame M). -> shared volume"""
    d = np.asarray(d, float) / np.linalg.norm(d)
    cyl = cq.Workplane(obj=cq.Solid.makeCylinder(r, length, cq.Vector(*(np.asarray(p, float) + d * start)), cq.Vector(*d)))
    cyl = tf(cyl, M)
    return max([vol(cyl, a) for a in against] + [0.0])

def analysis(s):
    R = {}
    st = place(s, robot())
    static_body = [p for p in st if p[1] == "body" or p[1].startswith("dock")]
    others = [p for p in st if p[1][:2] in ("FR", "RL", "RR")]
    # ---- 1. the drawn stance, everything against everything
    R["stance"] = clash(st)
    same = []
    for i, a in enumerate(st):                                             # also inside each group (servo in its bracket, rubber on its core)
        for b in st[i + 1:]:
            if a[1] == b[1]:
                same += clash([a], [b])
    R["stance_same"] = same
    # ---- 2. joint ranges, front left leg (claw) and rear left leg, one joint at a time from the stance
    stat = static_body + others
    R["hip"] = sweep_range(s, stat, DRAWN, 0, 3.0, 130.0)
    R["hip_free"] = sweep_range(s, [p for p in stat if not p[1].startswith("dock")], DRAWN, 0, 3.0, 130.0)
    R["knee"] = sweep_range(s, stat, DRAWN, 1, 3.0, 130.0)
    R["ankle"] = sweep_range(s, stat, DRAWN, 2, 3.0, 200.0)
    lo = 0.0
    for q in np.arange(5.0, 121.0, 5.0):
        if leg_clear(s, static_body, DRAWN, q):
            break
        lo = q
    R["finger"] = lo
    rl = [p for p in st if p[1][:2] != "RL"]
    def rear_range(idx, lim):
        res = []
        for sgn in (-1, 1):
            last, v = DRAWN[idx], DRAWN[idx]
            while abs(v + sgn * 3.0 - DRAWN[idx]) <= lim:
                v += sgn * 3.0
                p = list(DRAWN); p[idx] = v
                if leg_clear(s, rl, tuple(p), side="RL"):
                    break
                last = v
            res.append(last)
        return res
    R["rear_hip"], R["rear_knee"], R["rear_ankle"] = rear_range(0, 130.0), rear_range(1, 130.0), rear_range(2, 200.0)
    # ---- 3. assembly: every part drawn back along the way it goes in (front left leg, stance pose)
    H = Tr(XH, YH, 0)
    Mc, Mt, Ms = H @ Rz(SPLAY), H @ Rz(SPLAY) @ M_thigh(A0), H @ Rz(SPLAY) @ M_shin(A0, PSI0)
    P = lambda n, M: tf(s[n], M)
    hip = [P("lx", H @ Rz(90)), P("lxd", H @ Rz(90))]
    knee = [P("lx", Mc @ KM), P("lxd", Mc @ KM)]
    foot = [P("lx", Mt @ FM), P("lxd", Mt @ FM)]
    ax = lambda M, v: M[:3, :3] @ np.asarray(v, float)
    A = {}
    A["1 hip servo down into its pocket (lid off)"] = slide(s, hip, [s["tub"]], (0, 0, 1))
    A["2 lid down onto tub and servos"] = slide(s, [s["deck"]], [s["tub"]] + hip, (0, 0, 1), 20.0)
    A["3 hip bracket sideways onto the hip servo's two discs"] = slide(s, [P("coxa", Mc)], [s["tub"], s["deck"]] + hip, ax(Mc, (1, 0, 0)))
    A["4 knee servo into the cradle from the outer end, under the strap"] = slide(s, knee, [P("coxa", Mc), s["deck"]], ax(Mc, (1, 0, 0)))
    A["5 foot servo into the thigh's sleeve from the outer end"] = slide(s, foot, [P("thigh", Mt)], ax(Mt, (1, 0, 0)))
    A["6 thigh (with foot servo) onto the knee servo's two discs"] = slide(s, [P("thigh", Mt)] + foot, [P("coxa", Mc)] + knee, ax(Mt, (1, 0, 0)))
    A["7 claw servo into the shin's pocket from the ledge face"] = slide(s, [s["mg"]], [s["cshin"]], (0, 1, 0), 30.0)
    A["8 finger yoke over the head from outboard (slot passes the spline)"] = slide(s, [s["finger"]], [s["cshin"], s["mg"]], (1, 0, 0), 30.0)
    A["9 horn down onto the spline, cover over the horn"] = max(slide(s, [s["horn"]], [s["finger"], s["cshin"]], (0, 1, 0), 12.0), slide(s, [s["fcap"]], [s["finger"], s["horn"], s["mg"]], (0, 1, 0), 12.0))
    A["10 claw shin up onto the foot servo's two discs"] = slide(s, [P(n, Ms) for n in ("cshin", "mg", "finger", "fcap")], foot + [P("thigh", Mt)], ax(Ms, (0, 0, -1)))
    A["11 rear shin up onto the foot servo's two discs"] = slide(s, [P("shin", Ms)], foot + [P("thigh", Mt)], ax(Ms, (0, 0, -1)))
    A["12 boards and standoffs down into the bay (lid off)"] = slide(s, [s["board"], s["board2"], s["pillars"]], [s["tub"]], (0, 0, 1))
    A["13 basket down onto the lid"] = slide(s, [s["basket"]], [s["deck"], s["tub"]], (0, 0, 1), 30.0)
    R["snap"] = dict(shoe=slide(s, [s["shoe"]], [s["cshin"]], (0, 0, -1), 20.0, 1.0), fpad=slide(s, [s["fpad"]], [s["finger"]], (-math.sin(math.radians(TOE)), 0, -math.cos(math.radians(TOE))), 14.0, 1.0),
                     boot=slide(s, [s["boot"]], [s["shin"]], (0, 0, -1), 12.0, 1.0))
    R["assembly"] = A
    # ---- 4. screwdriver paths (front left leg at the stance, body; what is not yet fitted at that step is left out)
    D = {}
    tubdeck = [s["tub"], s["deck"]]
    cox = P("coxa", Mc)
    th = P("thigh", Mt)
    csh = [P(n, Ms) for n in ("cshin", "mg")]
    fing = [P(n, Ms) for n in ("finger", "fcap")]
    disc = [(DISC_PCD * math.cos(math.radians(45 + 90 * k)), DISC_PCD * math.sin(math.radians(45 + 90 * k))) for k in range(4)]
    D["hip disc, top, 4 x M2 (before the knee servo)"] = max(driver(Mc, (x, y, ZT1 - 1.8), (0, 0, 1), [cox] + tubdeck + hip) for x, y in disc)
    D["hip disc, underneath, 4 x M2"] = max(driver(Mc, (x, y, ZB0 + 1.8), (0, 0, -1), [cox] + tubdeck + hip) for x, y in disc)
    D["knee servo case, 4 x M2 through the cradle walls"] = max(driver(Mc, (XK - dx, sy * PW, KZ), (0, sy, 0), [cox] + tubdeck + knee) for dx in CASE_DX for sy in (1, -1))
    D["knee discs, 8 x M2"] = max(driver(Mt, (x, sy * PY1, z), (0, sy, 0), [cox, th] + knee + tubdeck) for x, z in disc for sy in (1, -1))
    D["foot servo case, 4 x M2 through the thigh"] = max(driver(Mt, (FEM - dx, sy * PY1, 0), (0, sy, 0), [cox, th] + foot) for dx in CASE_DX for sy in (1, -1))
    D["ankle discs, 8 x M2"] = max(driver(Ms, (x, sy * PY1, z), (0, sy, 0), [th] + csh + fing + foot) for x, z in disc for sy in (1, -1))
    D["hip servo case, outer wall, 2 x M2 per servo"] = max(driver(np.eye(4), (XE, sy * (YIN + 12.0), z), (1, 0, 0), tubdeck + hip) for z in (8.0, 24.0) for sy in (1, -1))
    D["hip servo case, bay wall, 2 x M2 per servo (boards out; 45 mm path: stubby driver or L key)"] = max(
        driver(np.eye(4), (XI, sy * (YIN + 12.0), z), (-1, 0, 0), [s["tub"]] + hip, length=45.0) for z in (8.0, 24.0) for sy in (1, -1))
    D["lid, 4 x M3 countersunk"] = max(driver(np.eye(4), (x, y, DZ1), (0, 0, 1), tubdeck + [p[2] for p in st if "coxa" in p[1] or "thigh" in p[1]]) for x, y in TOPS)
    D["boards: M3 from below into the standoffs, M3 from above (lid off)"] = max([driver(np.eye(4), (x, y, ZF0), (0, 0, -1), [s["tub"]]) for x, y in POSTS] +
                                                                              [driver(np.eye(4), (x, y, B2Z + 1.6), (0, 0, 1), [s["tub"], s["board2"]]) for x, y in POSTS])
    D["claw servo ears, 2 x M2 (before the finger; 3 mm driver shaft, the lower one passes 0.35 mm from the servo's casing)"] = max(driver(Ms, (0, HYT + mET, z), (0, 1, 0), csh, r=1.5) for z in EARZ)
    R["dbg"] = [[round(driver(Ms, (0, HYT + mET, z), (0, 1, 0), [a]), 2) for a in csh] for z in EARZ]
    D["finger pivot, M3 from the back"] = driver(Ms, (0, YF0, PZ), (0, -1, 0), csh + fing)
    D["finger cover, M2"] = driver(Ms, (CAPX, YC1, CAPZ), (0, 1, 0), csh + fing)
    D["horn screw through the cover"] = driver(Ms, (0, YA1 + 2.5, PZ), (0, 1, 0), csh + fing, r=1.5)
    R["driver"] = D
    # ---- 5. grip: a brick between thumb and finger
    brick = tf(s["brick_r"], Tr(TFX + 8.0, 0, -TIB + 0.3) @ Rz(90.0))
    f = lambda q: vol(tf(s["fpad"], Rd(q)), brick) + vol(tf(s["finger"], Rd(q)), brick) > 0.05
    lo_, hi_ = 0.0, 80.0
    for _ in range(11):
        m = (lo_ + hi_) / 2
        lo_, hi_ = (m, hi_) if f(m) else (lo_, m)
    R["phi_brick"] = hi_
    R["brick_vs_claw"] = vol(s["cshin"], brick) + vol(s["shoe"], brick)
    # ---- 6. pick to basket: front left claw, brick held, body shifted
    BR = ("brick_r", Tr(TFX + 8.0, 0, -TIB + 0.3) @ Rz(90.0))
    poses = []
    for a, b in zip(PICK, PICK[1:]):
        poses += [tuple(np.array(a) + (np.array(b) - np.array(a)) * t) for t in (0.0, 0.5)]
    poses.append(PICK[-1])
    stat_nofl = static_body + others
    pk = []
    for i, p in enumerate(poses):
        bad = leg_clear(s, stat_nofl, p, R["phi_brick"], held=(BR,))
        if i == 0:                                                         # on the floor the brick and sole touch the floor, nothing else to see
            bad = [b for b in bad]
        pk.append((tuple(round(float(v), 1) for v in p), bad[:2]))
    R["pick"] = pk
    R["drop_open"] = leg_clear(s, stat_nofl, PICK[-1], 60.0)
    # balance on the other three feet (their re-posing under the body shift is not in the centre of mass; see the report)
    feet = [sole(k)[:2] for k in ("FR", "RL", "RR")]
    cms = [mass(robot(poses=dict(FL=p), held=dict(FL=(BR,))), extra=[(FULL_G, (0.0, 0.0, DZ1 + 15.0))])[1][:2] for p in poses]
    best = None
    for dx in np.arange(-30.0, 1.0, 2.0):
        for dy in np.arange(-30.0, 1.0, 2.0):
            mn = min(r4.balance_margin(cm + [dx, dy], feet) for cm in cms)
            if mn >= 15.0 and (best is None or math.hypot(dx, dy) < math.hypot(*best[1])):
                best = (mn, (float(dx), float(dy)))
    if best is None:
        best = (min(r4.balance_margin(cm + [-30.0, -30.0], feet) for cm in cms), (-30.0, -30.0))
    R["balance0"] = min(r4.balance_margin(cm, feet) for cm in cms)
    R["balance"] = best
    reach = {}
    for k in ("FR", "RL", "RR"):
        try:
            reach[k] = [round(v, 1) for v in ik(k, sole(k) - np.array([best[1][0], best[1][1], 0.0]))]
        except ValueError:
            reach[k] = None
    R["shift_poses"] = reach
    R["shift_clear"] = {k: (leg_clear(s, static_body, tuple(v), side=k)[:2] if v else "out of reach") for k, v in reach.items()}
    # ---- 7. tool swap: the hip turns the held tool into the holster
    T_L = [("duster", np.eye(4))]
    T_R = [("mop_leg", np.eye(4))]
    nodock = [p for p in st if p[1] == "body"]
    dk = {}
    for side, tools, oth in (("FL", T_L, "dockR"), ("FR", T_R, "dockL")):
        rows = []
        for dth in (40.0, 30.0, 20.0, 15.0, 10.0, 6.0, 3.0, 1.0, 0.0):
            bad = leg_clear(s, nodock, (THD - dth, AD, 90.0 + AD), PHI_T, held=tools, side=side)
            rows.append((dth, bad[:2]))
        dk[side] = rows
    R["dock"] = dk
    # lowered onto the sill, finger open, thumb drawn back 3.5 mm inboard (knee and ankle), then lifted clear
    rel = {}
    for side, tool_items in (("FL", [p for p in st if p[1] == "dockL"]), ("FR", [p for p in st if p[1] == "dockR"])):
        sgn = SIDES[side][1]
        low = leg_items(side, (THD, AD, 90.0 + AD), 45.0)
        Mlow = Tr(0, 0, -(DROP + FIT))
        a = place(s, [(n, Mlow @ M, g) for n, M, g in low if g in ("shin", "finger")])
        rel[side + " lowered, finger open 45"] = clash(a, nodock + tool_items)[:2]
        c2 = math.cos(math.radians(THD)); s2 = math.sin(math.radians(THD))
        back = Tr(-3.5 * c2, -3.5 * s2 * sgn, -(DROP + FIT))
        a = place(s, [(n, back @ M, g) for n, M, g in low if g in ("shin", "finger")])
        rel[side + " drawn back 3.5 mm"] = clash(a, nodock + tool_items)[:2]
        for up in (5.0, 10.0, 20.0):
            a = place(s, [(n, Tr(0, 0, up) @ back @ M, g) for n, M, g in low if g in ("shin", "finger")])
            rel[side + f" lifted {up:.0f} mm"] = clash(a, nodock + tool_items)[:2]
    R["release"] = rel
    # tool held: handle against the claw
    hb = []
    for n in ("duster", "mop_leg"):
        for m, M in (("cshin", np.eye(4)), ("shoe", np.eye(4)), ("finger", Rd(PHI_T)), ("fpad", Rd(PHI_T)), ("fcap", Rd(PHI_T)), ("mg", np.eye(4))):
            v = vol(s[n], tf(s[m], M))
            vm = vol(s[n].mirror("XZ"), tf(s[m], M))                       # the mirror-image tool in the same (unmirrored) claw
            if max(v, vm) > 0.3:
                hb.append((n, m, round(max(v, vm), 2)))
    R["held"] = hb
    # ---- 8. the nose rail's three tools (2026-12-24), each fitted: walking stance and squat stance (body SQ lower, feet where they stand)
    SQ = NTP.SQ
    sq = squat_poses(SQ)
    R["squat_pose"] = [round(float(v), 1) for v in sq["FL"]]
    stq = place(s, robot(poses=sq))
    R["squat"] = clash(stq)
    legs_w = [p for p in st if ":" in p[1]]
    legs_q = [p for p in stq if ":" in p[1]]
    rod = place(s, [("lockrod", M_NOSE, "rod")])
    NR = {}
    for tool, work in (("gripper", "squat"), ("scoop", "squat"), ("mop", "walk")):
        N = place(s, nose_items(tool))
        r = dict(work=work)
        r["clash"] = clash(N) + clash(N, static_body + legs_w)
        r["clash_squat"] = clash(N, legs_q)
        r["lock"] = clash(rod, [q for q in N if "lockscrew" not in q[0]] + static_body + legs_w, tol=0.05)
        zmin = min(q[3][2] for q in N)
        r["floor_walk"], r["floor_squat"] = zmin - FLOOR, zmin - FLOOR - SQ
        lo, hi, why = sweep_range(s, static_body + others + N, DRAWN, 0, 3.0, 130.0)
        r["hip_walk"] = (lo, hi, why)
        r["ok"] = not (r["clash"] or r["lock"] or (work == "squat" and r["clash_squat"])) and r["floor_" + work] > -0.01
        NR[tool] = r
    R["nose"] = NR
    GC = NTP.grip_check(r4.brick())
    Bk = place(s, [("gbrick", M_NOSE, "brick")])
    Nop = place(s, nose_items("gripper", GC["open"]))
    GC["brick_robot"] = clash(Bk, static_body + legs_q, tol=0.05)
    GC["open_robot"] = clash(Nop, static_body + legs_q + legs_w)
    GC["brick_floor"] = float(Bk[0][3][2] - FLOOR - SQ)
    GC["ok"] = bool(GC["gap_open"] >= 35.0 and not GC["brick_robot"] and not GC["open_robot"] and GC["brick_in_body"] < 0.05 and abs(GC["brick_floor"]) < 0.01)
    R["grip_nose"] = GC
    Ns = place(s, nose_items("scoop"))
    oth_q = [p for p in stq if p[1][:2] in ("FR", "RL", "RR")]
    SWP = []
    for ty in (30.0, 25.0, 20.0):                                          # the left claw's sole sweeps a crumb across the outer third of the pan's mouth (further in the hip bracket meets the tub)
        tx = XE + RPAD + nt.SCD + 16.0
        try:
            ps = ik("FL", (tx, ty, FLOOR + SQ + 1.0))
            SWP.append((ty, round(ps[0]), leg_clear(s, static_body + oth_q + Ns, ps)[:2]))
        except ValueError:
            SWP.append((ty, None, ["out of reach"]))
    R["sweep"] = SWP
    R["scoop_lip"] = NR["scoop"]["floor_squat"]
    R["mop_plate"] = float(min(q[3][2] for q in place(s, [("mop_chassis", M_NOSE, "m")])) - FLOOR)
    HELD = {}                                                              # leg tools held in the stance, against the robot and each nose tool
    nd = [p for p in st if p[1] == "body"]
    for side, tname in (("FL", "duster"), ("FR", "mop_leg")):
        oth = [p for p in st if ":" in p[1] and p[1][:2] != side]
        h = leg_clear(s, nd + oth, DRAWN, PHI_T, held=[(tname, np.eye(4))], side=side)
        for tool in NOSE:
            h += clash(place(s, leg_items(side, DRAWN, PHI_T, [(tname, np.eye(4))])), place(s, nose_items(tool)))
        HELD[tname] = h[:3]
    R["held_stance"] = HELD
    R["tool_floor"] = {n: float(bb(s[n])[0][2] + TIB) for n in ("duster", "mop_leg", "mlpad")}
    return R

PICK = [(45.0, A0, PSI0), (45.0, 30.0, 85.0), (43.0, 60.0, 65.0), (40.0, 85.0, 35.0), (38.0, 92.0, 0.0), (36.0, 91.0, -40.0), (36.0, 90.0, -70.0), (36.0, 90.0, -97.0)]
FULL_G = 0.0                         # set below: a full basket of bricks

def report(s, R, vols):
    out = []
    P = out.append
    g_print = sum(GRAMS[sn] * q for _, sn, q, mat, *_ in PARTS)
    n_print = sum(q for _, _, q, *_ in PARTS)
    g_empty, cm = mass(robot())
    st_pts = np.array([sole(k) for k in SIDES])
    ext_lo, ext_hi = np.array([1e9] * 3), -np.array([1e9] * 3)
    for lab, g, sol, lo, hi in place(s, robot()):
        ext_lo, ext_hi = np.minimum(ext_lo, lo), np.maximum(ext_hi, hi)
    size = ext_hi - ext_lo
    P(f"overall standing   {size[0]:.0f} x {size[1]:.0f} x {ext_hi[2] - FLOOR:.0f} mm (duster and leg mop docked, basket on, no nose tool; the nose gripper adds {NTP.PX + nt.JAW1 + 2.0 - 7.0:.0f} mm in front)")
    P(f"chassis            {2 * XE + 14:.0f} x {2 * (YH + OFF):.0f} mm over the hip servos and the lid-screw bosses, {DZ1 - ZB0:.1f} high; stance {np.ptp(st_pts[:, 0]):.0f} x {np.ptp(st_pts[:, 1]):.0f} mm")
    P(f"belly              {ZB0 - FLOOR:.1f} mm under the hip brackets, {ZF0 - FLOOR:.1f} under the bay; body top (lid) {DZ1 - FLOOR:.1f}; basket rim {RIM - FLOOR:.1f}; leg top (strap) {ZS1 - FLOOR:.1f}")
    P(f"printed            {g_print:.0f} g in {n_print} pieces ({len(PARTS)} different files), solid density")
    P(f"servos             12 x LX-16A ({12 * SERVO_G:.0f} g) + 2 x MG92B ({2 * MICRO_G:.1f} g)")
    P(f"mass               {g_empty:.0f} g empty (prints {g_print:.0f}, servos {12 * SERVO_G + 2 * MICRO_G:.0f}, boards {BOARDS_G:.0f} ASSUMED, standoffs {PILLARS_G:.0f}, screws {FAST_G:.0f} and leads {WIRE_G:.0f} ASSUMED); no battery")
    ml = vols["basket_ml"]
    bricks = int(ml * 0.45 / 5.73)
    P(f"basket             inside {2 * (HXB - WT):.0f} x {2 * (HWB - WT):.0f} x {RIM - DZ1 - WT:.1f} mm (scalloped round the hips), {ml:.0f} ml, about {bricks} loose 2x4 bricks (volume x 0.45 / 5.73 ml), {bricks * BRICK_G:.0f} g; lifts off by hand")
    full = g_empty + bricks * BRICK_G
    arm_r, arm_f = FEM * math.cos(math.radians(A0)), FEM * math.cos(math.radians(A0)) + SX
    for label, m in (("empty", g_empty), ("full basket", full)):
        P(f"knee torque        {label}: trot (two feet down) {m / 2000 * arm_r / 10:.2f} kg.cm rear, {m / 2000 * arm_f / 10:.2f} front, of {STALL:.0f} stall = {m / 2000 * arm_r / 10 / STALL * 100:.0f} %; three feet down {m / 3000 * arm_r / 10:.2f}")
    P(f"ankle torque       trot, full basket: {full / 2000 * abs(SX) / 10:.2f} kg.cm front (sole {abs(SX):.1f} mm inboard of the ankle axis), 0 rear with the shin plumb; "
      f"shin leaning 20 degrees: {full / 2000 * TIB * math.sin(math.radians(20)) / 10:.2f} kg.cm = {full / 2000 * TIB * math.sin(math.radians(20)) / 10 / STALL * 100:.0f} % of stall")
    grip = MTQ / (math.hypot(F0[0], F0[1] - PZ) / 10) * 1000
    P(f"claw               pad {math.hypot(F0[0], F0[1] - PZ):.0f} mm from the pivot: about {grip:.0f} g of pinch at {MTQ:.0f} kg.cm stall; closes on a brick at phi {R['phi_brick']:.1f} deg (brick into thumb: {R['brick_vs_claw']:.2f} mm3); opens to {R['finger']:.0f} deg clear")
    P("")
    P(f"clashes, drawn stance, all parts of the robot incl. servos, boards, docked tools: {R['stance'] if R['stance'] else 'none'}")
    P(f"clashes inside groups (servo in bracket, rubber on core, board in bay): {R['stance_same'] if R['stance_same'] else 'none'}")
    for k, lab in (("hip", "hip swing  (front, claw)"), ("knee", "knee range (front, claw)"), ("ankle", "ankle range (front, claw)")):
        lo, hi, why = R[k]
        P(f"{lab:26s} {lo:.0f} .. {hi:.0f} deg, 3 deg steps, stops at: {why[0]} | {why[1]}")
    P(f"hip swing, tools out of their holsters: {R['hip_free'][0]:.0f} .. {R['hip_free'][1]:.0f} deg, stops at: {R['hip_free'][2][0]} | {R['hip_free'][2][1]}")
    P(f"rear leg                   hip {R['rear_hip'][0]:.0f} .. {R['rear_hip'][1]:.0f}, knee {R['rear_knee'][0]:.0f} .. {R['rear_knee'][1]:.0f}, ankle {R['rear_ankle'][0]:.0f} .. {R['rear_ankle'][1]:.0f} deg")
    P("")
    P("assembly, each part drawn back along the way it goes in (worst shared volume on the way, mm3):")
    for k, v in R["assembly"].items():
        P(f"  {k}: {v:.2f} {'ok' if v < 0.5 else 'BLOCKED'}")
    P(f"  rubber parts pushed on (TPU stretches over its snap bead; shared volume on the way = the bead, mm3): {R['snap']}")
    P("screwdriver paths (4 mm cylinder, 60 mm long, from each screw head; shared volume mm3):")
    for k, v in R["driver"].items():
        P(f"  {k}: {v:.2f} {'ok' if v < 0.5 else 'BLOCKED'}")
    P("")
    P("pick to basket, front left claw holding a brick (theta, alpha, psi): clashes")
    for p, bad in R["pick"]:
        P(f"  {p}: {bad if bad else 'clear'}")
    P(f"  finger opened 60 deg over the basket: {R['drop_open'][:2] if R['drop_open'] else 'clear'}")
    mn, sh = R["balance"]
    P(f"  balance on the other three feet with a full basket: body shift ({sh[0]:.0f}, {sh[1]:.0f}) mm, smallest margin {mn:.1f} mm over the path")
    P(f"  the three standing legs at that shift (theta, alpha, psi): {R['shift_poses']}; clashes {R['shift_clear']}")
    P("")
    P(f"tool swap, hip turning the held tool into the holster (degrees still to go: clashes), thigh {AD:.0f}, hip ends at {THD:.0f}:")
    for side in ("FL", "FR"):
        P(f"  {side}: " + "; ".join(f"{d:.0f}: {'clear' if not b else b}" for d, b in R["dock"][side]))
    for k, v in R["release"].items():
        P(f"  {k}: {'clear' if not v else v}")
    P(f"  tool in the claw (either hand) against the claw's parts: {R['held'] if R['held'] else 'no overlap'}")
    P(f"  slot fit {FIT} mm per side, lead-in {LEAD} mm per side over {MOUTH} mm; the path is an arc round the hip axis by construction (error = servo resolution: "
      f"0.24 deg = {math.radians(0.24) * RT:.2f} mm at {RT:.0f} mm, plus backlash, not measured)")
    P("")
    GC, NR = R["grip_nose"], R["nose"]
    P(f"TOOL SET of 2026-12-24. Squat stance = body {NTP.SQ:.0f} mm lower, feet where they stand (front leg theta, alpha, psi = {R['squat_pose']}); clashes in it: {R['squat'] if R['squat'] else 'none'}")
    names = dict(gripper="gripper_chassis", scoop="scoop", mop="mop_chassis")
    for k, r in NR.items():
        P(f"  {names[k]:16s} works in the {r['work']} stance; clashes walking: {r['clash'] if r['clash'] else 'none'}; squatting: {r['clash_squat'] if r['clash_squat'] else 'none'}; "
          f"lock screw's driver: {'free' if not r['lock'] else r['lock']}; lowest point {r['floor_walk']:.1f} mm above the floor walking, {r['floor_squat']:.1f} squatting; "
          f"front hip swing with it on {r['hip_walk'][0]:.0f} .. {r['hip_walk'][1]:.0f} deg -> {'ok' if r['ok'] else 'FAILED'}")
    P(f"  gripper_chassis  one MG92B, shaft down: closes on a 2x4 brick on the floor at {GC['closed']:.1f} deg, opens to {GC['open']:.0f} deg = {GC['gap_open']:.1f} mm between the jaws (35 needed), shuts to {GC['shut']:.0f} deg; "
          f"brick against the robot: {GC['brick_robot'] if GC['brick_robot'] else 'clear'}; open jaw against the robot: {GC['open_robot'] if GC['open_robot'] else 'clear'}; pinch about {GC['pinch']:.1f} N at 2.0 kg.cm -> {'ok' if GC['ok'] else 'FAILED'}")
    lw, bw, dp, wh = NTP.scoop_inside()
    P(f"  scoop            pan {lw:.0f} mm wide at the lip, {bw:.0f} at the back, {dp:.0f} deep; lip {R['scoop_lip']:.1f} mm above the floor squatting; left sole sweeping across its mouth (y, hip deg, clashes): "
      + "; ".join(f"{y:.0f}: {th}: {'clear' if not b else b}" for y, th, b in R["sweep"]))
    P(f"  mop_chassis      plate {2 * nt.MPW:.0f} x {nt.MP1 - max(nt.MP0, NTP.NECK_X + 0.3):.0f} mm, underside {R['mop_plate']:.1f} mm above the floor walking = the pad's thickness (ASSUMED {PAD_T:.0f} mm). Do NOT squat with it on.")
    P(f"  duster / mop_leg held in the stance against the robot and each nose tool: {R['held_stance']}")
    P(f"  duster paddle {R['tool_floor']['duster']:.1f} mm above the floor with the sole down, tip {abs(DU0) - JW:.0f} mm beyond the claw (cloth tail 24 more); mop_leg pad underside {R['tool_floor']['mlpad']:.1f} mm from the floor (level with the sole)")
    gt = {k: sum(GRAMS[n] for n in NOSE[k]) + (sum(GRAMS[n] for n in GFING) if k == "gripper" else 0.0) + (PADC_G if k == "mop" else 0.0) for k in NOSE}
    soft = [(CLOTH_G, mv(M_dock() @ REST, [(8.0, DU0, HT0)])[0]), (PADL_G, mv(MIR @ M_dock() @ REST, [(2.0, -MPY0, -TIB)])[0])]
    gh, cmh = mass(robot(nose="gripper"), extra=soft + [(bricks * BRICK_G, (0.0, 0.0, DZ1 + 15.0))])
    share = 0.5 + cmh[0] / np.ptp(st_pts[:, 0])
    kh = gh / 1000 * share * arm_f / 10
    P(f"  nose tools: gripper_chassis {gt['gripper']:.1f} g with its MG92B, scoop {gt['scoop']:.1f} g, mop_chassis {gt['mop']:.1f} g with pad; duster {GRAMS['duster'] + CLOTH_G:.1f} g, mop_leg {GRAMS['mop_leg'] + PADL_G:.1f} g with cloth / pad (soft parts ASSUMED)")
    P(f"  heaviest set-up (nose gripper + duster + leg mop + full basket): {gh:.0f} g, centre of mass {cmh[0]:+.1f} mm ahead of the middle, a front foot carries {share * 100:.0f} % in a trot: "
      f"front knee {kh:.2f} kg.cm = {kh / STALL * 100:.0f} % of {STALL:.0f} stall")
    return out, dict(nose_g=gt, heavy=gh, share=share, knee_heavy=kh, g_print=g_print, n_print=n_print, g_empty=g_empty, size=size, top=ext_hi[2] - FLOOR, ml=ml, bricks=bricks, full=full, stance=(np.ptp(st_pts[:, 0]), np.ptp(st_pts[:, 1])),
                     knee=full / 2000 * arm_r / 10, ankle=full / 2000 * abs(SX) / 10)

def COMPARE(N, R):
    return [
        "Numbers for `claw_basket_lx16a` are read from its PARTS.md as it stood when this set was generated (same servo, stock stacked-knee chassis).\n",
        "| | mini_lx16a | claw_basket_lx16a |",
        "|---|---|---|",
        f"| Standing size | {N['size'][0]:.0f} x {N['size'][1]:.0f} x {N['top']:.0f} mm | 279 x 229 x 102 mm |",
        f"| Mass, no battery | {N['g_empty']:.0f} g | 1224 g |",
        f"| Printed | {N['g_print']:.0f} g, {N['n_print']} pieces | 412 g, 31 pieces |",
        f"| Basket | {N['ml']:.0f} ml, {N['bricks']} bricks | 212 ml, 16 bricks |",
        f"| Knee torque, trot, full | {N['knee']:.1f} kg.cm of 17 | 3.6 kg.cm of 17 |",
        "| Tool change | leg tools by itself: hip turns the tool into a holster; nose tools by hand | by hand |",
        "",
        "On this servo the two end up close, as expected: twelve LX-16A are two thirds of the mass either way, the 100 mm boards and two 25 mm hip pockets fix the body length,",
        "and a 45 mm servo lying along the thigh fixes the leg. What the mini buys here is a narrower body (hip axes 72 mm apart, not 84), a shorter leg (thigh 54, shin 74.5, not 56 and 80),",
        "about a quarter less plastic, and tool changing by itself; what it costs is a third of the basket and a belly 10 mm lower.",
    ]

def check_part(name, sol):
    v = sol.val()
    n = len(sol.solids().vals())
    return n == 1 and v.isValid() and v.Volume() > 0, n, v.Volume()

if __name__ == "__main__":
    chk = "check" in sys.argv
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 16
    s = solids()
    weigh(s)
    inner = plan(WT, DZ1 + WT, RIM)
    vols = dict(basket_ml=inner.val().Volume() / 1000)
    FULL_G = int(vols["basket_ml"] * 0.45 / 5.73) * BRICK_G
    print("parts (one valid solid each?):")
    allok = True
    for fn, sn, q, mat, what, how, mir in PARTS:
        ok, n, v = check_part(fn, s[sn])
        lo, hi = bb(s[sn])
        allok &= ok
        print(f"  {fn:14s} x{q}  {mat:8s} {GRAMS[sn]:6.1f} g each  {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2] - lo[2]:.0f} mm  solids {n}  {'ok' if ok else 'NOT OK'}")
    key = hashlib.md5(open(os.path.abspath(__file__)).read().split("def report(")[0].encode()).hexdigest()
    cache = os.path.join(TMP, f"{PRE}_analysis.json")
    R = json.load(open(cache)) if os.path.exists(cache) else {}
    if R.get("key") != key or "fresh" in sys.argv:
        R = analysis(s)
        R["key"] = key
        json.dump(R, open(cache, "w"), default=lambda o: float(o) if isinstance(o, (np.floating,)) else str(o))
        R = json.load(open(cache))
    lines, N = report(s, R, vols)
    print("\n".join(lines)); print("ear", EAR, "dbg", R.get("dbg"), "balance without shift", R.get("balance0"))
    if chk:
        raise SystemExit
    import finish
    finish.run(sys.modules[__name__], s, R, lines, N, spp)
