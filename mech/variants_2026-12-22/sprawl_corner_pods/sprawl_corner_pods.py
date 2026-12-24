"""Round 2 variant "bolt-on leg pods" (2026-12-22): chassis + leg CONCEPT. FOR REVIEW ONLY, nothing is fitted or ordered.

The one idea: the chassis is a plain box for the two boards and a future battery, and each leg is a self-contained
unit. A printed POD holds the hip servo and carries the whole leg; it sits on a corner of the box, pointing out of
the corner at 45 degrees, and is held by two long bolts and one bus plug. One pod design fits all four corners
(pure rotation, no mirrored hand), so all four legs are the same part set.

Servo orientations (all Hiwonder LX-16A / HX-20L, sizes and assumptions from chassis_concept.py):
  hip    lies flat in the pod, shaft vertical at the outer end, long axis along the corner's diagonal.
  knee   LIES ON ITS SIDE along the thigh (shaft level, across the leg, at the inner end). Its case is the thigh.
         Its two discs are bolted to the hip bracket's cheeks; the case swings.
  foot   STANDS ON END in the baseline's sleeve, shaft level at the top, long end down; the sleeve continues into
         the shin. Its two discs are bolted to a fork that is screwed to the outer end of the knee servo's case.

Printed parts: 5 different, 17 pieces.
  box    floor, four walls, four board posts, nose with the tool rail. At every corner two lower ears (with nut
         slots) and two upper ears, one pair on each wall, and an open-topped notch for the bus lead.
  pod    a sleeve round the inner 22 mm of the hip servo (five faces, as the baseline's tub pocket) with a V-shaped
         back that seats on the box corner. Two lugs at the bottom and two at the top carry the bolts.
  coxa   hip-to-knee bracket: two arms on the hip servo's discs, two cheeks on the knee servo's discs.
  link   knee-to-foot bracket: end plate and strap on the outer end of the knee servo's case, fork to the ankle.
  shin   foot piece: the BASELINE part, unchanged (sleeve, leg, tool rail, push-on rubber tip).

Fixing of a pod: it slides in along the diagonal between the lower and upper ears until its V back meets the two
walls. Two M3 x 45 bolts go down through upper ear, pod lugs and lower ear into nuts held in slots in the lower
ears. The pod is clamped like a corner post between the ears. Load path: the leg's lifting moment is a push-pull
pair between the upper and lower ears (38 mm apart), the hip's turning moment is carried by the two bolts (27 mm
apart), and the push along the diagonal goes straight from the V back into both walls.

ASSUMED, as in the baseline: case height HC, shaft offset OFF, disc size, EVERY screw position in a servo case, and
that a servo case can carry leg loads. Also ASSUMED here: where the hip servo's bus socket is (the plug is drawn as
a placeholder block at the corner notch), the battery (placeholder block), bolt weight. Leads are not drawn.

Frames. Robot: X forward, Y left. Heights in all solids are leg-frame heights: z = 0 is the underside of the hip
servo's case; pictures put the floor at 0. Pod / leg frame: x outward along the leg, hip axis = z axis; the box
corner is at x = -XHP. Thigh frame: u along the knee servo from the knee axis, v up. Shin frame: ankle axis at 0,
leg along -z. Knee angle a = knee servo's long axis above level. Ankle angle psi = shin measured from the knee
servo's axis: 90 = square to it, larger = folded under the thigh.
Run: SHELL_TMP=<dir> uv run -q --with cadquery --with mitsuba --with numpy --with scipy --with pillow python sprawl_corner_pods.py [spp] [check]
  -> sprawl_corner_pods.png, step/*.step"""
import sys, os, math
import numpy as np
import cadquery as cq
from scipy.spatial import ConvexHull
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "chassis_concept"))
sys.path.insert(0, os.path.join(HERE, "..", "..", "gripper_concept"))
import chassis_concept as cc         # baseline constants, helpers and the baseline foot piece; importing builds nothing
from chassis_concept import box, rbox, zc, yc, xc, lc, L, W, HC, OFF, HG, HR, c, ARM0, ZT0, ZT1, ZB0, ZB1, HY, RAIL_D, RAIL_F
TMP = lc.TMP
SLUG = "sprawl_corner_pods"
R2 = math.sqrt(2.0)

# ---- box ----
WALL, FT = 2.5, 2.5                  # box walls and floor
XB, YB = 50.5, 30.5                  # half size of the board bay (board 100 x 60 + 0.5 all round)
XE, YE = XB + WALL, YB + WALL        # outer faces of the box
ZF0 = ZB0                            # belly: level with the underside of the hip brackets (-8.5)
ZF1 = ZF0 + FT
BZ, PILLAR = 12.5, 22.0              # underside of the main board (18 mm bay for the battery under it); gap between the boards
B2Z = BZ + 1.6 + PILLAR              # underside of the second board
POSTS = [(sx * 46.0, sy * 26.0) for sx in (1, -1) for sy in (1, -1)]      # board holes, 92 x 52 mm
NW, NX = 11.0, XE + 7.0              # nose: half width, front face
BATT = (70.0, 33.0, 15.0)            # PLACEHOLDER battery; slides in through a door in the back wall
# ---- pod and its fixing ----
PT, BW = 2.5, 2.5                    # pod walls / floor / roof, and its back wall at the corner
XHP = (L - OFF) + c + BW             # hip axis from the box corner, along the diagonal (37.0)
X1 = -12.5                           # the pod ends here: the 10 mm servo discs and the bracket arms turn beyond it
PW = W / 2 + c + PT                  # pod half width
PZ0, PZ1 = -c - PT, HC + c + PT      # pod underside and top
ZTOP = PZ1 + 3.0                     # top of the box walls = top of the upper ears
ES, EN = 14.0, 5.5                   # bolt position: along the wall from the corner, and out from the wall
ER, CR = 6.5, 5.0                    # radius of the box ears, radius of the pod lugs
BAND = 9.0                           # height of the pod's lower and upper lug bands (the bolt is bare between them)
BOLT_G = 2.9                         # ASSUMED: one M3 x 45 steel bolt with its nut, grams
HXR, HYR = XE + XHP / R2, YE + XHP / R2      # hip axes in the robot frame
# ---- leg ----
TC = 3.0                             # cheek thickness
COXA = 35.0                          # hip axis -> knee axis (the two 16.5 mm corner sweeps pass 2 mm apart)
KZ = HC / 2                          # knee axis at half the hip servo's height: the hip bracket is the same top and bottom
DU, DV = 60.0, 20.0                  # ankle axis in the thigh frame: along the knee servo, and BELOW its centre line
A = 39.0                             # drawn pose: knee servo this far above level, shin vertical
PSI0 = 90.0 + A
PY0, PY1 = HY + ARM0, HY + ARM0 + TC # cheeks, outside the discs
XB0, XB1 = 13.5, 19.0                # cross bars of the hip bracket
XC0, XWING = 17.5, 24.0              # back edge of the cheeks; the bars' wings reach this far along them
TP, TS = 3.0, 3.0                    # knee-to-foot bracket: end plate, top strap
U0, U1 = L - OFF + c, L - OFF + c + TP
V0, V1 = -W / 2, W / 2 + c + TS
TIB = cc.TIB                         # ankle -> floor: the baseline foot piece
BALL = 8.5                           # radius of the rubber tip
FEM = math.hypot(DU, DV)
XA = COXA + DU * math.cos(math.radians(A)) + DV * math.sin(math.radians(A))
ZA = KZ + DU * math.sin(math.radians(A)) - DV * math.cos(math.radians(A))
FLOOR = ZA - TIB
NYLON = 1.01                         # g/cm3, as the baseline
TROT_KG, RATED = 0.55, 17.0          # 1.1 kg robot on two feet; servo rating at 6 V, kg.cm
STEEL = "#8d9095"

# ---------------------------------------------------------------- matrices and small helpers
def Rz(deg):
    a = math.radians(deg)
    return np.array([[math.cos(a), -math.sin(a), 0, 0], [math.sin(a), math.cos(a), 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.0]])

def Ry(deg):                         # same sense as cadquery's rotate about +y
    a = math.radians(deg)
    return np.array([[math.cos(a), 0, math.sin(a), 0], [0, 1, 0, 0], [-math.sin(a), 0, math.cos(a), 0], [0, 0, 0, 1.0]])

def Tr(x, y, z):
    M = np.eye(4)
    M[:3, 3] = (x, y, z)
    return M

def xf(wp, M):
    """A solid moved by a rigid 4 x 4 matrix (the same matrices place the meshes in the pictures)."""
    from OCP.gp import gp_Trsf
    t = gp_Trsf()
    t.SetValues(*[float(v) for r in M[:3] for v in r])
    return cq.Workplane("XY").newObject([wp.val().moved(cq.Location(t))])

def mv(M, P):
    return P @ M[:3, :3].T + M[:3, 3]

def M_thigh(a):
    return Tr(COXA, 0, KZ) @ Ry(-a)

def M_shin(a, psi):
    return M_thigh(a) @ Tr(DU, 0, -DV) @ Ry(psi - 90.0)

CORNERS = (("front left", 1, 1), ("front right", 1, -1), ("rear left", -1, 1), ("rear right", -1, -1))

def corner_M(sx, sy):                # pod frame -> robot frame: a pure rotation, so one pod fits all four corners
    return Tr(sx * HXR, sy * HYR, 0) @ Rz(math.degrees(math.atan2(sy, sx)))

def frames(sx=None, sy=1, swing=0.0, a=A, psi=PSI0):
    """Frame -> robot matrices for one leg. swing: hip turned this far FORWARD of the drawn pose. sx None: the bare pod frame."""
    Pm = np.eye(4) if sx is None else corner_M(sx, sy)
    Lg = Pm @ Rz(-sy * swing)
    return dict(robot=np.eye(4), pod=Pm, leg=Lg, thigh=Lg @ M_thigh(a), shin=Lg @ M_shin(a, psi))

def circ(cx, cy, r, n=40):
    return [(cx + r * math.cos(t), cy + r * math.sin(t)) for t in np.linspace(0, 2 * math.pi, n, endpoint=False)]

def hull_xy(pts, z0, z1):
    Pn = np.array(pts)
    h = [tuple(map(float, Pn[i])) for i in ConvexHull(Pn).vertices]
    return cq.Workplane("XY").polyline(h).close().extrude(z1 - z0).translate((0, 0, z0))

def hull_plate(corners, cx, cz, r, y0, y1):
    """Plate in the x-z plane: the convex outline of some corner points and a circle, from y0 to y1."""
    Pn = np.array(list(corners) + circ(cx, cz, r, 48))
    pts = [tuple(map(float, Pn[i])) for i in ConvexHull(Pn).vertices]
    return cq.Workplane("XZ").polyline(pts).close().extrude(-(y1 - y0)).translate((0, y0, 0)).union(yc(cx, cz, r, y0, y1))

def disc_holes(p, x, z, y0, y1):     # shaft access and four disc screws, along y
    p = p.cut(yc(x, z, 4.0, y0, y1))
    for j in range(4):
        a = math.radians(45 + 90 * j)
        p = p.cut(yc(x + 7 * math.cos(a), z + 7 * math.sin(a), 1.15, y0, y1))
    return p

def wall_pt(s, n, sgn):
    """Pod frame: the point s along a box wall from the corner and n outside that wall (sgn picks the wall)."""
    return ((n - s) / R2 - XHP, sgn * (n + s) / R2)

# ---------------------------------------------------------------- box (robot frame) and what is in it
def ear(sgn, z0, z1):                # pod frame: one ear of the box
    cx, cy = wall_pt(ES, EN, sgn)
    return hull_xy(circ(cx, cy, ER) + [wall_pt(ES - ER, -0.3, sgn), wall_pt(ES + ER, -0.3, sgn)], z0, z1).union(zc(cx, cy, ER, z0, z1))

def corner_add():
    p = None
    for sgn in (1.0, -1.0):
        for z0, z1 in ((ZF0, PZ0), (PZ1, ZTOP)):
            e = ear(sgn, z0, z1)
            p = e if p is None else p.union(e)
    return p

def corner_cut():
    p = box(-XHP - 10, -XHP + 1, -4.5, 4.5, 20.0, ZTOP + 1)                # open-topped notch: the bus lead leaves the box here
    for sgn in (1.0, -1.0):
        cx, cy = wall_pt(ES, EN, sgn)
        p = p.union(zc(cx, cy, 1.7, ZF0 - 1, ZTOP + 1))                    # bolt, clearance
        slot = box(-2.9, ER + 2, -2.9, 2.9, ZF0 + 1.5, ZF0 + 4.2)          # nut slot in the lower ear, open to the outside
        p = p.union(slot.rotate((0, 0, 0), (0, 0, 1), sgn * 45.0).translate((cx, cy, 0)))
    return p

def box_part():
    b = box(-XE, XE, -YE, YE, ZF0, ZTOP).cut(box(-XB, XB, -YB, YB, ZF1, ZTOP + 1))
    for x, y in POSTS:
        b = b.union(zc(x, y, 3.5, ZF1 - 0.1, BZ))
    b = b.union(rbox(XE - 1, NX, -NW, NW, ZF0, ZTOP, 2.0))                 # nose
    b = b.union(box(NX, NX + RAIL_D, -RAIL_F / 2, RAIL_F / 2, ZF0, ZF0 + 3.5))   # stop under the nose rail
    add, cut = corner_add(), corner_cut()
    for _, sx, sy in CORNERS:
        b = b.union(xf(add, corner_M(sx, sy)))
    for _, sx, sy in CORNERS:
        b = b.cut(xf(cut, corner_M(sx, sy)))
    for sy in (1.0, -1.0):                                                 # side windows between the boards
        y0, y1 = sorted((sy * (YB - 1), sy * (YE + 1)))
        b = b.cut(rbox(-29, 29, y0, y1, 17.0, 32.0, 3.0, "|Y"))
    b = b.cut(box(-XE - 1, -XB + 1, -BATT[1] / 2 - 1, BATT[1] / 2 + 1, ZF1, ZF1 + BATT[2] + 1.5))   # battery door
    for x, y in POSTS:                                                     # board screw from above, nut pocket under the belly
        b = b.cut(zc(x, y, 1.7, ZF0 - 1, BZ + 1))
        b = b.cut(cq.Workplane("XY").polygon(6, 6.6).extrude(2.4).translate((x, y, ZF0 - 0.01)))
    zl = ZTOP - 14.0                                                       # nose rail lock: M3 from the front, nut slot from above
    return b.cut(xc(0, zl, 1.7, XE + 1, NX + 1)).cut(box(NX - 4.7, NX - 2.0, -2.9, 2.9, zl - 2.9, ZTOP + 1))

def rail_nose():
    zl = ZTOP - 14.0
    return cc.dovetail_x(NX, 0, ZF0 + 3.5, ZTOP).cut(xc(0, zl, 1.7, NX - 1, NX + RAIL_D + 1))

def board(z):
    return cc.board().translate((0, 0, z - cc.BZ))

def pillars():
    p = None
    for x, y in POSTS:
        k = cq.Workplane("XY").polygon(6, 6.0).extrude(PILLAR).translate((x, y, BZ + 1.6))
        p = k if p is None else p.union(k)
    return p

def battery():                       # PLACEHOLDER
    return box(-XB + 6, -XB + 6 + BATT[0], -BATT[1] / 2, BATT[1] / 2, ZF1, ZF1 + BATT[2])

# ---------------------------------------------------------------- pod and what stays on it (pod frame)
def wing(sgn, z0, z1):               # the V back on one wall, with its bolt lug
    cx, cy = wall_pt(ES, EN, sgn)
    tri = cq.Workplane("XY").polyline([(-XHP, 0), (-XHP, sgn * PW), (-XHP - PW, sgn * PW)]).close().extrude(z1 - z0).translate((0, 0, z0))
    return tri.union(zc(cx, cy, CR, z0, z1))

def pod():
    p = box(-XHP, X1, -PW, PW, PZ0, PZ1)
    for sgn in (1.0, -1.0):
        for z0, z1 in ((PZ0, PZ0 + BAND), (PZ1 - BAND, PZ1)):
            p = p.union(wing(sgn, z0, z1))
    p = p.cut(box(-(L - OFF) - c, X1 + 1, -W / 2 - c, W / 2 + c, -c, HC + c))   # the hip servo slides in from the outer end
    p = p.cut(box(-XHP - 9, -XHP + 9, -6, 6, 20.0, PZ1 + 1))               # lead notch, open to the top: reach the plug from above
    p = p.cut(rbox(-31, -17, -8, 8, PZ0 - 1, 1.0, 3.0))                    # window in the floor (lighter)
    for sgn in (1.0, -1.0):
        cx, cy = wall_pt(ES, EN, sgn)
        p = p.cut(zc(cx, cy, 1.7, PZ0 - 1, PZ1 + 1))
    for z in (8.0, 24.0):                                                  # ASSUMED: two screws per side wall into the hip servo's case
        p = p.cut(yc(-(L - OFF) + 12.0, z, 1.15, -PW - 1, PW + 1))
    return p

def bolts():                         # two M3 x 45, heads on the upper ears
    p = None
    for sgn in (1.0, -1.0):
        cx, cy = wall_pt(ES, EN, sgn)
        k = zc(cx, cy, 1.5, ZF0 + 1.3, ZTOP).union(zc(cx, cy, 2.75, ZTOP, ZTOP + 1.8))
        p = k if p is None else p.union(k)
    return p

def plug():                          # PLACEHOLDER: the one bus plug of a leg, in the corner notch
    return box(-XHP - 5.5, -XHP + 2.3, -3.5, 3.5, 23.0, 29.0)

# ---------------------------------------------------------------- leg parts
def coxa():                          # leg frame
    p = None
    for z0, z1 in ((ZT0, ZT1), (ZB0, ZB1)):                                # the baseline's two arms, each ending in a cross bar
        arm = zc(0, 0, 12.0, z0, z1).union(box(0, XB1, -12, 12, z0, z1)).union(box(XB0, XB1, -PY1, PY1, z0, z1))
        for sy in (1.0, -1.0):                                             # wings outside the knee servo's width: the cheeks hang from these
            y0, y1 = sorted((sy * (HY + 0.5), sy * PY1))
            arm = arm.union(box(XB0, XWING, y0, y1, z0, z1))
        p = arm if p is None else p.union(arm)
    for y0, y1 in ((PY0, PY1), (-PY1, -PY0)):                              # cheeks: from both arms to the knee servo's disc
        p = p.union(hull_plate([(XC0, ZB0), (XC0, ZT1)], COXA, KZ, 11.0, y0, y1))
        p = disc_holes(p, COXA, KZ, y0 - 1, y1 + 1)
    for z0, z1 in ((ZT0 - 1, ZT1 + 1), (ZB0 - 1, ZB1 + 1)):                # shaft access and four disc screws, top and bottom
        p = p.cut(zc(0, 0, 4.0, z0, z1))
        for k in range(4):
            a = math.radians(45 + 90 * k)
            p = p.cut(zc(7 * math.cos(a), 7 * math.sin(a), 1.15, z0, z1))
    return p

def servo_thigh():                   # thigh frame: shaft along y at u = 0, long end towards +u, lying on its side
    return box(-OFF, L - OFF, -HY, HY, -W / 2, W / 2).union(yc(0, 0, 6.0, HY, HY + HG)).union(yc(0, 0, 6.0, -HY - HG, -HY))

def discs(x, z):
    return yc(x, z, HR, HY + HG, HY + ARM0).union(yc(x, z, HR, -HY - ARM0, -HY - HG))

def link():                          # thigh frame (u, y, v)
    k = box(U0, U1, -PY1, PY1, V0, V1)                                     # end plate over the outer end of the knee servo
    k = k.union(box(U1 - 18.0, U1, -12, 12, W / 2 + c, V1))                # strap along the top of the case
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * PY0, sy * PY1))
        k = k.union(hull_plate([(U0, V0), (U1, V0), (U1, V1), (U0, V1)], DU, -DV, 11.0, y0, y1))   # cheek to the foot servo's disc
        k = disc_holes(k, DU, -DV, y0 - 1, y1 + 1)
    k = k.cut(rbox(U0 - 1, U1 + 1, -8, 8, -7, 7, 2.0, "|X"))               # window in the end plate: lighter, and the lead can pass
    for y in (-7.0, 7.0):                                                  # ASSUMED: two screws down through the strap into the case
        k = k.cut(zc(U1 - 12.0, y, 1.15, W / 2, V1 + 1))
    for y in (-11.5, 11.5):                                                # ASSUMED: two screws through the end plate into the case end
        k = k.cut(xc(y, 0.0, 1.15, U0 - 1, U1 + 1))
    return k

def parts():
    """Every part in its own frame: name -> (frame, solid)."""
    back = (-cc.XA, 0.0, -cc.ZA)                                           # baseline leg frame -> shin frame
    return dict(box=("robot", box_part()), rail_nose=("robot", rail_nose()), board=("robot", board(BZ)), board2=("robot", board(B2Z)),
                pillars=("robot", pillars()), battery=("robot", battery()),
                pod=("pod", pod()), hip=("pod", cc.servo_hip()), horn_hip=("pod", cc.horns()[0]), bolts=("pod", bolts()), plug=("pod", plug()),
                coxa=("leg", coxa()), horn_knee=("leg", discs(COXA, KZ)),
                knee=("thigh", servo_thigh()), link=("thigh", link()), horn_foot=("thigh", discs(DU, -DV)),
                foot=("shin", cc.servo_side(0.0, 0.0)), shin=("shin", cc.shin().translate(back)), rail_shin=("shin", cc.rail_shin().translate(back)),
                boot=("shin", cc.boot().translate(back)))

ROBOT = ("box", "rail_nose", "board", "board2", "pillars", "battery")
PODSET = ("pod", "hip", "horn_hip", "bolts", "plug")
LEGF = ("coxa", "horn_knee")
THIGH = ("knee", "link", "horn_foot")
SHANK = ("foot", "shin", "rail_shin", "boot")
MOVING = LEGF + THIGH + SHANK
PRINTED = (("box", 1), ("pod", 4), ("coxa", 4), ("link", 4), ("shin", 4))
COLOURS = dict(cc.COLOURS, box=cc.COLOURS["tub"], pod="#c9563c", board2="#3f7d58", pillars=STEEL, bolts=STEEL, battery="#a8408a", plug="#f2f2f0")
lc.ROUGH.update(bolts=0.12, pillars=0.15, board2=0.3)

def mesh(sol, tol=0.03, ang=0.15):
    vs, ts = sol.val().tessellate(tol, ang)
    return np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts)

def robot_items(dz, a=A, psi=PSI0, dx=0.0, dy=0.0, skip=(), only=None):
    """Picture / extent items for the whole robot: [(name, 4 x 4)]."""
    D = Tr(dx, dy, dz)
    out = [(n, D) for n in ROBOT if n not in skip]
    for cn, sx, sy in CORNERS:
        if only and cn not in only:
            continue
        F = frames(sx, sy, 0.0, a, psi)
        out += [(n, D @ F[FR[n]]) for n in PODSET + MOVING if n not in skip]
    return out

def extent(items):
    Q = np.vstack([mv(M, PTS[n]) for n, M in items])
    return Q.min(0), Q.max(0)

# ---------------------------------------------------------------- checks
def bbx(sol):
    b = sol.val().BoundingBox()
    return np.array([b.xmin, b.ymin, b.zmin]), np.array([b.xmax, b.ymax, b.zmax])

def vol(a, b):
    try:
        return a.intersect(b).val().Volume()
    except Exception:
        return 0.0

def boxed(d):
    return {n: (s,) + bbx(s) for n, s in d.items()}

OK_PAIRS = ({"shin", "rail_shin"}, {"shin", "boot"}, {"box", "rail_nose"})

def hits(mov, fixed, lim=0.5, first=True):
    """mov, fixed: boxed dicts. Pairs that overlap by more than lim mm3."""
    out = []
    for a, (sa_, alo, ahi) in mov.items():
        for b, (sb, blo, bhi) in fixed.items():
            if {a.split(" @")[0], b.split(" @")[0]} in OK_PAIRS:
                continue
            if np.all(alo < bhi) and np.all(blo < ahi):
                v = vol(sa_, sb)
                if v > lim:
                    out.append(f"{a}/{b}")
                    if first:
                        return out
    return out

def self_hits(d, lim=0.5):
    names, out = list(d), []
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if {a.split(" @")[0], b.split(" @")[0]} in OK_PAIRS:
                continue
            (sa_, alo, ahi), (sb, blo, bhi) = d[a], d[b]
            if np.all(alo < bhi) and np.all(blo < ahi):
                v = vol(sa_, sb)
                if v > lim:
                    out.append((a, b, round(v, 1)))
    return out

def clear_range(test, start, lo, hi, step=5.0):
    """Walk out from `start` both ways until test(angle) names a clash; edges refined to 1 deg. -> (lo, why, hi, why)"""
    res = []
    for sgn, end in ((-1.0, lo), (1.0, hi)):
        a, why = start, None
        while sgn * (end - a) > 0:
            why = test(a + sgn * step)
            if why:
                break
            a += sgn * step
        if why:
            for _ in range(int(step) - 1):
                w = test(a + sgn)
                if w:
                    why = w
                    break
                a += sgn
        res += [a, ", ".join(why) if why else "end of the sweep"]
    return res

def static_set():
    """Everything that does not move when the front left leg moves, in the robot frame."""
    S = {n: P[n][1] for n in ROBOT}
    for cn, sx, sy in CORNERS[:3]:                                         # the rear right corner is too far away to matter
        M = corner_M(sx, sy)
        for n in PODSET:
            S[f"{n} @{cn}"] = xf(P[n][1], M)
    return boxed(S)

def movers(names, swing=0.0, a=A, psi=PSI0):
    F = frames(1, 1, swing, a, psi)
    return boxed({n: xf(P[n][1], F[FR[n]]) for n in names})

def pose_clash(a, psi):
    m = movers(MOVING, 0.0, a, psi)
    return self_hits(m) + hits(m, STAT, first=False)

def pose_stats(a, psi):
    """Leg-frame numbers for a knee / ankle pose: floor height, lowest point of the leg other than the rubber tip, top, foot x."""
    Mt, Ms = M_thigh(a), M_shin(a, psi)
    t, s, b = mv(Mt, TH_PTS), mv(Ms, SH_PTS), mv(Ms, PTS["boot"])
    fx = float((Ms @ np.array([0.0, 0.0, -(TIB - BALL), 1.0]))[0])         # centre of the tip's ball: the foot stands under it
    return b[:, 2].min(), min(t[:, 2].min(), s[:, 2].min()), max(t[:, 2].max(), s[:, 2].max(), b[:, 2].max()), fx

def search(klo, khi, plo, phi, mode):
    """1 degree grid over the clear knee and ankle ranges. mode 'crouch': smallest overall height with only the rubber tips on
    the floor, 5 mm under the belly and 2 mm under every other leg part. mode 'tall': largest belly height with the trot knee
    torque at or under half the rating. Candidates are then tried best first until one passes the solid clash check."""
    top_fixed = max(ZT1, ZTOP + 1.8)
    cands = []
    for a in range(int(math.ceil(klo)), int(khi) + 1):
        for psi in range(int(math.ceil(plo)), int(phi) + 1):
            fl, low, top, fx = pose_stats(a, psi)
            if low < fl + 2.0:
                continue
            tq = TROT_KG * abs(fx - COXA) / 10.0
            r = dict(a=a, psi=psi, floor=fl, belly=ZF0 - fl, h=max(top, top_fixed) - fl, legtop=top - fl, reach=fx, tq=tq)
            if mode == "crouch":
                if r["belly"] < 5.0:
                    continue
                cands.append(((round(r["h"] * 2) / 2, fx), r))
            elif tq <= RATED / 2:
                cands.append(((-round(r["belly"] * 2) / 2, tq), r))
    cands.sort(key=lambda k: k[0])
    for tried, (_, r) in enumerate(cands[:40]):
        bad = pose_clash(r["a"], r["psi"])
        if not bad:
            return dict(r, tried=tried + 1)
    return None

def gripper_fit():
    """The baseline leg gripper, unchanged, on this shin's rail (the shin is the baseline part). Done in the shin frame."""
    import leg_gripper_concept as lg
    back = (-cc.XA, 0.0, -cc.ZA)
    Minv = np.linalg.inv(Tr(DU, 0, -DV) @ Ry(PSI0 - 90.0))                 # thigh frame -> shin frame, drawn pose
    mine = boxed(dict({n: xf(P[n][1], Minv) for n in THIGH}, **{n: P[n][1] for n in ("foot", "shin", "rail_shin")}))
    g = boxed({n: s.translate(back) for n, s in dict(g_servo=lg.servo(), g_base=lg.base(), g_palm=lg.palm()).items()})
    a_empty = lg.close_on(lg.palm(), 30, (lg.base(), cc.shin()))
    bad = []
    for a, (sa_, _, _) in g.items():
        for b, (sb, _, _) in mine.items():
            if {a, b} in ({"g_palm", "shin"},):
                continue
            v = vol(sa_, sb)
            if v > 0.3:
                bad.append((a, b, round(v, 1)))
    for ang in range(int(a_empty), int(lg.STOW) + 1, 3):
        f = lg.finger(ang).translate(back)
        for b, (sb, _, _) in mine.items():
            v = vol(f, sb)
            if v > 0.3:
                bad.append((f"finger at {ang}", b, round(v, 1)))
    on_shin = dict(g_servo=lg.servo().translate(back), g_base=lg.base().translate(back), g_finger=lg.finger(lg.STOW).translate(back))
    return a_empty, bad, on_shin

if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 64
    P = parts()
    FR = {n: f for n, (f, _) in P.items()}
    PTS = {}
    for n, (_, sol) in P.items():
        V, _ = mesh(sol, 0.1, 0.3)
        PTS[n] = V[ConvexHull(V).vertices]
    TH_PTS = np.vstack([PTS[n] for n in THIGH])
    SH_PTS = np.vstack([PTS[n] for n in ("foot", "shin", "rail_shin")])
    STAT = static_set()
    grams = {n: P[n][1].val().Volume() / 1000 * NYLON for n in P}
    grams["box"] += grams["rail_nose"]
    grams["shin"] += grams["rail_shin"]

    # ---- sizes
    stand = robot_items(-FLOOR)
    lo, hi = extent(stand)
    chassis = [(n, M) for n, M in stand if n in ROBOT + PODSET]
    clo, chi = extent(chassis)
    one_leg = [(n, M) for n, M in robot_items(-FLOOR, only=("front left",)) if n in MOVING]
    llo, lhi = extent(one_leg)
    ll, lh = extent([(n, Tr(0, 0, -FLOOR) @ frames()[FR[n]]) for n in MOVING])        # one leg in its own frame
    fx, fy = HXR + XA / R2, HYR + XA / R2
    belly = ZF0 - FLOOR
    body_top = max(mv(M, PTS[n])[:, 2].max() for n, M in chassis if n != "plug")
    print(f"drawn pose: knee servo {A:.0f} deg above level, shin vertical (ankle {PSI0:.0f} deg from the knee servo's axis); legs turned out 45 deg")
    print(f"hip axis -> knee axis {COXA:.0f} mm; knee -> ankle {FEM:.1f} mm ({DU:.0f} along the knee servo, {DV:.0f} below its centre line); ankle -> floor {TIB:.0f} mm")
    print(f"hip axes at X +-{HXR:.1f}, Y +-{HYR:.1f} ({XHP:.1f} mm out from the box corners along the diagonals)   [baseline +-{cc.XH:.0f}, +-{cc.YH:.0f}]")
    print(f"overall standing: {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2]:.0f} mm, no tools (length includes the nose rail)")
    print(f"chassis: {chi[0] - clo[0]:.0f} x {chi[1] - clo[1]:.0f} x {chi[2] - clo[2]:.0f} mm over box, nose, pods, hip servos and bolt heads; the box alone {2 * XE:.0f} x {2 * YE:.0f} x {ZTOP - ZF0:.1f}"
          f"   [baseline tub {2 * cc.XE:.0f} (+{cc.NX + RAIL_D - cc.XE:.0f} nose) x {2 * (cc.YH + OFF):.0f}]")
    print(f"stance: {2 * fx:.0f} x {2 * fy:.0f} mm between the feet   [baseline 209 x 209]")
    print(f"belly: {belly:.1f} mm (box floor and lower ears)")
    print(f"body top: {body_top:.1f} mm (bolt heads; top of the second board {B2Z + 1.6 - FLOOR:.1f}, top of the box walls {ZTOP - FLOOR:.1f})")
    print(f"leg top: {lhi[2]:.1f} mm (top of the hip bracket {ZT1 - FLOOR:.1f})")
    print(f"leg height: {lh[2] - ll[2]:.1f} mm, floor to the top of the knee-to-foot bracket; the same leg is {lh[0] - ll[0]:.0f} long from the hip bracket's back to the tool rail and {lh[1] - ll[1]:.0f} wide")

    # ---- clashes in the drawn pose
    m0 = movers(MOVING)
    bad = self_hits(m0) + hits(m0, STAT, first=False) + self_hits(STAT)
    print("clashes in the drawn pose (front left leg with itself and with everything fixed; all fixed parts with each other):", bad if bad else "none")

    # ---- ranges
    fixed_a = dict(STAT, **movers(LEGF + THIGH))
    plo, w0, phi, w1 = clear_range(lambda psi: hits(movers(SHANK, psi=psi), fixed_a), PSI0, -120.0, 200.0)
    print(f"ankle range: {plo:.0f} to {phi:.0f} deg from the knee servo's axis ({phi - plo:.0f} deg; servo travel 240) = {phi - PSI0:.0f} deg further under and {PSI0 - plo:.0f} deg out and up from the drawn pose."
          f" Stops: {w0} / {w1}")
    fixed_k = dict(STAT, **movers(LEGF))
    kpsi = lambda a: min(max(90.0 + a, plo + 2.0), phi - 2.0)
    klo, w2, khi, w3 = clear_range(lambda a: hits(movers(THIGH + SHANK, a=a, psi=kpsi(a)), fixed_k), A, -150.0, 160.0)
    print(f"knee range: {klo:.0f} to {khi:.0f} deg above level ({khi - klo:.0f} deg), shin kept vertical where the ankle allows = {khi - A:.0f} up and {A - klo:.0f} down from the drawn pose."
          f" Stops: {w2} / {w3}")
    slo, w4, shi, w5 = clear_range(lambda sw: hits(movers(MOVING, swing=sw), STAT), 0.0, -170.0, 170.0)
    cross = None
    for sw in range(0, 171):                                               # where it reaches the centre plane: the other front leg lives there
        if min(mv(frames(1, 1, sw)[FR[n]], PTS[n])[:, 1].min() for n in MOVING) < 0:
            cross = sw
            break
    print(f"hip swing: {shi:.0f} deg forward and {-slo:.0f} deg backward of the drawn pose, front left leg against box, boards, nose rail and the three nearest pods (servo travel +-120)."
          f" Stops: forward {w5} / backward {w4}. It reaches the robot's centre line, where the other front leg works, at {cross} deg forward")
    arm = XA - COXA
    print(f"knee torque: {TROT_KG} kg x {arm:.1f} mm = {TROT_KG * arm / 10:.2f} kg.cm = {100 * TROT_KG * arm / 10 / RATED:.0f} % of {RATED:.0f} kg.cm (trot, two feet down, 1.1 kg, drawn pose); ankle about zero, the foot is under the ankle axis")

    # ---- crouch and tallest stand
    cr = search(klo, khi, plo, phi, "crouch")
    ta = search(klo, khi, plo, phi, "tall")
    for label, r in (("lowest crouch", cr), ("tallest stand", ta)):
        if r is None:
            print(f"{label}: NOT FOUND (no clash-free pose among the 40 best of the grid)")
            continue
        sx_, sy_ = 2 * (HXR + r["reach"] / R2), 2 * (HYR + r["reach"] / R2)
        head = (f"{r['h']:.1f} mm overall, belly {r['belly']:.1f} mm" if label == "lowest crouch" else f"belly {r['belly']:.1f} mm, overall {r['h']:.1f} mm")
        print(f"{label}: {head}; knee {r['a']:+d} deg from level, ankle {r['psi']} deg (shin {90 + r['a'] - r['psi']:+d} deg out from vertical); leg top {r['legtop']:.1f}; "
              f"feet {r['reach']:.0f} mm from the hip axis = stance {sx_:.0f} x {sy_:.0f}; trot knee torque {r['tq']:.1f} kg.cm ({100 * r['tq'] / RATED:.0f} %). "
              f"Found by a 1 deg grid over the clear knee and ankle ranges, only the rubber tips on the floor, 2 mm under every other leg part; "
              f"pose {r['tried']} of the sorted list passed the solid clash check")
    if ta:
        print("   tallest stand: the torque limit never binds; the legs are simply straight down, feet almost under the knees. It is a reach figure, not a walking pose")

    # ---- weights
    leg_g = sum(grams[n] for n in ("pod", "coxa", "link", "shin"))
    total = grams["box"] + 4 * leg_g
    for n, k in PRINTED:
        b = P[n][1].val().BoundingBox()
        print(f"  {n:5s} {grams[n]:5.1f} g nylon (x{k})   {b.xlen:.0f} x {b.ylen:.0f} x {b.zlen:.0f} mm")
    print(f"printed: {total:.0f} g solid nylon in 17 pieces (5 different), whole robot; per leg {leg_g:.1f} g in 4 pieces "
          f"(pod {grams['pod']:.1f}, hip bracket {grams['coxa']:.1f}, knee-to-foot bracket {grams['link']:.1f}, foot piece with rail {grams['shin']:.1f}); 12 servos {12 * cc.SERVO_G:.0f} g")
    base_ch = (cc.tub().val().Volume() + cc.deck().val().Volume() + cc.rail_nose().val().Volume()) / 1000 * NYLON
    ears_g = 4 * corner_add().val().Volume() / 1000 * NYLON
    wings_g = 4 * sum(wing(s_, z0, z1).val().Volume() for s_ in (1.0, -1.0) for z0, z1 in ((PZ0, PZ0 + BAND), (PZ1 - BAND, PZ1))) / 1000 * NYLON
    backs_g = 4 * BW * 2 * PW * (PZ1 - PZ0) / 1000 * NYLON
    ch_g = grams["box"] + 4 * grams["pod"]
    bw, cw = 2 * (cc.YH + OFF), chi[1] - clo[1]
    print(f"pods against a one-piece tub, weight: box {grams['box']:.0f} g + four pods {4 * grams['pod']:.0f} g = {ch_g:.0f} g, against {base_ch:.0f} g for the baseline tub and deck (which do not wall in the boards)."
          f" Of that, {ears_g:.0f} g of box ears, {wings_g:.0f} g of pod lugs and V backs and {backs_g:.0f} g of pod back walls exist only because the leg comes off = {ears_g + wings_g + backs_g:.0f} g of print,"
          f" plus 8 bolts and nuts {8 * BOLT_G:.0f} g (ASSUMED {BOLT_G} g each)")
    print(f"pods against a one-piece tub, width: chassis {cw:.0f} mm wide and {chi[0] - clo[0]:.0f} long against the baseline's {bw:.0f} and {2 * cc.XE + cc.NX + RAIL_D - cc.XE:.0f} = {cw - bw:+.0f} mm wide."
          f" The same box with the four pockets moulded on would be only {2 * (BW + c) / R2:.1f} mm narrower: the width is the price of keeping the hip servos outside a box that walls in the boards, not of the bolts")

    # ---- gripper
    a_empty, gbad, on_shin = gripper_fit()
    glo, w6, ghi, w7 = clear_range(lambda psi: hits(dict(movers(SHANK, psi=psi), **boxed({n: xf(s, frames(1, 1, 0.0, A, psi)["shin"]) for n, s in on_shin.items()})), fixed_a),
                                   PSI0, -120.0, 200.0)
    print(f"gripper: {'yes, unchanged (the foot piece and its rail are the baseline parts); no clash with this leg' if not gbad else 'NO: ' + str(gbad)}, finger checked every 3 deg from closed ({a_empty:.0f}) to stowed."
          f" Ankle range with it on, finger stowed: {glo:.0f} to {ghi:.0f} deg. Stops: {w6} / {w7}")
    if cr:
        cb = pose_clash(cr["a"], cr["psi"])
        print("clashes in the crouch pose (front left leg, itself and everything fixed):", cb if cb else "none")
    if "check" in sys.argv:
        raise SystemExit

    # ---- STEP, each part in its own frame
    os.makedirs(os.path.join(HERE, "step"), exist_ok=True)
    for n, f in (("box", "box"), ("pod", "leg_pod"), ("coxa", "hip_knee_bracket"), ("link", "knee_foot_bracket"), ("shin", "foot_piece")):
        sol = P[n][1].union(P["rail_shin"][1]) if n == "shin" else P[n][1].union(P["rail_nose"][1]) if n == "box" else P[n][1]
        cq.exporters.export(sol, os.path.join(HERE, "step", f"{SLUG}_{f}.step"))

    # ---- meshes and pictures
    files = {}
    for n, (_, sol) in P.items():
        files[n] = os.path.join(TMP, f"scp_{n}.ply")
        lc.write_flat(files[n], *mesh(sol))

    def at(target, d, dist):
        d = np.asarray(d, float)
        return tuple(np.asarray(target, float) + dist * d / np.linalg.norm(d))
    # 1: the whole robot
    t = (8, 0, 44)
    r1 = lc.shot("scp_1.png", files, stand, cam=at(t, (0.74, 0.50, 0.46), 1230), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    # 2: from the front, standing (left) and lowest crouch (right)
    crp = cr or dict(a=A, psi=PSI0, floor=FLOOR, h=hi[2], belly=belly, reach=XA)
    ws, wc = hi[1] - lo[1], 2 * (HYR + crp["reach"] / R2) + 40.0
    gap = 46.0
    ys, yc_ = -(wc + gap) / 2, (ws + gap) / 2                              # seen from the front, -Y is on the left
    two = robot_items(-FLOOR, dy=ys) + robot_items(-crp["floor"], crp["a"], crp["psi"], dy=yc_)
    t = (0, ((ys - ws / 2) + (yc_ + wc / 2)) / 2, 30)                      # middle of the pair; the camera stands back far enough to see both
    r2 = lc.shot("scp_2.png", files, two, cam=at(t, (1.0, 0.0, 0.30), (ws + wc + gap + 60) / 0.40), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    # 3: one leg on its pod
    F0 = frames()
    t = (44, 0, 44)
    r3 = lc.shot("scp_3.png", files, [(n, Tr(0, 0, -FLOOR) @ F0[FR[n]]) for n in PODSET + MOVING], cam=at(t, (0.40, -0.82, 0.36), 640), target=t, fov=24,
                 colours=COLOURS, floor=0.0, spp=spp)
    # 4: the front left leg pulled off its corner, bolts lifted, second board lifted, battery half out
    out = 62.0
    lift = lambda n, dx=0.0, dz=0.0: (n, Tr(dx, 0, -FLOOR + dz))
    FL = frames(1, 1)
    apart = [lift("box"), lift("rail_nose"), lift("board"), lift("pillars", dz=0), lift("board2", dz=34), lift("battery", dx=-52)]
    for n in PODSET + MOVING:
        D = Tr(0, 0, -FLOOR) if n == "plug" else Tr(out / R2, out / R2, -FLOOR + (62 if n == "bolts" else 0))
        apart.append((n, D @ FL[FR[n]]))
    RR = frames(-1, -1)
    apart += [(n, Tr(0, 0, -FLOOR) @ RR[FR[n]]) for n in PODSET + MOVING]
    t = (30, 40, 44)
    r4 = lc.shot("scp_4.png", files, apart, cam=at(t, (0.30, 0.80, 0.52), 1090), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    crt = (f"lowest crouch {cr['h']:.0f} mm" if cr else "crouch not found")
    lc.sheet(os.path.join(HERE, f"{SLUG}.png"), "Round 2: bolt-on leg pods. Four identical legs, each held by two bolts and one plug",
             [f"Standing {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2]:.0f} mm, feet {2 * fx:.0f} x {2 * fy:.0f} mm apart, belly {belly:.0f} mm, body top {body_top:.0f} mm, leg top {lhi[2]:.0f} mm; {crt}. "
              f"Printed {total:.0f} g in 17 pieces, 5 different; 12 servos.",
              f"Chassis {chi[0] - clo[0]:.0f} x {cw:.0f} mm over the pods (baseline tub {2 * cc.XE:.0f} x {bw:.0f}). Servo case sizes and all screw positions are assumed; battery and bus plug are placeholder blocks; leads are not drawn."],
             [(r1, "Whole robot, review colours\nBoth boards sit inside the box. Each red pod holds one hip servo and points out of its corner at 45 degrees."),
              (r2, f"From the front: standing {hi[2]:.0f} mm (left), lowest crouch {crp['h']:.0f} mm (right)\nCrouch: thighs near level, shins laid out flat, {crp['belly']:.0f} mm under the belly, feet {2 * (HXR + crp['reach'] / R2):.0f} x {2 * (HYR + crp['reach'] / R2):.0f} mm apart."),
              (r3, "One leg on its pod\nHip: flat, shaft vertical. Knee: on its side, its case is the thigh. Foot: on end in the shin sleeve."),
              (r4, "Front left leg pulled off its corner (rear right leg in place)\nPull the plug at the corner notch, lift out two M3 x 45 bolts, slide the pod out. Nuts stay in the box.")],
             [("box", COLOURS["box"]), ("leg pod", COLOURS["pod"]), ("hip-to-knee bracket", COLOURS["coxa"]), ("knee-to-foot bracket", COLOURS["link"]), ("foot piece", COLOURS["shin"]),
              ("tool rails", COLOURS["rail_nose"]), ("servos", COLOURS["hip"]), ("main board", COLOURS["board"]), ("second board", COLOURS["board2"]),
              ("bolts, pillars", STEEL), ("battery (placeholder)", COLOURS["battery"]), ("bus plug (placeholder)", COLOURS["plug"])], cols=2)
    print("sheet written")
