"""Round 2 variant "long-legged spider, low-slung body" (2026-12-22). CONCEPT FOR REVIEW ONLY: nothing is fitted or ordered.

The one idea: the body is a flat pan that hangs LOW between long legs whose knees ride above it, so the body height
can be changed over a very wide range: flat on the floor to get under furniture, tall to step over things.

Servo layout of one leg (twelve servos in all):
  hip servo   lies flat ON TOP of the chassis floor in a corner pocket, shaft vertical (driven disc DOWN, free disc
              up), turned 45 degrees outward. Its outer 24 mm overhang the chassis so the bracket can hold both discs.
  knee servo  LIES ON ITS SIDE (25 mm high, 45 mm along the leg) as the inner half of the thigh. Shaft level, at the
              inner end, held on both discs by a fork on the hip bracket.
  foot servo  LIES ON ITS SIDE as the outer half of the thigh, back to back with the knee servo, shaft at the outer
              end. Chosen over "servo on top of the shin" because the whole shin is then one clean printed strut
              with the tool rail along it, and both heavy servos stay near the body.

Printed parts (5 different, 14 pieces):
  tub     chassis floor with a low walled bay for the two boards, four corner pockets for the hip servos (screws
          through the pocket walls into the servo case, positions ASSUMED), nose with the standard tool rail.
  frame   flat ring on top: clamps the four hip servos, 4 x M3 into captive nuts, window over the boards.
  coxa    hip bracket: a C on the hip servo's two discs, with a fork that holds the knee servo's two discs.
  thigh   two flanges and a web: the two lying servos slide in from the ends and ARE the thigh.
  shin    fork on the foot servo's two discs, then a cranked strut: the strut is offset outward from the joint so
          the shin can fold in under the thigh. Rubber tip and lower rail are the baseline's, so its tools fit.

Frames: leg frame as in chassis_concept (x outward, z up, hip axis = z axis, z = 0 = underside of the hip servo).
Thigh frame: origin on the knee axis, x along the thigh. Shin frame: origin on the ankle axis, drawn hanging straight
down. Chassis: X forward, Y left, z as in the leg frame. Angles: alpha = thigh above level; beta = shin strut leaning
outward from vertical; phi = beta - 90 - alpha = shin relative to the thigh (0 = in line, negative = folded under).
Everything about the servo itself is the baseline's ASSUMPTION (see chassis_concept.py). Leads are not drawn.
Run: SHELL_TMP=<dir> uv run --with cadquery --with mitsuba --with numpy --with scipy --with pillow python sprawl_spider_long.py [spp] [check]
  -> sprawl_spider_long.png, step/*.step"""
import sys, os, math, hashlib
import numpy as np
import cadquery as cq
from scipy.spatial import ConvexHull
from OCP.gp import gp_Trsf
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "chassis_concept"))
sys.path.insert(0, os.path.join(HERE, "..", "..", "gripper_concept"))
import chassis_concept as cc         # baseline constants, helpers, picture helpers; importing builds nothing
from chassis_concept import box, rbox, zc, yc, xc, L, W, HC, OFF, HG, HR, c, T, ARM0, RAIL_D, RAIL_F, COL
lc = cc.lc
TMP = lc.TMP

# ---- leg (servo sizes come from chassis_concept and are ASSUMED there) ----
RATED, ROBOT_KG = 17.0, 1.1          # servo kg.cm at 6 V; robot mass given in the brief
COXA = 40.0                          # hip axis -> knee axis: the knee servo's end (16.5 mm sweep) must clear the bracket wall
KZ = HC / 2                          # knee axis height: level with the middle of the hip servo
FEM = 72.0                           # knee axis -> ankle axis: two servos back to back (2 x 34.2) plus a 3.6 mm gap for the web
TIBZ = 125.0                         # ankle axis -> floor, shin hanging straight down
SOFF = 16.0                          # the shin strut is this far outward of the ankle axis (lets it fold under the thigh)
BOOT_R = 8.5                         # baseline rubber tip
A0, B0 = 50.0, 5.0                   # drawn ("normal") stance: thigh 50 deg above level, strut 5 deg out from vertical
SPLAY = 45.0
ZT0, ZT1 = HC + ARM0, HC + ARM0 + T  # hip bracket top arm
ZB0, ZB1 = -ARM0 - T, -ARM0          # hip bracket bottom arm
XW0, XW1 = 18.0, 22.0                # hip bracket back wall (the hip servo's corner sweeps 16.5)
HY = HC / 2
PY0, PY1 = HY + ARM0, HY + ARM0 + T  # fork plates on the discs of a lying servo
TF = 3.0                             # thigh flange thickness
FV0, FV1 = W / 2 + c, W / 2 + c + TF
FU0, FU1, FYW = -4.0, FEM + 4.0, 14.0
R0, BR, TAPER = 19.5, 4.0, 22.0      # shin: bridge starts this far below the ankle axis, bridge thickness, taper length
SX0, SX1 = SOFF - COL, SOFF + COL    # strut faces (COL = 7: the baseline's 14 mm square leg)
CZ1, CZ0 = -R0 - BR - TAPER, -TIBZ + 16.0
RZ0, RZ1 = -TIBZ + 17.5, CZ1 - 1.0   # shin rail: starts where the baseline's does, runs the whole strut
LOCKS = (-TIBZ + 28.5, -TIBZ + 62.5) # rail lock screws; the lower one is at the baseline's height
# ---- chassis ----
WALL, FLOOR_T = 2.0, 2.5
ZF0, ZF1 = ZB0, ZB0 + FLOOR_T        # chassis floor: underside flush with the hip brackets' bottom arms
XB, YB = 50.5, 30.5                  # board bay, inside
XE, YE = XB + WALL, YB + WALL
XH, YH = 70.5, 63.0                  # hip axes: as far in as the board corners allow (the servo's inner end stops 1.3 mm from one)
PW, EW = 2.5, 2.0                    # hip pocket: side wall, end wall
PU0, PU1 = -(L - OFF) - c - EW, -13.0     # pocket along the servo; the bracket's 12 mm discs turn beyond PU1
PV = W / 2 + c + PW
FRT = 2.5                            # frame thickness
FZ0, FZ1 = HC, HC + FRT
NX = XE + 6.5                        # front face of the nose
BZ = ZF1 + 7.0                       # underside of the main board: 7 mm of lead space under it
PILLAR = 22.0
B2Z = BZ + 1.6 + PILLAR
POSTS = [(sx * 46.0, sy * 26.0) for sx in (1, -1) for sy in (1, -1)]
BOSS = [(sx * 26.0, sy * (YE + 3.5)) for sx in (1, -1) for sy in (1, -1)]
EXTRA_G = 150.0                      # ASSUMED: boards, leads, screws (mass estimate only; torques use the brief's 1.1 kg)
LIFT_LEAN = 45                       # a lifted foot counts as a step only with its strut within this of vertical
PH_CAP = 30                          # the searches do not use the shin bent more than this far above the thigh line
STEEL = "#8d9095"

def Rz(deg):
    a = math.radians(deg)
    return np.array([[math.cos(a), -math.sin(a), 0, 0], [math.sin(a), math.cos(a), 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.0]])

def Ryu(deg):                        # about y: +x turns towards +z by deg
    a = math.radians(deg)
    return np.array([[math.cos(a), 0, -math.sin(a), 0], [0, 1, 0, 0], [math.sin(a), 0, math.cos(a), 0], [0, 0, 0, 1.0]])

def Tr(x, y, z):
    M = np.eye(4)
    M[:3, 3] = (x, y, z)
    return M

def M_thigh(al):                     # thigh frame -> leg frame
    return Tr(COXA, 0, KZ) @ Ryu(al)

def M_shin(al, be):                  # shin frame -> leg frame
    a = math.radians(al)
    return Tr(COXA + FEM * math.cos(a), 0, KZ + FEM * math.sin(a)) @ Ryu(be)

def M_leg(sx=1.0, sy=1.0, swing=0.0):
    """Leg frame -> chassis. swing: degrees towards the nose (front legs) or tail (rear legs) from the 45 degree pose."""
    return np.diag([sx, sy, 1.0, 1.0]) @ Tr(XH, YH, 0) @ Rz(SPLAY - swing)

# ---------------------------------------------------------------- servos and discs
def servo_lying(u0, flip=False):     # thigh frame: on its side, shaft along y at u = u0, body towards +u (or -u if flip)
    u = (u0 - (L - OFF), u0 + OFF) if flip else (u0 - OFF, u0 + L - OFF)
    return box(u[0], u[1], -HY, HY, -W / 2, W / 2).union(yc(u0, 0, 6.0, HY, HY + HG)).union(yc(u0, 0, 6.0, -HY - HG, -HY))

def horn_lying(u0):
    return yc(u0, 0, HR, HY + HG, HY + ARM0).union(yc(u0, 0, HR, -HY - ARM0, -HY - HG))

def disc_holes(p, axis_cut):         # shaft access and four disc screws
    p = p.cut(axis_cut(0.0, 0.0, 4.0))
    for k in range(4):
        a = math.radians(45 + 90 * k)
        p = p.cut(axis_cut(7 * math.cos(a), 7 * math.sin(a), 1.15))
    return p

# ---------------------------------------------------------------- printed leg parts
def coxa():
    """Hip bracket, leg frame."""
    p = zc(0, 0, 12.0, ZT0, ZT1).union(box(0, XW1, -12, 12, ZT0, ZT1))
    p = p.union(zc(0, 0, 12.0, ZB0, ZB1)).union(box(0, XW1, -12, 12, ZB0, ZB1))
    p = p.union(box(XW0, XW1, -12, 12, ZB0, ZT1)).union(box(XW0, XW1, -PY1, PY1, KZ - 11, KZ + 11))
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * PY0, sy * PY1))
        p = p.union(box(XW0, COXA, y0, y1, KZ - 11, KZ + 11)).union(yc(COXA, KZ, 11.0, y0, y1))
        p = disc_holes(p, lambda dx, dz, r: yc(COXA + dx, KZ + dz, r, y0 - 1, y1 + 1))
    for z0, z1 in ((ZT0 - 1, ZT1 + 1), (ZB0 - 1, ZB1 + 1)):
        p = disc_holes(p, lambda dx, dy, r: zc(dx, dy, r, z0, z1))
    return p.cut(rbox(XW0 - 1, XW1 + 1, -8, 8, KZ - 7, KZ + 7, 2.5, "|X"))        # window: the thigh's leads pass to the hip

def thigh():
    """Thigh frame. The two servos slide in from the ends; screws through the flanges into their cases (ASSUMED)."""
    p = box(L - OFF + c, FEM - (L - OFF) - c, -FYW, FYW, -FV1, FV1)                # web between the two servo ends
    for sv in (1.0, -1.0):
        z0, z1 = sorted((sv * FV0, sv * FV1))
        p = p.union(rbox(FU0, FU1, -FYW, FYW, z0, z1, 3.0))
    for u in (8.0, 26.0, FEM - 26.0, FEM - 8.0):
        for y in (-8.0, 8.0):
            p = p.cut(zc(u, y, 1.15, -FV1 - 1, FV1 + 1))
    return p

def plate_outline():
    """Fork plate of the shin, (x, z): the hull of a disc round the ankle axis and the bridge."""
    pts = [(11.0 * math.cos(math.radians(a)), 11.0 * math.sin(math.radians(a))) for a in range(0, 360, 6)]
    pts += [(SX0, -R0 - BR), (SX1, -R0 - BR), (SX1, -R0 + 6.0)]
    P = np.array(pts)
    return [tuple(map(float, P[i])) for i in ConvexHull(P).vertices]

def shin():
    """Shin frame: ankle axis along y through the origin, strut hanging down at x = SOFF."""
    out = plate_outline()
    s = box(SX0, SX1, -PY1, PY1, -R0 - BR, -R0)                                    # bridge between the two plates
    for sy in (1.0, -1.0):
        y0 = min(sy * PY0, sy * PY1)
        pl = cq.Workplane("XZ").polyline(out).close().extrude(-T).translate((0, y0, 0))
        s = s.union(disc_holes(pl, lambda dx, dz, r: yc(dx, dz, r, y0 - 1, y0 + T + 1)))
    taper = (cq.Workplane("XY").workplane(offset=CZ1).rect(2 * COL, 2 * COL).workplane(offset=TAPER).rect(2 * COL, 2 * PY1).loft()
             .translate((SOFF, 0, 0)))
    s = s.union(taper).union(box(SX0, SX1, -COL, COL, CZ0, CZ1)).union(zc(SOFF, 0, 5.5, -TIBZ + 6.0, CZ0))
    s = s.cut(box(SX0 - 0.1, SX0 + 4.5, -3.0, 3.0, CZ0 + 4.0, -R0 + 1))            # groove up the inner face for a tool's lead
    for zl in LOCKS:                                                               # tool lock: M3 through the rail, nut slides in from the side
        s = s.cut(xc(0, zl, 1.7, SOFF - 2, SX1 + 1)).cut(box(SOFF + 1.5, SOFF + 4.2, -2.9, COL + 1, zl - 2.9, zl + 2.9))
    return s

def rail_shin():
    r = cc.dovetail_x(SX1, 0, RZ0, RZ1)
    for zl in LOCKS:
        r = r.cut(xc(0, zl, 1.7, SX1 - 1, SX1 + RAIL_D + 1))
    return r

def boot():
    return cc.boot().translate((SOFF - cc.XA, 0, -TIBZ - cc.FLOOR))

# ---------------------------------------------------------------- chassis
def corner(sol, sx=1, sy=1):
    """A solid drawn in the leg frame, placed (not swung) at one corner of the chassis."""
    p = sol.rotate((0, 0, 0), (0, 0, 1), SPLAY).translate((XH, YH, 0))
    if sy < 0:
        p = p.mirror("XZ")
    if sx < 0:
        p = p.mirror("YZ")
    return p

def four(sol):
    out = None
    for sx in (1, -1):
        for sy in (1, -1):
            p = corner(sol, sx, sy)
            out = p if out is None else out.union(p)
    return out

def tub():
    t = rbox(-XE, XE, -YE, YE, ZF0, HC, 3.0).cut(box(-XB, XB, -YB, YB, ZF1, HC + 1))      # floor and bay walls
    t = t.union(four(box(PU0, PU1, -PV, PV, ZF0, HC)))                                    # hip pockets, solid for now
    for x, y in BOSS:
        t = t.union(zc(x, y, 4.0, ZF0, HC))                                               # frame screw bosses
    t = t.union(rbox(XE - 1, NX, -12, 12, ZF0, HC, 2.0))                                  # nose
    t = t.union(box(NX, NX + RAIL_D, -RAIL_F / 2, RAIL_F / 2, ZF0, ZF0 + 3.0))            # stop under the nose rail
    for x, y in POSTS:
        t = t.union(zc(x, y, 3.5, ZF1, BZ))                                               # board posts
    cav = box(-(L - OFF) - c, PU1 + 1, -W / 2 - c, W / 2 + c, 0.0, HC + 1)                # the servo itself
    cav = cav.union(box(PU0 + EW, PU1 + 1, -9.0, 9.0, ZF1, 1.0))                          # hollow under it: lead duct, less weight
    cav = cav.union(box(PU0 - 2.5, PU0 + EW + 1, -12.0, -4.5, ZF1, 0.5))                  # PLACEHOLDER: duct on into the bay, under the board
    for x in (-19.0, -30.0):                                                              # ASSUMED: screws into the hip servo's case
        for z in (8.0, 24.0):
            cav = cav.union(yc(x, z, 1.15, -PV - 1, PV + 1))
    t = t.cut(four(cav))
    for x, y in POSTS:                                                                    # board screw from above, nut pocket under the belly
        t = t.cut(zc(x, y, 1.7, ZF0 - 1, BZ + 1)).cut(cq.Workplane("XY").polygon(6, 6.6).extrude(2.4).translate((x, y, ZF0 - 0.01)))
    for x, y in BOSS:                                                                     # frame screw: clearance hole, nut slides in from outside
        sy = 1.0 if y > 0 else -1.0
        y0, y1 = sorted((y - sy * 2.9, y + sy * 6.0))
        t = t.cut(zc(x, y, 1.7, 16.0, HC + 1)).cut(box(x - 2.9, x + 2.9, y0, y1, 23.0, 25.7))
    zl = (ZF0 + 3.0 + HC) / 2                                                             # nose rail lock: M3 from the front, nut slot from above
    t = t.cut(xc(0, zl, 1.7, XE + 0.5, NX + 1)).cut(box(NX - 4.7, NX - 2.0, -2.9, 2.9, zl - 2.9, HC + 1))
    return t.cut(rbox(-XE - 1, -XB + 1, -14, 14, BZ + 3.0, BZ + 14.0, 2.0, "|X"))          # PLACEHOLDER: connector window in the back wall

def rail_nose():
    zl = (ZF0 + 3.0 + HC) / 2
    return cc.dovetail_x(NX, 0, ZF0 + 3.0, HC).cut(xc(0, zl, 1.7, NX - 1, NX + RAIL_D + 1))

def frame():
    f = rbox(-XE, XE, -YE, YE, FZ0, FZ1, 3.0).cut(rbox(-43, 43, -23, 23, FZ0 - 1, FZ1 + 1, 4.0))
    f = f.union(four(box(PU0, PU1, -PV, PV, FZ0, FZ1)))                                   # caps over the hip servos
    for x, y in BOSS:
        f = f.union(zc(x, y, 4.0, FZ0, FZ1))
    for x, y in BOSS:
        f = f.cut(zc(x, y, 1.7, FZ0 - 1, FZ1 + 1))
    return f

def board(z):
    return cc.board().translate((0, 0, z - cc.BZ))

def pillars():                       # not printed: M3 hex spacers
    p = None
    for x, y in POSTS:
        k = cq.Workplane("XY").polygon(6, 6.0).extrude(PILLAR).translate((x, y, BZ + 1.6))
        p = k if p is None else p.union(k)
    return p

# ---------------------------------------------------------------- assembly
G_FIXED, G_COXA = ("hip", "horn_hip"), ("coxa",)
G_THIGH = ("knee", "horn_knee", "foot", "horn_foot", "thigh")
G_SHIN = ("shin", "rail_shin", "boot")
LEG = G_FIXED + G_COXA + G_THIGH + G_SHIN
BODY = ("tub", "rail_nose", "frame", "board", "board2", "pillars")
PRINTED = (("tub", 1), ("frame", 1), ("coxa", 4), ("thigh", 4), ("shin", 4))
COLOURS = dict(cc.COLOURS, frame=cc.COLOURS["deck"], thigh=cc.COLOURS["link"], board2="#3f7d58", pillars=STEEL)
lc.ROUGH.update(pillars=0.15, board2=0.3)

def leg_mats(al, be, sx=1.0, sy=1.0, swing=0.0):
    ML = M_leg(sx, sy, swing)
    m = {n: M_leg(sx, sy, 0.0) for n in G_FIXED}
    m.update({n: ML for n in G_COXA})
    m.update({n: ML @ M_thigh(al) for n in G_THIGH})
    m.update({n: ML @ M_shin(al, be) for n in G_SHIN})
    return m

def robot_items(al, be, dz, dy=0.0, body=BODY, legs=True):
    """Whole robot for a picture or an extent: chassis underside of the hip servos at height dz."""
    P = Tr(0, dy, dz)
    items = [(n, P) for n in body]
    if legs:
        for sx in (1.0, -1.0):
            for sy in (1.0, -1.0):
                items += [(n, P @ M) for n, M in leg_mats(al, be, sx, sy).items()]
    return items

def build():
    s = dict(hip=cc.servo_hip(), horn_hip=cc.horns()[0], coxa=coxa(), knee=servo_lying(0.0), foot=servo_lying(FEM, True), horn_knee=horn_lying(0.0),
             horn_foot=horn_lying(FEM), thigh=thigh(), shin=shin(), rail_shin=rail_shin(), boot=boot(), tub=tub(), rail_nose=rail_nose(), frame=frame(),
             board=board(BZ), board2=board(B2Z), pillars=pillars())
    files, info, pts = {}, {}, {}
    for name, sol in s.items():
        vs, ts = sol.val().tessellate(0.03, 0.15)
        V, F = np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts)
        files[name] = os.path.join(TMP, f"ssl_{name}.ply")
        lc.write_flat(files[name], V, F)
        info[name] = (sol.val().Volume(), V.min(0), V.max(0))
        pts[name] = V[ConvexHull(V).vertices]
    return s, files, info, pts

def mv(M, P):
    return P @ M[:3, :3].T + M[:3, 3]

def extent(pts, items):
    P = np.vstack([mv(M, pts[n]) for n, M in items])
    return P.min(0), P.max(0)

# ---------------------------------------------------------------- clash checks
def shp(w):
    return w.val() if isinstance(w, cq.Workplane) else w

def tf(w, M):
    """A solid moved by a 4x4 matrix (rotation + shift, or the same mirrored in y)."""
    if np.linalg.det(M[:3, :3]) < 0:
        return tf(w, np.diag([1.0, -1.0, 1.0, 1.0]) @ M).mirror("XZ")
    t = gp_Trsf()
    t.SetValues(*[float(v) for v in M[:3].ravel()])
    return shp(w).moved(cq.Location(t))

def bbx(a):
    b = shp(a).BoundingBox()
    return np.array([b.xmin, b.ymin, b.zmin]), np.array([b.xmax, b.ymax, b.zmax])

def vol(a, b):
    try:
        return shp(a).intersect(shp(b)).Volume()
    except Exception:
        return 0.0

def boxed(d):
    return {n: (shp(o),) + bbx(o) for n, o in d.items()}

def hits(movers, static, tol=0.5):
    """movers: {name: shape}; static: boxed dict. Names of the pairs that overlap by more than tol mm3."""
    out = []
    for a, m in movers.items():
        lo, hi = bbx(m)
        for b, (o, blo, bhi) in static.items():
            if np.all(lo < bhi) and np.all(blo < hi) and vol(m, o) > tol:
                out.append(f"{a}/{b}")
    return out

def posed(s, al, be, sx=1.0, sy=1.0, swing=0.0, names=LEG):
    m = leg_mats(al, be, sx, sy, swing)
    return {n: tf(s[n], m[n]) for n in names}

def fuse(s, names):
    out = s[names[0]]
    for n in names[1:]:
        out = out.union(s[n])
    return out

OK_PAIRS = ({"shin", "rail_shin"}, {"shin", "boot"}, {"tub", "rail_nose"})

def pose_clashes(s, al, be, others=True):
    """Front left leg in the pose against itself, the chassis, and (others) the front right and rear left legs in the same pose."""
    leg = posed(s, al, be)
    bad, names = [], list(leg)
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if {a, b} not in OK_PAIRS and vol(leg[a], leg[b]) > 0.5:
                bad.append(f"{a}/{b}")
    bad += hits({n: leg[n] for n in G_COXA + G_THIGH + G_SHIN}, boxed({n: s[n] for n in BODY}))
    bad += hits({n: leg[n] for n in G_FIXED}, boxed({n: s[n] for n in ("frame", "board", "board2", "pillars")}))
    if vol(leg["hip"], s["tub"]) > 0.5:
        bad.append("hip/tub")
    if others:
        for k, (sx, sy) in (("front right", (1.0, -1.0)), ("rear left", (-1.0, 1.0))):
            bad += hits(leg, boxed({f"{k} {n}": o for n, o in posed(s, al, be, sx, sy).items()}))
    return bad

def body_clashes(s):
    bad = []
    for i, a in enumerate(BODY):
        for b in BODY[i + 1:]:
            if {a, b} not in OK_PAIRS and vol(s[a], s[b]) > 0.5:
                bad.append(f"{a}/{b}")
    rear = posed(s, A0, B0, -1.0, 1.0)                                    # the rear leg sees no nose, so check it too
    return bad + hits({f"rear left {n}": o for n, o in rear.items() if n != "hip"}, boxed({n: s[n] for n in BODY}))

def scan(test, start, lo, hi):
    """Walk from `start` both ways in 5 degree steps, then 1 degree, until test() returns something. -> [(angle, stop), (angle, stop)]"""
    ends = []
    for step in (-1, 1):
        x, stop = start, []
        while lo <= x + 5 * step <= hi:
            stop = test(x + 5 * step)
            if stop:
                break
            x += 5 * step
        if stop:
            for _ in range(4):
                h = test(x + step)
                if h:
                    stop = h
                    break
                x += step
        ends.append((x, stop))
    return ends

def ranges(s, info):
    """Clear joint ranges of the front left leg, measured with solids. Cached in the temp folder per geometry (volumes, sizes, layout)."""
    sig = [(n, round(v, 2), np.round(lo, 2).tolist(), np.round(hi, 2).tolist()) for n, (v, lo, hi) in sorted(info.items())]
    key = hashlib.md5(repr((sig, A0, B0, SPLAY, XH, YH, COXA, KZ, FEM, PH_CAP, "v2")).encode()).hexdigest()[:12]
    path = os.path.join(TMP, f"ssl_ranges_{key}.npz")
    if os.path.exists(path):
        d = np.load(path, allow_pickle=True)
        return {k: d[k].item() if d[k].shape == () else d[k] for k in d.files}
    TG, SG, ML = fuse(s, G_THIGH), fuse(s, G_SHIN), M_leg()
    st = posed(s, A0, B0, names=G_FIXED + G_COXA)
    static = boxed(dict({n: s[n] for n in BODY}, **{f"own {n}": o for n, o in st.items()}))
    R = {}
    # knee: the thigh (with both servos) about the knee axis, against the hip bracket, the hip servo and the chassis
    k = scan(lambda al: hits({"thigh": tf(TG, ML @ M_thigh(al))}, static), int(A0), -120, 120)
    R.update(alo=k[0][0], ahi=k[1][0], alo_stop=", ".join(k[0][1]), ahi_stop=", ".join(k[1][1]))
    # ankle: the shin about the ankle axis, against the thigh and its two servos (same at every knee angle)
    tg = boxed({"thigh": TG})
    k = scan(lambda ph: hits({"shin": tf(SG, Tr(FEM, 0, 0) @ Ryu(ph + 90))}, tg), int(B0 - 90 - A0), -200, 120)
    R.update(plo=k[0][0], phi=k[1][0], plo_stop=", ".join(k[0][1]), phi_stop=", ".join(k[1][1]))
    # shin against bracket, hip servo and chassis: depends on both angles, 5 degree grid
    als = np.arange(5 * math.floor(R["alo"] / 5), 5 * math.ceil(R["ahi"] / 5) + 1, 5)
    phs = np.arange(5 * math.floor(R["plo"] / 5), 5 * math.ceil(min(R["phi"], PH_CAP) / 5) + 1, 5)
    grid = np.ones((len(als), len(phs)), bool)
    for i, al in enumerate(als):
        for j, ph in enumerate(phs):
            grid[i, j] = not hits({"shin": tf(SG, ML @ M_shin(al, ph + 90 + al))}, static)
    R.update(als=als, phs=phs, grid=grid)
    # hip: the whole leg in the drawn stance about the hip axis
    nb = {f"{k} {n}": o for k, (sx, sy) in (("front right", (1.0, -1.0)), ("rear left", (-1.0, 1.0))) for n, o in posed(s, A0, B0, sx, sy).items()}
    own = boxed(dict({n: s[n] for n in BODY}, **{f"own {n}": st[n] for n in G_FIXED}))
    for tag, stat in (("", own), ("n", boxed(nb))):
        def test(sw):
            M = M_leg(swing=sw)
            return hits({"bracket": tf(s["coxa"], M), "thigh": tf(TG, M @ M_thigh(A0)), "shin": tf(SG, M @ M_shin(A0, B0))}, stat)
        k = scan(test, 0, -130, 130)
        R.update({f"h{tag}lo": k[0][0], f"h{tag}hi": k[1][0], f"h{tag}lo_stop": ", ".join(k[0][1][:3]), f"h{tag}hi_stop": ", ".join(k[1][1][:3])})
    np.savez(path, **R)
    return R

# ---------------------------------------------------------------- kinematics and searches
def survey(R, pts):
    """Every knee / ankle angle pair (1 degree) inside the clear ranges: where the foot is, what is lowest and highest."""
    al, ph = np.arange(R["alo"], R["ahi"] + 1), np.arange(R["plo"], min(R["phi"], PH_CAP) + 1)
    AL, PH = np.meshgrid(al, ph, indexing="ij")
    BE = PH + 90 + AL
    ia, ip = (AL - R["als"][0]) / 5.0, (PH - R["phs"][0]) / 5.0
    g = R["grid"]
    f0, c0 = np.floor(ia).astype(int), np.minimum(np.ceil(ia).astype(int), g.shape[0] - 1)
    f1, c1 = np.floor(ip).astype(int), np.minimum(np.ceil(ip).astype(int), g.shape[1] - 1)
    ok = g[f0, f1] & g[f0, c1] & g[c0, f1] & g[c0, c1]                     # clear only if the four grid points round it are
    a, b = np.radians(AL), np.radians(BE)
    ax, az = COXA + FEM * np.cos(a), KZ + FEM * np.sin(a)
    fx = ax + np.cos(b) * SOFF + np.sin(b) * (TIBZ - BOOT_R)               # centre of the tip's ball
    floor = az + np.sin(b) * SOFF - np.cos(b) * (TIBZ - BOOT_R) - BOOT_R   # underside of the ball
    TH = np.vstack([pts[n] for n in G_THIGH])
    tz = np.array([mv(M_thigh(x), TH)[:, 2] for x in al])
    tmin, tmax = tz.min(1)[:, None], tz.max(1)[:, None]
    SH = np.vstack([pts[n] for n in ("shin", "rail_shin")])
    bes = np.arange(BE.min(), BE.max() + 1)
    rz = np.sin(np.radians(bes))[:, None] * SH[None, :, 0] + np.cos(np.radians(bes))[:, None] * SH[None, :, 2]
    smin, smax = az + rz.min(1)[BE - bes[0]], az + rz.max(1)[BE - bes[0]]
    top_leg = np.maximum(np.maximum(tmax, smax), ZT1)
    return dict(al=AL, ph=PH, be=BE, ok=ok, ax=ax, az=az, fx=fx, floor=floor, tmin=tmin + 0 * az, smin=smin, top_leg=top_leg,
                belly=ZF0 - floor, height=top_leg - floor, arm_k=np.abs(fx - COXA) / 10, arm_a=np.abs(fx - ax) / 10,
                stands=ok & (tmin >= floor + 5.0) & (smin >= floor + 2.0) & (ZF0 - floor >= 5.0))

def pick(S, idx):
    return {k: float(v[idx]) for k, v in S.items()}

def numbers(al, be, pts):
    """The same quantities for one pose that need not be on the grid."""
    a, b = math.radians(al), math.radians(be)
    ax, az = COXA + FEM * math.cos(a), KZ + FEM * math.sin(a)
    fx = ax + math.cos(b) * SOFF + math.sin(b) * (TIBZ - BOOT_R)
    floor = az + math.sin(b) * SOFF - math.cos(b) * (TIBZ - BOOT_R) - BOOT_R
    lo, hi = extent(pts, [(n, M) for n, M in leg_mats(al, be).items() if n not in G_FIXED])
    return dict(al=al, be=be, ph=be - 90 - al, ax=ax, az=az, fx=fx, floor=floor, belly=ZF0 - floor, top_leg=hi[2], height=hi[2] - floor,
                arm_k=abs(fx - COXA) / 10, arm_a=abs(fx - ax) / 10)

def stance(p):
    r = p["fx"] / math.sqrt(2)
    return 2 * (XH + r), 2 * (YH + r)

def lift_tables(S):
    """Per 2 mm of foot reach: the highest the tip can be held with the strut no more than LIFT_LEAN from vertical
    (so the tip is clearly the lowest point of the lifted shin)."""
    low = np.where(S["ok"] & (np.abs(S["be"]) <= LIFT_LEAN) & (S["floor"] <= S["smin"]), S["floor"], -1e9)
    k = np.round(S["fx"] / 2.0).astype(int)
    k0 = k.min() - 2
    best = np.full(k.max() - k0 + 3, -1e9)
    np.maximum.at(best, k - k0, low)
    near = np.maximum(np.maximum(best, np.roll(best, 1)), np.roll(best, -1))    # within about 3 mm of the same reach
    out = np.maximum.accumulate(best[::-1])[::-1]                               # at this reach or further out
    return k - k0, near, out

def gripper_fit(s):
    """The baseline leg gripper moved from the baseline shin to this one: same strut section, same rail start, same tip."""
    import leg_gripper_concept as lg
    d = (SOFF - cc.XA, 0.0, -TIBZ - cc.FLOOR)
    mine = boxed({"shin": s["shin"], "rail": s["rail_shin"]})
    parts = {"base": lg.base().translate(d), "servo": lg.servo().translate(d)}
    for ang in range(-30, 136, 15):
        parts[f"finger {ang}"] = lg.finger(ang).translate(d)
    bad = hits(parts, mine, tol=0.3)
    return bad, lg.RZ1 - lg.RZ0, lg.SERVO_G

if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 64
    s, files, info, PTS = build()
    R = ranges(s, info)
    S = survey(R, PTS)
    half = RATED / 2
    trot, four_ft = ROBOT_KG / 2, ROBOT_KG / 4
    N = numbers(A0, B0, PTS)
    # ---- sizes in the drawn stance
    lo, hi = extent(PTS, robot_items(A0, B0, -N["floor"]))
    clo, chi = extent(PTS, [(n, np.eye(4)) for n in ("tub", "rail_nose", "frame")])
    hlo, hhi = extent(PTS, [(n, M_leg(sx, sy)) for sx in (1.0, -1.0) for sy in (1.0, -1.0) for n in G_FIXED])
    body_top = max(info[n][2][2] for n in BODY) - N["floor"]
    sl, sw = stance(N)
    print(f"links: hip axis to knee axis {COXA:.0f}, knee to ankle {FEM:.0f}, ankle to floor {TIBZ:.0f} mm (baseline 35 / 55 / 90); strut {SOFF:.0f} mm outward of the ankle axis")
    print(f"drawn stance: thigh {A0:.0f} deg above level, strut {B0:.0f} deg out from vertical, shin {N['ph']:.0f} deg from the thigh line; hip axes at X +-{XH:.1f}, Y +-{YH:.1f}")
    print(f"overall standing: {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2]:.0f} mm, no tools")
    print(f"chassis: {chi[0] - clo[0]:.0f} x {chi[1] - clo[1]:.0f} x {chi[2] - clo[2]:.0f} mm printed, nose rail included ({hhi[0] - hlo[0]:.0f} x {hhi[1] - hlo[1]:.0f} over the hip servos; "
          f"baseline {2 * cc.XE:.0f} x {2 * (cc.YH + OFF):.0f})")
    print(f"stance: {sl:.0f} x {sw:.0f} mm (baseline 209 x 209); foot {N['fx']:.0f} mm from its hip axis")
    print(f"belly: {N['belly']:.1f} mm")
    print(f"body top: {body_top:.1f} mm (frame; top of the second board {B2Z + 1.6 - N['floor']:.1f}, bare boards, {FZ1 - B2Z - 1.6:.1f} mm of part height before it shows above the frame)")
    print(f"leg top: {N['top_leg'] - N['floor']:.1f} mm (shin fork; ankle axis {N['az'] - N['floor']:.1f}, top of the hip brackets {ZT1 - N['floor']:.1f})")
    print(f"leg height: {N['height']:.1f} mm in the drawn stance, tip to the top of the shin fork (knee and foot servos themselves are {W:.1f} high lying down); "
          f"{ZT1 - ZB0:.0f} mm with the leg laid flat (the hip bracket)")
    # ---- weights
    grams, pieces, leg_g = 0.0, 0, 0.0
    for n, k in PRINTED:
        v = info[n][0] + (info["rail_nose"][0] if n == "tub" else info["rail_shin"][0] if n == "shin" else 0.0)
        plo, phi_ = info[n][1], info[n][2]
        grams, pieces = grams + k * v / 1000 * 1.01, pieces + k
        leg_g += v / 1000 * 1.01 if k == 4 else 0.0
        print(f"  {n:6s} {v / 1000:6.2f} cm3 = {v / 1000 * 1.01:5.1f} g nylon (x{k})   {phi_[0] - plo[0]:.0f} x {phi_[1] - plo[1]:.0f} x {phi_[2] - plo[2]:.0f} mm")
    print(f"printed: {grams:.0f} g solid nylon in {pieces} pieces, whole robot (baseline 342 g in 14); {leg_g:.0f} g in 3 pieces per leg; chassis {grams - 4 * leg_g:.0f} g in 2")
    print(f"  12 servos {12 * cc.SERVO_G:.0f} g; with {EXTRA_G:.0f} g assumed for boards, leads and screws: {grams + 12 * cc.SERVO_G + EXTRA_G:.0f} g, no battery. Torques below use the brief's {ROBOT_KG * 1000:.0f} g.")
    # ---- torque sum for the chosen lengths
    print(f"knee torque: {trot:.2f} kg per foot in a trot x {N['arm_k']:.2f} cm (foot {N['fx']:.0f} mm from the hip axis less {COXA:.0f} to the knee axis) = {trot * N['arm_k']:.1f} kg.cm "
          f"= {100 * trot * N['arm_k'] / RATED:.0f} % of {RATED:.0f}; ankle {trot * N['arm_a']:.1f} kg.cm")
    print(f"  half rating ({half:.1f} kg.cm) in a trot allows the foot {half / trot * 10:.0f} mm out from the knee axis; fully laid out the foot is {FEM + math.hypot(SOFF, TIBZ - BOOT_R):.0f} mm out "
          f"({trot * (FEM + math.hypot(SOFF, TIBZ - BOOT_R)) / 10:.1f} kg.cm in a trot, {four_ft * (FEM + math.hypot(SOFF, TIBZ - BOOT_R)) / 10:.1f} on four feet)")
    print(f"  so torque does not set the lengths. Thigh = the two servos back to back; shin = what puts the belly at {N['belly']:.0f} mm with the knees {N['az'] - N['floor'] - body_top:.0f} mm above the body top.")
    # ---- ranges
    print(f"knee range: {R['alo']:+d} to {R['ahi']:+d} deg from level = {R['ahi'] - R['alo']} deg (stops: down on {R['alo_stop'] or 'nothing'}; up on {R['ahi_stop'] or 'nothing'}); servo travel 240")
    print(f"ankle range: {R['plo']:+d} to {R['phi']:+d} deg from the thigh line = {R['phi'] - R['plo']} deg (stops: folded on {R['plo_stop'] or 'nothing'}; opened on {R['phi_stop'] or 'nothing'}); "
          f"the searches use up to {PH_CAP:+d} only")
    print(f"  shin against hip bracket, hip servo and chassis on a 5 deg grid: {int((~R['grid']).sum())} of {R['grid'].size} knee/ankle pairs blocked, all excluded from the searches")
    print(f"hip swing: {R['hhi']} deg forward and {-R['hlo']} deg backward for the front left leg in the drawn stance, against chassis and own hip servo "
          f"(stops: forward on {R['hhi_stop'] or 'nothing, limit of the check'}; backward on {R['hlo_stop'] or 'nothing, limit of the check'})")
    print(f"  against the neighbouring legs standing still: {R['hnhi']} forward (front right: {R['hnhi_stop'] or 'not reached'}), {-R['hnlo']} backward (rear left: {R['hnlo_stop'] or 'not reached'})")
    # ---- lowest crouch
    cand = S["stands"] & (S["fx"] >= COXA + 30.0) & (four_ft * np.maximum(S["arm_k"], S["arm_a"]) <= half)
    hmin = S["height"][cand].min()
    near = cand & (S["height"] <= hmin + 0.5)
    C = pick(S, np.unravel_index(np.where(near, S["fx"], 1e9).argmin(), near.shape))
    C = numbers(C["al"], C["be"], PTS)
    cl, cw = stance(C)
    clo_, chi_ = extent(PTS, robot_items(C["al"], C["be"], -C["floor"]))
    print(f"lowest crouch: {C['height']:.1f} mm overall, on its four feet with {C['belly']:.1f} mm under the belly; thigh {C['al']:+.0f} deg, shin {C['ph']:+.0f} deg from the thigh line. "
          f"Found by a 1 deg search over knee and ankle angles inside the clear ranges (thigh at least 5 and shin 2 mm off the floor, feet at least 30 mm outside the knee axes, torque on four feet under half rating), narrowest of the lowest.")
    print(f"  stance in the lowest crouch: {cl:.0f} x {cw:.0f} mm, robot {chi_[0] - clo_[0]:.0f} x {chi_[1] - clo_[1]:.0f} mm overall; knee {four_ft * C['arm_k']:.1f} kg.cm on four feet, "
          f"{ROBOT_KG / 3 * C['arm_k']:.1f} on three, {trot * C['arm_k']:.1f} in a trot ({100 * trot * C['arm_k'] / RATED:.0f} %)")
    for cap in (N["fx"], N["fx"] + 40, N["fx"] + 80):
        m = cand & (S["fx"] <= cap)
        if m.any():
            q = pick(S, np.unravel_index(np.where(m, S["height"], 1e9).argmin(), m.shape))
            print(f"  lowest with the feet no further than {cap:.0f} mm from the hip axes (stance {2 * (YH + cap / math.sqrt(2)):.0f} wide): {q['height']:.1f} mm overall, belly {q['belly']:.1f}, "
                  f"thigh {q['al']:+.0f} deg, shin {q['ph']:+.0f}")
    # ---- tallest stand
    load_ok = S["stands"] & (trot * np.maximum(S["arm_k"], S["arm_a"]) <= half)
    tall = {}
    for tag, margin in (("A", 0.0), ("B", 30.0)):
        m = load_ok & (S["fx"] >= COXA + margin)
        tall[tag] = pick(S, np.unravel_index(np.where(m, S["belly"], -1e9).argmax(), m.shape))
    TA, TB = tall["A"], tall["B"]
    print(f"tallest stand: {TA['belly']:.1f} mm belly, legs straight down (thigh {TA['al']:+.0f} deg, shin {TA['ph']:+.0f}); knee {trot * TA['arm_k']:.1f} kg.cm in a trot; "
          f"stance {stance(TA)[0]:.0f} x {stance(TA)[1]:.0f} mm, the feet under the knee axes: stilts, no sideways bracing")
    print(f"  tallest stand with every foot at least 30 mm outside its knee axis: {TB['belly']:.1f} mm belly (thigh {TB['al']:+.0f} deg, shin {TB['ph']:+.0f}); "
          f"knee {trot * TB['arm_k']:.1f} kg.cm in a trot ({100 * trot * TB['arm_k'] / RATED:.0f} %); stance {stance(TB)[0]:.0f} x {stance(TB)[1]:.0f} mm; overall {TB['height']:.0f} high")
    print(f"  belly range {C['belly']:.0f} to {TB['belly']:.0f} mm (to {TA['belly']:.0f} on stilts); overall height {C['height']:.0f} to {TB['height']:.0f} mm")
    # ---- foot lift
    kk, near_t, out_t = lift_tables(S)
    def lifts(al, be):
        p = numbers(al, be, PTS)
        k = int(round(p["fx"] / 2.0)) - (int(np.round(S["fx"] / 2.0).min()) - 2)
        return near_t[k] - p["floor"], out_t[k] - p["floor"]
    up_n, out_n = lifts(A0, B0)
    up_t, out_t_ = lifts(TB["al"], TB["be"])
    up_all = np.where(load_ok & (S["fx"] >= COXA + 30.0), near_t[kk] - S["floor"], -1e9)
    Q = pick(S, np.unravel_index(up_all.argmax(), up_all.shape))
    both = np.minimum(up_all, S["belly"])
    Q2 = pick(S, np.unravel_index(both.argmax(), both.shape))
    reach_up = np.where(S["ok"], S["floor"], -1e9).max() - N["floor"]
    print(f"foot lift: {up_n:.0f} mm straight up from the drawn stance (tip stays within 3 mm of its reach, strut within {LIFT_LEAN} deg of vertical; the other three standing, "
          f"taken at trot load, {100 * trot * N['arm_k'] / RATED:.0f} % of rating); {out_n:.0f} mm if the foot may swing further out")
    print(f"  with the shin turned upwards the tip can be raised to {reach_up:.0f} mm above the floor from the drawn stance (reach for a leg tool, not a step)")
    print(f"  from the tall stand (belly {TB['belly']:.0f}): {up_t:.0f} mm straight up, {out_t_:.0f} mm swinging out")
    print(f"  best straight-up lift over all stances under half rating: {up_all.max():.0f} mm, standing with the belly at {Q['belly']:.0f} mm")
    print(f"  highest obstacle that passes under a lifted foot AND under the belly: {both.max():.0f} mm (belly {Q2['belly']:.0f}, thigh {Q2['al']:+.0f} deg, stance {stance(Q2)[1]:.0f} wide)")
    # ---- gripper
    gbad, glen, gg = gripper_fit(s)
    print(f"gripper: {'yes, unchanged' if not gbad else 'NO: ' + ', '.join(gbad[:4])}. Same 14 mm strut, same rail start {RZ0 + TIBZ:.1f} mm above the floor, same tip; it uses the lowest {glen:.0f} of this "
          f"{RZ1 - RZ0:.0f} mm rail. Checked: base, micro servo and finger (-30 to 135 deg) against shin and rail with the shin vertical. Not checked: the grip with the strut leaning.")
    # ---- clashes
    for label, p in (("drawn stance", N), ("lowest crouch", C), ("tall stand (30 mm)", TB), ("tallest stand", TA)):
        bad = pose_clashes(s, p["al"], p["be"])
        print(f"clashes, {label}, front left leg against itself, chassis, front right and rear left legs: {bad if bad else 'none'}")
    bad = body_clashes(s)
    print(f"clashes, chassis parts against each other and the rear left leg against the chassis: {bad if bad else 'none'}")
    if "check" in sys.argv:
        raise SystemExit
    os.makedirs(os.path.join(HERE, "step"), exist_ok=True)
    for n, _ in PRINTED:
        sol = s[n].union(s["rail_shin"]) if n == "shin" else s[n].union(s["rail_nose"]) if n == "tub" else s[n]
        cq.exporters.export(sol, os.path.join(HERE, "step", f"spider_long_{n}.step"))

    from PIL import Image, ImageDraw
    def at(target, d, dist):
        d = np.asarray(d, float)
        return tuple(np.asarray(target, float) + dist * d / np.linalg.norm(d))
    # 1: the whole robot
    t = (0, 0, 62)
    r1 = lc.shot("ssl_r1.png", files, robot_items(A0, B0, -N["floor"]), cam=at(t, (0.74, 0.50, 0.44), 1230), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    # 2: from the front, three heights at one scale (two strips pasted into one panel)
    wn, wt = stance(N)[1] + 60, stance(TB)[1] + 60
    span = max(stance(C)[1] + 80, wn + wt + 110)
    dist = span / (2 * math.tan(math.radians(12)))
    def strip(fname, items, px):
        zmid = span * px / 1040 / 2 - 22
        return Image.open(lc.shot(fname, files, items, cam=at((0, 0, zmid), (1.0, 0.0, 0.07), dist), target=(0, 0, zmid), fov=24, colours=COLOURS, floor=0.0,
                                  spp=spp, size=(1040, px))).convert("RGB")
    yn, yt = -span / 2 + 40 + wn / 2, span / 2 - 40 - wt / 2
    top = strip("ssl_r2a.png", robot_items(C["al"], C["be"], -C["floor"]), 280)
    bot = strip("ssl_r2b.png", robot_items(A0, B0, -N["floor"], dy=yn) + robot_items(TB["al"], TB["be"], -TB["floor"], dy=yt), 500)
    pan = Image.new("RGB", (1040, 780), "#f6f4f0")
    pan.paste(top, (0, 0))
    pan.paste(bot, (0, 280))
    d = ImageDraw.Draw(pan)
    d.line((0, 280, 1040, 280), fill="#f6f4f0", width=4)
    px = lambda y: 520 + y / span * 1040                                    # camera on +X looks back: +Y is to the right
    d.text((14, 10), f"lowest crouch: {C['height']:.0f} mm high, belly {C['belly']:.0f} mm, feet {stance(C)[1]:.0f} mm apart", fill="#222", font=lc.font(20, True))
    for y, txt in ((yn, f"normal: belly {N['belly']:.0f} mm, {N['height']:.0f} high"), (yt, f"tall: belly {TB['belly']:.0f} mm, {TB['height']:.0f} high")):
        d.text((px(y) - d.textlength(txt, font=lc.font(20, True)) / 2, 292), txt, fill="#222", font=lc.font(20, True))
    r2 = os.path.join(TMP, "ssl_r2.png")
    pan.save(r2)
    # 3: one leg
    t = (62, 0, (N["top_leg"] + N["floor"]) / 2)
    one = [(n, np.linalg.inv(M_leg()) @ M) for n, M in leg_mats(A0, B0).items()]
    r3 = lc.shot("ssl_r3.png", files, one, cam=at(t, (0.42, -0.84, 0.30), 620), target=t, fov=24, colours=COLOURS, floor=N["floor"], spp=spp)
    # 4: chassis and the front right leg pulled apart (the two lying servos slide out of the ends of the thigh)
    Z = -N["floor"]
    u = np.array([math.cos(math.radians(SPLAY)), -math.sin(math.radians(SPLAY)), 0.0])
    out = lambda k, dz=0.0: Tr(*(k * u + [0, 0, Z + dz]))
    apart = [("tub", Tr(0, 0, Z)), ("rail_nose", Tr(0, 0, Z)), ("board", Tr(0, 0, Z + 22)), ("pillars", Tr(0, 0, Z + 44)), ("board2", Tr(0, 0, Z + 44)), ("frame", Tr(0, 0, Z + 84))]
    for sx, sy in ((1.0, 1.0), (-1.0, 1.0), (-1.0, -1.0)):
        apart += [(n, Tr(0, 0, Z) @ M_leg(sx, sy)) for n in G_FIXED]
    m = leg_mats(A0, B0, 1.0, -1.0)
    apart += [(n, out(0, 50) @ m[n]) for n in G_FIXED] + [("coxa", out(36) @ m["coxa"])]
    apart += [(n, out(100) @ m[n] @ Tr(-46, 0, 0)) for n in ("knee", "horn_knee")] + [("thigh", out(100) @ m["thigh"])]
    apart += [(n, out(100) @ m[n] @ Tr(46, 0, 0)) for n in ("foot", "horn_foot")] + [(n, out(178) @ m[n]) for n in G_SHIN]
    t = (105, -105, 80)
    r4 = lc.shot("ssl_r4.png", files, apart, cam=at(t, (0.62, 0.58, 0.54), 1500), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    lc.sheet(os.path.join(HERE, "sprawl_spider_long.png"), "Round 2: long-legged spider, low-slung body. Knees above the body, a flat pan hanging between the legs",
             [f"Belly from {C['belly']:.0f} mm (robot {C['height']:.0f} mm high, goes under furniture) to {TB['belly']:.0f} mm (steps over things), {N['belly']:.0f} mm in the normal stance. Links {COXA:.0f} / {FEM:.0f} / {TIBZ:.0f} mm. "
              f"Normal stance {sl:.0f} x {sw:.0f} mm, knee torque {trot * N['arm_k']:.1f} of {RATED:.0f} kg.cm in a trot.",
              f"Chassis {chi[0] - clo[0]:.0f} x {chi[1] - clo[1]:.0f} x {chi[2] - clo[2]:.0f} mm, {hhi[0] - hlo[0]:.0f} x {hhi[1] - hlo[1]:.0f} over the hip servos. Printed parts {grams:.0f} g in {pieces} pieces. "
              "Servo size, disc and screw positions are assumed. Leads are not drawn. No tools fitted."],
             [(r1, f"Whole robot, review colours, normal stance\nBoth boards sit low between the four hip servos; the frame clamps the servos. {hi[2]:.0f} mm high over the knees."),
              (r2, "From the front, one scale: lowest crouch, normal stance, tall stand\nThe crouch is low but very wide. Tall stand shown with the feet 30 mm outside the knee axes."),
              (r3, "One leg: hip servo flat, shaft vertical; knee and foot servos lying on their sides\nThe two lying servos are the thigh. The shin is one printed strut with the rail along it."),
              (r4, "Chassis and one leg pulled apart\nTub, main board, second board on pillars, frame. The knee and foot servos slide out of the ends of the thigh.")],
             [("tub", COLOURS["tub"]), ("frame", COLOURS["frame"]), ("hip bracket", COLOURS["coxa"]), ("thigh", COLOURS["thigh"]), ("shin", COLOURS["shin"]),
              ("tool rails", COLOURS["rail_nose"]), ("servos", COLOURS["hip"]), ("servo discs", COLOURS["horn_hip"]), ("main board", COLOURS["board"]),
              ("second board", COLOURS["board2"]), ("pillars", STEEL)], cols=2)
    print("sheet written")
