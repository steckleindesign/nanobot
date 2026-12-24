"""Round-2 variant "sprawl_stacked_knee" (2026-12-22): chassis + leg CONCEPT. FOR REVIEW ONLY, nothing is fitted or ordered.

The idea: the knee servo LIES ON ITS SIDE directly on top of the hip servo, body pointing inward over the chassis,
and its case turns with the hip. The hip-to-knee distance shrinks from the baseline's 35 mm to 12 mm, so a folded
leg adds almost nothing to the footprint seen from above.

Servo orientations (all Hiwonder LX-16A / HX-20L; sizes and assumptions are chassis_concept.py's):
  hip    as the baseline: lying across the body in a tub pocket, shaft vertical at the outer end.
  knee   lying on its side (25 mm high, 45 mm long) in a cradle on the hip bracket's top arm, shaft level and
         square to the leg, body pointing INWARD. The shaft is 12 mm outboard of the hip axis (XK), which centres
         the knee servo's body over the hip shaft: the swept circle over the chassis is then as small as it gets.
  foot   lying along the thigh, case screwed between the thigh's two side plates, shaft level at the OUTER end.
         The shin is a fork and a stick on the foot servo's two discs; there is no servo below the ankle.

What the sweeping knee servo does to the boards (worked out in `check`): the cradle sweeps a 33 mm circle round
every hip axis between 36.5 and 65.5 mm above the hip servo's underside. Boards on posts as in the baseline would
sit in that layer, so they must go either ABOVE it (main board 67 mm up, chassis about 104 mm high) or out of it.
Drawn here: both boards drop into a bay between the front and rear hip pockets, under a flat lid. That makes the
chassis 50 mm longer than the baseline but only 43.5 mm high, and nothing on the lid is in the way of the legs.

Printed parts (5 different, 14 pieces):
  tub    hip pockets front and rear as the baseline, a 101 x 61 mm bay between them for both boards (belly pan
         level with the underside of the hip brackets), nose with the standard tool rail.
  deck   flat lid: clamps the four hip servos, closes the bay (window over the second board), four M3 into captive nuts.
  coxa   hip bracket: bottom arm on the hip servo's idler, web round its outer end, top arm widened into a platform
         with a three-walled cradle for the knee servo. The platform hides the hip disc screws: fit those first.
  link   thigh: two side plates on the knee servo's two discs, pads that clamp the foot servo's case, one cross bar.
  shin   foot piece: two rings on the foot servo's discs, a cross bar, a V and a 14 mm square stick with the
         standard tool rail and the baseline's push-on rubber tip.

ASSUMED as in the baseline: case height HC, shaft offset OFF, disc size and EVERY screw position in a servo case.
New assumptions: the foot servo's case can be clamped by screws through its two large faces and carry the thigh's
bending load; the knee servo can be held by its inner 22 mm. Leads are NOT drawn.

Frames. Leg: x outward, y across the leg, z up, hip axis = z axis, z = 0 = underside of the hip servo.
Thigh: knee axis at the origin, u (= x) along the thigh, v (= z) up. Shin: ankle axis at the origin, stick along -z.
Chassis solids: X forward, Y left, z as in the leg frame. Pictures: Z up from the floor.
Angles. theta: hip, 0 = straight ahead for a front leg, 90 = straight out (drawn 45). alpha: thigh above level
(drawn -10). psi: shin from the thigh's line, 0 = straight on, 90 = square to it on the under side (drawn 80).
Run: SHELL_TMP=<dir> uv run --with cadquery --with mitsuba --with numpy --with scipy --with pillow python sprawl_stacked_knee.py [spp] [check]
  -> sprawl_stacked_knee.png, step/*.step"""
import sys, os, math, json, hashlib
import numpy as np
import cadquery as cq
from scipy.spatial import ConvexHull
from OCP.gp import gp_Trsf
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "chassis_concept"))
sys.path.insert(0, os.path.join(HERE, "..", "..", "gripper_concept"))
import chassis_concept as cc         # baseline constants and helpers; importing builds nothing
from chassis_concept import box, rbox, zc, yc, xc, dovetail_x, L, W, HC, OFF, HG, HR, c, T, ARM0, ZT0, ZT1, ZB0, ZB1, HY, COL, RAIL_D, RAIL_F
lc = cc.lc
TMP = lc.TMP
SLUG = "sprawl_stacked_knee"

# ---- leg layout ----
XK = 12.0                            # knee axis outboard of the hip axis: centres the knee servo over the hip shaft
XW0, XW1, WEB = 18.0, 22.0, 12.0     # hip bracket web (the hip servo's corner sweeps 16.5 mm); half width
KZ = ZT1 + c + W / 2                 # knee axis height: the knee servo lies on the top arm
PW = HY + c + 3.0                    # half width of the platform and cradle
TAILX = XK - (L - OFF) - c - 3.0     # inner end of the cradle
ZW = KZ + 8.0                        # top of the cradle walls
FEM, TIB = 56.0, 80.0                # knee axis -> ankle axis, ankle axis -> floor
A0 = -10.0                           # drawn pose: thigh 10 deg below level, shin vertical
PSI0 = 90.0 + A0
PY0, PY1 = HY + ARM0, HY + ARM0 + T  # side plates of thigh and shin, outside the discs
UE = FEM - 12.0                      # the thigh plates stop here: the shin's rings turn beyond
U0 = FEM - (L - OFF) - c - 3.2       # thigh cross bar, between the knee servo's sweep (16.5) and the foot servo's inner end
NECK = 6.0                           # half width of the shin's plates and bar (narrow = more ankle travel)
BAR0, BAR1, TAPER = 17.5, 21.5, 16.0 # shin cross bar below the ankle axis (the foot servo's end sweeps 16.5), V below it
CZ0, CZ1 = -TIB + 16.0, -BAR1 - TAPER                # shin frame: straight stick
RZ0, RZ1 = -TIB + 17.5, -TIB + 39.5  # shin rail: same height above the floor and same length as the baseline's
ZA0 = KZ + FEM * math.sin(math.radians(A0))
XA0 = XK + FEM * math.cos(math.radians(A0))
FLOOR = ZA0 - TIB                    # drawn pose, leg frame
# ---- chassis layout ----
XI = 50.5                            # half length of the board bay (board 100 + 0.5 each end)
XO = XI + 4.0                        # bay end wall = bay-side wall of a hip pocket
XH = XO + c + W / 2                  # hip axes at +-XH
XE = XH + W / 2 + c + 4.0            # front and back faces of the tub
NX = XE + 7.0                        # front face of the nose
YH = 42.0                            # hip axes from the centre line, as the baseline
YG = YH - 13.0                       # the pockets end here: the bracket arms (12 mm discs) turn outside
YIN = YH - (L - OFF)                 # inner end of a hip servo
YB = 30.5                            # half width of the bay
YW = YB + 2.5                        # bay side walls 2.5 mm
ZF0, FLR = ZB0, 2.0                  # belly pan under the bay: level with the brackets' underside; thickness
BZ = -1.0                            # underside of the main board (5 mm of lead space under it)
PILLAR = 22.0
B2Z = BZ + 1.6 + PILLAR              # underside of the second board
DZ0, DZ1 = HC, HC + 3.0              # deck
WINX, WINY = 40.0, 22.0              # window in the deck over the second board
SPLAY = 45.0
POSTS = [(sx * 46.0, sy * 26.0) for sx in (1, -1) for sy in (1, -1)]     # board holes, 92 x 52 mm
TOPSCREWS = [(XE - 7.5, 0.0), (-(XE - 7.5), 0.0), (0.0, YW + 3.5), (0.0, -(YW + 3.5))]   # deck M3
ROBOT_KG, RATED = 1.1, 17.0          # from the brief: robot mass for the torque numbers, servo rating at 6 V (kg.cm)
NYLON = 1.01

# ---------------------------------------------------------------- matrices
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

def M_thigh(alpha):                  # thigh frame -> leg frame
    return Tr(XK, 0, KZ) @ Ry_up(alpha)

def M_shin(alpha, psi):              # shin frame -> leg frame
    return M_thigh(alpha) @ Tr(FEM, 0, 0) @ Ry_up(90.0 - psi)

def mv(M, P):
    return P @ M[:3, :3].T + M[:3, 3]

def tf(sol, M):                      # a solid moved by a rigid 4 x 4 matrix
    t = gp_Trsf()
    t.SetValues(*[float(v) for v in np.asarray(M, float)[:3].ravel()])
    return cq.Workplane(obj=sol.val().moved(cq.Location(t)))

def hull_plate(corners, cx, cz, r, y0, y1):
    """Plate in the x-z plane: the convex outline of some corner points and a circle, from y0 to y1."""
    P = np.array(list(corners) + [(cx + r * math.cos(t), cz + r * math.sin(t)) for t in np.linspace(0, 2 * math.pi, 48, endpoint=False)])
    pts = [tuple(map(float, P[i])) for i in ConvexHull(P).vertices]
    return cq.Workplane("XZ").polyline(pts).close().extrude(-(y1 - y0)).translate((0, y0, 0)).union(yc(cx, cz, r, y0, y1))

def disc_holes_y(p, x, z, y0, y1):   # shaft access and four disc screws, along y
    p = p.cut(yc(x, z, 4.0, y0, y1))
    for j in range(4):
        a = math.radians(45 + 90 * j)
        p = p.cut(yc(x + 7 * math.cos(a), z + 7 * math.sin(a), 1.15, y0, y1))
    return p

# ---------------------------------------------------------------- servos and discs
def servo_knee():                    # leg frame: on its side, shaft along y at the outer end, body inward
    return (box(XK - (L - OFF), XK + OFF, -HY, HY, KZ - W / 2, KZ + W / 2)
            .union(yc(XK, KZ, 6.0, HY, HY + HG)).union(yc(XK, KZ, 6.0, -HY - HG, -HY)))

def servo_foot():                    # thigh frame: on its side along the thigh, shaft along y at the outer end
    return (box(FEM - (L - OFF), FEM + OFF, -HY, HY, -W / 2, W / 2)
            .union(yc(FEM, 0, 6.0, HY, HY + HG)).union(yc(FEM, 0, 6.0, -HY - HG, -HY)))

def discs_y(x, z):
    return yc(x, z, HR, HY + HG, HY + ARM0).union(yc(x, z, HR, -HY - ARM0, -HY - HG))

# ---------------------------------------------------------------- printed leg parts
def coxa():                          # leg frame
    plat = rbox(TAILX, XK + OFF, -PW, PW, ZT0, ZT1, 3.0)                   # top arm = platform under the knee servo
    bot = zc(0, 0, 12.0, ZB0, ZB1).union(box(0, XW1, -WEB, WEB, ZB0, ZB1))
    web = box(XW0, XW1, -WEB, WEB, ZB0, ZT0)
    p = plat.union(bot).union(web)
    for sy in (1.0, -1.0):                                                 # cradle side walls: the knee servo's inner 22 mm
        y0, y1 = sorted((sy * (HY + c), sy * PW))
        p = p.union(box(TAILX, XK - 11.0, y0, y1, ZT1, ZW))
    p = p.union(box(TAILX, TAILX + 3.0, -PW, PW, ZT1, ZW))                 # end wall
    p = p.cut(box(TAILX - 1, TAILX + 4, -6, 6, KZ - 3.0, ZW + 1))          # PLACEHOLDER: notch for the knee servo's lead
    for z0, z1 in ((ZT0 - 1, ZT1 + 1), (ZB0 - 1, ZB1 + 1)):                # shaft access and four disc screws, top and bottom
        p = p.cut(zc(0, 0, 4.0, z0, z1))
        for k in range(4):
            a = math.radians(45 + 90 * k)
            p = p.cut(zc(7 * math.cos(a), 7 * math.sin(a), 1.15, z0, z1))
    for x in (XK - 18.0, XK - 30.0):                                       # ASSUMED: screws through the walls into the knee servo's case
        p = p.cut(yc(x, KZ, 1.15, -PW - 1, PW + 1))
    return p

def link():                          # thigh frame
    k = box(U0, U0 + 3.2, -PY1, PY1, -3.0, W / 2)                          # cross bar (upper part only: the lower corner must pass the hip bracket)
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * PY0, sy * PY1))
        k = k.union(hull_plate([(UE, -7.0), (UE, 7.0)], 0, 0, 11.0, y0, y1))             # side plate on the knee disc
        p0, p1 = sorted((sy * (HY + c), sy * PY0))
        k = k.union(box(U0, UE, p0, p1, -7.0, 7.0))                                    # pad against the foot servo's case
    k = disc_holes_y(k, 0, 0, -PY1 - 1, PY1 + 1)
    for u in (FEM - 17.0, FEM - 29.0):                                     # ASSUMED: screws through plate and pad into the foot servo's case
        k = k.cut(yc(u, 0, 1.15, -PY1 - 1, -HY)).cut(yc(u, 0, 1.15, HY, PY1 + 1))
    return k

def shin():                          # shin frame
    s = box(-NECK, NECK, -PY1, PY1, -BAR1, -BAR0)                          # cross bar under the foot servo's outer end
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * PY0, sy * PY1))
        s = s.union(yc(0, 0, 11.0, y0, y1)).union(box(-NECK, NECK, y0, y1, -BAR1, 0))
    vee = cq.Workplane("XY").workplane(offset=CZ1).rect(2 * COL, 2 * COL).workplane(offset=-BAR1 - CZ1).rect(2 * NECK, 2 * PY1).loft()
    win = cq.Workplane("YZ").polyline([(-15.0, -BAR1 - 1.0), (15.0, -BAR1 - 1.0), (0.0, -BAR1 - 12.5)]).close().extrude(2 * COL + 4).translate((-COL - 2, 0, 0))
    s = s.union(vee.cut(win)).union(box(-COL, COL, -COL, COL, CZ0, CZ1)).union(zc(0, 0, 5.5, -TIB + 6.0, CZ0))
    s = disc_holes_y(s, 0, 0, -PY1 - 1, PY1 + 1)
    zl = (RZ0 + RZ1) / 2                                                   # tool lock: M3 through the rail, nut slides in from the side
    return s.cut(xc(0, zl, 1.7, -2, COL + 1)).cut(box(1.5, 4.2, -2.9, COL + 1, zl - 2.9, zl + 2.9))

def rail_shin():
    zl = (RZ0 + RZ1) / 2
    return dovetail_x(COL, 0, RZ0, RZ1).cut(xc(0, zl, 1.7, COL - 1, COL + RAIL_D + 1))

def from_cc_shin(sol):               # a baseline solid built round the baseline foot -> this shin frame
    return sol.translate((-cc.XA, 0, -TIB - cc.FLOOR))

# ---------------------------------------------------------------- chassis
def tub():
    t = rbox(-XO, XO, -YW, YW, ZF0, HC, 5.0).cut(box(-XI, XI, -YB, YB, ZF0 + FLR, HC + 1))      # board bay
    for sx in (1.0, -1.0):
        x0, x1 = sorted((sx * (XO - 1.0), sx * XE))
        t = t.union(rbox(x0, x1, -YG, YG, -3.0, 0.0, 4.0))                                    # pocket floor
        x0, x1 = sorted((sx * (XE - 4.0), sx * XE))
        t = t.union(box(x0, x1, -YG, YG, 0, HC))                                              # outer pocket wall
        x0, x1 = sorted((sx * XO, sx * (XE - 4.0)))
        for sy in (1.0, -1.0):                                                                # end stops for the two servos
            y0, y1 = sorted((sy * (YIN - c - 3.0), sy * (YIN - c)))
            t = t.union(box(x0, x1, y0, y1, 0, HC))
        x0, x1 = sorted((sx * (XE - 11.0), sx * (XE - 4.0)))
        t = t.union(box(x0, x1, -4.5, 4.5, 0, HC))                                            # column for a deck screw
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * (YW - 0.5), sy * (YW + 7.0)))
        t = t.union(box(-4.5, 4.5, y0, y1, 12.0, HC))                                         # boss for a deck screw
    t = t.union(rbox(XE - 1, NX, -15, 15, -3.0, HC + 3.0, 2.0))                               # nose
    t = t.union(box(NX, NX + RAIL_D, -RAIL_F / 2, RAIL_F / 2, -3.0, 0.5))                     # stop under the nose rail
    for x, y in POSTS:
        t = t.union(zc(x, y, 3.5, ZF0 + FLR - 0.1, BZ))                                       # board posts
    for x, y in POSTS:                                                                        # board screw from above, nut pocket under the belly
        t = t.cut(zc(x, y, 1.7, ZF0 - 1, BZ + 1))
        t = t.cut(cq.Workplane("XY").polygon(6, 6.6).extrude(2.0).translate((x, y, ZF0 - 0.01)))
    for sx in (1.0, -1.0):
        x0, x1 = sorted((sx * (XI - 1), sx * (XO + 1)))
        t = t.cut(box(x0, x1, -(YIN - c - 3.0), YIN - c - 3.0, 4.0, HC - 6.0))                # hip leads into the bay, between the boards
        for sy in (1.0, -1.0):                                                                # ASSUMED: two screws per wall into the hip servo's case
            for z in (8.0, 24.0):
                for a, b in ((XI, XO), (XE - 4.0, XE)):
                    x0, x1 = sorted((sx * a - sx, sx * b + sx))
                    t = t.cut(xc(sy * (YIN + 12.0), z, 1.15, x0, x1))
        x = sx * (XE - 7.5)                                                                   # deck screw: clearance hole + nut slot open to the lead space
        x0, x1 = sorted((x + sx * 2.9, x - sx * 5.0))
        t = t.cut(zc(x, 0, 1.7, 14.0, HC + 1)).cut(box(x0, x1, -2.9, 2.9, 23.0, 25.7))
    for sy in (1.0, -1.0):
        y = sy * (YW + 3.5)
        y0, y1 = sorted((y - sy * 2.9, y + sy * 5.0))
        t = t.cut(zc(0, y, 1.7, 11.0, HC + 1)).cut(box(-2.9, 2.9, y0, y1, 23.0, 25.7))        # nut slot open to the outside
        for x in (-26.0, 26.0):                                                               # PLACEHOLDER: connector windows between the boards (also lighter)
            y0, y1 = sorted((sy * (YB - 1), sy * (YW + 1)))
            t = t.cut(rbox(x - 18.0, x + 18.0, y0, y1, 3.0, 21.0, 3.0, "|Y"))
    zl = HC / 2 + 1                                                                           # nose rail lock: M3 from the front, nut slot from above
    return t.cut(xc(0, zl, 1.7, XE + 1, NX + 1)).cut(box(NX - 4.7, NX - 2.0, -2.9, 2.9, zl - 2.9, HC + 4))

def rail_nose():
    return cc.rail_nose().translate((NX - cc.NX, 0, 0))

def deck():
    d = rbox(-XO, XO, -YW, YW, DZ0, DZ1, 5.0).union(rbox(-XE, XE - 1, -YG, YG, DZ0, DZ1, 4.0))
    d = d.union(rbox(-4.5, 4.5, -YW - 7.0, YW + 7.0, DZ0, DZ1, 2.0))
    d = d.cut(rbox(-WINX, WINX, -WINY, WINY, DZ0 - 1, DZ1 + 1, 5.0))                          # window over the second board
    for x, y in TOPSCREWS:                                                                    # countersunk M3: nothing may stand above the deck
        d = d.cut(zc(x, y, 1.7, DZ0 - 1, DZ1 + 1)).cut(cq.Workplane("XY").circle(3.2).workplane(offset=-1.6).circle(1.7).loft().translate((x, y, DZ1 + 0.01)))
    return d

def board(z):
    return cc.board().translate((0, 0, z - cc.BZ))

def pillars():
    p = None
    for x, y in POSTS:
        k = cq.Workplane("XY").polygon(6, 6.0).extrude(PILLAR).translate((x, y, BZ + 1.6))
        p = k if p is None else p.union(k)
    return p

# ---------------------------------------------------------------- assembly
GROUPS = dict(fixed=("hip", "horn_hip"), coxa=("coxa", "knee", "horn_knee"), thigh=("link", "foot", "horn_foot"), shin=("shin", "rail_shin", "boot"))
BODY = ("tub", "rail_nose", "deck", "board", "board2", "pillars")
PRINTED = (("tub", 1), ("deck", 1), ("coxa", 4), ("link", 4), ("shin", 4))
LEGS = (("front left", 1.0, 1.0), ("front right", 1.0, -1.0), ("rear left", -1.0, 1.0), ("rear right", -1.0, -1.0))
STEEL = "#8d9095"
COLOURS = dict(cc.COLOURS, board2="#3f7d58", pillars=STEEL)
lc.ROUGH.update(pillars=0.15, board2=0.3)

def leg_mats(theta, alpha, psi):
    """Front left leg, group -> chassis-coordinate matrix."""
    H = Tr(XH, YH, 0)
    Mc = H @ Rz(theta)
    return dict(fixed=H @ Rz(90.0), coxa=Mc, thigh=Mc @ M_thigh(alpha), shin=Mc @ M_shin(alpha, psi))

def robot_items(theta=SPLAY, alpha=A0, psi=PSI0, dx=0.0, dz=-FLOOR, hook=None, body=BODY):
    P = Tr(dx, 0, dz)
    items = [(n, P) for n in body]
    m = leg_mats(theta, alpha, psi)
    for name, sx, sy in LEGS:
        S = P @ np.diag([sx, sy, 1.0, 1.0])
        for g, names in GROUPS.items():
            items += [(n, S @ m[g]) for n in names]
        if hook == name:
            items.append(("hook", S @ m["shin"]))
    return items

def build():
    s = dict(hip=cc.servo_hip(), horn_hip=cc.horns()[0], coxa=coxa(), knee=servo_knee(), horn_knee=discs_y(XK, KZ), link=link(), foot=servo_foot(),
             horn_foot=discs_y(FEM, 0), shin=shin(), rail_shin=rail_shin(), boot=from_cc_shin(cc.boot()), hook=from_cc_shin(cc.hook()),
             tub=tub(), rail_nose=rail_nose(), deck=deck(), board=board(BZ), board2=board(B2Z), pillars=pillars())
    files, info, pts = {}, {}, {}
    for name, sol in s.items():
        vs, ts = sol.val().tessellate(0.03, 0.15)
        V, F = np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts)
        files[name] = os.path.join(TMP, f"ssk_{name}.ply")
        lc.write_flat(files[name], V, F)
        info[name] = (sol.val().Volume(), V.min(0), V.max(0))
        pts[name] = V[ConvexHull(V).vertices]
    return s, files, info, pts

def extent(pts, items):
    P = np.vstack([mv(M, pts[n]) for n, M in items])
    return P.min(0), P.max(0)

# ---------------------------------------------------------------- clash checks
def vol(a, b):
    try:
        return a.intersect(b).val().Volume()
    except Exception:
        return 0.0

def bb(sol):
    b = sol.val().BoundingBox()
    return np.array([b.xmin, b.ymin, b.zmin]), np.array([b.xmax, b.ymax, b.zmax])

def boxed(d):
    return {n: (sol,) + bb(sol) for n, sol in d.items()}

def hits(A, B, skip=()):
    out = []
    for a, (sa, alo, ahi) in A.items():
        for b, (sb, blo, bhi) in B.items():
            if {a, b} in skip or not (np.all(alo < bhi) and np.all(blo < ahi)):
                continue
            if vol(sa, sb) > 0.5:
                out.append(f"{a}/{b}")
    return out

def leg_placed(s, theta, alpha, psi, groups=("fixed", "coxa", "thigh", "shin")):
    m = leg_mats(theta, alpha, psi)
    return {g: boxed({n: tf(s[n], m[g]) for n in GROUPS[g]}) for g in groups}

def pose_hits(s, body, theta, alpha, psi, others=None, only=None):
    """What the front left leg touches at this pose: its own other groups, the chassis, and `others` (placed solids)."""
    g = leg_placed(s, theta, alpha, psi)
    pairs = only or (("fixed", "coxa"), ("fixed", "thigh"), ("fixed", "shin"), ("coxa", "thigh"), ("coxa", "shin"), ("thigh", "shin"))
    out = []
    for a, b in pairs:
        out += hits(g[a], g[b])
    if only is None:
        for a in ("coxa", "thigh", "shin"):
            out += hits(g[a], body)
            if others:
                out += hits(g[a], others)
    return out

def sweep(test, start, span=175):
    """Clear range of one angle about `start`: 5 degree steps, refined to 1 degree. -> (low, high, stop low, stop high)"""
    assert not test(start), test(start)
    ends = []
    for step in (-1, 1):
        x, stop = start, []
        while abs(x - start) < span:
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
    return [float(ends[0][0]), float(ends[1][0]), ends[0][1], ends[1][1]]

def foot_xz(alpha, psi):
    p = M_shin(alpha, psi) @ np.array([0, 0, -TIB, 1.0])
    return p[0], p[2]

def torque(alpha, psi):              # knee, static, trot: two feet share the robot
    return ROBOT_KG / 2 * abs(foot_xz(alpha, psi)[0] - XK) / 10.0

def stance_search(s, body, pts, info, krange, arange, mode):
    """mode 'crouch': smallest overall height standing on the rubber tips with 5 mm under chassis, brackets and thighs.
    mode 'tall': largest belly height with the knee torque at or under half the rating.
    Grid over the clear knee and ankle ranges (1 x 0.5 deg), best candidates verified with the solid clash check."""
    lowfix = min(min(info[n][1][2] for n in BODY), min(info[n][1][2] for n in GROUPS["fixed"] + GROUPS["coxa"]))
    topfix = max(max(info[n][2][2] for n in BODY), max(info[n][2][2] for n in GROUPS["fixed"] + GROUPS["coxa"]))
    Pt = np.vstack([pts[n] for n in GROUPS["thigh"]])
    Ps = np.vstack([pts[n] for n in ("shin", "rail_shin")])
    cands = []
    for al in np.arange(krange[0], krange[1] + 0.01, 1.0):
        zt = mv(M_thigh(al), Pt)[:, 2]
        for ps in np.arange(arange[0], arange[1] + 0.01, 0.5):
            Ms = M_shin(al, ps)
            floor = mv(Ms, pts["boot"])[:, 2].min()
            zs = mv(Ms, Ps)[:, 2]
            if min(lowfix, zt.min()) < floor + 5.0 or zs.min() < floor + 1.5:
                continue
            fx = foot_xz(al, ps)[0]
            tq = torque(al, ps)
            top = max(topfix, zt.max(), zs.max())
            r = dict(alpha=float(al), psi=float(ps), floor=float(floor), h=float(top - floor), belly=float(lowfix - floor), reach=float(fx), tq=float(tq))
            if mode == "crouch" and tq <= RATED and fx > XK:
                cands.append(((round(r["h"] * 2) / 2, round(tq, 1)), len(cands), r))
            if mode == "tall" and tq <= RATED / 2 and fx > XK:
                cands.append(((-round(r["belly"] * 2) / 2, round(tq, 1)), len(cands), r))
    cands.sort()
    for n, (_, _, r) in enumerate(cands[:40]):
        if not pose_hits(s, body, SPLAY, r["alpha"], r["psi"]):
            r["tried"] = n + 1
            return r
    return None

def fold_search(s, body, pts, krange, arange):
    """Smallest rectangle seen from above, robot resting on its belly, all four legs posed alike (mirror images), every leg
    kept inside its own quarter of the plan so legs cannot meet. Grid 5 deg hip x 5 deg knee x 4 deg ankle, then solid check.
    Returns the pose with the smallest rectangle and the LOWEST pose whose rectangle is within 3 % of that."""
    Pc = np.vstack([pts[n] for n in GROUPS["coxa"]])
    Pt = np.vstack([pts[n] for n in GROUPS["thigh"]])
    Ps = np.vstack([pts[n] for n in GROUPS["shin"]])
    th = np.radians(np.arange(-30.0, 181.0, 5.0))
    ct, st = np.cos(th)[:, None], np.sin(th)[:, None]
    cands = []
    als = sorted(set(list(np.arange(math.ceil(krange[0] / 5) * 5, krange[1] + 0.01, 5.0)) + [float(krange[1])]))
    pss = sorted(set(list(np.arange(math.ceil(arange[0] / 4) * 4, arange[1] + 0.01, 4.0)) + [float(arange[0]), float(arange[1])]))
    for al in als:
        Qt = mv(M_thigh(al), Pt)
        for ps in pss:
            Q = np.vstack([Pc, Qt, mv(M_shin(al, ps), Ps)])
            if Q[:, 2].min() < ZF0:
                continue
            ztop = max(Q[:, 2].max(), DZ1)
            X = XH + ct * Q[:, 0] - st * Q[:, 1]
            Y = YH + st * Q[:, 0] + ct * Q[:, 1]
            ok = (X.min(1) >= 1.0) & (Y.min(1) >= 1.0)
            for i in np.nonzero(ok)[0]:
                xm, ym = X[i].max(), Y[i].max()
                ln, wd = max(NX + RAIL_D, xm) + max(XE, xm), 2 * max(YH + OFF, ym)
                cands.append((ln * wd, ztop - ZF0, len(cands), dict(theta=float(np.degrees(th[i])), alpha=float(al), psi=float(ps), length=float(ln), width=float(wd), h=float(ztop - ZF0))))
    cands.sort()
    out = []
    for n, (_, _, _, r) in enumerate(cands[:60]):                          # smallest rectangle
        if not pose_hits(s, body, r["theta"], r["alpha"], r["psi"]):
            out.append(dict(r, tried=n + 1))
            break
    near = sorted([k for k in cands if k[0] <= 1.03 * out[0]["length"] * out[0]["width"]], key=lambda k: (round(k[1]), k[0]))
    for n, (_, _, _, r) in enumerate(near[:60]):                           # lowest among the nearly-smallest
        if not pose_hits(s, body, r["theta"], r["alpha"], r["psi"]):
            out.append(dict(r, tried=n + 1))
            break
    return out

def gripper_check(s):
    """The baseline leg gripper on this shin's rail: its parts are placed by their own script, this leg is moved under them."""
    import leg_gripper_concept as lg
    D = Tr(cc.XA - XA0, 0, cc.FLOOR - FLOOR)
    leg = {}
    for g, M in (("coxa", np.eye(4)), ("thigh", M_thigh(A0)), ("shin", M_shin(A0, PSI0))):
        for n in GROUPS[g]:
            leg[n] = tf(s[n], D @ M)
    palm, base, srv = lg.palm(), lg.base(), lg.servo()
    a_empty = lg.close_on(palm, 30, (base, leg["shin"]))
    bad = []
    mine = boxed({n: leg[n] for n in leg if n != "boot"})                  # the palm replaces the rubber tip
    for name, sol in (("base", base), ("servo", srv), ("palm", palm)):
        bad += hits(boxed({name: sol}), mine, skip=({"palm", "shin"},))
    for ang in range(int(a_empty), int(lg.STOW) + 1, 5):
        bad += [f"{h} at {ang}" for h in hits(boxed({"finger": lg.finger(ang)}), mine)]
    return a_empty, lg.STOW, bad

if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 96
    s, files, info, PTS = build()
    body = boxed({n: s[n] for n in ("tub", "deck", "rail_nose", "board", "board2", "pillars")})
    a = math.radians(SPLAY)
    fx, fy = XH + XA0 * math.cos(a), YH + XA0 * math.sin(a)
    lo, hi = extent(PTS, robot_items())
    blo, bhi = extent(PTS, [(n, Tr(0, 0, -FLOOR)) for n in BODY])
    legtop = max(info[n][2][2] for n in GROUPS["coxa"]) - FLOOR
    Mdrawn = dict(coxa=np.eye(4), thigh=M_thigh(A0), shin=M_shin(A0, PSI0))
    llo, lhi = extent(PTS, [(n, Mdrawn[g]) for g in ("coxa", "thigh", "shin") for n in GROUPS[g]])
    print(f"knee axis {XK:.0f} mm outboard of the hip axis (baseline {cc.COXA:.0f}), {KZ:.1f} above the hip servo's underside; thigh {FEM:.0f}, ankle to floor {TIB:.0f}")
    print(f"overall standing: {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2]:.0f} mm (length x width x height, no tools)")
    print(f"chassis: {bhi[0] - blo[0]:.0f} x {2 * (YH + OFF):.0f} x {DZ1 - ZF0:.1f} mm (length with nose and rail; width over the hip servos; belly pan to deck). "
          f"Baseline {2 * cc.XE + 11:.0f} x {2 * (cc.YH + OFF):.0f}")
    print(f"stance: {2 * fx:.0f} x {2 * fy:.0f} mm (feet apart, length x width, hips at {SPLAY:.0f} deg)")
    print(f"belly: {ZF0 - FLOOR:.1f} mm (belly pan and the hip brackets' bottom arms are level)")
    print(f"body top: {bhi[2]:.1f} mm (deck; second board top {B2Z + 1.6 - FLOOR:.1f}, main board top {BZ + 1.6 - FLOOR:.1f})")
    print(f"leg top: {legtop:.1f} mm (top face of the knee servos)")
    print(f"leg height: {lhi[2] - llo[2]:.1f} mm in the drawn pose, floor to the top of the knee servo (the knee servo is 24.7 of it; thigh and foot servo top out {lhi[2] - mv(Mdrawn['thigh'], PTS['foot'])[:, 2].max():.1f} lower)")
    grams, pieces, per_leg = 0.0, 0, 0.0
    for n, k in PRINTED:
        v, plo, phi = info[n]
        v += info["rail_nose"][0] if n == "tub" else info["rail_shin"][0] if n == "shin" else 0.0
        grams += k * v / 1000 * NYLON
        pieces += k
        per_leg += v / 1000 * NYLON if k == 4 else 0.0
        print(f"    {n:5s} {v / 1000:6.2f} cm3 = {v / 1000 * NYLON:5.1f} g (x{k})   {phi[0] - plo[0]:.0f} x {phi[1] - plo[1]:.0f} x {phi[2] - plo[2]:.0f} mm")
    print(f"printed: {grams:.0f} g solid nylon in {pieces} pieces, whole robot ({len(PRINTED)} different, tool rails included); per leg {per_leg:.0f} g in 3 pieces. 12 servos {12 * cc.SERVO_G:.0f} g")
    # --- clashes in the drawn pose: every pair in one leg, the chassis, the hip servo in its pocket
    g0 = leg_placed(s, SPLAY, A0, PSI0)
    flat = {n: v for g in g0.values() for n, v in g.items()}
    bad = hits(flat, flat, skip=tuple({n, n} for n in flat) + ({"shin", "rail_shin"}, {"shin", "boot"}))
    bad = sorted(set("/".join(sorted(h.split("/"))) for h in bad))
    bad += hits(flat, body) + hits(body, body, skip=tuple({n, n} for n in body) + ({"tub", "rail_nose"},))[::2]
    hook = boxed({"hook": tf(s["hook"], leg_mats(SPLAY, A0, PSI0)["shin"])})
    bad += hits(hook, {n: v for n, v in flat.items() if n != "rail_shin"}) + hits(hook, body)
    print("clashes in the drawn pose (one leg pair by pair, leg against chassis and boards, chassis parts, example hook):", bad if bad else "none")
    # --- ranges, stances and the fold: slow (about 4 minutes), so a render reuses the last check of the same geometry
    key = hashlib.md5(open(os.path.abspath(__file__)).read().split("if __name__")[0].encode()).hexdigest()
    cache = os.path.join(TMP, "ssk_analysis.json")
    R = json.load(open(cache)) if os.path.exists(cache) and "check" not in sys.argv else {}
    if R.get("key") != key:
        fr = {f"front right {n}": v[0].mirror("XZ") for n, v in flat.items()}
        rl = {f"rear left {n}": v[0].mirror("YZ") for n, v in flat.items()}
        others = boxed(dict(fr, **rl))
        R = dict(key=key)
        R["hip"] = sweep(lambda t: pose_hits(s, body, t, A0, PSI0, others), SPLAY)
        R["knee"] = sweep(lambda x: pose_hits(s, body, SPLAY, x, 90.0), A0)
        R["ankle"] = sweep(lambda x: pose_hits(s, body, SPLAY, 20.0, x, only=(("thigh", "shin"),)), PSI0, span=235)
        R["ankle_drawn"] = sweep(lambda x: pose_hits(s, body, SPLAY, A0, x), PSI0, span=235)
        kr, ar = R["knee"][:2], R["ankle"][:2]
        R["crouch"] = stance_search(s, body, PTS, info, kr, ar, "crouch")
        R["tall"] = stance_search(s, body, PTS, info, kr, ar, "tall")
        R["fold"] = fold_search(s, body, PTS, kr, ar)
        ga, gs, gbad = gripper_check(s)
        R["gripper"] = [float(ga), float(gs), gbad]
        json.dump(R, open(cache, "w"), default=float)
    h0, h1, hs0, hs1 = R["hip"]
    k0, k1, ks0, ks1 = R["knee"]
    j0, j1, js0, js1 = R["ankle"]
    d0, d1, ds0, ds1 = R["ankle_drawn"]
    cr, tl, (fmin, fo) = R["crouch"], R["tall"], R["fold"]
    print(f"hip swing: {SPLAY - h0:.0f} deg forward and {h1 - SPLAY:.0f} deg backward of the drawn pose for a front leg (theta {h0:+.0f} to {h1:+.0f}; the other legs stand in the drawn pose)")
    print(f"    stops forward on {', '.join(hs0) or 'nothing'}; backward on {', '.join(hs1) or 'nothing'}")
    print(f"knee range: {k0:+.0f} to {k1:+.0f} deg from level = {k1 - k0:.0f} deg (shin held square to the thigh)")
    print(f"    stops below on {', '.join(ks0) or 'nothing'}; above on {', '.join(ks1) or 'nothing'}")
    print(f"ankle range: {j0:+.0f} to {j1:+.0f} deg from straight = {j1 - j0:.0f} deg against its own thigh (servo travel 240)")
    print(f"    stops on {', '.join(js0) or 'nothing'} and on {', '.join(js1) or 'nothing'}; with the thigh at the drawn angle: {d0:+.0f} to {d1:+.0f}, stops on {', '.join(ds0) or 'nothing'} and {', '.join(ds1) or 'nothing'}")
    print(f"knee torque: {torque(A0, PSI0):.1f} kg.cm standing in a trot (two feet down, {ROBOT_KG} kg, foot {XA0 - XK:.0f} mm out from the knee axis) against {RATED:.0f}")
    print(f"lowest crouch: {cr['h']:.1f} mm overall on its four rubber tips, 5 mm under belly and brackets; thigh {cr['alpha']:+.0f} deg, shin {cr['psi']:.1f} deg from the thigh's line, "
          f"feet {cr['reach']:.0f} mm out from the hip axes, knee torque {cr['tq']:.1f} kg.cm in a trot. Grid search 1 x 0.5 deg over the clear ranges, solid clash check on the winner (candidate {cr['tried']})")
    print(f"tallest stand: belly {tl['belly']:.1f} mm, {tl['h']:.0f} mm overall; thigh {tl['alpha']:+.0f} deg, shin {tl['psi']:.1f} deg, knee torque {tl['tq']:.1f} kg.cm in a trot (limit {RATED / 2:.1f}): "
          f"the knee's clear range sets this, not the torque (candidate {tl['tried']})")
    print(f"folded: {fo['length']:.0f} x {fo['width']:.0f} mm seen from above, {fo['h']:.0f} mm high, resting on the belly; hips {fo['theta']:+.0f}, thighs {fo['alpha']:+.0f}, shins {fo['psi']:+.0f} deg "
          f"(chassis alone {NX + RAIL_D + XE:.0f} x {2 * (YH + OFF):.0f}; standing {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2]:.0f}). This is the lowest pose within 3 % of the smallest rectangle, "
          f"which is {fmin['length']:.0f} x {fmin['width']:.0f} but {fmin['h']:.0f} high (hips {fmin['theta']:+.0f}, thighs {fmin['alpha']:+.0f}, shins {fmin['psi']:+.0f}). "
          f"Grid 5 x 5 x 4 deg, legs posed alike, each kept in its own quarter of the plan, solid clash check (candidates {fmin['tried']} and {fo['tried']})")
    rc = math.hypot(TAILX, PW)
    print(f"boards: the knee cradle sweeps a {rc:.0f} mm circle round each hip axis from {ZT0:.1f} to {KZ + W / 2:.1f} above the hip servo's underside, {YH - rc:.0f} mm short of the centre line. "
          f"On top they would need the main board at {KZ + W / 2 + 1.5:.0f} and the second board's top at {KZ + W / 2 + 1.5 + 1.6 + PILLAR + 1.6:.0f}: chassis {KZ + W / 2 + 1.5 + 1.6 + PILLAR + 1.6 - ZF0:.0f} mm high. "
          f"In the bay the chassis is {DZ1 - ZF0:.1f} high and {2 * XE:.0f} long (baseline {2 * cc.XE:.0f}); {DZ0 - B2Z - 1.6:.1f} mm between the second board and the lid")
    ga, gs, gbad = R["gripper"]
    print(f"gripper: {'yes, unchanged' if not gbad else 'no: ' + ', '.join(gbad)} (baseline base, micro servo, palm tip and finger from {ga:.0f} to {gs:.0f} deg checked against this leg in the drawn pose)")
    if "check" in sys.argv:
        raise SystemExit
    os.makedirs(os.path.join(HERE, "step"), exist_ok=True)
    for n, _ in PRINTED:
        sol = s[n].union(s["rail_shin"]) if n == "shin" else s[n].union(s["rail_nose"]) if n == "tub" else s[n]
        cq.exporters.export(sol, os.path.join(HERE, "step", f"{SLUG}_{n}.step"))

    def at(target, d, dist):
        d = np.asarray(d, float)
        return tuple(np.asarray(target, float) + dist * d / np.linalg.norm(d))
    from PIL import Image
    # 1: the whole robot
    t = (5, 0, 42)
    r1 = lc.shot("ssk_r1.png", files, robot_items(hook="front left"), cam=at(t, (0.74, 0.50, 0.46), 1060), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    # 2: from the side, standing and lowest crouch; below, folded from the side and from above
    DS, DC = -165.0, 150.0
    two = robot_items(dx=DS) + robot_items(alpha=cr["alpha"], psi=cr["psi"], dx=DC, dz=-cr["floor"])
    t = (0, 0, 42)
    pa = lc.shot("ssk_r2a.png", files, two, cam=at(t, (0.0, -1.0, 0.16), 1620), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp, size=(1040, 390))
    fold = robot_items(theta=fo["theta"], alpha=fo["alpha"], psi=fo["psi"], dz=-ZF0)
    t = (0, 0, 52)
    pb = lc.shot("ssk_r2b.png", files, fold, cam=at(t, (0.0, -1.0, 0.30), 760), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp, size=(520, 390))
    t = (0, 0, 40)
    pc = lc.shot("ssk_r2c.png", files, fold, cam=at(t, (0.0, -0.12, 1.0), 720), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp, size=(520, 390))
    im = Image.new("RGB", (1040, 780))
    im.paste(Image.open(pa).convert("RGB").resize((1040, 390)), (0, 0))
    im.paste(Image.open(pb).convert("RGB").resize((520, 390)), (0, 390))
    im.paste(Image.open(pc).convert("RGB").resize((520, 390)), (520, 390))
    r2 = os.path.join(TMP, "ssk_r2.png")
    im.save(r2)
    # 3: one leg
    leg = [(n, Mdrawn.get(g)) for g in GROUPS for n in GROUPS[g]]
    t = (28, 0, 12)
    r3 = lc.shot("ssk_r3.png", files, leg, cam=at(t, (0.42, -0.82, 0.34), 560), target=t, fov=24, colours=COLOURS, floor=FLOOR, spp=spp)
    # 4: chassis and the front right leg pulled apart (that leg spreads square to the view)
    m = leg_mats(SPLAY, A0, PSI0)
    P = Tr(0, 0, -FLOOR)
    out = lambda g, dx, dz: P @ np.diag([1.0, -1.0, 1.0, 1.0]) @ m["coxa"] @ Tr(dx, 0, dz) @ Mdrawn[g]
    apart = [("tub", P), ("rail_nose", P), ("board", P @ Tr(0, 0, 42)), ("pillars", P @ Tr(0, 0, 42)), ("board2", P @ Tr(0, 0, 62)), ("deck", P @ Tr(0, 0, 96))]
    for name, sx, sy in LEGS:
        apart += [(n, P @ np.diag([sx, sy, 1.0, 1.0]) @ m["fixed"]) for n in GROUPS["fixed"]]
    apart += [("coxa", out("coxa", 44, 0)), ("knee", out("coxa", 44, 40)), ("horn_knee", out("coxa", 44, 40)), ("link", out("thigh", 96, 40)), ("foot", out("thigh", 96, 78)),
              ("horn_foot", out("thigh", 96, 78)), ("shin", out("shin", 142, 28)), ("rail_shin", out("shin", 142, 28)), ("boot", out("shin", 142, 6))]
    t = (72, -62, 62)
    r4 = lc.shot("ssk_r4.png", files, apart, cam=at(t, (0.50, 0.66, 0.50), 1180), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    lc.sheet(os.path.join(HERE, f"{SLUG}.png"), "Round 2: knee servo on its side, stacked on the hip servo. Both boards in a bay between the hips",
             [f"Knee axis {XK:.0f} mm from the hip axis (baseline {cc.COXA:.0f}). Standing {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2]:.0f} mm, belly {ZF0 - FLOOR:.0f}; lowest crouch {cr['h']:.0f}; folded {fo['length']:.0f} x {fo['width']:.0f} mm seen from above. "
              f"Chassis {bhi[0] - blo[0]:.0f} x {2 * (YH + OFF):.0f} x {DZ1 - ZF0:.0f} mm.",
              f"The knee servos sweep over the chassis, so the boards cannot stand on posts: they sit in the bay under the lid. Printed {grams:.0f} g in {pieces} pieces. Servo hole positions are assumed, leads not drawn."],
             [(r1, f"Whole robot, review colours\nHips turned out {SPLAY:.0f} deg. Hook on one shin rail. The second board shows through the lid."),
              (r2, f"From the side: standing {hi[2]:.0f} mm (left), lowest crouch {cr['h']:.0f} mm (right)\nBelow: legs folded, resting on the belly, {fo['length']:.0f} x {fo['width']:.0f} mm from above and {fo['h']:.0f} mm high."),
              (r3, "One leg\nHip: flat in the tub, shaft vertical. Knee: on its side on the hip, body inward. Foot: on its side along the thigh."),
              (r4, "Chassis and one leg pulled apart\nTub with the four hip servos, both boards, lid; hip bracket, knee servo, thigh, foot servo, shin.")],
             [("tub", COLOURS["tub"]), ("deck", COLOURS["deck"]), ("hip-to-knee bracket", COLOURS["coxa"]), ("knee-to-foot bracket (thigh)", COLOURS["link"]),
              ("foot piece", COLOURS["shin"]), ("tool rails", COLOURS["rail_nose"]), ("example tool", COLOURS["hook"]), ("servos", COLOURS["hip"]),
              ("main board", COLOURS["board"]), ("second board", COLOURS["board2"]), ("pillars", STEEL)], cols=2)
    print("sheet written")
