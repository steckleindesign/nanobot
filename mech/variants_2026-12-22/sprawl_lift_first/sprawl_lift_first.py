"""Variant "sprawl, lift first" (round 2, 2026-12-22): chassis + leg layout CONCEPT. FOR REVIEW ONLY, nothing is fitted or ordered.

The one idea: a different JOINT ORDER. In the baseline the first servo (in the chassis) swings the leg fore and aft
and the two servos out on the leg lift and reach. Here:
  1  LIFT servo, fixed in the chassis, shaft ALONG THE BODY. It raises and lowers the whole leg.
  2  SWING servo, carried on the lift bracket, shaft vertical (when the leg is not lifted). It swings the leg fore and aft.
  3  SHIN servo, carried on the thigh bracket, shaft level and across the thigh. It bends the shin.
So the servo that carries the robot's weight sits in the chassis and the swinging parts carry one servo less.

Servo case orientations (case 45.2 x 24.7 mm, 32 mm between the two disc faces, all ASSUMED as in chassis_concept):
  lift   LYING across the body: 45 across, 25 high, 32 along the body; shaft at the outboard end.
  swing  LYING FLAT (it has to, the shaft is vertical): 45 along the body pointing towards the robot's middle, 25 out, 32 high.
  shin   LYING ON ITS SIDE along the thigh: 45 along the thigh, 25 high, 32 across; shaft at the outer end.
No servo stands on end.

Printed parts (5 different, 14 pieces):
  tub     chassis lower half. Each lift servo lies across the body in a pocket that grips its inner 21 mm (floor, two
          walls, end stop; the deck is the fifth face). Solid spine between the left and right servos. Nose with tool rail.
  deck    chassis lid: clamps the four lift servos (4 x M3, captive nuts), carries the main board on four short posts.
          The second board stands 22 mm above the main one on hex pillars (bought parts).
  lift    lift bracket (orange): a C on the lift servo's two discs with a web outboard of the servo; a pocket on the web
          grips the body end of the swing servo (web, shelf, cap, end wall).
  thigh   thigh bracket (teal): a C on the swing servo's top and bottom discs; a sleeve grips the inner 21 mm of the shin servo.
  shin    foot piece (purple): a fork on the shin servo's two discs, a square leg with the standard tool rail, rubber tip.
Every joint is held on both servo discs.

Leg frame: x = outward from the body, y = along the body towards the robot's nearer end (forward for a front leg),
z = up. The lift axis is the y axis; the origin is the middle of the lift servo. Chassis solids: X forward, Y left,
same z (z = 0 is the height of the lift axes). Pictures: Z up from the floor.
Joint angles: lift phi (+ = leg raised), swing psi (0 = straight out sideways, + = towards the robot's end; drawn 45),
shin k (0 = square to the thigh = straight down when not lifted, + = foot outward).
Run: SHELL_TMP=<dir> uv run --with cadquery --with mitsuba --with numpy --with scipy --with pillow python sprawl_lift_first.py [spp] [check]
  -> sprawl_lift_first.png, step/*.step"""
import sys, os, math
import numpy as np
import cadquery as cq
from scipy.spatial import ConvexHull
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "chassis_concept"))
sys.path.insert(0, os.path.join(HERE, "..", "..", "gripper_concept"))
import chassis_concept as cc         # baseline constants, helpers and example tools; importing builds nothing
from chassis_concept import box, rbox, zc, yc, xc, L, W, HC, OFF, HG, HR, c, T, ARM0, COL, RAIL_D, RAIL_F
lc = cc.lc
TMP = lc.TMP

# ---- layout (everything about the servo itself comes from chassis_concept and is ASSUMED there) ----
HY = HC / 2                          # half the servo's height between its disc faces
PY0, PY1 = HY + ARM0, HY + ARM0 + T  # a bracket arm sits on a disc: inner and outer face, from the middle of the servo
WALL = 3.0
XH, YH = 38.0, 37.0                  # lift servo middles at X = +-XH; lift axes at Y = +-YH
ZF, Z0 = -W / 2 - WALL, -W / 2       # belly plate
ZD0, ZD1 = W / 2, W / 2 + WALL       # deck
XP0, XP1 = XH - HY - c, XH + HY + c  # pocket walls (inner faces) either side of a lift servo
XI, XE = XP0 - 4.0, XP1 + 4.0        # bay-side face of the inner wall; front and back faces of the tub
YG = YH - 13.0                       # tub and deck end here: the lift bracket's arms (12 mm discs) turn outside it
YIN = YH - (L - OFF)                 # inner end of a lift servo
NX = XE + 7.0                        # front face of the nose
BZ = ZD1 + 1.5                       # underside of the main board
PILLAR = 22.0                        # gap between the two boards
B2Z = BZ + 1.6 + PILLAR              # underside of the second board
POSTS = [(sx * 46.0, sy * 26.0) for sx in (1, -1) for sy in (1, -1)]      # board holes, 92 x 52 mm
DSCREWS = [(sx * (XI - 4.0), sy * (YG - 8.0)) for sx in (1, -1) for sy in (1, -1)]   # deck M3
XW0 = 18.0                           # inner face of the lift bracket's web (the lift servo's corner sweeps 16.5 mm)
D1 = XW0 + T + c + W / 2             # lift axis -> swing axis
YS = L / 2 - OFF                     # swing axis this far towards the robot's end: the swing servo's case is centred on the lift servo
DZ = PY1 + ZF                        # middle of the swing servo above the lift axis: thigh bracket's underside level with the belly
UW0 = 18.0                           # inner face of the thigh bracket's web, from the swing axis
UK = UW0 + T + c + (L - OFF)         # swing axis -> shin axis
XK = D1 + UK                         # shin axis, leg drawn straight out
ZK = DZ + PY1 - (W / 2 + c + WALL)   # shin axis above the lift axis: top of the sleeve level with the thigh bracket's top
LS = 75.0                            # shin axis -> floor
FLOOR = ZK - LS                      # floor in the drawn pose, below the lift axis
WH = 11.0                            # half width of the thigh bracket's arms and web
FW, FC0, FC1 = 8.0, 21.0, 25.0       # shin fork: half width of an arm, crosspiece this far below the shin axis
CZ0, CZ1 = FLOOR + 16.0, FLOOR + 40.5                # straight square leg (as the baseline, so the baseline leg tools fit)
RZ0, RZ1 = CZ0 + 1.5, CZ1 - 1.0      # shin rail
RB = 8.5                             # radius of the rubber tip's ball
SPLAY = 45.0                         # drawn swing angle
MASS = 1100.0                        # g, whole robot, as given in the brief
RATED = 17.0                         # kg.cm at 6 V

def Tr(x, y, z):
    M = np.eye(4)
    M[:3, 3] = (x, y, z)
    return M

def Ry_up(deg):                      # turn about the y axis so that +x goes UP
    a = math.radians(deg)
    return np.array([[math.cos(a), 0, -math.sin(a), 0], [0, 1, 0, 0], [math.sin(a), 0, math.cos(a), 0], [0, 0, 0, 1.0]])

def Rz(deg):
    a = math.radians(deg)
    return np.array([[math.cos(a), -math.sin(a), 0, 0], [math.sin(a), math.cos(a), 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.0]])

def pose(phi, psi, k):
    """Leg-frame matrices for the lift group, the thigh group and the shin group. Parts are built at (0, 0, 0)."""
    A1 = Ry_up(phi)
    A2 = A1 @ Tr(D1, YS, 0) @ Rz(psi) @ Tr(-D1, -YS, 0)
    return A1, A2, A2 @ Tr(XK, 0, ZK) @ Ry_up(k) @ Tr(-XK, 0, -ZK)

# ---------------------------------------------------------------- servos and discs (leg frame, leg straight out)
def servo_lift():
    return box(-(L - OFF), OFF, -HY, HY, -W / 2, W / 2).union(yc(0, 0, 6.0, HY, HY + HG)).union(yc(0, 0, 6.0, -HY - HG, -HY))

def servo_swing():
    return (box(D1 - W / 2, D1 + W / 2, YS - (L - OFF), YS + OFF, DZ - HY, DZ + HY)
            .union(zc(D1, YS, 6.0, DZ + HY, DZ + HY + HG)).union(zc(D1, YS, 6.0, DZ - HY - HG, DZ - HY)))

def servo_shin():
    return (box(XK - (L - OFF), XK + OFF, YS - HY, YS + HY, ZK - W / 2, ZK + W / 2)
            .union(yc(XK, ZK, 6.0, YS + HY, YS + HY + HG)).union(yc(XK, ZK, 6.0, YS - HY - HG, YS - HY)))

def discs():
    lift = yc(0, 0, HR, HY + HG, PY0).union(yc(0, 0, HR, -PY0, -HY - HG))
    swing = zc(D1, YS, HR, DZ + HY + HG, DZ + PY0).union(zc(D1, YS, HR, DZ - PY0, DZ - HY - HG))
    shin = yc(XK, ZK, HR, YS + HY + HG, YS + PY0).union(yc(XK, ZK, HR, YS - PY0, YS - HY - HG))
    return lift, swing, shin

def disc_holes_y(p, x, z, y0, y1):   # shaft access and four disc screws through an arm that lies in an x-z plane
    p = p.cut(yc(x, z, 4.0, y0 - 1, y1 + 1))
    for j in range(4):
        a = math.radians(45 + 90 * j)
        p = p.cut(yc(x + 7 * math.cos(a), z + 7 * math.sin(a), 1.15, y0 - 1, y1 + 1))
    return p

def disc_holes_z(p, x, y, z0, z1):
    p = p.cut(zc(x, y, 4.0, z0 - 1, z1 + 1))
    for j in range(4):
        a = math.radians(45 + 90 * j)
        p = p.cut(zc(x + 7 * math.cos(a), y + 7 * math.sin(a), 1.15, z0 - 1, z1 + 1))
    return p

# ---------------------------------------------------------------- printed leg parts
def lift_bracket():
    zt = DZ + HY + WALL                                                    # top of the swing servo's pocket
    p = box(XW0, XW0 + T, -PY1, PY1, -10.0, zt)                            # web
    for sg in (1.0, -1.0):
        y0, y1 = sorted((sg * PY0, sg * PY1))
        p = p.union(yc(0, 0, 12.0, y0, y1)).union(box(0, XW0 + T, y0, y1, -10.0, 12.0))
        g = cq.Workplane("XZ").polyline([(4.0, 12.0), (XW0 + T, 12.0), (XW0 + T, zt), (XW0, zt)]).close().extrude(-(y1 - y0)).translate((0, y0, 0))
        p = p.union(g)                                                     # gusset up to the top of the web
    ye = YS - (L - OFF) - c                                                # body end of the swing servo
    pk = box(XW0 + T - 0.5, D1 + W / 2, ye - WALL, YS - 13.0, DZ - HY - WALL, zt)
    pk = pk.cut(box(D1 - W / 2 - c, D1 + W / 2 + 1, ye, YS - 12.0, DZ - HY, DZ + HY))
    p = p.union(pk)
    for sg in (1.0, -1.0):
        y0, y1 = sorted((sg * PY0, sg * PY1))
        p = disc_holes_y(p, 0, 0, y0, y1)
    for y in (YS - 8.0, YS - 26.0):                                        # ASSUMED: screws through the web into the swing servo's case
        for z in (DZ - 8.0, DZ + 8.0):
            p = p.cut(xc(y, z, 1.15, XW0 - 1, XW0 + T + 1))
    return p

def thigh():
    za0, za1, zb0, zb1 = DZ + PY0, DZ + PY1, DZ - PY1, DZ - PY0
    p = box(D1 + UW0, D1 + UW0 + T, YS - WH, YS + WH, zb0, za1)            # web
    for z0, z1 in ((za0, za1), (zb0, zb1)):
        p = p.union(zc(D1, YS, 12.0, z0, z1)).union(box(D1, D1 + UW0 + T, YS - WH, YS + WH, z0, z1))
    x0, x1 = D1 + UW0 + T, XK - 13.0                                       # sleeve round the inner 21 mm of the shin servo
    wy, wz = HY + c + WALL, W / 2 + c + WALL
    sl = rbox(x0 - 0.5, x1, YS - wy, YS + wy, ZK - wz, ZK + wz, 2.5, "|X")
    sl = sl.cut(box(x0 + c, x1 + 1, YS - HY - c, YS + HY + c, ZK - W / 2 - c, ZK + W / 2 + c))
    p = p.union(sl)
    for z0, z1 in ((za0, za1), (zb0, zb1)):
        p = disc_holes_z(p, D1, YS, z0, z1)
    for x in (x0 + 7.0, x0 + 15.0):                                        # ASSUMED: screws through the sleeve into the shin servo's case
        for z in (ZK - 6.0, ZK + 6.0):
            p = p.cut(yc(x, z, 1.15, YS - wy - 1, YS + wy + 1))
    return p

def shin():
    s = box(XK - FW, XK + FW, YS - PY1, YS + PY1, ZK - FC1, ZK - FC0)      # crosspiece under the shin servo
    for sg in (1.0, -1.0):
        y0, y1 = sorted((YS + sg * PY0, YS + sg * PY1))
        s = s.union(yc(XK, ZK, 11.0, y0, y1)).union(box(XK - FW, XK + FW, y0, y1, ZK - FC1, ZK))
    taper = (cq.Workplane("XY").workplane(offset=CZ1).rect(2 * COL, 2 * COL).workplane(offset=ZK - FC1 - CZ1).rect(2 * FW, 2 * PY1).loft()
             .translate((XK, YS, 0)))
    s = s.union(taper).union(box(XK - COL, XK + COL, YS - COL, YS + COL, CZ0, CZ1)).union(zc(XK, YS, 5.5, FLOOR + 6.0, CZ0))
    for sg in (1.0, -1.0):
        y0, y1 = sorted((YS + sg * PY0, YS + sg * PY1))
        s = disc_holes_y(s, XK, ZK, y0, y1)
    zl = (RZ0 + RZ1) / 2                                                   # tool lock: M3 through the rail, nut slides in from the side
    s = s.cut(xc(YS, zl, 1.7, XK - 2, XK + COL + 1)).cut(box(XK + 1.5, XK + 4.2, YS - 2.9, YS + COL + 1, zl - 2.9, zl + 2.9))
    return s

def rail_shin():
    zl = (RZ0 + RZ1) / 2
    return cc.dovetail_x(XK + COL, YS, RZ0, RZ1).cut(xc(YS, zl, 1.7, XK + COL - 1, XK + COL + RAIL_D + 1))

def to_shin(sol):                    # a baseline solid built on the baseline shin, moved to this shin
    return sol.translate((XK - cc.XA, YS, FLOOR - cc.FLOOR))

# ---------------------------------------------------------------- chassis (X forward, Y left, z = 0 at the lift axes)
def tub():
    t = rbox(-XE, XE, -YG, YG, ZF, Z0, 4.0)
    for sx in (1.0, -1.0):
        for a, b in ((XI, XP0), (XP1, XE)):
            x0, x1 = sorted((sx * a, sx * b))
            t = t.union(box(x0, x1, -YG, YG, Z0, ZD0))                     # pocket walls
        x0, x1 = sorted((sx * XP0, sx * XP1))
        t = t.union(box(x0, x1, -(YIN - c), YIN - c, Z0, ZD0))             # spine = end stop for the left and right servo
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * (YG - 4.0), sy * YG))
        t = t.union(box(-XI, XI, y0, y1, Z0, ZD0))                         # side walls of the middle bay
        for sx in (1.0, -1.0):                                             # columns for the deck screws
            x0, x1 = sorted((sx * (XI - 8.0), sx * XI))
            y0, y1 = sorted((sy * (YG - 12.0), sy * (YG - 4.0)))
            t = t.union(box(x0, x1, y0, y1, Z0, ZD0))
    t = t.union(rbox(XE - 1, NX, -15, 15, ZF, ZD1, 2.0))                   # nose
    t = t.union(box(NX, NX + RAIL_D, -RAIL_F / 2, RAIL_F / 2, ZF, ZF + 3.5))   # stop under the nose rail
    for sx in (1.0, -1.0):
        x0, x1 = sorted((sx * (XI - 1), sx * (XP0 + 1)))
        for sy in (1.0, -1.0):
            y0, y1 = sorted((sy * (YIN + 4.0), sy * (YIN + 12.0)))
            t = t.cut(box(x0, x1, y0, y1, -7.0, 7.0))                      # PLACEHOLDER: lead window, pocket -> bay
            for z in (-6.0, 6.0):                                          # ASSUMED: two screws per wall into the lift servo's case
                for a, b in ((XI, XP0), (XP1, XE)):
                    xa, xb = sorted((sx * a - sx, sx * b + sx))
                    t = t.cut(xc(sy * (YIN + 17.0), z, 1.15, xa, xb))
    t = t.cut(xc(0, 0, 1.7, XE + 1, NX + 1)).cut(box(NX - 4.7, NX - 2.0, -2.9, 2.9, -2.9, ZD1 + 1))   # nose rail lock: M3 + nut slot
    for x, y in DSCREWS:                                                   # deck screws: clearance hole, nut slides in from the bay
        t = t.cut(zc(x, y, 1.7, ZD0 - 12.0, ZD0 + 1))
        x0, x1 = sorted((x - math.copysign(5.0, x), x + math.copysign(2.9, x)))
        t = t.cut(box(x0, x1, y - 2.9, y + 2.9, ZD0 - 8.0, ZD0 - 5.3))
    return t

def rail_nose():
    return cc.dovetail_x(NX, 0, ZF + 3.5, ZD1).cut(xc(0, 0, 1.7, NX - 1, NX + RAIL_D + 1))

def deck():
    d = rbox(-XE, XE - 1, -YG, YG, ZD0, ZD1, 4.0)
    for x, y in POSTS:
        y0, y1 = sorted((math.copysign(YG - 1, y), math.copysign(30.0, y)))
        d = d.union(box(x - 5.0, x + 5.0, y0, y1, ZD0, ZD1)).union(zc(x, y, 3.5, ZD1, BZ))   # ear over the fixed servo case, and a post
    for x, y in POSTS:
        d = d.cut(zc(x, y, 1.7, ZD0 - 1, BZ + 1))
        d = d.cut(cq.Workplane("XY").polygon(6, 6.6).extrude(2.4).translate((x, y, ZD0 - 0.01)))   # captive nut under the ear
    for x, y in DSCREWS:
        d = d.cut(zc(x, y, 1.7, ZD0 - 1, ZD1 + 1))
    return d.cut(rbox(-9, 9, -12, 12, ZD0 - 1, ZD1 + 1, 3.0))             # leads up to the board

def board(z):
    return cc.board().translate((0, 0, z - cc.BZ))

def pillars():
    p = None
    for x, y in POSTS:
        k = cq.Workplane("XY").polygon(6, 6.0).extrude(PILLAR).translate((x, y, BZ + 1.6))
        p = k if p is None else p.union(k)
    return p

def stack():                         # keep-out for the clash checks only: everything between and including the two boards
    return box(-50, 50, -30, 30, BZ, B2Z + 1.6)

# ---------------------------------------------------------------- assembly
LEG_FIXED = ("s_lift", "d_lift")
G_LIFT = ("lift", "s_swing", "d_swing")
G_THIGH = ("thigh", "s_shin", "d_shin")
G_SHIN = ("shin", "rail_shin", "boot")
BODY = ("tub", "rail_nose", "deck", "board", "board2", "pillars")
PRINTED = (("tub", 1), ("deck", 1), ("lift", 4), ("thigh", 4), ("shin", 4))
STEEL = "#8d9095"
SERVO, DISC = cc.COLOURS["hip"], cc.COLOURS["horn_hip"]
COLOURS = dict(cc.COLOURS, board2="#3f7d58", pillars=STEEL, s_lift=SERVO, s_swing=SERVO, s_shin=SERVO, d_lift=DISC, d_swing=DISC, d_shin=DISC,
               lift=cc.COLOURS["coxa"], thigh=cc.COLOURS["link"])
lc.ROUGH.update(d_lift=0.15, d_swing=0.15, d_shin=0.15, pillars=0.15, board2=0.3)
LEGS = (("front left", 1.0, 1.0), ("front right", 1.0, -1.0), ("rear left", -1.0, 1.0), ("rear right", -1.0, -1.0))

def leg_base(sx, sy, dz=-FLOOR, dx=0.0, dy=0.0):
    """Leg frame -> robot: x out sideways, y towards the robot's nearer end."""
    return np.array([[0, sx, 0, dx + sx * XH], [sy, 0, 0, dy + sy * YH], [0, 0, 1, dz], [0, 0, 0, 1.0]])

def leg_items(phi=0.0, psi=SPLAY, k=0.0, extra_on=None, dz=-FLOOR, dx=0.0, only=None):
    A1, A2, A3 = pose(phi, psi, k)
    items = []
    for name, sx, sy in LEGS:
        if only and name not in only:
            continue
        B = leg_base(sx, sy, dz, dx)
        items += [(n, B) for n in LEG_FIXED] + [(n, B @ A1) for n in G_LIFT] + [(n, B @ A2) for n in G_THIGH] + [(n, B @ A3) for n in G_SHIN]
        if extra_on and name == extra_on[0]:
            items.append((extra_on[1], B @ A3))
    return items

def build():
    dl, ds, dk = discs()
    dn = (NX - cc.NX, 0, FLOOR - cc.FLOOR)                                 # the baseline's example nose gripper, moved to this nose
    s = dict(s_lift=servo_lift(), s_swing=servo_swing(), s_shin=servo_shin(), d_lift=dl, d_swing=ds, d_shin=dk, lift=lift_bracket(), thigh=thigh(),
             shin=shin(), rail_shin=rail_shin(), boot=to_shin(cc.boot()), hook=to_shin(cc.hook()), tub=tub(), rail_nose=rail_nose(), deck=deck(),
             board=board(BZ), board2=board(B2Z), pillars=pillars(), gripper=cc.gripper().translate(dn), gripper_servo=cc.gripper_servo().translate(dn))
    files, info, pts = {}, {}, {}
    for name, sol in s.items():
        vs, ts = sol.val().tessellate(0.03, 0.15)
        V, F = np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts)
        files[name] = os.path.join(TMP, f"slf_{name}.ply")
        lc.write_flat(files[name], V, F)
        info[name] = (sol.val().Volume(), V.min(0), V.max(0))
        pts[name] = V[ConvexHull(V).vertices]                              # enough for any extreme of the part after a rigid move
    s["stack"] = stack()
    return s, files, info, pts

def mv(M, P):
    return P @ M[:3, :3].T + M[:3, 3]

def extent(pts, items):
    P = np.vstack([mv(M if np.ndim(M) == 2 else Tr(*M), pts[n]) for n, M in items])
    return P.min(0), P.max(0)

# ---------------------------------------------------------------- kinematics and statics (closed form, leg frame)
def foot(phi, psi, k):
    """Where the rubber ball touches a level floor. Angles in degrees (arrays allowed)."""
    phi, psi, k = np.radians(phi), np.radians(psi), np.radians(k)
    r, h = UK + (LS - RB) * np.sin(k), ZK - (LS - RB) * np.cos(k)          # ball centre: out from the swing axis, above the lift axis
    xp = D1 + r * np.cos(psi)
    return xp * np.cos(phi) - h * np.sin(phi), YS + r * np.sin(psi), xp * np.sin(phi) + h * np.cos(phi) - RB

def torques(phi, psi, k, load):
    """Static torque (kg.cm) at the lift, swing and shin servo for a vertical floor force `load` (kg) on the foot."""
    x, y, z = foot(phi, psi, k)
    ph, ps = np.radians(phi), np.radians(psi)
    t1 = load * x / 10
    t2 = load * np.sin(ph) * (y - YS) / 10
    kx, ky = D1 + UK * np.cos(ps), YS + UK * np.sin(ps)                    # shin axis before the lift
    px = kx * np.cos(ph) - ZK * np.sin(ph)
    a3x, a3y = -np.sin(ps) * np.cos(ph), np.cos(ps)
    t3 = load * (a3x * (y - ky) - a3y * (x - px)) / 10
    return np.abs(t1), np.abs(t2), np.abs(t3)

# ---------------------------------------------------------------- clash checks (solids, in the frame of the front right leg)
def vol(a, b):
    try:
        return a.intersect(b).val().Volume()
    except Exception:
        return 0.0

def bb(sol):
    b = sol.val().BoundingBox()
    return np.array([b.xmin, b.ymin, b.zmin]), np.array([b.xmax, b.ymax, b.zmax])

def in_leg(sol):
    """A chassis solid seen from the front right leg's frame (a pure rotation; the chassis is symmetric left to right)."""
    return sol.rotate((0, 0, 0), (0, 0, 1), 90).translate((-YH, -XH, 0))

def posed(s, phi, psi, k, extra=()):
    out = {}
    lift = lambda w: w.rotate((0, 0, 0), (0, 1, 0), -phi)
    swing = lambda w: w.rotate((D1, YS, 0), (D1, YS, 1), psi)
    for n in G_LIFT:
        out[n] = lift(s[n])
    for n in G_THIGH:
        out[n] = lift(swing(s[n]))
    for n in G_SHIN + tuple(extra):
        out[n] = lift(swing(s[n].rotate((XK, 0, ZK), (XK, 1, ZK), -k)))
    return out

def statics(s, names):
    st = {n: in_leg(s[n]) for n in names}
    st["own lift servo"] = s["s_lift"]
    return {n: (sol,) + bb(sol) for n, sol in st.items()}

def pose_hits(s, static, phi, psi, k, extra=()):
    """What touches what with the front leg at (phi, psi, k): leg against chassis, and the leg's groups against each other."""
    p = posed(s, phi, psi, k, extra)
    box_of = {n: bb(sol) for n, sol in p.items()}
    hits = []
    for n, sol in p.items():
        lo, hi = box_of[n]
        for b, (ssol, blo, bhi) in static.items():
            if np.all(lo < bhi) and np.all(blo < hi) and vol(sol, ssol) > 0.5:
                hits.append(f"{n}/{b}")
    groups = (G_LIFT, G_THIGH, G_SHIN + tuple(extra))
    for i, ga in enumerate(groups):
        for gb in groups[i + 1:]:
            for a in ga:
                for b in gb:
                    if np.all(box_of[a][0] < box_of[b][1]) and np.all(box_of[b][0] < box_of[a][1]) and vol(p[a], p[b]) > 0.5:
                        hits.append(f"{a}/{b}")
    return hits

def sweep(s, static, joint, extra=()):
    """Clear range of one joint from the drawn pose (the other two stay as drawn), 1 degree resolution.
    Returns (low end, high end, what stops it low, what stops it high)."""
    start = dict(phi=0.0, psi=SPLAY, k=0.0)
    assert not pose_hits(s, static, extra=extra, **start), pose_hits(s, static, extra=extra, **start)
    ends = []
    for step in (-1, 1):
        a, stop = start[joint], []
        while abs(a - start[joint]) < 175:
            stop = pose_hits(s, static, extra=extra, **dict(start, **{joint: a + 5 * step}))
            if stop:
                break
            a += 5 * step
        if stop:
            for _ in range(4):
                h = pose_hits(s, static, extra=extra, **dict(start, **{joint: a + step}))
                if h:
                    stop = h
                    break
                a += step
        ends.append((a, stop))
    return ends[0][0], ends[1][0], ends[0][1], ends[1][1]

def drawn_clashes(s):
    bad = []
    leg = LEG_FIXED + G_LIFT + G_THIGH + G_SHIN + ("hook",)
    for i, a in enumerate(leg):
        for b in leg[i + 1:]:
            if {a, b} in ({"shin", "rail_shin"}, {"shin", "boot"}):
                continue
            v = vol(s[a], s[b])
            if v > 0.5:
                bad.append((a, b, round(v, 1)))
    body = BODY + ("gripper", "gripper_servo")
    for i, a in enumerate(body):
        for b in body[i + 1:]:
            if {a, b} in ({"tub", "rail_nose"},):
                continue
            v = vol(s[a], s[b])
            if v > 0.5:
                bad.append((a, b, round(v, 1)))
    for n in LEG_FIXED:                                                    # a lift servo in its pocket
        for b in ("tub", "deck", "board", "board2", "pillars"):
            v = vol(s[n], in_leg(s[b]))
            if v > 0.5:
                bad.append((n, b, round(v, 1)))
    return bad

def crosses(pts, plane, lo, hi):
    """First swing angle, going from the drawn one, at which the front leg reaches the robot's centre plane:
    'x' = the plane between left and right (it would meet the other front leg doing the same), 'y' = the plane between front and rear."""
    A = {g: np.vstack([pts[n] for n in g]) for g in (G_THIGH, G_SHIN)}
    for psi in (range(int(SPLAY), hi + 1) if plane == "x" else range(int(SPLAY), lo - 1, -1)):
        _, A2, A3 = pose(0.0, psi, 0.0)
        P = np.vstack([mv(A2, A[G_THIGH]), mv(A3, A[G_SHIN])])
        if (plane == "x" and P[:, 0].min() < -YH) or (plane == "y" and P[:, 1].min() < -XH):
            return psi
    return None

# ---------------------------------------------------------------- searches over the joint angles (hull points, 1 degree grid)
def stand_search(pts, info, phis, ks, mode, body_top):
    """mode 'crouch': smallest overall height, standing on the four rubber tips with 5 mm under the chassis and brackets
    (1.5 mm under the foot piece away from its tip), every joint within the servo rating on four feet.
    mode 'tall': largest belly height with every joint at or under half the rating in a trot.
    mode ('tall', d): the same with the feet at least d mm outside the lift axes."""
    G = {g: np.vstack([pts[n] for n in g]) for g in (G_LIFT, G_THIGH)}
    shin_pts = np.vstack([pts[n] for n in ("shin", "rail_shin")])
    best = None
    for phi in phis:
        for k in ks:
            A1, A2, A3 = pose(phi, SPLAY, k)
            zb = mv(A3, pts["boot"])[:, 2]
            zl, zt, zs = mv(A1, G[G_LIFT])[:, 2], mv(A2, G[G_THIGH])[:, 2], mv(A3, shin_pts)[:, 2]
            floor = zb.min()
            fx, fy, fz = foot(phi, SPLAY, k)
            if min(zl.min(), zt.min(), ZF) < floor + 5.0 or zs.min() < floor + 1.5:
                continue
            top = max(body_top, zl.max(), zt.max(), zs.max())
            if mode == "crouch":
                if max(torques(phi, SPLAY, k, MASS / 4000)) > RATED:
                    continue
                key = (round(top - floor, 1), round(fx, 0))                # among equal heights take the narrowest stance
            else:
                if max(torques(phi, SPLAY, k, MASS / 2000)) > RATED / 2 or (mode != "tall" and fx < mode[1]):
                    continue
                key = (-round(ZF - floor, 1), abs(phi))
            if best is None or key < best[0]:
                best = (key, dict(phi=phi, k=k, floor=floor, top=top, h=top - floor, belly=ZF - floor, fx=fx, fy=fy,
                                  legtop=max(zl.max(), zt.max(), zs.max()) - floor))
    return best[1]

def slice_area(x, y, z, z0, cell=4.0):
    """Floor area (cm2) the foot covers at height z0, and the cells themselves."""
    m = np.abs(z - z0) < 1.0
    cells = set(zip(np.floor(x[m] / cell).astype(int).tolist(), np.floor(y[m] / cell).astype(int).tolist()))
    return len(cells) * cell * cell / 100, cells

def run_through(cells, ix, iy, axis):
    """Length (cells) of the unbroken run of covered cells through (ix, iy) along axis 0 (x) or 1 (y): (steps back, steps forward)."""
    out = []
    for step in (-1, 1):
        n, p = 0, [ix, iy]
        while True:
            p[axis] += step
            if tuple(p) not in cells:
                break
            n += 1
        out.append(n)
    return out

def workspace(r_lift, r_swing, r_shin):
    """Foot workspace at the standing height, this leg against the baseline leg (each with its own clear joint ranges)."""
    cell = 4.0
    phi, psi, k = np.meshgrid(np.arange(r_lift[0], r_lift[1] + 0.5, 1.0), np.arange(r_swing[0], r_swing[1] + 0.5, 1.0),
                              np.arange(r_shin[0], r_shin[1] + 0.25, 0.5), indexing="ij")
    x, y, z = foot(phi, psi, k)
    area, cells = slice_area(x.ravel(), y.ravel(), z.ravel(), FLOOR, cell)
    x0, y0, _ = foot(0.0, SPLAY, 0.0)
    ix, iy = int(math.floor(x0 / cell)), int(math.floor(y0 / cell))
    mine = dict(area=area, fore=run_through(cells, ix, iy, 1), out=run_through(cells, ix, iy, 0))
    # baseline: hip th (0 = straight out, + forward; clear -60..+90 by its own check), knee al, ankle be (ranges ASSUMED: -70..60, -30..100)
    th, al, be = np.meshgrid(np.radians(np.arange(-60, 90.5, 1.0)), np.radians(np.arange(-70, 60.5, 1.0)), np.radians(np.arange(-30, 100.25, 0.5)), indexing="ij")
    r = cc.COXA + cc.FEM * np.cos(al) + (cc.TIB - RB) * np.sin(be)
    zb = cc.KZ + cc.FEM * np.sin(al) - (cc.TIB - RB) * np.cos(be) - RB
    xb, yb = r * np.cos(th), r * np.sin(th)
    area_b, cells_b = slice_area(xb.ravel(), yb.ravel(), zb.ravel(), cc.FLOOR, cell)
    jx, jy = int(math.floor(cc.XA * math.cos(math.radians(45)) / cell)), int(math.floor(cc.XA * math.sin(math.radians(45)) / cell))
    base = dict(area=area_b, fore=run_through(cells_b, jx, jy, 1), out=run_through(cells_b, jx, jy, 0))
    return mine, base, cell

def swung(s):
    """Mass (g) and inertia about the fore-aft swing axis (g.cm2, each part as a point at its centre), this leg and the baseline leg."""
    def tot(parts, ax, ay):
        m_sum, i_sum = 0.0, 0.0
        for sol, m in parts:
            cm = sol.val().Center()
            m = sol.val().Volume() / 1000 * 1.01 if m is None else m
            m_sum += m
            i_sum += m * ((cm.x - ax) ** 2 + (cm.y - ay) ** 2) / 100
        return m_sum, i_sum
    mine = tot([(s["thigh"], None), (s["s_shin"], cc.SERVO_G), (s["shin"], None), (s["rail_shin"], None), (s["boot"], None)], D1, YS)
    lifted = tot([(s["lift"], None), (s["s_swing"], cc.SERVO_G)], 0, 0)[0] + mine[0]
    base = tot([(cc.coxa(), None), (cc.servo_side(cc.COXA, cc.KZ), cc.SERVO_G), (cc.link(), None), (cc.servo_side(cc.XA, cc.ZA), cc.SERVO_G),
                (cc.shin(), None), (cc.rail_shin(), None), (cc.boot(), None)], 0, 0)
    base_lifted = tot([(cc.link(), None), (cc.servo_side(cc.XA, cc.ZA), cc.SERVO_G), (cc.shin(), None), (cc.rail_shin(), None), (cc.boot(), None)], 0, 0)[0]
    return mine, lifted, base, base_lifted

def gripper_fit(s, static):
    """The baseline leg gripper, unchanged, moved onto this shin's rail: clashes with the leg over the finger's and the shin's travel."""
    import leg_gripper_concept as lg
    fixed = dict(g_servo=to_shin(lg.servo()), g_base=to_shin(lg.base()), g_palm=to_shin(lg.palm()))
    closed = lg.close_on(lg.palm(), 30, (lg.base(), cc.shin()))
    bad = []
    for n, sol in fixed.items():
        for b in ("shin", "s_shin", "d_shin", "thigh") + (("rail_shin",) if n != "g_base" else ()):
            if n == "g_palm" and b == "shin":
                continue                                                   # the palm is pushed onto the shin's stem, like the round tip
            v = vol(sol, s[b])
            if v > 0.3:
                bad.append((n, b, round(v, 1)))
    for ang in range(int(closed), int(lg.STOW) + 1, 3):
        f = to_shin(lg.finger(ang))
        for b in ("shin", "rail_shin", "s_shin", "d_shin", "thigh"):
            v = vol(f, s[b])
            if v > 0.3:
                bad.append((f"finger at {ang}", b, round(v, 1)))
    s2 = dict(s, g_servo=fixed["g_servo"], g_base=fixed["g_base"], g_finger=to_shin(lg.finger(lg.STOW)))
    for k in (-20, 0, 30, 60, 90):                                         # folded gripper carried through the shin's travel
        h = [x for x in pose_hits(s2, static, 0.0, SPLAY, k, extra=("g_servo", "g_base", "g_finger")) if "g_" in x]
        if h:
            bad.append((f"shin at {k}", h))
    return bad, closed, lg.STOW

if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 96
    s, files, info, PTS = build()
    ZJ = -FLOOR                                                            # lift axes above the floor, drawn pose
    Z = (0.0, 0.0, ZJ)
    body_items = [(n, Z) for n in BODY]
    fx, fy, fz = foot(0.0, SPLAY, 0.0)
    assert abs(fz - FLOOR) < 1e-6
    lo, hi = extent(PTS, body_items + leg_items())
    lo_t, hi_t = extent(PTS, body_items + leg_items(extra_on=("front left", "hook")) + [("gripper", Z), ("gripper_servo", Z)])
    body_top = max(info[n][2][2] for n in BODY)                            # above the lift axes
    leg_lo, leg_hi = extent(PTS, [(n, M) for n, M in leg_items(only=("front left",)) if n not in LEG_FIXED])
    print(f"lift axis -> swing axis {D1:.2f} mm; swing axis -> shin axis {UK:.1f}; shin axis -> floor {LS:.0f}; swing servo's middle {DZ:.2f} and shin axis {ZK:.1f} above the lift axis")
    print(f"overall standing: {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2]:.0f} mm (length x width x height, no tools; the second board is the highest point); "
          f"with the example nose gripper and hook {hi_t[0] - lo_t[0]:.0f} x {hi_t[1] - lo_t[1]:.0f} x {hi_t[2]:.0f}")
    print(f"chassis: {2 * XE:.0f} x {2 * (YH + OFF):.0f} x {ZD1 - ZF:.1f} mm (tub + deck; +{NX + RAIL_D - XE:.0f} nose and rail; width is over the lift servos' ends, the printed tub is {2 * YG:.0f} wide); "
          f"{body_top - ZF:.1f} high with both boards; baseline {2 * cc.XE:.0f} x {2 * (cc.YH + OFF):.0f} x {cc.HC + 6:.0f}")
    print(f"stance: {2 * (XH + fy):.0f} x {2 * (YH + fx):.0f} mm (feet apart, length x width, swing {SPLAY:.0f} deg, shin straight down); baseline 209 x 209")
    print(f"belly: {ZF + ZJ:.1f} mm (the thigh brackets' undersides are level with it)")
    print(f"body top: {body_top + ZJ:.1f} mm (top of the second board, bare; main board top {BZ + 1.6 + ZJ:.1f}, deck {ZD1 + ZJ:.1f})")
    print(f"leg top: {leg_hi[2]:.1f} mm (thigh bracket and shin servo sleeve; baseline legs 106)")
    print(f"leg height: {leg_hi[2] - leg_lo[2]:.1f} mm from the floor to the top of one leg's moving parts in the drawn pose; above the foot piece the "
          f"moving parts are {leg_hi[2] - (ZF + ZJ):.1f} mm tall (belly level to thigh top)")
    grams, pieces, per_leg = 0.0, 0, 0.0
    for n, kq in PRINTED:
        v, plo, phi_ = info[n]
        extra = info["rail_nose"][0] if n == "tub" else info["rail_shin"][0] if n == "shin" else 0.0
        g = (v + extra) / 1000 * 1.01
        grams += kq * g
        pieces += kq
        per_leg += g if kq == 4 else 0.0
        print(f"  {n:5s} {(v + extra) / 1000:6.2f} cm3 = {g:5.1f} g nylon (x{kq})   {phi_[0] - plo[0]:.0f} x {phi_[1] - plo[1]:.0f} x {phi_[2] - plo[2]:.0f} mm")
    print(f"printed: {grams:.0f} g solid nylon incl. tool rails, {pieces} pieces (5 different); per leg {per_leg:.0f} g in 3 pieces; 12 servos {12 * cc.SERVO_G:.0f} g; baseline 342 g, 14 pieces")
    t1, t2, t3 = torques(0.0, SPLAY, 0.0, MASS / 2000)
    tb = MASS / 2000 * (cc.XA - cc.COXA) / 10
    print(f"knee torque: the LIFT servo is the weight carrier here: {t1:.1f} kg.cm standing in a trot (two feet down, {MASS / 1000:.1f} kg; foot {fx:.0f} mm out from the lift axis) "
          f"against {RATED:.0f} = {100 * t1 / RATED:.0f} %; shin servo {t3:.1f}, swing servo {t2:.1f}. Baseline knee, same sum: {tb:.1f} kg.cm")
    (m_sw, i_sw), m_li, (mb_sw, ib_sw), mb_li = swung(s)
    print(f"swung fore and aft by one servo: {m_sw:.0f} g, inertia about the swing axis {i_sw:.0f} g.cm2 (baseline {mb_sw:.0f} g, {ib_sw:.0f} g.cm2; parts as points); "
          f"raised by the weight-carrying servo: {m_li:.0f} g (baseline knee {mb_li:.0f} g)")
    bad = drawn_clashes(s)
    print("clashes in the drawn parts:", bad if bad else "none")
    if "check" in sys.argv:
        body = ("tub", "deck", "stack", "pillars", "rail_nose")
        st = statics(s, body)
        h45 = pose_hits(s, st, 0.0, SPLAY, 0.0, extra=("hook",))
        print("clashes in the drawn pose (leg turned 45, against the chassis and itself, hook fitted):", h45 if h45 else "none")
        p0, p1, w0, w1 = sweep(s, st, "psi")
        print(f"hip swing: {p1 - SPLAY:.0f} deg forward and {SPLAY - p0:.0f} deg backward of the drawn pose (swing servo; psi {p0:+.0f} to {p1:+.0f}, 0 = straight out). "
              f"Stops forward on {', '.join(w1) or 'nothing'}; backward on {', '.join(w0) or 'nothing'}. Baseline 45 forward (not tested further), 105 backward")
        g0, g1, v0, v1 = sweep(s, statics(s, body + ("gripper", "gripper_servo")), "psi")
        print(f"   with the example nose gripper fitted: {g1 - SPLAY:.0f} forward (stops on {', '.join(v1) or 'nothing'}); "
              f"reaches the left/right centre plane at psi {crosses(PTS, 'x', -90, 180)}, the front/rear centre plane at psi {crosses(PTS, 'y', -90, 180)} (other legs doing the same)")
        l0, l1, x0, x1 = sweep(s, st, "phi")
        print(f"knee range: here the LIFT joint (first servo): {l1:.0f} deg up, {-l0:.0f} deg down from the drawn pose. Stops up on {', '.join(x1) or 'nothing'}; "
              f"down on {', '.join(x0) or 'nothing (175 tested)'}. 'stack' = the space between and including the two boards")
        k0, k1, y0, y1 = sweep(s, st, "k")
        print(f"ankle range: here the SHIN joint (third servo): {k1:.0f} deg outward, {-k0:.0f} deg inward from straight down. Stops outward on {', '.join(y1) or 'nothing (175 tested: the fork passes over the servo; the 240 deg of servo travel is the limit)'}; "
              f"inward on {', '.join(y0) or 'nothing'}")
        r_lift, r_shin = (max(l0, -90), l1), (k0, min(k1, 120))           # searches stay inside +-120 deg of servo travel
        np.save(os.path.join(TMP, "slf_ranges.npy"), np.array([r_lift[0], r_lift[1], r_shin[0], r_shin[1]]))
        cr = stand_search(PTS, info, range(int(r_lift[0]), int(r_lift[1]) + 1), range(int(k0), int(min(k1, 120)) + 1), "crouch", body_top)
        c4 = torques(cr["phi"], SPLAY, cr["k"], MASS / 4000)
        ch = pose_hits(s, st, cr["phi"], SPLAY, cr["k"])
        print(f"lowest crouch: {cr['h']:.1f} mm overall, on the four rubber tips with {cr['belly']:.1f} mm under the belly and brackets (1 degree grid over lift and shin, swing 45; "
              f"lift {cr['phi']:+d}, shin {cr['k']:+d} deg out); legs top out at {cr['legtop']:.1f}; feet {2 * (XH + cr['fy']):.0f} x {2 * (YH + cr['fx']):.0f} mm apart; "
              f"torque on four feet: lift {c4[0]:.1f}, swing {c4[1]:.1f}, shin {c4[2]:.1f} kg.cm; clashes in that pose: {ch if ch else 'none'}")
        for label, mode in (("no limit on where the feet are", "tall"), (f"feet at least as far out as drawn ({fx:.0f} mm from the lift axis)", ("tall", fx - 0.5))):
            ta = stand_search(PTS, info, range(int(r_lift[0]), int(r_lift[1]) + 1), range(int(k0), int(min(k1, 120)) + 1), mode, body_top)
            tt = torques(ta["phi"], SPLAY, ta["k"], MASS / 2000)
            th = pose_hits(s, st, ta["phi"], SPLAY, ta["k"])
            print(f"{'tallest stand' if mode == 'tall' else '   tallest stand'}: belly {ta['belly']:.1f} mm, {label}: lift {ta['phi']:+d}, shin {ta['k']:+d} deg, feet {ta['fx']:.0f} mm out from the lift axis "
                  f"= {2 * (YH + ta['fx']):.0f} mm apart sideways; trot torque lift {tt[0]:.1f}, swing {tt[1]:.1f}, shin {tt[2]:.1f} kg.cm (limit {RATED / 2:.1f}: "
                  f"{'not reached, the geometry stops it' if max(tt) < RATED / 2 - 0.3 else 'reached'}); clashes: {th if th else 'none'}")
        # --- how the workspace differs from the baseline
        print("workspace against the baseline:")
        for ph in (10, 20, 30):
            za = foot(ph, np.array([SPLAY - 20, SPLAY, SPLAY + 20]), 0.0)[2]
            print(f"   leg lifted {ph} deg: the swing axis leans {ph} deg in over the body; swinging 20 deg back / forward then moves the foot {za[0] - za[1]:+.1f} / {za[2] - za[1]:+.1f} mm "
                  f"in height (baseline: 0), and the swing servo takes {torques(ph, SPLAY, 0.0, MASS / 2000)[1]:.1f} kg.cm of the weight")
        for psi in (0, 45, 90):
            rise = foot(15.0, psi, 0.0)[2] - foot(0.0, psi, 0.0)[2]
            side = foot(15.0, psi, 0.0)[0] - foot(0.0, psi, 0.0)[0]
            print(f"   lifting 15 deg with the leg at swing {psi}: foot up {rise:.0f} mm, sideways {side:+.0f} mm ({'straight out' if psi == 0 else 'drawn' if psi == 45 else 'pointing along the body'})")
        mine, base, cell = workspace(r_lift, (p0, p1), r_shin)
        print(f"   floor the foot can cover at the standing height: {mine['area']:.0f} cm2 (baseline {base['area']:.0f} cm2; {cell:.0f} mm cells; each joint's clear range found alone, "
              f"combinations not clash-checked; baseline knee and ankle ranges ASSUMED -70..60 and -30..100)")
        print(f"   from the drawn foot position at that height: {mine['fore'][0] * cell:.0f} mm back and {mine['fore'][1] * cell:.0f} mm forward along the body, "
              f"{mine['out'][0] * cell:.0f} mm inward and {mine['out'][1] * cell:.0f} mm outward (baseline {base['fore'][0] * cell:.0f} / {base['fore'][1] * cell:.0f} and {base['out'][0] * cell:.0f} / {base['out'][1] * cell:.0f})")
        gb, closed, stow = gripper_fit(s, st)
        print(f"gripper: {'yes, unchanged' if not gb else 'NO as drawn'}: the baseline leg gripper on this shin's rail, finger checked every 3 deg from {closed:.0f} to {stow:.0f}, "
              f"folded gripper carried through shin angles -20..90: {gb if gb else 'no clashes'}")
        raise SystemExit
    os.makedirs(os.path.join(HERE, "step"), exist_ok=True)
    for n, _ in PRINTED:
        sol = s[n].union(s["rail_shin"]) if n == "shin" else s[n].union(s["rail_nose"]) if n == "tub" else s[n]
        cq.exporters.export(sol, os.path.join(HERE, "step", f"sprawl_lift_first_{n}.step"))
    # the crouch for the picture: same search as in check, with the ranges found there (kept here so a render needs no sweep)
    CR_LIFT, CR_SHIN = (-90, 44), (-25, 120)
    if os.path.exists(os.path.join(TMP, "slf_ranges.npy")):
        r = np.load(os.path.join(TMP, "slf_ranges.npy"))
        CR_LIFT, CR_SHIN = (int(r[0]), int(r[1])), (int(r[2]), int(r[3]))
    cr = stand_search(PTS, info, range(CR_LIFT[0], CR_LIFT[1] + 1), range(CR_SHIN[0], min(CR_SHIN[1], 120) + 1), "crouch", body_top)

    def at(target, d, dist):
        d = np.asarray(d, float)
        return tuple(np.asarray(target, float) + dist * d / np.linalg.norm(d))
    TOOLS = [(n, Z) for n in ("gripper", "gripper_servo")]
    # 1: the whole robot
    t = (8, 0, 40)
    r1 = lc.shot("slf_r1.png", files, body_items + TOOLS + leg_items(extra_on=("front left", "hook")), cam=at(t, (0.74, 0.50, 0.46), 1010), target=t, fov=24,
                 colours=COLOURS, floor=0.0, spp=spp)
    # 2: from the side, standing (left) and lowest crouch (right)
    DS, DC = -150.0, 165.0
    zc_ = -cr["floor"]
    two = ([(n, (DS, 0.0, ZJ)) for n in BODY] + leg_items(dx=DS)
           + [(n, (DC, 0.0, zc_)) for n in BODY] + leg_items(phi=cr["phi"], k=cr["k"], dz=zc_, dx=DC))
    t = (20, 0, 34)
    r2 = lc.shot("slf_r2.png", files, two, cam=at(t, (0.0, -1.0, 0.30), 1680), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    # 3: one leg (front left), on its own
    one = [(n, M) for n, M in leg_items(only=("front left",))]
    t = (XH + 20, YH + 42, 46)
    r3 = lc.shot("slf_r3.png", files, one, cam=at(t, (-0.5, 0.75, 0.5), 540), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    # 4: chassis and the front left leg pulled apart
    B = leg_base(1.0, 1.0)
    A1, A2, A3 = pose(0.0, SPLAY, 0.0)
    d45 = np.array([math.sin(math.radians(SPLAY)), math.cos(math.radians(SPLAY)), 0.0])   # the thigh's direction in robot axes
    apart = [("tub", Z), ("rail_nose", Z), ("deck", (0, 0, ZJ + 30)), ("board", (0, 0, ZJ + 48)), ("pillars", (0, 0, ZJ + 62)), ("board2", (0, 0, ZJ + 76))]
    apart += [(n, leg_base(sx, sy)) for name, sx, sy in LEGS for n in LEG_FIXED if name != "front left"]
    apart += [(n, Tr(0, 18, 0) @ B) for n in LEG_FIXED]
    apart += [("lift", Tr(0, 50, 0) @ B @ A1), ("s_swing", Tr(0, 78, 0) @ B @ A1), ("d_swing", Tr(0, 78, 0) @ B @ A1)]
    o2, o3 = np.array([0, 78.0, 0]) + 36 * d45, np.array([0, 78.0, 0]) + 66 * d45
    apart += [("thigh", Tr(*o2) @ B @ A2), ("s_shin", Tr(*o3) @ B @ A2), ("d_shin", Tr(*o3) @ B @ A2)]
    apart += [(n, Tr(o3[0], o3[1], -30) @ B @ A3) for n in ("shin", "rail_shin")] + [("boot", Tr(o3[0], o3[1], -46) @ B @ A3)]
    t = (48, 104, 54)
    r4 = lc.shot("slf_r4.png", files, apart, cam=at(t, (0.80, 0.42, 0.55), 1180), target=t, fov=24, colours=COLOURS, floor=-46.0, spp=spp)
    t1 = torques(0.0, SPLAY, 0.0, MASS / 2000)[0]
    lc.sheet(os.path.join(HERE, "sprawl_lift_first.png"), "Variant: sprawl, lift first. The servo in the chassis lifts the leg, the second swings it, the third bends the shin",
             [f"Chassis {2 * XE:.0f} x {2 * (YH + OFF):.0f} mm, {body_top - ZF:.0f} mm high with both boards. Standing {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2]:.0f} mm, feet {2 * (XH + fy):.0f} x {2 * (YH + fx):.0f} mm apart, "
              f"belly {ZF + ZJ:.0f} mm, legs top out at {leg_hi[2]:.0f} mm (baseline 106). Lowest crouch {cr['h']:.0f} mm.",
              f"No servo stands on end. Lift servo {t1:.1f} kg.cm standing in a trot (rated {RATED:.0f}). Twelve servos, 14 printed pieces, {grams:.0f} g. Servo sizes and hole positions are assumed. Tools are placeholders."],
             [(r1, "Whole robot, review colours\nLegs turned out 45 degrees. Example gripper on the nose rail, hook on the front left shin rail."),
              (r2, f"From the side: standing {hi[2]:.0f} mm, lowest crouch {cr['h']:.0f} mm\nCrouch: on its feet, {cr['belly']:.0f} mm under the belly, feet {2 * (YH + cr['fx']):.0f} mm apart sideways."),
              (r3, "One leg, seen from outside and behind\nLift servo lies across the body, swing servo flat along it, shin servo on its side along the thigh."),
              (r4, "Chassis and one leg pulled apart\nTub, deck, two boards on pillars. Each of the three leg brackets holds its joint on both servo discs.")],
             [("tub", COLOURS["tub"]), ("deck", COLOURS["deck"]), ("lift bracket", COLOURS["lift"]), ("thigh bracket", COLOURS["thigh"]),
              ("foot piece", COLOURS["shin"]), ("tool rails", COLOURS["rail_nose"]), ("example tools", COLOURS["gripper"]), ("servos", SERVO),
              ("main board", COLOURS["board"]), ("second board", COLOURS["board2"]), ("pillars", STEEL)], cols=2)
    print("sheet written")
