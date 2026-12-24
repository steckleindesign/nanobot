"""Round-4 design "r4_cone_coupling" (2026-12-23): A SELF-ALIGNING CONE COUPLING between shin and tool, and a dock that floats on
springs, so the leg changes tools by itself although its joints are a degree or two off. CONCEPT FOR REVIEW ONLY.

The idea, in three stages:
  taper   the plug on every tool starts as an 8 mm round nose and grows into an 18 mm rounded square; the socket in the shin is
          the same shape with a chamfered 21 mm mouth. Round nose in wide mouth: catches 6.5 mm of error. Square foot: turns the
          tool straight and later takes the twist. The seat is a flat 25 mm collar on the socket's flat end: walking loads go there.
  magnet  one 6 x 4 mm disc in the nose, one in the roof of the socket: pulls the last millimetres shut and takes out rattle.
  latch   a pivoted hook on the socket drops under the collar's edge. It carries the pull, not the magnet. A pull closes it further.
The dock gives way instead of the leg: every tool hangs in a green fork (the "nest"), and the fork hangs on four soft springs with
8 mm of free travel. All close fits are between tool, socket and nest, which line each other up; the sloppy joint is between
nest and chassis. Release needs no motor: a nose on the nest presses the hook's upper end while the leg is in the dock.
  hang up   leg slides the tool sideways into the empty fork (flared 6 mm each way); the nose opens the hook; leg goes straight up.
  fetch     leg comes down on the plug, 4.5 mm further than the seat, against the springs; slides out sideways; the hook closes.
Shape, springs and the error simulation are in coupling.py; the solids here are built from the same corner points.

Based on ../r4_side_holsters (belt place, basket, pick path, sheet), ../stack_leg_toolfoot (tools) and ../sprawl_stacked_knee.
Printed parts: tub (stock + 4 holes), deck, hip bracket, thigh (stock), shin, latch hook, tool heads, 4 nests, 2 belt frames, basket.
ASSUMED: everything the stock design assumes (servo dimensions and holes), board mass from ../r4_common.py, printed PA12, spring
rates, friction 0.25, magnet Br 1.30 T. PLACEHOLDERS: springs, pogo pins, brush, hook end, leads. Frames and angles as stock.
Run: SHELL_TMP=<dir> uv run --with cadquery --with mitsuba --with numpy --with scipy --with pillow python r4_cone_coupling.py [spp] [check]
  -> r4_cone_coupling.png, step/*.step"""
import sys, os, math, json, hashlib
import numpy as np
import cadquery as cq
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(0, os.path.join(HERE, "..", "stack_leg_toolfoot"))
import r4_common as r4
import stack_leg_toolfoot as tf3     # round-3 quick-change foot; importing builds nothing
sys.path.insert(0, HERE)
import coupling as cp
sk, cc, lc, lg = tf3.sk, tf3.cc, tf3.lc, tf3.lg
from sprawl_stacked_knee import (box, rbox, zc, yc, xc, Rz, Tr, M_thigh, M_shin, mv, tf, vol, bb, boxed, hits, sweep, extent, dovetail_x, XK, KZ, FEM,
                                 PY0, PY1, NECK, BAR0, BAR1, TAPER, COL, XH, YH, XE, XO, NX, YW, YG, ZF0, DZ0, DZ1, BZ, B2Z, SPLAY, LEGS, ROBOT_KG, RATED, NYLON, OFF, L, W, HY, RAIL_D)
from coupling import MZ, LE, SQ, CL, STACK, NK, FQ, G0, G1, COL_T, HEAD1, PADZ, MNT, SX, SZ, YP0, YP1, SPG, XO1, NS, Dock
TMP, SLUG, PRE = lc.TMP, "r4_cone_coupling", "rcc"
hull = tf3.hull_solid

TIB = -MZ + STACK + 17.0             # ankle axis -> floor with the walking tip
A0, PSI0 = 0.0, 90.0                 # drawn stance: thigh level, shin plumb
GX = 3.0                             # gripper moved out by this much against the baseline: room for the socket's error
tf3.MZ, tf3.COLLAR, tf3.TIB, tf3.A0, tf3.PSI0 = MZ, STACK, TIB, A0, PSI0
SPX0, SPX1 = 19.2, 21.7              # gripper spine
SXS = SPX1 + 0.3                     # servo face
XP, ZP = SXS + lg.mW / 2, -TIB + 30.0
FLOOR = KZ - TIB
XA0 = XK + FEM
YB0, YB1 = YP1 + SPG, YP1 + SPG + 3.0                # belt frame plate behind the springs

# ---------------------------------------------------------------- plug, tool head, socket (shapes from coupling.py)
def plug():
    p = hull(np.vstack(cp.plug_pts()))
    return p.cut(zc(0, 0, 3.03, MZ + LE - 0.2 - 4.05, MZ + LE + 1))                                    # magnet pocket, open at the nose

HOOKW, HOOKY = 2.5, 11.3             # latch hook half width, edge of the ledge it holds
def head():                          # collar, neck and flange: the same on every tool
    c, n, f = (hull(P) for P in cp.tool_pieces()[1:])
    c = c.cut(box(-HOOKW - 0.5, HOOKW + 0.5, HOOKY, SQ + 1, G1 - 1, MZ + 1))
    return c.union(n).union(f)
tf3.plug, tf3.collar = (lambda powered=False: plug()), head
tf3.ring = lambda: hull(boxp8())     # not used; replaced by the magnets below

def boxp8():
    return cp.boxp(-1, 1, -1, 1, 0, 1)

def mag_t():                         # bought: 6 x 4 mm disc, glued into the plug
    return zc(0, 0, 3.0, MZ + LE - 0.2 - 4.0, MZ + LE - 0.2)

def mag_s():                         # its partner in the socket's roof
    return zc(0, 0, 3.0, MZ + LE + 0.1, MZ + LE + 4.1)

PINS = [(10.4, 10.4), (10.4, -10.4), (-10.4, -10.4)]
def pads():                          # three contact pads on the collar of a powered tool, PLACEHOLDER
    p = None
    for x, y in PINS:
        k = zc(x, y, 0.9, MZ - 0.5, MZ - 0.02)
        p = k if p is None else p.union(k)
    return p

def pogo():                          # spring pins in three corners of the socket, PLACEHOLDER, drawn pressed in
    p = None
    for x, y in PINS:
        k = zc(x, y, 0.8, MZ + 0.4, MZ + 8.0).union(zc(x, y, 0.45, MZ, MZ + 0.5))
        p = k if p is None else p.union(k)
    return p

PIVY, PIVZ = 10.0, MZ + 5.5
PADY = 15.2
def lever(turn=0.0):                 # the latch: hook below, press pad above, 2 mm steel pin between
    Y = lambda pts, w=HOOKW: cq.Workplane("YZ").polyline([tuple(map(float, p)) for p in pts]).close().extrude(2 * w).translate((-w, 0, 0))
    a = xc(PIVY, PIVZ, 1.9, -HOOKW, HOOKW).union(Y([(PIVY, PIVZ - 1.8), (13.3, PIVZ - 2.5), (13.3, PADZ[1]), (11.3, PADZ[1]), (11.3, PIVZ + 2.4), (PIVY, PIVZ + 1.8)]))
    a = a.union(Y([(11.5, PIVZ - 1.8), (13.3, PIVZ - 1.8), (13.3, G1 - 0.9), (11.6, G1 - 2.6), (10.0, G1 - 2.6), (10.0, G1 - 0.12), (11.5, G1 - 0.12)]))
    a = a.union(Y([(13.2, PADZ[0] - 1.0), (PADY, PADZ[0] + 0.6), (PADY, PADZ[1] - 0.6), (PADY - 0.6, PADZ[1]), (13.2, PADZ[1])]))
    a = a.cut(xc(PIVY, PIVZ, 1.05, -9, 9))
    return a.rotate((0, PIVY, PIVZ), (1, PIVY, PIVZ), turn)
OPEN_T = 13.6                        # deg: hook swung out by the nest's nose

def lpin():
    return xc(PIVY, PIVZ, 1.0, -7.0, 7.0)

def shin():
    s = box(-NECK, NECK, -PY1, PY1, -BAR1, -BAR0)                          # stock: cross bar, rings, plates
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * PY0, sy * PY1))
        s = s.union(yc(0, 0, 11.0, y0, y1)).union(box(-NECK, NECK, y0, y1, -BAR1, 0))
    z1 = HEAD1 + 2.5                                                       # starts inside the head's sloped shoulder
    vee = cq.Workplane("XY").workplane(offset=z1).rect(19, 19).workplane(offset=-BAR1 - z1).rect(2 * NECK, 2 * PY1).loft()
    win = cq.Workplane("YZ").polyline([(-14.0, -BAR1 - 1.0), (14.0, -BAR1 - 1.0), (0.0, -31.5)]).close().extrude(40).translate((-20, 0, 0))
    s = s.union(vee.cut(win))
    top = cq.Workplane("XY").workplane(offset=HEAD1 - 0.5).rect(2 * SQ - 1.0, 2 * SQ - 1.0).workplane(offset=5.0).rect(19.6, 19.6).loft()
    s = s.union(rbox(-SQ, SQ, -SQ, SQ, MZ, HEAD1, 3.0).union(top))
    for sy in (1, -1):                                                     # disc screws as stock
        s = s.cut(yc(0, 0, 4.0, *sorted((sy * (PY0 - 1), sy * (PY1 + 1)))))
        for j in range(4):
            a = math.radians(45 + 90 * j)
            s = s.cut(yc(7 * math.cos(a), 7 * math.sin(a), 1.15, *sorted((sy * (PY0 - 1), sy * (PY1 + 1)))))
    c = cp.cavity_pts()
    low = c[0].copy(); low[:, 2] -= 1.0; low[:, :2] *= 1.05
    s = s.cut(hull(np.vstack([c[0], c[1]]))).cut(hull(np.vstack([c[1], c[2]])))
    s = s.cut(zc(0, 0, 3.03, MZ + LE - 0.05, MZ + LE + 4.15))              # magnet pocket in the roof
    for x, y in PINS:
        s = s.cut(zc(x, y, 0.85, MZ - 1, MZ + 8.1))
    w = HOOKW + 0.3                                                        # slot for the latch hook
    s = s.cut(box(-w, w, 11.2, SQ + 1, MZ - 1, PADZ[1] + 1.5)).cut(box(-w, w, 9.2, SQ + 1, PIVZ + 1.5, PADZ[1] + 1.5)).cut(xc(PIVY, PIVZ, 2.2, -w, w)).cut(box(-w, w, PIVY, SQ + 1, PIVZ - 2.2, PIVZ + 2.2))
    s = s.cut(xc(PIVY, PIVZ, 1.0, -7.0, 14))                               # pin goes in from the side
    s = s.cut(yc(0, PADZ[1] - 1.6, 1.5, 6.2, 9.5))                           # seat of the latch spring
    b = s.val().BoundingBox()
    assert b.zmax > 10.9 and b.ymax > PY1 - 0.1 and b.zmin < MZ + 0.1, "a boolean lost part of the shin"
    zl = (RZ0 + RZ1) / 2                                                   # rail lock: M3 through the rail, nut slot open to the side
    return s.cut(yc(0, zl, 1.7, -SQ - 1, -8.0)).cut(box(-2.9, SQ + 1, -11.0, -8.4, zl - 2.9, zl + 2.9))

def lspring():                       # bought, PLACEHOLDER: 3 mm coil that keeps the hook shut
    return yc(0, PADZ[1] - 1.6, 1.4, 6.3, 11.2)

RZ0, RZ1 = MZ, HEAD1                 # the standard dovetail rail, now on the head's trailing side (-y), away from dock and gripper
def rail_shin():
    zl = (RZ0 + RZ1) / 2
    r = dovetail_x(SQ, 0, RZ0, RZ1).cut(xc(0, zl, 1.7, SQ - 1, SQ + RAIL_D + 1))
    return r.rotate((0, 0, 0), (0, 0, 1), -90)

def lead():                          # PLACEHOLDER: tool lead on the shin's inner face
    return rbox(-SQ - 1.2, -SQ, -2.0, 2.0, MZ + 8.0, HEAD1, 0.5)

# ---------------------------------------------------------------- tools
def t_grip():                        # gripper body: arm at collar height, spine against the micro servo
    ye = lg.mH / 2 - lg.mED - lg.mET - 0.3
    g = plug().union(head())
    arm = [(x, y, z) for x in (8.0, SPX1) for y, z in ((-FQ, G1), (-FQ, MZ), (ye, MZ), (ye, G1 + 1.4), (ye - 1.4, G1))]
    g = g.union(hull(arm).cut(box(8, SQ + 0.2, -HOOKW - 0.5, HOOKW + 0.5, MZ - 9, MZ - 8)))
    g = g.union(zc(0, 0, 5.5, -TIB + 6.0, MZ - STACK + 0.1))
    ztop, zlow = ZP + lg.mL - lg.mOFF + lg.mEO + 1.0, ZP - lg.mOFF - lg.mEO - 1.0
    g = g.union(box(SPX0, SPX1, -FQ, ye, zlow, ztop))
    zc_ = ZP - lg.mOFF + lg.mL / 2
    for z0, z1, zh in ((zlow, ZP - lg.mOFF - 0.3, zc_ - lg.mHOLE / 2), (ZP + lg.mL - lg.mOFF + 0.3, ztop, zc_ + lg.mHOLE / 2)):
        g = g.union(box(SPX0, SXS + lg.mW, 2.5, ye, z0, z1)).cut(yc(XP, zh, 1.15, 1.5, ye + 1))
    for x, y in PINS:
        g = g.cut(zc(x, y, 0.95, MZ - 0.55, MZ + 0.1))
    return g

shiftg = lambda f: (lambda *a: f(*a).translate((GX, 0, 0)))
g_servo, g_finger, g_fpad = shiftg(tf3.g_servo), shiftg(tf3.g_finger), shiftg(tf3.g_fpad)
def g_palm():                        # baseline palm, its flat face GX further out
    x1 = lg.PALM_X - cc.XA
    return tf3.g_palm().union(rbox(x1 - 3.0, x1 + GX, -9, 9, -TIB + 3.0, -TIB + 17.0, 2.0, "|Y"))

# ---------------------------------------------------------------- kinematics
def seat(alpha):                     # docked: shin square to the thigh
    return M_shin(alpha, 90.0)

def dock_pose(alpha, d):             # socket d mm above its seat, its mouth kept on the plug's axis
    return cp.path_angles(alpha, d)

def leg_M(theta, alpha, psi):
    return sk.leg_mats(theta, alpha, psi)

def ik(foot, lean_bias=1):
    """Front-left-type leg: angles that put the walking tip at a chassis point (mirror the point first)."""
    dx, dy = foot[0] - XH, foot[1] - YH
    th = math.degrees(math.atan2(dy, dx))
    u, v = math.hypot(dx, dy) - XK, foot[2] - KZ
    D = math.hypot(u, v)
    c_ = (FEM ** 2 + TIB ** 2 - D ** 2) / (2 * FEM * TIB)
    if abs(c_) > 1:
        return None
    psi = 180.0 - math.degrees(math.acos(c_))
    k = math.degrees(math.acos((FEM ** 2 + D ** 2 - TIB ** 2) / (2 * FEM * D)))
    return th, math.degrees(math.atan2(v, u)) + k, psi

# ---------------------------------------------------------------- the belt: per side one frame, two floating nests
TH_D = 149.0                         # hip angle at the dock
LOOPS = dict(A=10.0, B=62.0)         # thigh angle when seated: low nest (small tools), high nest (any tool)
SLIDE = 34.0                         # mm the tool slides sideways out of the fork
SLD = {k: math.degrees(SLIDE / cp.r_groove(a)) for k, a in LOOPS.items()}

def nest(alpha):                     # one print, in the docked shin's frame
    s = None
    for P in cp.nest_pieces(cp.r_groove(alpha), alpha):
        k = hull(P)
        s = k if s is None else s.union(k)
    x, _, z = MNT
    s = s.union(yc(x, z, 3.0, YP1 - 0.5, YB1 + 4.0))                       # stop post through the frame
    for sx in (1, -1):
        for sz in (1, -1):
            s = s.cut(yc(x + sx * SX, z + sz * SZ, 3.0, YP1 - 1.2, YP1 + 1))
    return s.cut(yc(x, z, 1.3, YP0 - 1, YB1 + 5)).cut(yc(x, z, 3.0, YP0 - 1, YP0 + 1.4))

def bumps():                         # part of the nest print: a parked tool must snap past them, 0.25 mm each side
    s = None
    for sx in (1, -1):
        k = zc(sx * (NK + 0.75), -7.2, 1.0, G0 + 1.5, G1 - 1.5)
        s = k if s is None else s.union(k)
    return s

def nsprings(alpha=None):            # bought, PLACEHOLDER: four 5.6 mm coils, drawn as tubes with rings
    s = None
    for sx in (1, -1):
        for sz in (1, -1):
            x, z = MNT[0] + sx * SX, MNT[2] + sz * SZ
            y0, y1 = YP1 - 1.2, YB0 + 1.2
            n = 6
            for i in range(n):
                y = y0 + (y1 - y0) * (i + 0.5) / n
                k = yc(x, z, 2.8, y - 0.5, y + 0.5).cut(yc(x, z, 1.9, y - 1, y + 1))
                s = k if s is None else s.union(k)
            s = s.union(yc(x, z, 2.1, y0, y1).cut(yc(x, z, 1.7, y0 - 1, y1 + 1)))
    return s

def washer():                        # printed or bought: 26 mm washer + M2.5 on the stop post, limits the pull-out to 4 mm
    x, _, z = MNT
    return yc(x, z, 13.0, YB1 + 4.0, YB1 + 5.5)

def frame():
    """Left side, chassis frame: one upright plate in the leg's plane behind both nests, two shelves to the tub's side wall."""
    from scipy.spatial import ConvexHull
    H = Tr(XH, YH, 0) @ Rz(TH_D)
    P, holes = [], []
    for k in "AB":
        M = seat(LOOPS[k])
        P.append(mv(M, np.array([(MNT[0] + sx * (SX + 4.0), 0, MNT[2] + sz * (SZ + 4.0)) for sx in (1, -1) for sz in (1, -1)])))
    Q = np.vstack(P)[:, [0, 2]]
    pl = tf3.wedge_y([tuple(Q[i]) for i in ConvexHull(Q).vertices], YB0, YB1)
    for k in "AB":
        M = seat(LOOPS[k])
        pl = pl.cut(tf(yc(MNT[0], MNT[2], 3.3 + cp.FLOAT, YB0 - 1, YB1 + 1), M))          # the nest's free travel round the stop post
        for sx in (1, -1):
            for sz in (1, -1):
                pl = pl.cut(tf(yc(MNT[0] + sx * SX, MNT[2] + sz * SZ, 3.0, YB0 - 1, YB0 + 1.2), M))
    s = tf(pl, H)
    c = lambda r: (H @ np.array([r, YB1 - 0.5, 0, 1.0]))[:2]
    for z, ra, rb, xa, xb in SHELVES:
        s = s.union(tf3.prism_z([c(ra), c(rb), (xb, YW + 0.2), (xa, YW + 0.2)], z, z + 3.0))
    w = rbox(-46.5, -5.0, YW + 0.2, YW + 3.2, SHELVES[0][0], 31.0, 2.0, "|Y")                             # wall plate, bears beside and above the tub's connector window
    for x in WSCREW:                                                       # two M3 at the top, nut pocket on the outside
        w = w.cut(yc(x, 27.5, 1.7, YW - 1, YW + 5)).cut(cq.Workplane("XZ").polygon(6, 6.6).extrude(-2.2).translate((x, YW + 1.2, 27.5)))
    return s.union(w)
SHELVES = ((13.0, 76.0, 94.0, -8.0, -34.0), (28.0, 82.0, 100.0, -8.0, -40.0))      # height, along the plate from..to, tub wall from..to

WSCREW = (-42.0, -11.0)
def tub():                           # stock tub plus two 3.4 mm holes per side wall for the belt frames
    t = sk.tub()
    for x in WSCREW:
        t = t.cut(yc(x, 27.5, 1.7, YW - 4, YW + 1)).cut(yc(x, 27.5, 1.7, -YW - 1, -YW + 4))
    return t

# ---------------------------------------------------------------- basket
BXL, BYL, BITE, WALL = 57.0, 32.5, 36.0, 1.6
BZ0, BZR = DZ1 + 0.1, 74.0           # floor's underside, rim
def basket_plan(g):                  # outline shrunk by g
    s = box(-BXL + g, BXL - g, -BYL + g, BYL - g, 0, 1)
    for sx in (1, -1):
        for sy in (1, -1):
            s = s.cut(zc(sx * XH, sy * YH, BITE + g, -1, 2))
            a, off = math.radians(180.0 - TH_D), PY1 + 3.2 + g             # room for the thigh when the leg is at the holster
            H = np.array([XH, YH]) + off * np.array([-math.sin(a), -math.cos(a)])
            e = np.array([-math.cos(a), math.sin(a)])
            q = [H - 30 * e, H + 90 * e, H + 90 * e + [60, 60], H - 30 * e + [60, 60]]
            s = s.cut(tf3.prism_z([(sx * p[0], sy * p[1]) for p in q], -1, 2))
    try:
        return s.edges("|Z").fillet(3.4 - g)
    except Exception:
        return s.edges("|Z").fillet(1.0)

def slab(g, z0, z1):
    f = basket_plan(g).faces("<Z").val()
    return cq.Workplane(obj=cq.Solid.extrudeLinear(f.outerWire(), [], cq.Vector(0, 0, z1 - z0)).moved(cq.Location(cq.Vector(0, 0, z0))))

def basket():
    b = slab(0, BZ0, BZR).cut(slab(WALL, BZ0 + 1.6, BZR + 1))
    b = b.union(slab(-1.2, BZR - 3.0, BZR).cut(slab(WALL, BZR - 4, BZR + 1)))                                 # rolled rim
    for x in np.arange(-22.5, 22.6, 9.0):                                                                   # slats: 4 mm slots, no brick gets out
        b = b.cut(rbox(x - 2, x + 2, -60, 60, BZ0 + 8, BZR - 8, 1.9, "|Y"))
    b = b.cut(rbox(-70, 70, -2, 2, BZ0 + 8, BZR - 8, 1.9, "|X"))
    return b.union(rbox(-39.6, 39.6, -21.6, 21.6, DZ0 + 0.6, BZ0 + 0.1, 4.6).cut(rbox(-37.6, 37.6, -19.6, 19.6, DZ0, BZ0 + 0.05, 3.0)))   # ring that drops into the lid window

def basket_ml():
    return slab(WALL, BZ0 + 1.6, BZR).val().Volume() / 1000.0

# ---------------------------------------------------------------- assembly
HOLD, OPENF = 0.0, 35.0              # finger angle on a brick (found in build), and how much further it opens to drop
W4, BARE = ("t_walk", "boot", "mag_t"), ("shin", "rail_shin", "pogo", "lead", "mag_s", "lpin", "lspring", "lever")
tf3.GROUPS["shin"] = ("shin", "rail_shin", "lead", "lpin", "lever") + W4        # what the round-3 clash checks move with the shin
GRIPB = ("t_grip", "g_servo", "g_palm", "pads", "mag_t")
TOOLSET = dict(walk=W4, grip=GRIPB + ("g_finger", "g_fpad"), grip_hold=GRIPB + ("f_hold", "p_hold"), grip_open=GRIPB + ("f_open", "p_open"),
               pad=("t_pad", "pad", "mag_t"), hook=("t_hook", "mag_t"), bare=())
BELT = ("frame",) + tuple(f"{n}{k}" for k in "AB" for n in ("nest", "nspr", "wash", "bump"))
CHASSIS = ("tub", "rail_nose", "deck", "board", "board2", "pillars") + BELT + tuple(n + "_R" for n in BELT) + ("basket",)
PARK = {("front left", "A"): "pad", ("front right", "B"): "hook"}       # what hangs in the nests when the robot walks with the gripper fitted front left
SGN = {n: np.diag([sx, sy, 1.0, 1.0]) for n, sx, sy in LEGS}
RUBBER = ("boot", "g_palm", "g_fpad", "p_hold", "p_open")
COLOURS = dict(tf3.COLOURS, basket="#f3efe4", f_hold="#e9e4d8", f_open="#e9e4d8", p_hold="#141416", p_open="#141416", brick_r="#cc1a12", brick_y="#f2b70f", brick_b="#1240bf", brick_held="#cc1a12",
               tub="#cfcbc2", mag_t="#d8dbe0", mag_s="#d8dbe0", lever="#d63b2f", lever_open="#d63b2f", lpin="#8d9095", lspring="#8d9095", lead="#3a3d42")
for n in BELT:
    COLOURS[n] = COLOURS[n + "_R"] = "#74b356" if n[:4] in ("nest", "bump") else "#4d8a3a" if n == "frame" else "#c4c7cb"
lc.ROUGH.update(brick_r=0.2, brick_y=0.2, brick_b=0.2, brick_held=0.2, p_hold=0.5, p_open=0.5, mag_t=0.15, mag_s=0.15, nsprA=0.2, nsprB=0.2, nsprA_R=0.2, nsprB_R=0.2)

def held_brick():                    # shin frame: LEGO 2x4 lying on the floor against the gripper's flat palm
    return r4.brick().rotate((0, 0, 0), (0, 0, 1), 90).translate((lg.PALM_X - cc.XA + GX + 8.1, 0, -TIB))

def finger_on(obj, a=75):
    while a > -60 and vol(g_fpad(a - 1), obj) < 0.05 and vol(g_finger(a - 1), obj) < 0.05:
        a -= 1
    return a

def mesh(name, sol, files, info, pts):
    from scipy.spatial import ConvexHull
    vs, ts = sol.val().tessellate(0.03, 0.15)
    V = np.array([[v.x, v.y, v.z] for v in vs])
    files[name] = os.path.join(TMP, f"{PRE}_{name}.ply")
    lc.write_flat(files[name], V, np.array(ts))
    c_ = sol.val().Center()
    info[name] = (sol.val().Volume(), V.min(0), V.max(0), np.array([c_.x, c_.y, c_.z, 1.0]))
    pts[name] = V[ConvexHull(V).vertices]

def build():
    held = held_brick()
    hold = finger_on(held)
    H = Tr(XH, YH, 0) @ Rz(TH_D)
    s = dict(hip=cc.servo_hip(), horn_hip=cc.horns()[0], coxa=sk.coxa(), knee=sk.servo_knee(), horn_knee=sk.discs_y(XK, KZ), link=sk.link(), foot=sk.servo_foot(),
             horn_foot=sk.discs_y(FEM, 0), shin=shin(), rail_shin=rail_shin(), pogo=pogo(), lead=lead(), mag_t=mag_t(), mag_s=mag_s(), lever=lever(), lever_open=lever(OPEN_T), lpin=lpin(), lspring=lspring(),
             t_walk=tf3.t_walk(), boot=tf3.boot(), t_hook=tf3.t_hook(), t_pad=tf3.t_pad(), pad=tf3.pad(), t_grip=t_grip(), pads=pads(), g_servo=g_servo(), g_finger=g_finger(lg.STOW), g_fpad=g_fpad(lg.STOW),
             f_hold=g_finger(hold), p_hold=g_fpad(hold), f_open=g_finger(hold + OPENF), p_open=g_fpad(hold + OPENF), g_palm=g_palm(), brick_held=held,
             tub=tub(), rail_nose=sk.rail_nose(), deck=sk.deck(), board=sk.board(BZ), board2=sk.board(B2Z), pillars=sk.pillars(), basket=basket(),
             frame=frame(), brick_r=r4.brick(), brick_y=r4.brick(), brick_b=r4.brick())
    for k, al in LOOPS.items():
        M = H @ seat(al)
        s["nest" + k], s["nspr" + k], s["wash" + k], s["bump" + k] = tf(nest(al), M), tf(nsprings(), M), tf(washer(), M), tf(bumps(), M)
    for n in BELT:
        s[n + "_R"] = s[n].mirror("XZ")
    files, info, pts = {}, {}, {}
    for n, sol in s.items():
        mesh(n, sol, files, info, pts)
    return s, files, info, pts, hold

def leg_parts(pose, tool, extra=()):
    m = leg_M(*pose)
    out = [(n, m["fixed"]) for n in ("hip", "horn_hip")] + [(n, m["coxa"]) for n in ("coxa", "knee", "horn_knee")] + [(n, m["thigh"]) for n in ("link", "foot", "horn_foot")]
    return out + [(n, m["shin"]) for n in BARE + TOOLSET[tool] + tuple(extra)]

def scene(poses, tools, park=PARK, body=CHASSIS, extra=()):
    """Everything in the chassis frame. poses, tools: per leg name."""
    it = [(n, np.eye(4)) for n in body]
    for n in SGN:
        it += [(p, SGN[n] @ M) for p, M in leg_parts(poses[n], tools[n], extra if n == "front left" else ())]
    for (leg, k), t in park.items():
        it += [(p, SGN[leg] @ leg_M(TH_D, LOOPS[k], 90.0)["shin"]) for p in TOOLSET[t]]
    return it

STAND = {n: (SPLAY, A0, PSI0) for n in SGN}
FEET = {n: (SGN[n] @ leg_M(SPLAY, A0, PSI0)["shin"] @ np.array([0, 0, -TIB, 1.0]))[:3] for n in SGN}
def shifted(sx, sy):                 # leg poses with the feet left on the floor and the body moved by (sx, sy)
    out = {}
    for n in SGN:
        p = FEET[n] - np.array([sx, sy, 0.0])
        out[n] = ik((SGN[n] @ np.append(p, 1.0))[:3])
    return out

def grams(n, info):
    if n in ("hip", "knee", "foot"):
        return r4.SERVO_G
    if n == "g_servo":
        return r4.MICRO_G
    if n in ("board", "board2"):
        return r4.BOARDS_G / 2
    if n.startswith("brick"):
        return r4.MASS["brick"]
    if n.startswith("horn") or n in ("pads", "pogo", "lead", "pillars", "lspring", "lpin") or n[:3] == "mag":
        return 1.0 if n == "pillars" else 0.6 if n[:3] == "mag" else 0.4
    if n[:4] in ("nspr", "wash"):
        return 0.8
    return info[n][0] / 1000 * (1.15 if n in RUBBER else 0.1 if n == "pad" else NYLON)

def mass_com(items, info):
    return r4.com([(grams(n, info), (M @ info[n][3])[:3]) for n, M in items])

def solids(items, s):
    d = {}
    for i, (n, M) in enumerate(items):
        k = n if n not in d else f"{n}#{i}"
        d[k] = tf(s[n], M) if np.linalg.det(M[:3, :3]) > 0 else tf(s[n].mirror("XZ"), M @ np.diag([1.0, -1.0, 1.0, 1.0]))
    return boxed(d)

LEGG = dict(fixed=("hip", "horn_hip"), coxa=("coxa", "knee", "horn_knee"), thigh=("link", "foot", "horn_foot"))
def moving_hits(s, pose, tool, others, extra=()):
    """Front left leg in `pose` with `tool`, against `others` and its own non-neighbouring parts."""
    it = leg_parts(pose, tool, extra)
    g = {k: solids([x for x in it if x[0] in v], s) for k, v in LEGG.items()}
    g["shin"] = solids([x for x in it if x[0] not in sum(LEGG.values(), ()) + ("lever", "lspring", "pogo")], s)       # the latch moves: checked on its own
    out = []
    for a, b in (("fixed", "coxa"), ("fixed", "thigh"), ("fixed", "shin"), ("coxa", "thigh"), ("coxa", "shin"), ("thigh", "shin")):
        out += hits(g[a], g[b])
    for k in ("coxa", "thigh", "shin"):
        out += hits(g[k], others)
    return out

def between(a, b, n):
    return [tuple(np.array(a) + (np.array(b) - np.array(a)) * t) for t in np.linspace(0, 1, n + 2)[1:-1]]

# ---------------------------------------------------------------- the two moves
CROSS = ((TH_D,) + dock_pose(LOOPS['B'], 22), (TH_D, 80.0, 116.0), (TH_D, 62.0, 116.0), (TH_D, 46.0, 118.0))     # from the high nest to above the low one
SHIFT = (-4.0, -27.0)                # body shift, mostly sideways (the rear left leg must not swing into the belt), for everything the front left leg does
DROP = (30.0, 104.0, -76.0)          # over the basket: shin level, palm facing down
def pick_path():
    b = shifted(*SHIFT)["front left"]
    f = (30.0, 0.0, 90.0)
    way = [("on the floor", f)] + [("lifting", p) for p in between(f, (30.0, 45.0, 90.0), 1)] + [("lifted", (30.0, 45.0, 90.0))]
    way += [("swinging out and up", p) for p in between((30.0, 45.0, 90.0), (30.0, 104.0, 0.0), 2)] + [("shin straight up", (30.0, 104.0, 0.0))]
    way += [("over the top", p) for p in between((30.0, 104.0, 0.0), DROP, 2)] + [("over the basket", DROP)]
    return b, way

def swap_path():
    """[(label, pose, tool on the leg, parked tools)] for: hang the gripper in the high loop, fetch the brush from the low loop."""
    aA, aB = LOOPS["A"], LOOPS["B"]
    P0 = {("front left", "A"): "pad", ("front right", "B"): "hook"}
    P1 = dict(P0); P1[("front left", "B")] = "grip"
    P2 = {("front left", "B"): "grip", ("front right", "B"): "hook"}
    st = shifted(*SHIFT)["front left"]
    oA, oB = TH_D - SLD["A"], TH_D - SLD["B"]
    w = [("lift the foot", (st[0], 30.0, 90.0), "grip", P0)]
    w += [("swing back", p, "grip", P0) for p in between((st[0], 30.0, 90.0), (oB, aB, 90.0), 3)]
    w += [("slide in", (t, aB, 90.0), "grip", P0) for t in np.linspace(oB, TH_D, 10)]
    w += [("lift off", (TH_D,) + dock_pose(aB, d), "bare", P1) for d in range(0, 16)]
    w += [("cross over", p, "bare", P1) for p in CROSS]
    w += [("push on", (TH_D,) + dock_pose(aA, d), "bare", P1) for d in (24, 20) + tuple(range(15, -1, -1))]
    w += [("slide out", (t, aA, 90.0), "pad", P2) for t in np.linspace(TH_D, oA, 10)]
    w += [("swing forward", p, "pad", P2) for p in between((oA, aA, 90.0), (st[0], 25.0, 90.0), 3)] + [("ready", (st[0], 25.0, 90.0), "pad", P2)]
    return w

# ---------------------------------------------------------------- analysis (cached between a check and a render of the same geometry)
def others_for(poses, park, s):
    it = [(n, np.eye(4)) for n in CHASSIS if n[:4] != "bump"]          # snapping past the bumps is meant to touch
    for n in SGN:
        if n != "front left":
            it += [(p, SGN[n] @ M) for p, M in leg_parts(poses[n], "walk")]
    for (leg, k), t in park.items():
        it += [(p, SGN[leg] @ leg_M(TH_D, LOOPS[k], 90.0)["shin"]) for p in TOOLSET[t]]
    return solids(it, s)

def fit_table(s, alpha=16.0):
    """The commanded path without servo error, 1 mm steps: insertion() of r4_common (mm to go, sideways, tilt, twist), overlap of the
    socket with a tool held still, and how far sideways the mouth may be off before the nose misses the taper (from the shape)."""
    path = [M_shin(*dock_pose(alpha, d)) for d in range(0, 16)]
    T0 = np.linalg.inv(seat(alpha))
    out = []
    k = (cp.HB - cp.RT) / LE
    for r, P in zip(r4.insertion([p @ Tr(0, 0, MZ) for p in path], seat(alpha) @ Tr(0, 0, MZ)), path):
        h = r[0]
        free = CL + k * h if h < LE - cp.CH else cp.HB + CL + (cp.CH if h >= LE - 0.2 else 0) - (cp.RT - 0.9)
        out.append([round(float(v), 3) for v in r] + [round(vol(tf(s["shin"], T0 @ P), s["t_walk"]), 3), round(min(free, 6.6), 2)])
    return out

def sim_solids(s, n=3, lim=2.0):
    """The simulation against the real solids: worst corners and random cases, final position: overlap of nest + tool with the shin (mm3)."""
    out = []
    for k, al in LOOPS.items():
        D = Dock(al, TH_D)
        N = nest(al)
        for e in [np.zeros(3)] + [lim * c_ for c_ in cp.CORNERS[[1, 6]]] + list(cp.samples(n, lim, seed=7)):
            f = cp.fetch(D, np.asarray(e, float))
            T = cp.pose(f["q"])
            sh = tf(s["shin"], f["M"])
            out.append([k, [float(v) for v in e], f["ok"], vol(sh, tf(s["t_walk"], T)), vol(sh, tf(N, T))])
    return out

MC_N = 300
def acceptance():
    """Random joint errors, all three joints at once, uniform within +-lim. Fetch (push on) and hang-up (slide in), both nests."""
    R = {}
    for lim, mu, k, n in ((2.0, 0.25, "A", MC_N), (2.0, 0.25, "B", MC_N), (2.0, 0.0, "A", 100), (1.0, 0.25, "A", 100), (3.0, 0.25, "A", 100)):
        E = np.vstack([cp.samples(n, lim, seed=11), lim * cp.CORNERS]) if n == MC_N else cp.samples(n, lim, seed=12)
        T = cp.trial(LOOPS[k], E, mu)
        R[f"{k} {lim} {mu}"] = dict(k=k, lim=lim, mu=mu, n=n, rows=T[:n], corners=T[n:])
    return R

def errors():
    """The error itself where the nose meets the mouth: [typical sideways, worst sideways, worst tilt, worst twist] of the socket's mouth
    against the tool's axis (r4_common.insertion), the commanded path's own turn included."""
    R = {}
    for lim in (1.0, 2.0, 3.0):
        q = []
        for k, al in LOOPS.items():
            D = Dock(al, TH_D)
            p = [D.leg(LE, e) @ Tr(0, 0, MZ) for e in np.vstack([cp.samples(400, lim, seed=11), lim * cp.CORNERS])]
            q += [(a_[1], a_[2], a_[3]) for a_ in r4.insertion(p, Tr(0, 0, MZ))]
        q = np.array(q)
        R[f"err {lim}"] = [float(np.median(q[:, 0])), float(q[:, 0].max()), float(q[:, 1].max()), float(np.abs(q[:, 2]).max())]
    return R

def fold(s, body, pts, info, krange, arange):
    """Smallest plan rectangle resting on the belly, legs alike, each in its own quarter (grid 5 x 6 x 6 deg, solid check)."""
    P = {g: np.vstack([pts[n] for n in tf3.GROUPS[g]]) for g in ("coxa", "thigh", "shin")}
    th = np.radians(np.arange(-5.0, 166.0, 5.0))
    ct, st = np.cos(th)[:, None], np.sin(th)[:, None]
    hx = max(max(abs(info[n][1][0]), abs(info[n][2][0])) for n in CHASSIS)
    hy = max(max(abs(info[n][1][1]), abs(info[n][2][1])) for n in CHASSIS)
    cands = []
    for al in np.arange(krange[0], krange[1] + 0.1, 6.0):
        for ps in np.arange(arange[0], arange[1] + 0.1, 6.0):
            Q = np.vstack([P["coxa"], mv(M_thigh(al), P["thigh"]), mv(M_shin(al, ps), P["shin"])])
            if Q[:, 2].min() < ZF0:
                continue
            X, Y = XH + ct * Q[:, 0] - st * Q[:, 1], YH + st * Q[:, 0] + ct * Q[:, 1]
            for i in np.nonzero((X.min(1) >= 1) & (Y.min(1) >= 1))[0]:
                ln, wd = 2 * max(hx, X[i].max()), 2 * max(hy, Y[i].max())
                cands.append((round(ln * wd, -2), float(max(Q[:, 2].max(), BZR) - ZF0), len(cands), float(np.degrees(th[i])), float(al), float(ps), float(ln), float(wd)))
    cands.sort()
    for n, c_ in enumerate(cands[:500]):
        if not tf3.pose_hits(s, body, c_[3], c_[4], c_[5]):
            return dict(length=c_[6], width=c_[7], h=c_[1], theta=c_[3], alpha=c_[4], psi=c_[5], tried=n + 1)
    return None

def latch_check(s):
    """Hook shut: clear of the seated tool, holding under its ledge. Hook open (nest's nose in): clear of tool, nest and shin."""
    N = {k: nest(al) for k, al in LOOPS.items()}
    r = dict(shut_tool=vol(s["lever"], s["t_walk"]), shut_shin=vol(s["lever"], s["shin"]), pulled=vol(s["lever"], s["t_walk"].translate((0, 0, -0.6))),
             open_shin=vol(s["lever_open"], s["shin"]), open_lift=max(vol(s["lever_open"], s["t_walk"].translate((0, 0, -d))) for d in (0, 1, 2, 3, 4, 6)))
    for k in "AB":
        r["open_nest" + k], r["shut_nest" + k], r["shin_nest" + k] = vol(s["lever_open"], N[k]), vol(s["lever"], N[k]), vol(s["shin"], N[k])
        for t in ("t_walk", "t_grip", "t_pad", "t_hook"):
            r[t + k] = vol(s[t], N[k])
    return {k: round(v, 3) for k, v in r.items()}

def analyse(s, info, pts):
    R = dict(fit=fit_table(s), sols=sim_solids(s), latch=latch_check(s))
    sh = shifted(*SHIFT)
    feet = [FEET[n][:2] - np.array(SHIFT) for n in SGN if n != "front left"]
    def margin(pose, tool, park, extra=()):
        t = dict.fromkeys(SGN, "walk"); t["front left"] = tool
        c_ = mass_com(scene(dict(sh, **{"front left": pose}), t, park, extra=extra), info)[1]
        return r4.balance_margin(c_, feet), c_
    # standing legs with the body shifted
    bad = []
    for n in ("front right", "rear left", "rear right"):
        me = solids([(p, SGN[n] @ M) for p, M in leg_parts(sh[n], "walk") if p not in ("hip", "horn_hip")], s)
        rest = [(k, np.eye(4)) for k in CHASSIS] + [(p, SGN["front right"] @ leg_M(TH_D, LOOPS["B"], 90.0)["shin"]) for p in TOOLSET["hook"]]
        rest += [(p, leg_M(TH_D, LOOPS[k], 90.0)["shin"]) for k, t in (("A", "pad"), ("B", "grip")) for p in TOOLSET[t]]
        bad += hits(me, solids(rest, s))
    R["shift_bad"] = bad
    O = others_for(sh, PARK, s)
    R["pick"] = []
    for lab, p in pick_path()[1]:
        m, c_ = margin(p, "grip_hold", PARK, ("brick_held",))
        R["pick"].append([lab, list(map(float, p)), moving_hits(s, p, "grip_hold", O, ("brick_held",)), float(m)])
    R["open_bad"] = moving_hits(s, DROP, "grip_open", O)
    M = leg_M(*DROP)["shin"]
    ins = slab(WALL, 0, 1).val()
    cs = mv(M, np.array([(x, y, z) for x in (10.2 + GX, 26.0 + GX) for y in (-15.9, 15.9) for z in (-TIB, -TIB + 11.4)]))
    R["over"] = [bool(all(ins.isInside(cq.Vector(float(a), float(b), 0.5), 0.01) for a, b, _ in cs)), float(cs[:, 2].min() - BZR), [float(v) for v in (M[:3, :3] @ np.array([1.0, 0, 0]))]]
    R["swap"], last = [], None
    for lab, p, t, pk in swap_path():
        if pk is not last:
            O, last = others_for(sh, pk, s), pk
        R["swap"].append([lab, [float(v) for v in p], t, moving_hits(s, p, t, O), float(margin(p, t, pk)[0])])
    R["m0"] = float(r4.balance_margin(mass_com(scene(dict(STAND, **{"front left": pick_path()[1][0][1]}), dict(dict.fromkeys(SGN, "walk"), **{"front left": "grip_hold"}), PARK, extra=("brick_held",)), info)[1],
                                     [FEET[n][:2] for n in SGN if n != "front left"]))
    # the other small tools in the low loop, every tool in the high loop
    R["loops"] = {}
    st = {n: STAND[n] for n in SGN}
    base = solids([(k, np.eye(4)) for k in CHASSIS if k not in ("nestA", "nestB")] + [(p, SGN["rear left"] @ M_) for p, M_ in leg_parts(st["rear left"], "walk")], s)
    for k in "AB":
        for t in ("walk", "pad", "hook", "grip"):
            T = solids([(p, leg_M(TH_D, LOOPS[k], 90.0)["shin"]) for p in TOOLSET[t]], s)
            R["loops"][k + " " + t] = [hits(T, base), float(min(v[1][2] for v in T.values()) - FLOOR), float(max(v[2][1] for v in T.values())), float(max(v[2][2] for v in T.values()) - FLOOR)]
    # ranges and stances, with the belt fitted and carrying brush (low) and gripper (high)
    tf3.BODY = CHASSIS
    full = solids([(k, np.eye(4)) for k in CHASSIS] + [(p, leg_M(TH_D, LOOPS[k], 90.0)["shin"]) for k, t in (("A", "pad"), ("B", "grip")) for p in TOOLSET[t]], s)
    empty = solids([(k, np.eye(4)) for k in CHASSIS], s)
    g0 = {n: v for g in tf3.leg_placed(s, SPLAY, A0, PSI0).values() for n, v in g.items()}
    ot = boxed(dict({f"front right {n}": v[0].mirror("XZ") for n, v in g0.items()}, **{f"rear left {n}": v[0].mirror("YZ") for n, v in g0.items()}))
    R["hip"] = sweep(lambda t: tf3.pose_hits(s, full, t, A0, PSI0, ot), SPLAY)
    rear = lambda t: hits(boxed({f"rear {n}": tf(sol, M_).mirror("YZ") for g, M_ in leg_M(t, A0, PSI0).items() if g != "fixed" for n, sol in ((k, s[k]) for k in tf3.GROUPS[g])}), full)
    R["hip_rear"] = sweep(rear, SPLAY)
    R["knee"] = sweep(lambda x: tf3.pose_hits(s, empty, SPLAY, x, 90.0), A0)
    R["ankle"] = sweep(lambda x: tf3.pose_hits(s, empty, SPLAY, 20.0, x, only=(("thigh", "shin"),)), PSI0, span=235)
    kr, ar = R["knee"][:2], R["ankle"][:2]
    R["crouch"] = tf3.stance_search(s, empty, pts, info, kr, ar, "crouch")
    R["tall"] = tf3.stance_search(s, empty, pts, info, kr, ar, "tall")
    R["fold"] = fold(s, empty, pts, info, kr, ar)
    R["lid"] = tf3.lid_space(s, R["hip"][:2])
    # what else the gripper closes on, object on the floor against the palm
    R["obj"] = {}
    for n, sol, dx in (("small brick", r4.small_brick(), 7.9), ("cap", r4.cap(), 15.0), ("wrapper", r4.wrapper().rotate((0, 0, 0), (0, 0, 1), 90), 17.5)):
        o = sol.translate((lg.PALM_X - cc.XA + GX + dx + 0.2, 0, -TIB))
        a = finger_on(o, 110)
        fv = g_fpad(a).val().BoundingBox()
        R["obj"][n] = [float(a), float(fv.zmin + TIB)]
    hard = boxed({n: s[n] for n in ("shin", "rail_shin", "t_grip", "g_servo", "g_palm")})
    gbad, ga = [], finger_on(s["g_palm"], 60)
    for ang in range(int(ga), int(lg.STOW) + 1, 5):
        gbad += [f"finger at {ang}: {h}" for h in hits(boxed({"finger": g_finger(ang)}), hard)]
    R["gripper"] = [float(ga), gbad]
    return R

# ---------------------------------------------------------------- main
if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 64
    s, files, info, PTS, HOLD = build()
    g_of = lambda *n: sum(info[k][0] / 1000 * NYLON for k in n)
    key = hashlib.md5((open(os.path.abspath(__file__)).read().split("# ---------------------------------------------------------------- main")[0] + open(cp.__file__).read()).encode()).hexdigest()
    cache = os.path.join(TMP, "rcc_analysis.json")
    R = json.load(open(cache)) if os.path.exists(cache) and "check" not in sys.argv else {}
    if R.get("key") != key:
        R = dict(analyse(s, info, PTS), key=key)
        json.dump(R, open(cache, "w"), default=float)
    mcf, mkey = os.path.join(HERE, "acceptance.json"), hashlib.md5((open(cp.__file__).read() + str(LOOPS) + str(TH_D) + str(MC_N)).encode()).hexdigest()
    A = json.load(open(mcf)) if os.path.exists(mcf) else {}
    if A.get("key") != mkey:                                                # about 15 minutes with 3 processes
        A = dict(acceptance(), key=mkey)
        json.dump(A, open(mcf, "w"))
    A.update(errors())
    rate = lambda k, w="rows": tuple(sum(r[x] for r in A[k][w]) for x in ("fetch", "drop")) + (sum(r["fetch"] and r["drop"] for r in A[k][w]), len(A[k][w]))
    U = Tr(0, 0, -FLOOR)
    stand = scene(STAND, dict.fromkeys(SGN, "walk"), park={})
    lo, hi = extent(PTS, [(n, U @ M) for n, M in stand])
    blo, bhi = extent(PTS, [(n, U) for n in CHASSIS])
    legtop = max(info[n][2][2] for n in tf3.GROUPS["coxa"]) - FLOOR
    st = tf3.STOCK
    leg_g = g_of("coxa", "link", "shin", "rail_shin", "lever", "t_walk")
    bk = r4.basket_numbers(0, 0, 0, basket_ml())
    m_empty = mass_com(stand, info)[0]
    FIT = dict(dict.fromkeys(SGN, "walk"), **{"front left": "grip"})
    m_full = mass_com(scene(STAND, FIT), info)[0]
    a45 = math.radians(SPLAY)
    fx, fy = XH + XA0 * math.cos(a45), YH + XA0 * math.sin(a45)
    print(f"overall standing: {hi[0]-lo[0]:.0f} x {hi[1]-lo[1]:.0f} x {hi[2]:.1f} mm, walking tips, empty nests, basket on; without the basket {legtop:.1f} high")
    print(f"chassis: {bhi[0]-blo[0]:.0f} x {bhi[1]-blo[1]:.0f} x {bhi[2]-blo[2]:.1f} mm with tool belt and basket; tub is stock plus four 3.4 mm holes, lid is stock ({st['chassis'][0]} x {st['chassis'][1]} x {st['chassis'][2]})")
    print(f"stance: {2*fx:.0f} x {2*fy:.0f} mm")
    print(f"belly: {ZF0-FLOOR:.1f} mm")
    print(f"body top: {bhi[2]:.1f} mm (basket rim); lid {DZ1-FLOOR:.1f}")
    print(f"leg top: {legtop:.1f} mm")
    print(f"leg height: {legtop:.1f} mm")
    cr, tl, fo = R["crouch"], R["tall"], R["fold"]
    print(f"lowest crouch: {cr['h']:.1f} mm with the basket ({cr['h']-(BZR-KZ-W/2):.1f} with it lifted off); thigh {cr['alpha']:+.0f}, shin {cr['psi']:.1f}")
    print(f"tallest stand: belly {tl['belly']:.1f} mm, knee torque {tl['tq']:.1f}")
    tot_p = g_of("tub", "rail_nose", "deck", "basket") + 2 * g_of("frame", "nestA", "nestB") + 4 * leg_g
    print(f"printed: {tot_p:.0f} g in {3 + 6 + 20} pieces walking (tub, deck, basket {g_of('basket'):.0f} g; per side a belt frame {g_of('frame'):.0f} g and two nests {g_of('nestA'):.0f} + {g_of('nestB'):.0f} g; 5 per leg); spare tools: gripper body {g_of('t_grip'):.1f} + finger {g_of('g_finger'):.1f}, brush holder {g_of('t_pad'):.1f}, hook {g_of('t_hook'):.1f} g")
    print(f"per leg: {leg_g:.0f} g printed in 5 pieces, 33 screws, 1 pin joint (latch hook on a 2 mm steel pin); bought: 6 x 4 mm magnet in socket and in each tool, 3 mm latch spring, 3 pogo pins and lead for a powered tool")
    h0, h1, a_, b_ = R["hip"]
    print(f"hip swing: front leg {SPLAY-h0:.0f} forward, {h1-SPLAY:.0f} backward at walking height with brush and gripper parked (stops: {', '.join(a_)}; {', '.join(b_)}); lifted, it reaches {TH_D:.0f} deg = {TH_D-SPLAY:.0f} backward. "
          f"Rear leg towards the belt {R['hip_rear'][1]-SPLAY:.0f} (stops: {', '.join(R['hip_rear'][3])})")
    print(f"knee range: {R['knee'][0]:+.0f} to {R['knee'][1]:+.0f} deg")
    print(f"ankle range: {R['ankle'][0]:+.0f} to {R['ankle'][1]:+.0f} deg")
    print(f"knee torque: {tf3.torque(A0, PSI0):.1f} kg.cm of {RATED:.0f} (1.1 kg, trot); {tf3.torque(A0, PSI0)*m_full/1000/ROBOT_KG:.1f} at the estimated {m_full:.0f} g")
    print(f"folded: {fo['length']:.0f} x {fo['width']:.0f} x {fo['h']:.0f} mm, nests empty, basket on (hips {fo['theta']:+.0f}, thighs {fo['alpha']:+.0f}, shins {fo['psi']:+.0f})" if fo else "folded: NO clear pose found in the first 500 candidates")
    stz = max(tf3.foot_xz(al, ps)[1] for al in np.arange(R["knee"][0], R["knee"][1], 2.0) for ps in np.arange(R["ankle"][0], R["ankle"][1], 2.0)) - FLOOR
    print(f"reach: {XK+FEM+TIB:.0f} mm from the hip axis; highest touch {stz:.0f} mm above the floor (geometry)")
    pay = (RATED / 2 * 10000 - tf3.own_moment(s, info, 0.0, 0.0, BARE + W4)) / (FEM + TIB)
    payg = (RATED / 2 * 10000 - tf3.own_moment(s, info, 0.0, 0.0, BARE + ("t_grip", "g_servo", "g_finger", "g_palm"))) / (FEM + TIB)
    print(f"payload: {pay:.0f} g at the tip, leg level, knee at half rating; {payg:.0f} g with the gripper")
    print(f"tool mount: cone socket at the shin's end, 14 mm taper, magnet + hook latch, no screws, one tool per leg; plus the 20 mm rail on the socket head's trailing side and the nose rail")
    x0, x1, b = R["lid"]
    print(f"lid space: {x1-x0:.0f} x {2*b:.0f} mm clear of the hip stacks and level legs; the basket covers it but for its cut corners; rim {BZR-KZ-W/2:+.1f} mm against the leg top. Nothing else stands on the lid")
    bi = slab(WALL, 0, 1).val().BoundingBox()
    print(f"basket: inside {bi.xlen:.0f} x {bi.ylen:.0f} x {BZR-BZ0-1.6:.0f} mm at its widest (corners cut for the hips), {bk['ml']} ml, {bk['bricks']} bricks loose (volume x 0.45 / 5.73 ml), emptied by hand: lifts out of the lid window; rim {BZR-FLOOR:.0f} mm above the floor")
    ph = [r for r in R["pick"] if r[2]]
    print(f"pick to basket: front left leg with the gripper; {len(R['pick'])} poses from floor to basket + finger open over it, clashes: {ph or R['open_bad'] or 'none'}; brick wholly over the opening: {R['over'][0]}, its lowest corner {R['over'][1]:.0f} mm above the rim, palm normal z {R['over'][2][2]:.2f}; "
          f"body shift {-SHIFT[0]:.0f} mm back and {-SHIFT[1]:.0f} mm right, margin {min(r[3] for r in R['pick']):.1f} to {max(r[3] for r in R['pick']):.1f} mm (without the shift {R['m0']:.1f}); shifted standing legs clash: {R['shift_bad'] or 'none'}")
    print(f"    finger closes on: brick at {HOLD:.0f} deg; " + "; ".join(f"{k} at {v[0]:.0f} deg, pad's lower edge {v[1]:.0f} mm above the floor" for k, v in R["obj"].items()) + " (contact only, grip force NOT checked)")
    sb = [r for r in R["swap"] if r[3]]
    a2, b2 = rate("A 2.0 0.25"), rate("B 2.0 0.25")
    print(f"tool swap: by itself, in simulation; nominal path {len(R['swap'])} poses (gripper into the high nest, brush out of the low nest), clashes: {sb or 'none'}; balance margin {min(r[4] for r in R['swap']):.1f} to {max(r[4] for r in R['swap']):.1f} mm on three feet, same body shift")
    ps_ = [np.array(r[1]) for r in R["swap"]]
    travel = sum(float(np.abs(b_ - a_).max()) for a_, b_ in zip(ps_, ps_[1:]))
    print(f"    steps: lean back, swing back, slide in, lift off, cross, push on, slide out, swing forward, stand. Time about {travel/100 + 4*0.3 + 2*0.8:.0f} s (ESTIMATE: {travel:.0f} deg of joint travel at 100 deg/s, 4 settling pauses of 0.3 s, 2 body shifts of 0.8 s)")
    print("    ACCEPTANCE, random error at hip, knee and ankle at once, uniform within +-lim; rigid parts, nest on springs, friction mu:")
    for k, v in A.items():
        if isinstance(v, dict):
            f_, d_, c_, n_ = rate(k)
            print(f"      nest {v['k']}, +-{v['lim']:.0f} deg, mu {v['mu']}: fetch {f_}/{n_}, hang up {d_}/{n_}, both {c_}/{n_}" + (f"; all three joints at the limit (8 corner cases): fetch {rate(k, 'corners')[0]}, hang up {rate(k, 'corners')[1]}" if v["corners"] else "")
                  + "")
            bad = [r for r in v["rows"] if not r["fetch"]]
            if bad:
                print("        fetch fails: " + "; ".join(f"{np.round(r['e'], 1).tolist()} stops {r['gap']:.1f} mm short" for r in bad[:6]))
            bad = [r for r in v["rows"] if not r["drop"]]
            if bad:
                print("        hang-up fails: " + "; ".join(f"{np.round(r['e'], 1).tolist()} {r['at'][1]:+.1f} mm from the stop" for r in bad[:6]))
    for lim in (1.0, 2.0, 3.0):
        v = A[f"err {lim}"]
        print(f"      where the nose meets the mouth, +-{lim:.0f} deg: sideways {v[0]:.1f} mm typical, {v[1]:.1f} worst; tilt up to {v[2]:.1f} deg, twist up to {v[3]:.1f} deg")
    print("    commanded path without error, seated first: mm to go | sideways mm | tilt | twist | overlap mm3 | lead-in mm")
    for r in R["fit"]:
        print("    " + " | ".join(f"{v:5.2f}" for v in r))
    print("    simulation against the real solids, end position (nest, errors, ok, overlap mm3 shin/tool, shin/nest):")
    for r in R["sols"]:
        print("      ", r[0], np.round(r[1], 1).tolist(), r[2], f"{r[3]:.2f} {r[4]:.2f}")
    F0, F1, F2 = (cp.MAGF[list(cp.MAGX).index(x)] for x in (0, 1, 2))
    L_ = {k: cp.r_groove(a) / 1000 for k, a in LOOPS.items()}
    print(f"    magnet (calculated, 6 x 4 mm pair, Br 1.30 T): {F0:.1f} N seated, {F1:.1f} N 1 mm open, {F2:.1f} N 2 mm open. Pulling off with the hook open: {F0 * max(XK + FEM * math.cos(math.radians(a)) + 62 * math.sin(math.radians(a)) - XK for a in LOOPS.values()) / 98.07:.1f} kg.cm at the knee of {RATED:.0f}")
    lean = 25.0
    wt = m_full / 1000 * 9.81
    drag = wt / 2 * 0.6
    print(f"    walking: a foot pushes the tool into its seat; the worst side load, half the robot on one foot at friction 0.6, is {drag:.1f} N at {STACK + 17:.0f} mm = {drag * (STACK + 17):.0f} N.mm. Magnet {F0 * SQ:.0f} N.mm about the collar's edge + foot load {wt / 2 * SQ:.0f} N.mm hold it shut; beyond that the taper ({LE:.0f} mm deep) and the hook carry it")
    lift = info["t_grip"][0] / 1000 * NYLON + r4.MICRO_G + 12
    print(f"    swinging: gripper about {lift:.0f} g; at 5 g it pulls {lift / 1000 * 9.81 * 5:.1f} N, less than the magnet alone")
    A_h = 2 * HOOKW * 2.4
    print(f"    hook: {2 * HOOKW:.0f} x 2.4 mm root = {A_h:.0f} mm2; at 10 MPa shear (printed nylon, cautious, handbook) {A_h * 10:.0f} N; pin 2 mm steel in 2 x 3 mm of nylon, 10 MPa bearing: {2 * 2 * 3 * 10:.0f} N, the weaker one. The knee at full rating pulls {RATED * 98.07 / (FEM + 0):.0f} N at the ankle. NOT tested. The ledge sits {(HOOKY + 10.0) / 2 - PIVY:.1f} mm outside the pin, so a pull turns the hook shut")
    lt = R["latch"]
    print(f"    latch solids (mm3): {lt}")
    print(f"    release: the nest's nose presses the pad {PADY - (SQ + cp.BGAP):.1f} mm, the hook swings out {math.radians(OPEN_T) * (PIVZ - G1 + 1.2):.1f} mm (it holds {HOOKY - 10.0:.1f} mm); no motor, no hand")
    K = cp.stiff()
    print(f"    nest: springs {K[0]:.1f} N/mm up/down and in/out, {K[1]:.1f} N/mm along the slide (ASSUMED coils); gripper sags {lift / 1000 * 9.81 / K[2]:.1f} mm; travel +-{cp.FLOAT:.1f} mm sideways and up/down, {cp.FLOATY:.1f} in and {cp.PULL:.0f} out along the slide, held by end stops")
    for k, v in R["loops"].items():
        print(f"    parked in nest {k}: clash {v[0] or 'none'}, lowest {v[1]:.0f} mm above the floor, {v[2]:.0f} mm from the centre line, top {v[3]:.0f} mm above the floor")
    print(f"tools carried: 4 at the front legs (gripper and walking tip fitted, brush in the left low nest, hook in the right high nest) + 2 rear walking tips; two nests a side, one kept empty for the tool coming off")
    print(f"servos: 12 Hiwonder bus servos + 1 MG90S-size micro servo in the gripper, on its own 3-wire lead through three spring pins in the socket's corners to a PWM output of the board")
    print(f"mass: {m_empty:.0f} g with empty basket and nests, {m_full:.0f} g with gripper, brush and hook; servos {12*r4.SERVO_G:.0f}, boards {r4.BOARDS_G:.0f} (ASSUMED), prints as above; screws, leads and battery NOT included")
    print(f"gripper: yes, as a socket tool (closes empty at {R['gripper'][0]:.0f} deg, {'no clashes' if not R['gripper'][1] else R['gripper'][1]})")
    print(f"against stock: standing {hi[2]:.0f} against {st['standing'][2]} high, crouch {cr['h']:.0f} against {st['crouch']}, belly {ZF0-FLOOR:.1f} against {st['belly']}, tallest belly {tl['belly']:.0f} against {st['tall']}, hip back {h1-SPLAY:.0f} against {st['hip'][1]} at walking height, "
          f"printed {tot_p:.0f} g against {st['grams']}, leg {leg_g:.0f} against {st['leg_g']}, knee torque {tf3.torque(A0, PSI0):.1f} against {st['torque']}")
    if "check" in sys.argv:
        raise SystemExit
    # ---------------------------------------------------------------- export and pictures
    os.makedirs(os.path.join(HERE, "step"), exist_ok=True)
    for n in ("tub", "deck", "coxa", "link", "shin", "t_walk", "t_grip", "g_finger", "t_pad", "t_hook", "nestA", "nestB", "frame", "frame_R", "lever", "basket"):
        sol = s[n].union(s["rail_shin"]) if n == "shin" else s[n].union(s["rail_nose"]) if n == "tub" else s[n].union(s["bump" + n[-1]]) if n[:4] == "nest" else s[n]
        cq.exporters.export(sol, os.path.join(HERE, "step", f"{SLUG}_{n}.step"))
    from PIL import Image, ImageDraw
    COLS = ("brick_r", "brick_y", "brick_b")

    def pile(n, seed=5):                                                    # bricks lying in layers in the basket, no two through each other
        rng, inner, got = np.random.default_rng(seed), slab(WALL + 0.8, 0, 1).val(), []
        def corners(x, y, a, g=0.4):
            c_, s_ = math.cos(a), math.sin(a)
            return np.array([(x + c_ * u - s_ * v, y + s_ * u + c_ * v) for u, v in ((-15.9 - g, -7.9 - g), (15.9 + g, -7.9 - g), (15.9 + g, 7.9 + g), (-15.9 - g, 7.9 + g))])
        def apart(P, Q):
            for A_ in (P, Q):
                for i in range(2):
                    e = A_[i + 1] - A_[i]
                    p, q = P @ e, Q @ e
                    if p.max() < q.min() or q.max() < p.min():
                        return True
            return False
        for layer in range(4):
            here = []
            for _ in range(1500):
                x, y, a = rng.uniform(-45, 45), rng.uniform(-24, 24), rng.uniform(0, math.pi)
                P = corners(x, y, a)
                if all(inner.isInside(cq.Vector(float(u), float(v), 0.5), 0.01) for u, v in P) and all(apart(P, Q) for Q in here):
                    here.append(P)
                    got.append((COLS[len(got) % 3], Tr(x, y, BZ0 + 1.8 + 11.7 * layer) @ Rz(math.degrees(a))))
                    if len(got) == n:
                        return got
        return got

    def floor_bricks(pts_):
        return [(COLS[i % 3], Tr(x, y, 0.0) @ Rz(a)) for i, (x, y, a) in enumerate(pts_)]

    def at(target, d, dist):
        d = np.asarray(d, float)
        return tuple(np.asarray(target, float) + dist * d / np.linalg.norm(d))
    def shot(name, items, t, d, dist, size, **k):
        return lc.shot(f"{PRE}_{name}.png", files, items, cam=at(t, d, dist), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp, size=size, **k)
    def tag(path, text, xy=(14, 12)):
        im = Image.open(path).convert("RGB")
        d = ImageDraw.Draw(im)
        f = lc.font(21, True)
        w = d.textlength(text, font=f)
        d.rounded_rectangle((xy[0], xy[1], xy[0] + w + 18, xy[1] + 34), 6, fill="#ffffff", outline="#333")
        d.text((xy[0] + 9, xy[1] + 5), text, fill="#161616", font=f)
        return im
    load = [(n, U @ M) for n, M in pile(bk["bricks"])]
    walk = dict.fromkeys(SGN, "walk")
    put = lambda poses, tools, park=PARK, extra=(), dx=0.0, dy=0.0: [(n, Tr(dx, dy, 0) @ U @ M) for n, M in scene(poses, tools, park, extra=extra)]
    mvd = lambda its, dx, dy, dz=0.0: [(n, Tr(dx, dy, dz) @ M) for n, M in its]
    # 1 hero
    r1 = shot("r1", put(STAND, dict(walk, **{"front left": "grip"})) + load + floor_bricks([(185, 40, 30), (150, 150, 100), (215, 45, 75), (95, 172, 15)]), (28, 26, 42), (0.62, 0.72, 0.60), 1030, (1040, 780))
    # 2 pick: on the floor | over the basket. Feet stay, the body has moved; blue triangle = the three standing feet
    sh = shifted(*SHIFT)
    tri = [FEET[n][:2] for n in ("front right", "rear left", "rear right")]
    mesh("tri", tf3.prism_z(tri, 0.05, 0.6), files, info, PTS)
    COLOURS["tri"] = "#9cc7ee"
    way = pick_path()[1]
    fl, ov = dict(sh, **{"front left": way[0][1]}), dict(sh, **{"front left": DROP})
    tri_i = [("tri", np.eye(4))]
    near = floor_bricks([(205, 60, 100), (196, 18, 75)])
    hold_t, open_t = dict(walk, **{"front left": "grip_hold"}), dict(walk, **{"front left": "grip_open"})
    few = [(n, U @ M) for n, M in pile(8)]
    size2 = (1040, 389)
    la = put(fl, hold_t, extra=("brick_held",), dx=SHIFT[0], dy=SHIFT[1]) + mvd(few, *SHIFT) + tri_i
    p2a = shot("r2a", la, (40, 14, 44), (0.30, 1.0, 0.60), 1330, size2)
    fall = Tr(0, 0, -20) @ leg_M(*DROP)["shin"]
    lb = put(ov, open_t, dx=SHIFT[0], dy=SHIFT[1]) + mvd(few, *SHIFT) + tri_i + near + [("brick_held", Tr(*SHIFT, 0) @ U @ fall)]
    p2b = shot("r2b", lb, (30, 14, 84), (0.30, 1.0, 0.60), 1250, size2)
    jaw = tuple((Tr(*SHIFT, 0) @ U @ leg_M(*way[0][1])["shin"] @ np.array([15.0, 0, -TIB + 20, 1.0]))[:3])
    p2z = shot("r2z", [x for x in la if x[0] != "tri"], jaw, (0.42, -0.90, 0.30), 260, (300, 250))
    im = Image.new("RGB", (1040, 780), "#ffffff")
    im.paste(tag(p2a, "1  close on the brick"), (0, 0)); im.paste(tag(p2b, "2  let go over the basket"), (0, 391))
    ImageDraw.Draw(im).rectangle((10, 124, 317, 381), fill="#333"); im.paste(Image.open(p2z).convert("RGB"), (14, 128))
    im.paste(tag(p2z, "brick in the jaw"), (14, 128))
    r2 = os.path.join(TMP, "rcc_r2.png"); im.save(r2)
    # 3 swap: slide in | lift off | push onto the brush | slide out with it
    aA, aB = LOOPS["A"], LOOPS["B"]
    P1 = {("front left", "B"): "grip", ("front left", "A"): "pad", ("front right", "B"): "hook"}
    P2 = {k: v for k, v in P1.items() if k != ("front left", "A")}
    fl_ = lambda pose, tool, pk: put(dict(sh, **{"front left": pose}), dict(walk, **{"front left": tool}), park=pk) + few
    ks = ((fl_((TH_D - 15.0, aB, 90.0), "grip", PARK), "1  slide the gripper into the empty fork"), (fl_((TH_D,) + dock_pose(aB, 24), "bare", P1), "2  lift off: the gripper stays"),
          (fl_((TH_D,) + dock_pose(aA, 17), "bare", P1), "3  push the cone onto the brush"), (fl_((TH_D - 38.0, aA + 4, 90.0), "pad", P2), "4  slide out: the hook has closed"))
    im = Image.new("RGB", (1040, 780), "#ffffff")
    for i, (k, lab) in enumerate(ks):
        q = shot(f"r3{i}", k, (4, 62, 78), (0.12, 1.0, 0.36), 700, (519, 389))
        im.paste(tag(q, lab), (521 * (i % 2), 391 * (i // 2)))
    r3 = os.path.join(TMP, "rcc_r3.png"); im.save(r3)
    # 4 the coupling, cut in half: 2 deg off at every joint | seated on the moved nest, hook held open | out of the dock, hook shut
    half = box(-60, 0.0, -80, 80, -130, 60)
    D = Dock(aA, TH_D)
    E = np.array([2.0, 2.0, -2.0]) * 0.9
    f = cp.fetch(D, E, mu=0.25)
    print("close-up case", E, "accepted", f["ok"], "gap", round(f["gap"], 2))
    cutn = {}
    def cut(name, base, clip=half):
        if name not in cutn:
            sol = s[base] if base in s else dict(nest=nest(aA), nspr=nsprings(), wash=washer())[base]
            sol = sol.intersect(clip)
            mesh(name, sol, files, info, PTS)
            COLOURS[name] = COLOURS.get(base, COLOURS.get(base + "A"))
            cutn[name] = 1
        return name
    side = cut_plate = None
    HF = Tr(0, 0, 0)
    def coupling_scene(Ms, Mn, lev, dock=True):
        it = [(cut("c_" + n, n), Ms) for n in ("shin", "mag_s", lev)]
        it += [(cut("c_" + n, n), Mn) for n in ("t_walk", "mag_t")] + [("c_boot", Mn)]
        if dock:
            it += [(cut("c_" + n, n), Mn) for n in ("nest",)]
            it += [(cut("c_nspr", "nspr"), Mn)]
        return it
    cut("c_boot", "boot")
    h_ = 17.0
    Mo = D.leg(h_, E)
    q0 = np.zeros(6)
    ims = []
    for i, (it, lab) in enumerate(((coupling_scene(Mo, np.eye(4), "lever"), f"open, joints {E[0]:.1f} deg off"), (coupling_scene(f["M"], cp.pose(f["q"]), "lever_open"), "seated: the fork gave way"),
                                   (coupling_scene(f["M"], f["M"], "lever", dock=False), "out of the dock: hook shut"))):
        it = [(n, Tr(0, 0, 140) @ M) for n, M in it]
        ims.append(tag(shot(f"r4c{i}", it, (0, 9, 76), (1.0, 0.0, 0.05), 198, (345, 780)), lab, (8, 12)))
    im = Image.new("RGB", (1040, 780), "#ffffff")
    for i, k in enumerate(ims):
        im.paste(k, (int(i * 347.5), 0))
    r4c = os.path.join(TMP, "rcc_r4c.png"); im.save(r4c)
    # 5 pulled apart
    m = leg_M(SPLAY, A0, PSI0)
    ap = [(n, U) for n in ("tub", "rail_nose", "deck", "board", "board2", "pillars")] + [("basket", U @ Tr(0, 0, 62))] + mvd(load, 0, 0, 62)
    ap += [("frame", U @ Tr(-10, 40, 0))] + [(n + k, U @ Tr(-10, 78, 0)) for k in "AB" for n in ("nest", "nspr", "wash", "bump")]
    ap += [(n, U @ Tr(6, 112, -6) @ leg_M(TH_D, aA, 90.0)["shin"]) for n in TOOLSET["pad"]] + [(n, U @ Tr(-6, 118, 0) @ leg_M(TH_D, aB, 90.0)["shin"]) for n in TOOLSET["grip"]] + [(n, U) for n in CHASSIS if n.endswith("_R")]
    for n in SGN:
        ap += [(p, U @ SGN[n] @ m["fixed"]) for p in ("hip", "horn_hip")]
    e = lambda g, d, z: U @ Tr(d * 0.707, d * 0.707, z) @ m[g]
    ap += [("coxa", e("coxa", 34, 0)), ("knee", e("coxa", 34, 36)), ("horn_knee", e("coxa", 34, 36)), ("link", e("thigh", 74, 26)), ("foot", e("thigh", 74, 62)), ("horn_foot", e("thigh", 74, 62))]
    ap += [(n, e("shin", 112, 46)) for n in BARE if n != "lever"] + [("lever", e("shin", 112, 46) @ Tr(0, 16, 0))] + [(n, e("shin", 112, 4)) for n in W4]
    r5p = shot("r5", ap, (30, 66, 62), (0.42, 1.0, 0.55), 1120, (1040, 780))
    # 6 acceptance map
    im = Image.new("RGB", (1040, 780), "#ffffff")
    d = ImageDraw.Draw(im)
    f1, f2 = lc.font(22, True), lc.font(18)
    bars = [("+-1 deg, low nest", "A 1.0 0.25"), ("+-2 deg, low nest", "A 2.0 0.25"), ("+-2 deg, high nest", "B 2.0 0.25"), ("+-3 deg, low nest", "A 3.0 0.25")]
    d.text((40, 28), "Random error at hip, knee and ankle at once: share of swaps that work", fill="#161616", font=f1)
    d.text((40, 60), "simulated, rigid parts, sprung nest, friction 0.25", fill="#555", font=f2)
    for i, (lab, k) in enumerate(bars):
        f_, d_, c_, n_ = rate(k)
        y = 116 + i * 140
        d.text((40, y), f"{lab}   ({n_} cases)", fill="#161616", font=f1)
        for j, (nm, v, col) in enumerate((("push onto a tool", f_, "#2a78d6"), ("hang a tool up", d_, "#4d8a3a"))):
            yy = y + 36 + j * 40
            d.text((40, yy + 4), nm, fill="#444", font=f2)
            d.rounded_rectangle((230, yy, 930, yy + 28), 4, fill="#ecebe6")
            if v:
                d.rounded_rectangle((230, yy, 230 + 700 * v / n_, yy + 28), 4, fill=col)
            d.text((942, yy + 3), f"{100 * v / n_:.0f} %", fill="#161616", font=f1)
    v = A["err 2.0"]
    d.text((40, 690), f"At +-2 deg the nose meets the mouth up to {v[1]:.1f} mm off and {v[2]:.1f} deg tilted.", fill="#161616", font=f2)
    d.text((40, 716), "Earlier designs: lead-in 1.55 mm (side holsters, 1 deg at one joint) and 1.25 mm (arm dock, 0.5 deg).", fill="#161616", font=f2)
    r6 = os.path.join(TMP, "rcc_r6.png"); im.save(r6)
    mg = min(r[3] for r in R["pick"])
    a2, b2 = rate("A 2.0 0.25"), rate("B 2.0 0.25")
    lc.sheet(os.path.join(HERE, f"{SLUG}.png"), "Cone coupling: the tool pulls itself straight, and the dock gives way instead of the leg",
             [f"Standing {hi[0]-lo[0]:.0f} x {hi[1]-lo[1]:.0f} x {hi[2]:.0f} mm, belly {ZF0-FLOOR:.0f}, about {m_full:.0f} g with tools (no battery). Basket {bk['ml']} ml = {bk['bricks']} loose 2x4 bricks. 12 bus servos + 1 micro servo. Four sprung nests, 4 front tools carried.",
              f"Simulated with random +-2 deg at all three joints: pushing on works in {a2[0]+b2[0]} of {a2[3]+b2[3]} cases, hanging up in {a2[1]+b2[1]} of {a2[3]+b2[3]}. Body leans {math.hypot(*SHIFT):.0f} mm, {mg:.0f} mm balance margin. Nothing printed yet."],
             [(r1, "Gripper on, brush parked on the left, basket full\nOnly the basket stands on the lid. Hook parked on the right (hidden)."),
              (r2, "Pick to basket with one leg\nThe body leans sideways over the other three feet (blue triangle); the shin goes over the top."),
              (r3, "Tool swap, no hand needed\nThe green forks hang on springs. A nose on the fork holds the red hook open while the leg is in the dock."),
              (r4c, "The coupling cut in half: open, seated, locked\nRound nose finds the mouth, square foot turns it straight, magnets close it, the red hook takes the pull."),
              (r5p, "Pulled apart: basket, chassis, belt frame, two nests with gripper and brush, front left leg\nHip servo flat, knee servo on its side on it, foot servo in the thigh. Brush, springs: placeholders."),
              (r6, "How much joint error the swap takes\nServo play itself has not been measured.")],
             [("tub, lid", COLOURS["tub"]), ("basket", COLOURS["basket"]), ("nests, belt frame", COLOURS["nestA"]), ("hip bracket", COLOURS["coxa"]), ("thigh", COLOURS["link"]), ("shin + socket", COLOURS["shin"]),
              ("latch hook", COLOURS["lever"]), ("tools", COLOURS["t_walk"]), ("tool rails", COLOURS["rail_nose"]), ("rubber", COLOURS["boot"]), ("bus servos", COLOURS["hip"]), ("micro servo", COLOURS["g_servo"])], cols=2)
    print("sheet written")
