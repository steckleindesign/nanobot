"""Variant "sprawl_top_hips" (round 2, 2026-12-22): chassis + leg CONCEPT. FOR REVIEW ONLY, nothing is fitted or ordered.

The one idea: HIPS ON TOP. The chassis is a single flat deck. The four hip servos sit ON the deck, lying flat along
the body with the shaft at the outer end pointing DOWN through a hole in the deck. The 100 x 60 mm main board and
the second board 22 mm above it sit low on the deck BETWEEN the two rows of hip servos, lower than the servo tops.

Servo orientations in one leg:
  hip    lies flat on the deck (45 x 25 footprint, 32 high), shaft vertical, output disc DOWN through the deck,
         free-turning idler disc on top.
  knee   LIES ON ITS SIDE (25 high, 45 along the leg), pointing outward: inner 21 mm in a sleeve that is part of
         the hip bracket, shaft horizontal at the OUTER end, so the thigh link swings on its two discs.
  foot   stands on end in the baseline foot piece (sleeve that continues into the shin), shaft horizontal on top.

Printed parts (5 different, 15 pieces):
  deck    the chassis: a 3 mm plate with a walled bay for the boards, a strip under each row of hip servos ending
          in a round lobe (17 mm radius) under each hip shaft, a column between the two servos of a row (end stop,
          lead pocket, captive nut for the clamp), four board posts with captive nuts, and the nose with the
          standard tool rail. The hip bracket turns round the lobe, so the lobe is as small as the servo allows.
  clamp   x2. A bar across the tops of the two hip servos of one row, one M3 into the column's captive nut. Holds
          the servos down without relying on the (assumed) screw holes; two assumed screws per servo come up
          through the deck as well.
  coxa    x4. Hip-to-knee bracket. A C that reaches under the deck to the output disc and up and over the servo to
          the idler disc on top (the joint IS held on both discs), with the knee servo's sleeve on its outer side.
          The sleeve floor is the lower arm carried outward, so nothing of the bracket is lower than that arm.
  link    x4. Knee-to-foot bracket: the baseline part's geometry (two side plates and a hood), unchanged.
  shin    x4. Foot piece: the baseline part, unchanged, so the baseline rail, rubber tip and leg gripper fit.

Angles: hip theta 0 = straight along the body away from the middle (front legs: straight ahead), 90 = straight
out sideways, drawn at 45. Knee alpha = thigh link above level. Ankle beta = shin leaning outward from vertical.
Frames: leg frame x outward, z up, hip axis = z axis, z = 0 = top of the deck = underside of the hip servo.
Chassis solids: X forward, Y left, same z. Link frame: knee axis at the origin, u along the link. Foot frame: ankle
axis at the origin, shin down. Pictures: Z up from the floor.

ASSUMED (from chassis_concept.py, not measured): servo case 32 mm between the disc faces, shaft 11 mm from the
nearer end, 20 x 3 mm discs, every screw hole in a servo case. Robot mass 1.1 kg for the torque figures (the brief's
number). Boards are drawn bare: no component heights, no leads, no battery.
Run: SHELL_TMP=<dir> uv run -q --with cadquery --with mitsuba --with numpy --with scipy --with pillow python sprawl_top_hips.py [spp] [check]
  -> sprawl_top_hips.png, step/*.step"""
import sys, os, math
import numpy as np
import cadquery as cq
from scipy.spatial import ConvexHull
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "chassis_concept"))
sys.path.insert(0, os.path.join(HERE, "..", "..", "gripper_concept"))
import chassis_concept as cc         # baseline constants, helpers and parts; importing builds nothing
from chassis_concept import box, rbox, zc, yc, xc, L, W, HC, OFF, HG, HR, c, ARM0, FEM, TIB, ZT0, ZT1, ZB0, ZB1, XW0, HY, PY0, PY1, HV0, HV1, RAIL_D, RAIL_F
lc = cc.lc
TMP = lc.TMP

# ---- chassis layout ----
TD = 3.0                             # deck plate
WALL = 2.5                           # bay walls
XB, YB = 50.5, 30.5                  # half length and half width of the board bay (board 100 x 60)
XE, YW = XB + WALL, YB + WALL        # outer faces of the bay walls
XH = 40.0                            # hip axes at +-XH: two servos end to end leave an 11.6 mm gap in the middle
YH = YW + c + W / 2                  # hip axes from the centre line: 45.65
YO = YH + W / 2 + 0.5                # outer edge of the strip under a row of hip servos
RL = 17.0                            # deck lobe under a hip shaft (the servo's end corners are 16.5 from the shaft)
RHOLE = HR + 0.6                     # hole for the output disc
RIB = 10.0                           # height of the bay walls
XG = XH - (L - OFF) - c              # half width of the column between two hip servos
YC = YH + 7.0                        # clamp screw, in the column
NX = XE + 7.0                        # front face of the nose
BZ = 6.0                             # underside of the main board above the deck (lead space under it)
PILLAR = 22.0                        # gap between the boards
B2Z = BZ + 1.6 + PILLAR              # underside of the second board
POSTS = [(sx * 46.0, sy * 26.0) for sx in (1, -1) for sy in (1, -1)]      # board holes, 92 x 52 mm
CLZ0, CLZ1 = HC, HC + 3.0            # clamp bar (the bracket's top arm passes 1.5 above it)
XCL = 28.0                           # half length of a clamp bar: it stops short of the idler discs
# ---- leg layout ----
WH = 12.0                            # half width of the hip bracket's back wall and arms
XW1 = XW0 + 4.35                     # outer face of the back wall (wall as thick as the baseline's)
COXA = XW1 + c + (L - OFF)           # hip axis -> knee axis: the knee servo lies with its inner end on the wall: 56.85
KZ = ZB1 + c + W / 2                 # knee axis: the lying knee servo rests on the lower arm carried outward: 8.15
SY = HY + c + 3.0                    # half width of the knee sleeve
XS1 = COXA - 13.0                    # outer end of the knee sleeve: the link's discs and plates (11 mm) turn beyond it
SZ1 = KZ + W / 2 + c + 3.0           # top of the knee sleeve
A0, B0, SPLAY = 40.0, 0.0, 45.0      # drawn pose: thigh 40 deg above level, shin vertical, hip turned out 45
FLOOR = KZ + FEM * math.sin(math.radians(A0)) - TIB   # floor in the drawn pose, leg-frame z
TIP = TIB - 8.5                      # ankle axis to the centre of the rubber tip's ball
MASS = 1100.0                        # g, for the torque figures (brief)
RATED = 17.0                         # kg.cm at 6 V
CLEAR_BODY, CLEAR_SHIN = 5.0, 1.5    # crouch: this much floor clearance under deck, brackets, links / under the foot piece

# ---------------------------------------------------------------- servos and discs
def servo_knee():                    # lying on its side: long axis along the leg, shaft along y at the outer end
    return (box(COXA - (L - OFF), COXA + OFF, -HY, HY, KZ - W / 2, KZ + W / 2)
            .union(yc(COXA, KZ, 6.0, HY, HY + HG)).union(yc(COXA, KZ, 6.0, -HY - HG, -HY)))

def discs(x, z):
    return yc(x, z, HR, HY + HG, HY + ARM0).union(yc(x, z, HR, -HY - ARM0, -HY - HG))

# ---------------------------------------------------------------- printed leg parts
def coxa():
    top = zc(0, 0, 12.0, ZT0, ZT1).union(box(0, XW1, -WH, WH, ZT0, ZT1))          # over the servo, on the idler disc
    bot = zc(0, 0, 12.0, ZB0, ZB1).union(box(0, XW1, -WH, WH, ZB0, ZB1))          # under the deck, on the output disc
    wall = box(XW0, XW1, -WH, WH, ZB0, ZT1)                                       # passes outside the deck lobe
    sleeve = rbox(XW1 - 1.0, XS1, -SY, SY, ZB0, SZ1, 2.0, "|X")                   # grips the knee servo's inner 21 mm
    rib = (cq.Workplane("XZ").polyline([(XW1 - 0.5, SZ1 - 0.5), (XW1 - 0.5, ZT1), (XW1 + 11.0, SZ1 - 0.5)]).close().extrude(-4.0)
           .translate((0, -2.0, 0)))                                              # stiffens the wall above the sleeve
    p = top.union(bot).union(wall).union(sleeve).union(rib)
    p = p.cut(box(XW1, XS1 + 1, -HY - c, HY + c, KZ - W / 2 - c, KZ + W / 2 + c))
    for z0, z1 in ((ZT0 - 1, ZT1 + 1), (ZB0 - 1, ZB1 + 1)):                      # shaft access and four disc screws, top and bottom
        p = p.cut(zc(0, 0, 4.0, z0, z1))
        for k in range(4):
            a = math.radians(45 + 90 * k)
            p = p.cut(zc(7 * math.cos(a), 7 * math.sin(a), 1.15, z0, z1))
    for y in (-8.0, 8.0):                                                        # ASSUMED: screws into the knee servo's inner end
        for z in (KZ - 6.0, KZ + 6.0):
            p = p.cut(xc(y, z, 1.15, XW0 - 1, XW1 + 1))
    for x in (XW1 + 7.0, XW1 + 16.0):                                            # ASSUMED: screws through the sleeve roof into the case
        p = p.cut(zc(x, 0, 1.15, SZ1 - 4, SZ1 + 1))
    return p

def link():                          # baseline geometry, in the link frame (knee axis at the origin)
    k = cc.side_plate(PY0, PY1).union(cc.side_plate(-PY1, -PY0))
    k = k.union(rbox(13, FEM - 13, -PY1, PY1, HV0, HV1, 1.2, "|X"))
    for u in (0.0, FEM):
        for y0, y1 in ((PY0 - 1, PY1 + 1), (-PY1 - 1, -PY0 + 1)):
            k = k.cut(yc(u, 0, 4.0, y0, y1))
            for j in range(4):
                a = math.radians(45 + 90 * j)
                k = k.cut(yc(u + 7 * math.cos(a), 7 * math.sin(a), 1.15, y0, y1))
    return k

def to_foot(wp):                     # a baseline leg-frame solid -> foot frame (ankle axis at the origin)
    return wp.translate((-cc.XA, 0, -cc.ZA))

# ---------------------------------------------------------------- chassis
def deck():
    d = rbox(-XE, XE, -YW, YW, -TD, 0.0, 4.0)                                    # bay floor
    d = d.union(rbox(-XE, XE, -YW, YW, 0.0, RIB, 4.0).cut(box(-XB, XB, -YB, YB, -1, RIB + 1)))      # bay walls
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * (YW - 1.0), sy * YO))
        d = d.union(box(-XH, XH, y0, y1, -TD, 0.0))                              # strip under a row of hip servos
        y0, y1 = sorted((sy * (YH + 2.0), sy * (YH + W / 2)))
        d = d.union(box(-XG, XG, y0, y1, 0.0, HC))                               # column between the two servos
        for sx in (1.0, -1.0):
            d = d.union(zc(sx * XH, sy * YH, RL, -TD, 0.0))                      # lobe under the hip shaft
    d = d.union(rbox(XE - 1, NX, -15, 15, -TD, HC + 3.0, 2.0))                   # nose
    d = d.union(box(NX, NX + RAIL_D, -RAIL_F / 2, RAIL_F / 2, -TD, 0.5))         # stop under the nose rail
    for x, y in POSTS:
        d = d.union(box(x - 4.5, x + 4.5, y - 4.5, y + 4.5, 0.0, BZ))            # board posts
    for x, y in POSTS:                                                           # pillar stud from above, nut slides in from the bay side
        sy = 1.0 if y > 0 else -1.0
        y0, y1 = sorted((y + sy * 2.9, y - sy * 5.0))
        d = d.cut(zc(x, y, 1.7, 0.8, BZ + 1)).cut(box(x - 2.9, x + 2.9, y0, y1, 1.5, 4.2))
    for sy in (1.0, -1.0):
        for sx in (1.0, -1.0):
            d = d.cut(zc(sx * XH, sy * YH, RHOLE, -TD - 1, 1))                   # the output disc turns in this hole
            for dx in (22.0, 31.0):                                              # ASSUMED: screws up into the hip servo's case, clear of the bracket's sweep
                d = d.cut(zc(sx * (XH - dx), sy * YH, 1.15, -TD - 1, 1))
        y0, y1 = sorted((sy * (YB - 1), sy * (YW + 1)))
        d = d.cut(box(-4.5, 4.5, y0, y1, 1.0, RIB + 1))                          # leads: pocket between the servos -> under the board
        y0, y1 = sorted((sy * (YC - 2.9), sy * (YH + W / 2 + 1)))
        d = d.cut(zc(0, sy * YC, 1.7, 15.0, HC + 1)).cut(box(-2.9, 2.9, y0, y1, 23.0, 25.7))    # clamp screw and its nut slot
    zl = HC / 2 + 1                                                              # nose rail lock: M3 from the front, nut slot from above
    d = d.cut(xc(0, zl, 1.7, XE + 0.5, NX + 1)).cut(box(NX - 4.7, NX - 2.0, -2.9, 2.9, zl - 2.9, HC + 4))
    return d

def clamp(sy=1.0):
    p = rbox(-XCL, XCL, YH - W / 2, YH + W / 2, CLZ0, CLZ1, 2.0)
    p = p.union(box(-14, 14, YH + W / 2 - 1.0, YH + W / 2 + 2.3, CLZ0, CLZ1))    # outer lip: stops the servos sliding outward
    p = p.union(box(-14, 14, YH + W / 2 + 0.3, YH + W / 2 + 2.3, CLZ0 - 10.0, CLZ0))
    p = p.cut(zc(0, YC, 1.7, CLZ0 - 1, CLZ1 + 1))
    return p if sy > 0 else p.mirror("XZ")

def board(z):
    return cc.board().translate((0, 0, z - cc.BZ))

def pillars():
    p = None
    for x, y in POSTS:
        k = cq.Workplane("XY").polygon(6, 6.0).extrude(PILLAR).translate((x, y, BZ + 1.6))
        p = k if p is None else p.union(k)
    return p

def nose_gripper():                  # the baseline's EXAMPLE nose tool (placeholder shape), on this nose; used in the swing check only
    zf = FLOOR + 6.0
    g = rbox(NX + 0.2, NX + 9.0, -12, 12, 0.5, HC + 3.0, 1.5).cut(cc.slot_x(NX, 0, -1, HC + 4))
    g = g.union(box(NX + 5.0, NX + 15.0, -10, 10, zf + 10, 2.0)).union(rbox(NX + 5.0, NX + 34.0, -24, 24, zf, zf + 14.0, 3.0))
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * 15.0, sy * 21.0))
        g = g.union(rbox(NX + 30.0, NX + 82.0, y0, y1, zf, zf + 14.0, 2.5))
    return g.union(box(NX + 16.0, NX + 36.0, -17, 17, zf + 14.0, zf + 40.0))

# ---------------------------------------------------------------- assembly
LEG_FIXED = ("hip",)
G_COXA, G_LINK, G_FOOT = ("horn_hip", "coxa", "knee", "horn_knee"), ("link",), ("foot", "horn_foot", "shin", "rail_shin", "boot")
LEG_MOVING = G_COXA + G_LINK + G_FOOT
GROUP = dict(hip="fix", **{n: "coxa" for n in G_COXA}, **{n: "link" for n in G_LINK}, **{n: "foot" for n in G_FOOT})
BODY = ("deck", "rail_nose", "clamp_l", "clamp_r", "board", "board2", "pillars")
PRINTED = (("deck", 1), ("clamp_l", 2), ("coxa", 4), ("link", 4), ("shin", 4))
STEEL = "#8d9095"
COLOURS = dict(cc.COLOURS, deck=cc.COLOURS["tub"], clamp_l=cc.COLOURS["deck"], clamp_r=cc.COLOURS["deck"], board2="#3f7d58", pillars=STEEL)
lc.ROUGH.update(pillars=0.15, board2=0.3)
O, YAX, ZAX = (0, 0, 0), (0, 1, 0), (0, 0, 1)

def Rz(deg):
    a = math.radians(deg)
    return np.array([[math.cos(a), -math.sin(a), 0, 0], [math.sin(a), math.cos(a), 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.0]])

def Ry(deg):                         # (x, z) -> (x cos - z sin, x sin + z cos): +x goes UP by deg
    a = math.radians(deg)
    return np.array([[math.cos(a), 0, -math.sin(a), 0], [0, 1, 0, 0], [math.sin(a), 0, math.cos(a), 0], [0, 0, 0, 1.0]])

def Tr(x, y, z):
    M = np.eye(4)
    M[:3, 3] = (x, y, z)
    return M

def ankle(alpha):
    return COXA + FEM * math.cos(math.radians(alpha)), KZ + FEM * math.sin(math.radians(alpha))

def pose(alpha, beta):
    """Leg-frame matrices for the link (from the link frame) and the foot group (from the foot frame)."""
    ax, az = ankle(alpha)
    return Tr(COXA, 0, KZ) @ Ry(alpha), Tr(ax, 0, az) @ Ry(beta)

def leg_frames(theta=SPLAY, dz=0.0, dx=0.0):
    out = []
    for sx, fr in ((1.0, "front"), (-1.0, "rear")):
        for sy, side in ((1.0, "left"), (-1.0, "right")):
            M = Tr(dx + sx * XH, sy * YH, dz) @ np.diag([sx, sy, 1.0, 1.0])
            out.append((f"{fr} {side}", M, M @ Rz(theta)))
    return out

def leg_items(theta=SPLAY, alpha=A0, beta=B0, dz=0.0, dx=0.0, only=None, skip=None):
    K, F = pose(alpha, beta)
    items = []
    for name, M, MR in leg_frames(theta, dz, dx):
        if (only and name != only) or (skip and name == skip):
            continue
        items += [(n, M) for n in LEG_FIXED] + [(n, MR) for n in G_COXA] + [(n, MR @ K) for n in G_LINK] + [(n, MR @ F) for n in G_FOOT]
    return items

def robot_items(alpha=A0, beta=B0, dz=0.0, dx=0.0):
    return [(n, Tr(dx, 0, dz)) for n in BODY] + leg_items(alpha=alpha, beta=beta, dz=dz, dx=dx)

def build():
    s = dict(hip=cc.servo_hip(), horn_hip=cc.horns()[0], coxa=coxa(), knee=servo_knee(), horn_knee=discs(COXA, KZ), link=link(),
             foot=cc.servo_side(0, 0), horn_foot=discs(0, 0), shin=to_foot(cc.shin()), rail_shin=to_foot(cc.rail_shin()), boot=to_foot(cc.boot()),
             deck=deck(), rail_nose=cc.rail_nose().translate((NX - cc.NX, 0, 0)), clamp_l=clamp(1.0), clamp_r=clamp(-1.0), board=board(BZ),
             board2=board(B2Z), pillars=pillars(), nose_gripper=nose_gripper())
    files, info, pts = {}, {}, {}
    for name, sol in s.items():
        vs, ts = sol.val().tessellate(0.03, 0.15)
        V, F = np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts)
        files[name] = os.path.join(TMP, f"sth_{name}.ply")
        lc.write_flat(files[name], V, F)
        info[name] = (sol.val().Volume(), V.min(0), V.max(0))
        pts[name] = V[ConvexHull(V).vertices]                              # enough for any extreme of the part after a rigid move
    return s, files, info, pts

def mv(M, P):
    return P @ M[:3, :3].T + M[:3, 3]

def extent(pts, items):
    P = np.vstack([mv(M, pts[n]) for n, M in items])
    return P.min(0), P.max(0)

# ---------------------------------------------------------------- checks
def vol(a, b):
    try:
        return a.intersect(b).val().Volume()
    except Exception:
        return 0.0

def bb(sol):
    b = sol.val().BoundingBox()
    return np.array([b.xmin, b.ymin, b.zmin]), np.array([b.xmax, b.ymax, b.zmax])

def posed(s, alpha, beta, extra=()):
    """Leg-frame solids of one leg with the knee and ankle at (alpha, beta). `extra`: more foot-frame solids to carry along."""
    ax, az = ankle(alpha)
    out = {n: s[n] for n in LEG_FIXED + G_COXA}
    out["link"] = s["link"].rotate(O, YAX, -alpha).translate((COXA, 0, KZ))
    for n in G_FOOT + tuple(extra):
        out[n] = s[n].rotate(O, YAX, -beta).translate((ax, 0, az))
    return out

def place(sol, theta, sx=1.0, sy=1.0):
    """A leg-frame solid placed on the chassis as the leg (sx, sy) at hip angle theta."""
    p = sol.rotate(O, ZAX, theta).translate((XH, YH, 0))
    if sy < 0:
        p = p.mirror("XZ")
    if sx < 0:
        p = p.mirror("YZ")
    return p

def leg_clashes(sl, cross_only=False):
    """Pairs of parts of one leg that overlap. cross_only: skip pairs that are rigidly fixed to each other."""
    names = [n for n in sl]
    boxes = {n: bb(sl[n]) for n in names}
    bad = []
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if {a, b} in ({"shin", "rail_shin"}, {"shin", "boot"}):
                continue
            if cross_only and GROUP.get(a, "foot") == GROUP.get(b, "foot"):
                continue
            (alo, ahi), (blo, bhi) = boxes[a], boxes[b]
            if np.all(alo < bhi) and np.all(blo < ahi):
                v = vol(sl[a], sl[b])
                if v > 0.5:
                    bad.append(f"{a}/{b} {v:.0f} mm3")
    return bad

def statics(s, names):
    st = {n: (s[n],) + bb(s[n]) for n in names}
    own = place(s["hip"], 0.0)
    st["own hip servo"] = (own,) + bb(own)
    return st

def chassis_hits(sl, theta, static):
    """Front left leg (solids sl) at hip angle theta: which moving parts touch the chassis."""
    hits = []
    for a in sl:
        if a in LEG_FIXED:
            continue
        m = place(sl[a], theta)
        lo, hi = bb(m)
        for b, (sol, blo, bhi) in static.items():
            if np.all(lo < bhi) and np.all(blo < hi) and vol(m, sol) > 0.5:
                hits.append(f"{a}/{b}")
    return hits

def scan(test, start, step, limit):
    """Walk from `start` in 5 degree steps of sign `step` until test() reports a hit, then refine to 1 degree.
    Returns (last clear angle, what stopped it or [] if the limit was reached)."""
    a, stop = start, []
    while abs(a - start) < limit:
        stop = test(a + 5 * step)
        if stop:
            break
        a += 5 * step
    if stop:
        for _ in range(4):
            h = test(a + step)
            if h:
                stop = h
                break
            a += step
    return a, stop

def crosses(pts, plane):
    """First hip angle, going from the drawn one, at which the front left leg (drawn knee and ankle) reaches the robot's centre
    plane: plane 1 (Y = 0) going forward/inward = it would meet the other front leg; plane 0 (X = 0) going backward = the rear leg."""
    K, F = pose(A0, B0)
    P = np.vstack([pts[n] for n in G_COXA] + [mv(K, pts["link"])] + [mv(F, pts[n]) for n in G_FOOT])
    th, step = SPLAY, (-1 if plane == 1 else 1)
    while abs(th - SPLAY) < 180:
        if mv(Tr(XH, YH, 0) @ Rz(th), P)[:, plane].min() < 0:
            return th
        th += step
    return None

def search(pts, info, mode, extra_foot=None):
    """Every knee / ankle angle on a 1 degree grid at which the robot stands on its four rubber tips with CLEAR_BODY under the deck,
    hip brackets and links and CLEAR_SHIN under the rest of the foot piece. mode 'crouch': sorted by overall height, lowest first.
    mode 'tall': sorted by belly height, highest first, knee torque (trot, two feet down) at or under half the rating, foot not
    tucked in under the knee. Geometry only (hull points); the caller clash-checks the candidates."""
    still = BODY + LEG_FIXED + G_COXA
    z0 = min(info[n][1][2] for n in still)
    z1 = max(info[n][2][2] for n in still)
    link = pts["link"]
    foot = np.vstack([pts[n] for n in G_FOOT if n != "boot"] + ([extra_foot] if extra_foot is not None else []))
    out = []
    for al in range(-90, 81):
        K, _ = pose(al, 0)
        zl = mv(K, link)[:, 2]
        for be in range(-40, 101):
            _, F = pose(al, be)
            zf, zb = mv(F, foot)[:, 2], mv(F, pts["boot"])[:, 2]
            floor = zb.min()
            if min(z0, zl.min()) < floor + CLEAR_BODY or zf.min() < floor + CLEAR_SHIN:
                continue
            top = max(z1, zl.max(), zf.max(), zb.max())
            ax, az = ankle(al)
            arm = ax + TIP * math.sin(math.radians(be)) - COXA               # foot contact, out from the knee axis
            torque = MASS / 2000 * abs(arm) / 10
            r = dict(h=top - floor, alpha=al, beta=be, floor=floor, belly=-TD - floor, under=min(z0, zl.min()) - floor, reach=COXA + arm,
                     torque=torque, legtop=max(zl.max(), zf.max(), zb.max(), info["coxa"][2][2]) - floor)
            if mode == "crouch":
                out.append(((round(r["h"], 1), abs(be)), r))
            elif torque <= RATED / 2 and arm >= 0:
                out.append(((-round(r["belly"], 1), abs(be)), r))
    return [r for _, r in sorted(out, key=lambda t: t[0])]

def first_clear(s, cands, static, extra=(), tries=80):
    """The first candidate pose whose solids do not clash (one leg against itself and the chassis, drawn hip angle)."""
    for i, r in enumerate(cands[:tries]):
        sl = posed(s, r["alpha"], r["beta"], extra)
        if not leg_clashes(sl, cross_only=True) and not chassis_hits(sl, SPLAY, static):
            return r, i
    return None, tries

if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 96
    s, files, info, PTS = build()
    a = math.radians(SPLAY)
    ax0, az0 = ankle(A0)
    reach0 = ax0 + TIP * math.sin(math.radians(B0))
    fx, fy = XH + reach0 * math.cos(a), YH + reach0 * math.sin(a)
    DZ = -FLOOR
    lo, hi = extent(PTS, robot_items(dz=DZ))
    clo, chi = extent(PTS, [(n, Tr(0, 0, DZ)) for n in ("deck", "rail_nose", "clamp_l", "clamp_r")])
    blo, bhi = extent(PTS, [(n, Tr(0, 0, DZ)) for n in BODY] + [(n, M) for _, M, _ in leg_frames(dz=DZ) for n in LEG_FIXED])
    llo, lhi = extent(PTS, [it for it in leg_items(dz=DZ, only="front left") if it[0] not in LEG_FIXED])
    K0, F0 = pose(A0, B0)
    one = [(n, np.eye(4)) for n in G_COXA] + [(n, K0) for n in G_LINK] + [(n, F0) for n in G_FOOT]
    olo, ohi = extent(PTS, one)
    grams, pieces, per = 0.0, 0, {}
    for n, k in PRINTED:
        v = info[n][0] + (info["rail_nose"][0] if n == "deck" else info["rail_shin"][0] if n == "shin" else 0.0)
        per[n] = v / 1000 * 1.01
        grams += k * per[n]
        pieces += k
    leg_g = per["coxa"] + per["link"] + per["shin"]
    static = statics(s, BODY)
    sl0 = posed(s, A0, B0)
    crouch_c = search(PTS, info, "crouch")
    crouch, n_c = first_clear(s, crouch_c, static)
    tall_c = search(PTS, info, "tall")
    tall, n_t = first_clear(s, tall_c, static)
    arm0 = reach0 - COXA
    trot0 = MASS / 2000 * arm0 / 10
    # baseline figures for comparison, from its own solids
    bparts = [cc.coxa(), cc.servo_side(cc.COXA, cc.KZ), cc.link(), cc.servo_side(cc.XA, cc.ZA), cc.shin(), cc.boot()] + list(cc.horns()[1:])
    b_legtop = max(p.val().BoundingBox().zmax for p in bparts) - cc.FLOOR

    print(f"hip axes at X +-{XH:.1f}, Y +-{YH:.2f}; hip -> knee {COXA:.1f}, knee -> ankle {FEM:.0f}, ankle -> floor {TIB:.0f}; knee axis {KZ:.2f} above the deck top; "
          f"drawn pose: thigh {A0:.0f} deg above level, shin vertical")
    print(f"overall standing: {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2]:.0f} mm, no tools")
    print(f"chassis: {chi[0] - clo[0]:.0f} x {chi[1] - clo[1]:.0f} x {chi[2] - clo[2]:.0f} mm (deck with lobes, nose and rail, clamps; the bay itself is {2 * XE:.0f} x {2 * YW:.0f}, "
          f"{2 * (YH + W / 2):.0f} wide over the hip servos; baseline {2 * cc.XE:.0f} x {2 * (cc.YH + OFF):.0f})")
    print(f"stance: {2 * fx:.0f} x {2 * fy:.0f} mm (feet {reach0:.0f} mm from the hip axis)")
    print(f"belly: {-TD - FLOOR:.1f} mm (deck underside); the hip brackets' lower arms and knee-sleeve floors are at {ZB0 - FLOOR:.1f} "
          f"(baseline: belly {-3 - cc.FLOOR:.1f}, bracket shelves {cc.ZB0 - cc.FLOOR:.1f})")
    print(f"body top: {bhi[2]:.1f} mm (nose and clamp tops; hip servo tops {HC + DZ:.1f}, second board top {B2Z + 1.6 + DZ:.1f}, main board top {BZ + 1.6 + DZ:.1f}; "
          f"baseline main board top {cc.BZ + 1.6 - cc.FLOOR:.1f}, with a second board {cc.BZ + 1.6 + PILLAR + 1.6 - cc.FLOOR:.1f})")
    print(f"leg top: {lhi[2]:.1f} mm (top of the foot servo; the hip brackets' top arms are at {ZT1 + DZ:.1f}; baseline {b_legtop:.1f})")
    if crouch:
        cx, cy = XH + crouch["reach"] * math.cos(a), YH + crouch["reach"] * math.sin(a)
        print(f"lowest crouch: {crouch['h']:.1f} mm overall, thigh {crouch['alpha']:+d} deg, shin {crouch['beta']:+d} deg out; {crouch['under']:.1f} mm under the brackets, "
              f"{crouch['belly']:.1f} under the deck; legs top out at {crouch['legtop']:.1f}; feet {2 * cx:.0f} x {2 * cy:.0f} apart; knee torque in a trot {crouch['torque']:.1f} kg.cm. "
              f"Found by a 1 degree grid over knee and ankle (hull points), then solid clash check; candidate {n_c + 1} was the first clear one")
    else:
        print(f"lowest crouch: NOT FOUND, the first {n_c} candidates all clash")
    if tall:
        print(f"tallest stand: belly {tall['belly']:.1f} mm, thigh {tall['alpha']:+d} deg, shin {tall['beta']:+d} deg, overall {tall['h']:.1f}; knee torque there {tall['torque']:.1f} kg.cm. "
              f"The torque limit ({RATED / 2:.1f}) never binds: at full stretch the foot is only {FEM + TIP:.0f} mm from the knee = {MASS / 2000 * (FEM + TIP) / 10:.1f} kg.cm. "
              f"The limit is the leg hanging straight down (search stops at thigh -90, foot not under the knee); candidate {n_t + 1} was the first clear one")
    else:
        print(f"tallest stand: NOT FOUND, the first {n_t} candidates all clash")
    print(f"printed: {grams:.0f} g solid nylon, {pieces} pieces ({len(PRINTED)} different), whole robot; per leg {leg_g:.1f} g, 3 pieces "
          f"(deck {per['deck']:.1f}, clamp {per['clamp_l']:.1f} x2, hip bracket {per['coxa']:.1f}, link {per['link']:.1f}, foot piece {per['shin']:.1f}); 12 servos {12 * cc.SERVO_G:.0f} g")
    print(f"knee torque: {trot0:.1f} kg.cm in a trot (two feet down, {MASS / 1000:.1f} kg, foot {arm0:.0f} mm out from the knee axis), against {RATED:.0f}; {trot0 / 2:.1f} on four feet")
    print(f"leg height: {ohi[2] - olo[2]:.1f} mm floor to top for one leg's moving parts in the drawn pose (baseline {b_legtop:.1f}). Pieces of it: hip bracket {ZT1 - ZB0:.0f} tall "
          f"(baseline {cc.ZT1 - cc.ZB0:.0f}), knee servo in its sleeve {SZ1 - ZB0:.1f} tall (baseline standing knee servo on its shelf {cc.KZ + OFF - cc.ZB0:.1f}), "
          f"foot servo + foot piece {TIB + OFF:.0f} (same as the baseline)")
    bad = leg_clashes(sl0)
    body = {n: s[n] for n in BODY}
    for i, (sx, sy) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1))):
        body[f"hip{i}"] = place(s["hip"], 0.0, sx, sy)
    names = list(body)
    for i, p in enumerate(names):
        for q in names[i + 1:]:
            v = vol(body[p], body[q])
            if v > 0.5 and {p, q} != {"deck", "rail_nose"}:
                bad.append(f"{p}/{q} {v:.0f} mm3")
    bad += chassis_hits(sl0, SPLAY, static)
    print("clashes in the drawn pose (one leg, chassis, boards, four hip servos, leg against chassis):", bad if bad else "none")
    if "check" in sys.argv:
        t0, w0 = scan(lambda th: chassis_hits(sl0, th, static), SPLAY, -1, 170)
        t1, w1 = scan(lambda th: chassis_hits(sl0, th, static), SPLAY, 1, 170)
        print(f"hip swing: {SPLAY - t0:.0f} deg forward and {t1 - SPLAY:.0f} deg backward of the drawn pose for the front left leg, no tools "
              f"(hip angle {t0:+.0f} to {t1:+.0f}; 0 = straight ahead, 90 = straight out)")
        print(f"   stops forward on {', '.join(w0) or 'nothing'}; backward on {', '.join(w1) or 'nothing'}")
        stg = dict(static, nose_gripper=(s["nose_gripper"],) + bb(s["nose_gripper"]))
        g0, v0 = scan(lambda th: chassis_hits(sl0, th, stg), SPLAY, -1, 170)
        print(f"   with the baseline's example nose gripper fitted: {SPLAY - g0:.0f} deg forward (to {g0:+.0f}); stops on {', '.join(v0) or 'nothing'}")
        print(f"   reaches the centre plane Y = 0 (the other front leg, if both swing in alike) at {crosses(PTS, 1)} deg; reaches X = 0 (the rear leg) at {crosses(PTS, 0)} deg")
        full = lambda al, be: leg_clashes(posed(s, al, be), cross_only=True) + chassis_hits(posed(s, al, be), SPLAY, static)
        k0, kw0 = scan(lambda al: full(al, B0), A0, -1, 150)
        k1, kw1 = scan(lambda al: full(al, B0), A0, 1, 150)
        print(f"knee range: thigh {k0:+.0f} to {k1:+.0f} deg from level ({A0 - k0:.0f} down, {k1 - A0:.0f} up from the drawn pose), shin kept vertical, hip at the drawn angle")
        print(f"   stops down on {', '.join(kw0) or 'nothing (scan limit)'}; up on {', '.join(kw1) or 'nothing (scan limit)'}")
        e0, ew0 = scan(lambda be: full(A0, be), B0, -1, 150)
        e1, ew1 = scan(lambda be: full(A0, be), B0, 1, 150)
        print(f"ankle range: shin {e0:+.0f} to {e1:+.0f} deg out from vertical ({B0 - e0:.0f} inward, {e1 - B0:.0f} outward), thigh at the drawn angle; "
              f"the servo's own travel is 240 deg")
        print(f"   stops inward on {', '.join(ew0) or 'nothing (scan limit)'}; outward on {', '.join(ew1) or 'nothing (scan limit)'}")
        # the baseline leg gripper on the (unchanged) shin and rail
        import leg_gripper_concept as lg
        gfix = dict(g_servo=to_foot(lg.servo()), g_base=to_foot(lg.base()), g_palm=to_foot(lg.palm()))
        gbad = []
        for ang in range(-20, int(lg.STOW) + 1, 5):
            sg = dict(s, **gfix, g_finger=to_foot(lg.finger(ang)))
            slg = posed(sg, A0, B0, extra=("g_servo", "g_base", "g_finger"))
            slg.pop("boot")
            for n in ("g_servo", "g_base", "g_finger"):
                for m in LEG_FIXED + G_COXA + G_LINK:
                    if vol(slg[n], slg[m]) > 0.3:
                        gbad.append(f"{n}@{ang}/{m}")
            gbad += [h for h in chassis_hits({n: slg[n] for n in ("g_servo", "g_base", "g_finger")}, SPLAY, static)]
        gpts = []
        for sol in (gfix["g_servo"], gfix["g_base"], to_foot(lg.finger(lg.STOW))):
            vs, _ = sol.val().tessellate(0.05, 0.2)
            gpts.append(np.array([[v.x, v.y, v.z] for v in vs]))
        sg = dict(s, **gfix, g_finger=to_foot(lg.finger(lg.STOW)))
        gcr, _ = first_clear(sg, search(PTS, info, "crouch", extra_foot=np.vstack(gpts)), static, extra=("g_servo", "g_base", "g_finger"))
        print(f"gripper: {'yes' if not gbad else 'NO: ' + ', '.join(gbad[:6])}. The shin, rail and tip are the baseline's, so the baseline leg gripper fits unchanged; "
              f"finger swept -20 to {lg.STOW:.0f} deg in the drawn pose against this leg's link, knee servo, hip bracket and the chassis. "
              + (f"With a gripper folded on a leg the lowest crouch is {gcr['h']:.1f} mm (shin {gcr['beta']:+d} deg) instead of {crouch['h']:.1f}" if gcr and crouch else "crouch with a gripper not found"))
        for label, r in (("lowest crouch", crouch), ("tallest stand", tall)):
            if r:
                sl = posed(s, r["alpha"], r["beta"])
                cb = leg_clashes(sl, cross_only=True) + chassis_hits(sl, SPLAY, static)
                print(f"clashes in the {label} pose: {cb if cb else 'none'}")
        try:                                                                   # the baseline legs through round 1's search, same rule
            sys.path.insert(0, os.path.join(HERE, "..", "chassis_inline_low"))
            import chassis_inline_low as il
            _, _, binfo, bpts = il.build()
            r1 = il.crouch(bpts, binfo, CLEAR_BODY, CLEAR_SHIN, body_top=cc.BZ + 1.6)
            r2 = il.crouch(bpts, binfo, CLEAR_BODY, CLEAR_SHIN, body_top=cc.BZ + 1.6 + PILLAR + 1.6)
            print(f"baseline for comparison (round 1's chassis_inline_low search on the baseline legs, same {CLEAR_BODY:.0f} mm rule, geometry only): lowest crouch {r1['h']:.1f} mm with the "
                  f"main board only (legs top out at {r1['legtop']:.1f}), {r2['h']:.1f} mm with the second board on the baseline's posts")
        except Exception as e:
            print("baseline crouch comparison not computed:", repr(e))
        raise SystemExit
    os.makedirs(os.path.join(HERE, "step"), exist_ok=True)
    for n, _ in PRINTED:
        sol = s[n].union(s["rail_shin"]) if n == "shin" else s[n].union(s["rail_nose"]) if n == "deck" else s[n]
        cq.exporters.export(sol, os.path.join(HERE, "step", f"sprawl_top_hips_{n.replace('_l', '')}.step"))

    def at(target, d, dist):
        d = np.asarray(d, float)
        return tuple(np.asarray(target, float) + dist * d / np.linalg.norm(d))
    # 1: the whole robot
    t = (5, 0, 44)
    r1 = lc.shot("sth_r1.png", files, robot_items(dz=DZ), cam=at(t, (0.74, 0.50, 0.46), 930), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    # 2: from the side, standing (left) and lowest crouch (right)
    DS, DC = -235.0, 150.0
    zcr = -crouch["floor"]
    two = robot_items(dz=DZ, dx=DS) + robot_items(alpha=crouch["alpha"], beta=crouch["beta"], dz=zcr, dx=DC)
    t = (-10, 0, 30)
    r2 = lc.shot("sth_r2.png", files, two, cam=at(t, (0.0, -1.0, 0.30), 1950), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    # 3: one leg, with a piece of nothing else: hip servo, bracket, lying knee servo, link, standing foot servo
    t = (48, 0, 4)
    r3 = lc.shot("sth_r3.png", files, [(n, None) for n in LEG_FIXED + G_COXA] + [(n, K0) for n in G_LINK] + [(n, F0) for n in G_FOOT],
                 cam=at(t, (0.34, -0.84, 0.40), 600), target=t, fov=24, colours=COLOURS, floor=FLOOR, spp=spp)
    # 4: chassis and the front left leg pulled apart
    Zd = Tr(0, 0, DZ)
    fl = [f for f in leg_frames(theta=90.0, dz=DZ) if f[0] == "front left"][0]      # this leg is drawn straight out sideways
    M, MR = fl[1], fl[2]
    apart = [("deck", Zd), ("rail_nose", Zd), ("board", Zd), ("pillars", Tr(0, 0, DZ + 34)), ("board2", Tr(0, 0, DZ + 34)), ("clamp_l", Tr(0, 0, DZ + 62)),
             ("clamp_r", Tr(0, 0, DZ + 62))]
    apart += leg_items(dz=DZ, only="rear left")[:1] + leg_items(dz=DZ, only="rear right")[:1] + leg_items(dz=DZ, only="front right")[:1]
    apart += [("hip", Tr(0, 0, 40) @ M), ("horn_hip", Tr(0, 0, 40) @ M), ("coxa", MR @ Tr(32, 0, 0)), ("knee", MR @ Tr(66, 0, 0)), ("horn_knee", MR @ Tr(66, 0, 0)),
              ("link", MR @ Tr(92, 0, 50) @ K0)] + [(n, MR @ Tr(122, 0, 0) @ F0) for n in G_FOOT]
    t = (5, 118, 58)
    r4 = lc.shot("sth_r4.png", files, apart, cam=at(t, (0.78, 0.36, 0.50), 1180), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    lc.sheet(os.path.join(HERE, "sprawl_top_hips.png"), "Variant: hips on top. Hip servos sit on the deck, shaft down; the knee servo lies on its side",
             [f"Standing {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2]:.0f} mm, feet {2 * fx:.0f} x {2 * fy:.0f} apart, belly {-TD - FLOOR:.0f} mm, leg top {lhi[2]:.0f} (baseline {b_legtop:.0f}). "
              f"Lowest crouch {crouch['h']:.0f} mm. Printed {grams:.0f} g in {pieces} pieces. Twelve servos.",
              f"Both boards sit between the hip servos, below the servo tops. The hip bracket reaches under the deck and up over the servo, so the hip is held on both discs. "
              f"Servo hole positions are assumed."],
             [(r1, "Whole robot, review colours\nLegs turned out 45 degrees. Light green: the second board, below the hip servo tops."),
              (r2, f"From the side: standing {hi[2]:.0f} mm, lowest crouch {crouch['h']:.0f} mm\nCrouch: {crouch['under']:.0f} mm under the brackets, thigh {crouch['alpha']:+d} deg, shin {crouch['beta']:+d} deg out."),
              (r3, "One leg\nHip servo flat, shaft down. Knee servo lying on its side, shaft at the outer end. Foot servo standing on end."),
              (r4, "Chassis and one leg pulled apart\nClamp bars and second board lifted; one hip servo lifted out; its bracket slides on from the side.")],
             [("deck", COLOURS["deck"]), ("clamp bars", COLOURS["clamp_l"]), ("hip-to-knee bracket", COLOURS["coxa"]), ("knee-to-foot bracket", COLOURS["link"]),
              ("foot piece", COLOURS["shin"]), ("tool rails", COLOURS["rail_nose"]), ("servos", COLOURS["hip"]), ("servo discs", COLOURS["horn_hip"]),
              ("main board", COLOURS["board"]), ("second board", COLOURS["board2"]), ("pillars", STEEL)], cols=2)
    print("sheet written")
