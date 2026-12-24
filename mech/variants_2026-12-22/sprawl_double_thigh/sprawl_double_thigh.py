"""Round 2 variant "double thigh" (2026-12-22): chassis + leg CONCEPT. FOR REVIEW ONLY: nothing is fitted or ordered.

The one idea: THE THIGH IS TWO SERVOS BACK TO BACK. One printed sleeve holds the knee servo and the foot servo lying on
their sides, end to end: knee shaft at the inner end, ankle shaft at the outer end. Nothing but a stick is below the
ankle. Twelve leg servos, three printed parts per leg.

Servo orientations (Hiwonder LX-16A / HX-20L; every servo size and hole is the baseline's ASSUMPTION, see chassis_concept.py):
  hip    lying flat, shaft vertical, turned 45 degrees so it points out of its corner along the leg (as round 1 chassis_x_plates).
  knee   lying on its side in the sleeve, shaft horizontal at the INNER end of the thigh, long end pointing outward.
  foot   lying on its side in the same sleeve, shaft horizontal at the OUTER end of the thigh, long end pointing inward.

Printed parts per leg (baseline colours for the same jobs):
  coxa    hip bracket. A C on the hip servo's two discs, a 49 x 49 mm wall with a lead window, and a fork on the knee
          servo's two discs.
  sleeve  the thigh. A rectangular tube: top and bottom walls over both servos, side walls between the two pairs of
          discs, a 1 mm web between the servo ends. Each servo slides in from its own end. PLACEHOLDER hood on top
          for the servo-to-servo bus lead, PLACEHOLDER windows underneath for the other two sockets.
  shin    a fork on the foot servo's two discs, a bridge OUTSIDE the servo's end, and a 14 mm square stick down to the
          baseline rubber tip, with the standard tool rail. The stick is offset SOFF outward of the ankle axis: that
          is what lets the shin fold flat under the thigh.
Chassis: two flat plates clamp the four hip servos (round 1 chassis_x_plates, code borrowed), with plain spacer tubes on
the board's own four holes, a printed nose block with the nose tool rail, the main board on posts above the sweep of
the hip brackets and the second board on 22 mm metal pillars above it. Why plates and not a tub: see `check`.

ASSUMED beyond the baseline: the servo can be held by screws through the sleeve's side walls into its case; the bus
sockets are on the servo's narrow long faces near the end away from the shaft; plates are 3 mm nylon; battery is a placeholder.

Frames. Leg: x outward along the leg, y across it, z up, hip axis = z axis, z = 0 = underside of the hip servo.
Parts are built with the thigh level and the shin square to it (alpha = 0, beta = 0).
alpha = thigh above level; beta = shin leaning outward from vertical; ankle angle phi = beta - alpha (0 = shin square
to the thigh, +90 = straight on, -90 = folded back under the thigh).
Robot: X forward, Y left, z as in the leg frame; pictures have Z up from the floor.
Run: SHELL_TMP=<dir> uv run --with cadquery --with mitsuba --with numpy --with scipy --with pillow python sprawl_double_thigh.py [spp] [check]
  -> sprawl_double_thigh.png, step/*.step"""
import sys, os, math
import numpy as np
import cadquery as cq
from scipy.spatial import ConvexHull
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "chassis_concept"))
sys.path.insert(0, os.path.join(HERE, "..", "..", "gripper_concept"))
import chassis_concept as cc         # baseline constants, helpers; importing builds nothing
from chassis_concept import box, rbox, zc, yc, xc, lc, L, W, HC, OFF, HG, HR, ARM0, c, ZT0, ZT1, ZB0, ZB1, HY, RAIL_D, RAIL_F
TMP = lc.TMP

# ---- leg ----
TP = 4.0                             # bracket arm thickness (baseline)
WEB = 1.0                            # sleeve web between the two servo ends
COXA = 40.0                          # hip axis -> knee axis: wall at 18..22, then the knee servo's end sweeps 16.5 round its shaft
FEM = 2 * (L - OFF) + 2 * c + WEB    # knee axis -> ankle axis: two servos end to end = 70.0 (68.4 if they touched)
TIB = 70.0                           # ankle axis -> floor, along the stick
SOFF = 25.5                          # stick centre line outward of the ankle axis
KZ = HC / 2                          # knee axis at mid height of the hip servo
A, B = 12.0, -15.0                   # drawn pose: thigh 12 deg above level, shin leaning 15 deg INWARD (foot about under the ankle)
XW0, XW1 = 18.0, 22.0                # hip bracket wall (the hip servo's corner sweeps 16.5, the plate lobe 17)
FY0, FY1 = HY + ARM0, HY + ARM0 + TP # fork arms, on the outer faces of the discs
AR = 11.0                            # half width of a fork arm
SW = 2.5                             # sleeve wall
END = 5.0                            # sleeve top and bottom walls stop this short of each servo end (so they sweep less than the servo's corner)
SU0, SU1 = HR + 1.5, FEM - HR - 1.5  # sleeve side walls: between the two pairs of discs
HOOD, HU0, HU1 = 4.0, 26.0, 44.0     # PLACEHOLDER lead hood on top of the sleeve: height, from, to (along the thigh)
BR0, BR1 = 18.5, 23.5                # shin bridge, from the ankle axis (outside the foot servo's end)
GUS = 17.0                           # gusset below the bridge
COL = 7.0                            # half width of the shin's square stick (baseline, so baseline shin tools fit)
XA0 = COXA + FEM                     # ankle axis, as built
XS = XA0 + SOFF                      # stick centre line, as built
FL0 = KZ - TIB                       # floor, as built
CZ0 = FL0 + 16.0                     # bottom of the stick (baseline)
RZ0, RZ1 = FL0 + 17.5, FL0 + 39.5    # shin rail: the same 22 mm, the same height above the floor as the baseline's
ZL_S = (RZ0 + RZ1) / 2
# ---- chassis (round 1 chassis_x_plates) ----
XH, YH, SPLAY = 41.0, 43.0, 45.0     # hip axes; hip servos turned SPLAY and the legs drawn straight along them
PT = 3.0                             # plate thickness
AM = 2.0                             # plate margin round the servo case
WA = W / 2 + AM
LOBE = 17.0                          # plate radius round a hip axis
DISC = HR + 0.8                      # hole for the servo's disc
DM = 38.0                            # half diagonal of the diamond in the middle
BOARD = cc.BOARD
BOLTS = [(sx * BOARD[2] / 2, sy * BOARD[3] / 2) for sx in (1, -1) for sy in (1, -1)]   # the board's own holes
SR, EAR = 3.0, 4.5                   # spacer radius, plate radius round a bolt
NX = 52.0                            # front face of the nose block
NW, NBAR, NLEN = 13.0, 5.0, 17.0
NBOLT = [(NX - 11.0, 8.5), (NX - 11.0, -8.5)]
TAIL = (-36.0, 0.0)
ZL_N = HC / 2 + 1                    # nose rail lock screw height
BZ = ZT1 + 1.5                       # underside of the main board: above the sweep of the hip brackets' top arms
PILLAR = 22.0                        # gap between the two boards
B2Z = BZ + 1.6 + PILLAR              # underside of the second board
BAT = (46.0, 34.0, 22.0)             # PLACEHOLDER battery in the bay between the four servo ends
NYLON = 1.01
ROBOT_KG, RATED = 1.1, 17.0          # brief: 1.1 kg robot, two feet down; servo 17 kg.cm at 6 V
BOOT_R = 8.5

# ---------------------------------------------------------------- servos and discs
def servo_flat(xa, za, d):
    """Leg servo lying on its side: shaft along y through (xa, za), long end towards d * x."""
    x0, x1 = sorted((xa - d * OFF, xa + d * (L - OFF)))
    return box(x0, x1, -HY, HY, za - W / 2, za + W / 2).union(yc(xa, za, 6.0, HY, HY + HG)).union(yc(xa, za, 6.0, -HY - HG, -HY))

def discs_y(xa, za):
    return yc(xa, za, HR, HY + HG, HY + ARM0).union(yc(xa, za, HR, -HY - ARM0, -HY - HG))

def disc_holes_y(xa, za):            # shaft access and four disc screws, through both fork arms
    h = None
    for y0, y1 in ((FY0 - 1, FY1 + 1), (-FY1 - 1, -FY0 + 1)):
        k = yc(xa, za, 4.0, y0, y1)
        for j in range(4):
            a = math.radians(45 + 90 * j)
            k = k.union(yc(xa + 7 * math.cos(a), za + 7 * math.sin(a), 1.15, y0, y1))
        h = k if h is None else h.union(k)
    return h

# ---------------------------------------------------------------- printed leg parts (built at alpha = 0, beta = 0)
def coxa():
    p = zc(0, 0, 12.0, ZT0, ZT1).union(box(0, XW1, -12, 12, ZT0, ZT1))
    p = p.union(zc(0, 0, 12.0, ZB0, ZB1)).union(box(0, XW1, -12, 12, ZB0, ZB1))
    wall = rbox(XW0, XW1, -FY1, FY1, ZB0, ZT1, 3.0, "|X").cut(rbox(XW0 - 1, XW1 + 1, -9, 9, KZ - 9, KZ + 9, 3.0, "|X"))   # window: knee lead into the body
    p = p.union(wall)
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * FY0, sy * FY1))
        p = p.union(box(XW0, COXA, y0, y1, KZ - AR, KZ + AR)).union(yc(COXA, KZ, AR, y0, y1))
    for z0, z1 in ((ZT0 - 1, ZT1 + 1), (ZB0 - 1, ZB1 + 1)):                # hip discs: shaft access and four screws, top and bottom
        p = p.cut(zc(0, 0, 4.0, z0, z1))
        for k in range(4):
            a = math.radians(45 + 90 * k)
            p = p.cut(zc(7 * math.cos(a), 7 * math.sin(a), 1.15, z0, z1))
    return p.cut(disc_holes_y(COXA, KZ))

def sleeve():
    yi, vi = HY + c, W / 2 + c                                             # cavity half sizes
    yo, vo = yi + SW, vi + SW
    u0, u1 = -OFF + END, FEM + OFF - END
    s = box(u0, u1, -yo, yo, vi, vo).union(box(u0, u1, -yo, yo, -vo, -vi))
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * yi, sy * yo))
        s = s.union(box(SU0, SU1, y0, y1, -vo, vo))
    uw = L - OFF + c
    s = s.union(box(uw, uw + WEB, -yo, yo, -vo, vo))
    s = s.union(rbox(HU0 - 2, HU1 + 2, -8, 8, vo - 0.5, vo + HOOD, 1.5))    # PLACEHOLDER hood over the two top sockets
    s = s.cut(box(HU0, HU1, -6, 6, vi - 0.1, vo + HOOD - 1.5))             # ... and the lead space under it, across the web
    for ua, ub in ((HU0, uw - 2.0), (uw + WEB + 2.0, HU1)):                # PLACEHOLDER windows for the two bottom sockets
        s = s.cut(rbox(ua, ub, -6, 6, -vo - 1, -vi + 0.1, 1.5))
    for u in (16.0, 28.0, FEM - 28.0, FEM - 16.0):                         # ASSUMED: screws through the side walls into the servo cases
        for v in (-6.0, 6.0):
            s = s.cut(yc(u, v, 1.15, -yo - 1, -yi + 1)).cut(yc(u, v, 1.15, yi - 1, yo + 1))
    return s.translate((COXA, 0, KZ))

def shin():
    p = box(XA0 + BR0, XA0 + BR1, -FY1, FY1, KZ - AR, KZ + AR)                                  # bridge
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * FY0, sy * FY1))
        p = p.union(box(XA0, XA0 + BR1, y0, y1, KZ - AR, KZ + AR)).union(yc(XA0, KZ, AR, y0, y1))
    pts = [(-FY1, KZ - AR), (FY1, KZ - AR), (COL, KZ - AR - GUS), (-COL, KZ - AR - GUS)]
    p = p.union(cq.Workplane("YZ").polyline(pts).close().extrude(BR1 - BR0).translate((XA0 + BR0, 0, 0)))   # gusset
    p = p.union(box(XS - COL, XS + COL, -COL, COL, CZ0, KZ + AR)).union(zc(XS, 0, 5.5, FL0 + 6.0, CZ0))      # stick and spigot for the tip
    p = p.cut(disc_holes_y(XA0, KZ))
    p = p.cut(box(XS - 4, XS + 4, -4, 4, ZL_S + 9.0, KZ + AR + 1))                               # hollow stick: lead duct for a shin tool
    p = p.cut(yc(XS, RZ1 + 6.0, 3.0, 3.0, COL + 1))                                              # ... and its port above the rail
    p = p.cut(xc(0, ZL_S, 1.7, XS - 2, XS + COL + 1)).cut(box(XS + 1.5, XS + 4.2, -2.9, 2.9, ZL_S - 2.9, ZL_S + 9.5))   # rail lock: M3, nut dropped down the duct
    return p

def rail_shin():
    return cc.dovetail_x(XS + COL, 0, RZ0, RZ1).cut(xc(0, ZL_S, 1.7, XS + COL - 1, XS + COL + RAIL_D + 1))

def boot():
    return cc.boot().translate((XS - cc.XA, 0, FL0 - cc.FLOOR))

# ---------------------------------------------------------------- chassis (borrowed from round 1 chassis_x_plates)
def corner(sol, sx=1, sy=1):
    """A leg-frame solid placed at one corner of the robot."""
    p = sol.rotate((0, 0, 0), (0, 0, 1), SPLAY).translate((XH, YH, 0))
    if sy < 0:
        p = p.mirror("XZ")
    if sx < 0:
        p = p.mirror("YZ")
    return p

def four(leg_solid):
    out = None
    for sx in (1, -1):
        for sy in (1, -1):
            p = corner(leg_solid, sx, sy)
            out = p if out is None else out.union(p)
    return out

def plate(z0, top):
    p = cq.Workplane("XY").polyline([(DM, 0), (0, DM), (-DM, 0), (0, -DM)]).close().extrude(PT)
    p = p.intersect(box(-DM + 5, DM, -DM + 7, DM - 7, 0, PT))
    p = p.union(four(box(-(L - OFF) - AM, 0, -WA, WA, 0, PT).union(zc(0, 0, LOBE, 0, PT))))
    p = p.union(box(18.0, NX - NBAR - 0.2, -NW, NW, 0, PT))
    for x, y in BOLTS + [TAIL]:
        p = p.union(zc(x, y, EAR, 0, PT))
    try:
        outer = p.faces("<Z").val().outerWire()
        p = cq.Workplane("XY").add(outer).toPending().offset2D(2.0).offset2D(-3.5).offset2D(1.5).extrude(PT)
    except Exception:
        print("  (plate outline left sharp: the 2D offset failed)")
    holes = zc(0, 0, DISC, -1, PT + 1)
    for u in (-15.0, -29.0):                                               # ASSUMED: M2 screws into the servo's large faces
        for v in (-8.0, 8.0):
            holes = holes.union(zc(u, v, 1.15, -1, PT + 1))
    p = p.cut(four(holes))
    for x, y in BOLTS + NBOLT + [TAIL]:
        p = p.cut(zc(x, y, 1.7, -1, PT + 1))
        if not top:
            p = p.cut(cq.Workplane("XY").add(cq.Solid.makeCone(3.2, 1.6, 1.7, pnt=cq.Vector(x, y, 0))))
    if top:
        p = p.cut(rbox(-13, 13, -8, 8, -1, PT + 1, 3.0))                   # leads up to the board
    return p.translate((0, 0, z0))

def tubes(z0, z1, where):
    s = None
    for x, y in where:
        t = zc(x, y, SR, z0, z1).cut(zc(x, y, 1.7, z0 - 1, z1 + 1))
        s = t if s is None else s.union(t)
    return s

def pillars():                       # not printed: M3 hex pillars, female below (the long bolt screws in), female above
    s = None
    for x, y in BOLTS:
        t = cq.Workplane("XY").polygon(6, 6.3).extrude(PILLAR).translate((x, y, BZ + 1.6))
        s = t if s is None else s.union(t)
    return s

def bolts():                         # not printed: four M3 x 50 countersunk from below into the pillars, three M3 x 40 + nuts, four M3 x 6 on top
    s = None
    for (x, y), ztop, nut in [(b, BZ + 1.6, False) for b in BOLTS] + [(b, HC + PT, True) for b in NBOLT + [TAIL]]:
        t = zc(x, y, 1.5, -PT, ztop + (3.2 if nut else 0.0))
        if nut:
            t = t.union(cq.Workplane("XY").polygon(6, 6.3).extrude(2.4).translate((x, y, ztop)))
        t = t.union(cq.Workplane("XY").add(cq.Solid.makeCone(3.1, 1.5, 1.65, pnt=cq.Vector(x, y, -PT))))
        s = t if s is None else s.union(t)
    for x, y in BOLTS:
        s = s.union(zc(x, y, 2.75, B2Z + 1.6, B2Z + 1.6 + 1.8))
    return s

def nose():
    x0 = NX - NLEN
    n = rbox(x0, NX - NBAR + 1, -NW, NW, 0, HC, 2.0)
    n = n.union(rbox(NX - NBAR, NX, -NW, NW, -PT, HC + PT, 1.2))
    n = n.union(box(NX, NX + RAIL_D, -RAIL_F / 2, RAIL_F / 2, -PT, 0.5))
    for x, y in NBOLT:
        n = n.cut(zc(x, y, 1.7, -1, HC + 1))
    n = n.cut(rbox(x0 - 1, NX - NBAR - 2.5, -5.0, 5.0, 3.0, HC - 3.0, 1.5, "|X"))
    n = n.cut(xc(0, ZL_N, 1.7, NX - NBAR - 3, NX + 1)).cut(box(NX - 4.7, NX - 2.0, -2.9, 2.9, ZL_N - 2.9, HC + PT + 1))
    return n

def rail_nose():
    return cc.dovetail_x(NX, 0, 0.5, HC + PT).cut(xc(0, ZL_N, 1.7, NX - 1, NX + RAIL_D + 1))

def battery():                       # PLACEHOLDER
    return box(-BAT[0] / 2, BAT[0] / 2, -BAT[1] / 2, BAT[1] / 2, 2.0, 2.0 + BAT[2]).rotate((0, 0, 0), (0, 0, 1), 45)

def board(z):
    return cc.board().translate((0, 0, z - cc.BZ))

# ---------------------------------------------------------------- assembly
HIPFIX = ("hip", "horn_hip")                         # stay with the chassis
G_COXA = ("coxa", "horn_knee")                       # turn with the hip
G_THIGH = ("sleeve", "knee", "foot")                 # turn with the knee
G_SHIN = ("shin", "rail_shin", "boot", "horn_foot")  # turn with the ankle
LEG = HIPFIX + G_COXA + G_THIGH + G_SHIN
CHASSIS = ("plate_bot", "plate_top", "spacers", "posts", "nose", "rail_nose", "board", "board2", "pillars", "bolts")
STEEL = "#8d9095"
COLOURS = dict(cc.COLOURS, plate_bot=cc.COLOURS["tub"], plate_top=cc.COLOURS["deck"], spacers="#5f7896", posts="#5f7896", nose="#c8553d",
               bolts="#c4c7cb", pillars=STEEL, battery="#b0478c", board2="#3f7d58", sleeve=cc.COLOURS["link"])
lc.ROUGH.update(bolts=0.15, pillars=0.15, battery=0.4, board2=0.3)

def Rz(deg):
    a = math.radians(deg)
    return np.array([[math.cos(a), -math.sin(a), 0, 0], [math.sin(a), math.cos(a), 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.0]])

def Tr(x, y, z):
    M = np.eye(4)
    M[:3, 3] = (x, y, z)
    return M

def raise_about(px, pz, deg):
    """Leg frame: turn about the y-parallel line through (px, pz) so that points further out (+x) go UP by deg."""
    a = math.radians(-deg)
    R = np.array([[math.cos(a), 0, math.sin(a), 0], [0, 1, 0, 0], [-math.sin(a), 0, math.cos(a), 0], [0, 0, 0, 1.0]])
    return Tr(px, 0, pz) @ R @ Tr(-px, 0, -pz)

def pose(alpha, beta):
    """Leg-frame matrices (thigh group, shin group)."""
    K = raise_about(COXA, KZ, alpha)
    return K, K @ raise_about(XA0, KZ, beta - alpha)

def foot_point(alpha, beta):
    """(x of the floor contact from the hip axis, z of the floor) in the leg frame: the tip is a ball."""
    _, S = pose(alpha, beta)
    x, _, z, _ = S @ np.array([XS, 0.0, FL0 + BOOT_R, 1.0])
    return x, z - BOOT_R

FOOT_X, FLOOR = foot_point(A, B)     # drawn pose

def leg_mats(dz, dx=0.0):
    B0 = Tr(XH, YH, dz) @ Rz(SPLAY)
    return [(f"{fr} {side}", Tr(dx, 0, 0) @ np.diag([sx, sy, 1.0, 1.0]) @ B0) for sx, fr in ((1.0, "front"), (-1.0, "rear")) for sy, side in ((1.0, "left"), (-1.0, "right"))]

def leg_items(alpha=A, beta=B, dz=None, dx=0.0, swing=0.0):
    """swing: every leg turned this far about its hip, + = front legs towards the nose and rear legs towards the tail."""
    dz = -FLOOR if dz is None else dz
    K, S = pose(alpha, beta)
    items = []
    for _, M in leg_mats(dz, dx):
        MS = M @ Rz(-swing)
        items += [(n, M) for n in HIPFIX] + [(n, MS) for n in G_COXA] + [(n, MS @ K) for n in G_THIGH] + [(n, MS @ S) for n in G_SHIN]
    return items

def build():
    g, gs = cc.gripper().translate((NX - cc.NX, 0, 0)), cc.gripper_servo().translate((NX - cc.NX, 0, 0))
    hip_discs = zc(0, 0, HR, HC + HG, HC + ARM0).union(zc(0, 0, HR, -ARM0, -HG))
    s = dict(hip=cc.servo_hip(), horn_hip=hip_discs, coxa=coxa(), horn_knee=discs_y(COXA, KZ), sleeve=sleeve(), knee=servo_flat(COXA, KZ, 1.0),
             foot=servo_flat(XA0, KZ, -1.0), shin=shin(), rail_shin=rail_shin(), boot=boot(), horn_foot=discs_y(XA0, KZ),
             plate_bot=plate(-PT, False), plate_top=plate(HC, True), spacers=tubes(0, HC, BOLTS + [TAIL]), posts=tubes(HC + PT, BZ, BOLTS), nose=nose(),
             rail_nose=rail_nose(), board=board(BZ), board2=board(B2Z), pillars=pillars(), bolts=bolts(), battery=battery(), gripper=g, gripper_servo=gs)
    files, pts = {}, {}
    for name, sol in s.items():
        vs, ts = sol.val().tessellate(0.03, 0.15)
        V, F = np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts)
        files[name] = os.path.join(TMP, f"sdt_{name}.ply")
        lc.write_flat(files[name], V, F)
        pts[name] = V[ConvexHull(V).vertices]
    return s, files, pts

def mv(M, P):
    return P @ M[:3, :3].T + M[:3, 3]

def extent(pts, items):
    P = np.vstack([mv(M if np.ndim(M) == 2 else Tr(*M), pts[n]) for n, M in items])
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

def uni(sols):
    out = None
    for w in sols:
        out = w if out is None else out.union(w)
    return out

def posed(s, alpha, beta):
    """The leg's solids in the leg frame with the knee and ankle turned."""
    kn = lambda w: w.rotate((COXA, 0, KZ), (COXA, 1, KZ), -alpha)
    an = lambda w: kn(w.rotate((XA0, 0, KZ), (XA0, 1, KZ), -(beta - alpha)))
    out = {n: s[n] for n in HIPFIX + G_COXA}
    out.update({n: kn(s[n]) for n in G_THIGH})
    out.update({n: an(s[n]) for n in G_SHIN})
    return out

def place(sol, swing=0.0, sx=1, sy=1):
    """A leg-frame solid on one corner of the chassis, turned `swing` degrees towards the nose (front) or the tail (rear)."""
    return corner(sol.rotate((0, 0, 0), (0, 0, 1), -swing), sx, sy)

def obst(d):
    return {n: (w,) + bb(w) for n, w in d.items()}

def hits(movers, obstacles, tol=0.5):
    out = []
    for a, m in movers.items():
        lo, hi = bb(m)
        for b, (w, blo, bhi) in obstacles.items():
            if np.all(lo < bhi) and np.all(blo < hi) and vol(m, w) > tol:
                out.append(f"{a}/{b}")
    return out

def scan(make, obstacles, a0, sgn, lim, coarse=5):
    """Step from a0 in direction sgn (coarse steps, then 1 degree) until make(angle) touches an obstacle. -> (last clear angle, what stops it)"""
    a, stop = a0, []
    while abs(a + sgn * coarse - a0) <= lim:
        stop = hits(make(a + sgn * coarse), obstacles)
        if stop:
            break
        a += sgn * coarse
    if stop:
        for _ in range(coarse - 1):
            h = hits(make(a + sgn), obstacles)
            if h:
                stop = h
                break
            a += sgn
    return a, stop

LEG_OK = ({"shin", "rail_shin"}, {"shin", "boot"})

def pose_clashes(s, alpha, beta, swing=0.0, chassis=None):
    """Front left leg at (alpha, beta, swing): against itself, its own hip servo and the chassis."""
    p = posed(s, alpha, beta)
    bad = []
    for i, a in enumerate(LEG):
        for b in LEG[i + 1:]:
            if {a, b} in LEG_OK:
                continue
            v = vol(p[a], p[b])
            if v > 0.5:
                bad.append(f"{a}/{b} {v:.1f}")
    if chassis:
        bad += hits({n: place(p[n], swing) for n in G_COXA + G_THIGH + G_SHIN}, chassis)
    return bad

def grid(pts, k_lo, k_hi, a_lo, a_hi, body_top):
    """Every knee / ankle pair inside the clear ranges (1 degree): heights from the convex hulls of the parts.
    Returns the lowest crouch and the tallest stand."""
    thigh = np.vstack([pts[n] for n in G_THIGH])
    shin = np.vstack([pts[n] for n in G_SHIN if n != "boot"])
    zc0, zc1 = pts["coxa"][:, 2].min(), pts["coxa"][:, 2].max()
    crouch = stand = None
    for al in range(int(k_lo), int(k_hi) + 1):
        K = raise_about(COXA, KZ, al)
        zt = mv(K, thigh)[:, 2]
        for ph in range(int(a_lo), int(a_hi) + 1):
            be = ph + al
            S = K @ raise_about(XA0, KZ, ph)
            zs = mv(S, shin)[:, 2]
            fx, floor = foot_point(al, be)
            low = min(zc0, zt.min(), zs.min())                             # lowest hard point of the leg other than the rubber tip
            if low < floor + 2.0 or fx < COXA:                             # stands on its tips, feet outside the knees
                continue
            belly = -PT - floor
            torque = ROBOT_KG / 2 * abs(fx - COXA) / 10
            top = max(body_top, zc1, zt.max(), zs.max())
            r = dict(alpha=al, beta=be, phi=ph, floor=floor, belly=belly, h=top - floor, torque=torque, fx=fx, legtop=max(zc1, zt.max(), zs.max()) - floor,
                     low=low - floor)
            if belly >= 5.0:
                key = (round(r["h"], 1), round(torque, 1))
                if crouch is None or key < crouch[0]:
                    crouch = (key, r)
            if torque <= RATED / 2:
                key = (-round(belly, 1), round(torque, 1))
                if stand is None or key < stand[0]:
                    stand = (key, r)
    return crouch[1], stand[1]

def gripper_fit(s):
    """The baseline leg gripper, unchanged, on this shin: its parts are moved onto this stick (same section, same rail,
    same height above the floor) and tested against this leg in the drawn pose, finger swept from closed to stowed."""
    import leg_gripper_concept as lg
    d = (XS - cc.XA, 0, FL0 - cc.FLOOR)
    an = lambda w: w.translate(d).rotate((XA0, 0, KZ), (XA0, 1, KZ), -(B - A)).rotate((COXA, 0, KZ), (COXA, 1, KZ), -A)
    p = posed(s, A, B)
    leg = obst({n: p[n] for n in LEG if n != "boot"})                      # the gripper's palm replaces the round tip
    base, palm = an(lg.base()), an(lg.palm())
    bad = hits(dict(g_base=base, g_servo=an(lg.servo())), leg, 0.3)
    bad += [h for h in hits(dict(g_palm=palm), leg, 0.3) if h != "g_palm/shin"]
    a_empty = lg.close_on(lg.palm(), 30, (lg.base(), s["shin"].translate((-d[0], 0, -d[2]))))
    for ang in range(int(a_empty), int(lg.STOW) + 1, 5):
        bad += [f"{h} at {ang}" for h in hits(dict(g_finger=an(lg.finger(ang))), leg, 0.3)]
    return bad, a_empty

if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 64
    s, files, PTS = build()
    V = lambda n: s[n].val().Volume() / 1000
    Z = (0.0, 0.0, -FLOOR)
    body_items = [(n, Z) for n in CHASSIS]
    a45 = math.radians(SPLAY)
    # ---- sizes
    lo, hi = extent(PTS, body_items + leg_items())
    clo, chi = extent(PTS, [(n, Z) for n in ("plate_bot", "plate_top", "nose", "rail_nose", "spacers")])
    blo, bhi = extent(PTS, body_items)
    llo, lhi = extent(PTS, [(n, M) for n, M in leg_items() if n not in HIPFIX])
    mlo, mhi = extent(PTS, [(n, M) for n, M in leg_items()[:len(LEG)] if n not in HIPFIX])
    fx, fy = XH + FOOT_X * math.cos(a45), YH + FOOT_X * math.sin(a45)
    body_top = PTS["bolts"][:, 2].max()
    print(f"thigh: knee axis to ankle axis {FEM:.1f} mm (68.4 if the two servos touched; baseline link {cc.FEM:.0f}); hip axis to knee axis {COXA:.0f} (baseline {cc.COXA:.0f}); "
          f"ankle axis to floor {TIB:.0f} along the stick (baseline {cc.TIB:.0f}); stick {SOFF:.1f} outward of the ankle axis")
    print(f"drawn pose: thigh {A:.0f} deg above level, shin {-B:.0f} deg inward of vertical (ankle angle {B - A:+.0f}); legs turned out {SPLAY:.0f} deg")
    print(f"overall standing: {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2]:.0f} mm, no tools")
    print(f"chassis: {chi[0] - clo[0]:.0f} x {chi[1] - clo[1]:.0f} x {chi[2] - clo[2]:.0f} mm (plates, spacers, nose with its rail); with both boards on top {bhi[2] - blo[2]:.0f} high")
    print(f"stance: {2 * fx:.0f} x {2 * fy:.0f} mm (feet {FOOT_X:.0f} mm from the hip axes; baseline 209 x 209)")
    print(f"belly: {-PT - FLOOR:.1f} mm (bottom plate); the hip brackets' lower arms hang {-PT - ZB0:.1f} lower, {ZB0 - FLOOR:.1f} above the floor")
    print(f"body top: {body_top - FLOOR:.1f} mm (screw heads on the second board; main board top {BZ + 1.6 - FLOOR:.1f}, top plate {HC + PT - FLOOR:.1f})")
    print(f"leg top: {lhi[2]:.1f} mm (outer end of the thigh; hip bracket {ZT1 - FLOOR:.1f})")
    print(f"leg height: {mhi[2] - mlo[2]:.1f} mm = floor to the top of one leg's moving parts in the drawn pose; without the stick the thigh is "
          f"{W + 2 * c + 2 * SW + HOOD:.1f} thick and the hip bracket {ZT1 - ZB0:.0f} tall")
    reach = COXA + FEM + math.hypot(TIB - BOOT_R, SOFF) + BOOT_R
    print(f"reach: foot tip {reach:.0f} mm from the hip axis with the leg stretched straight out (baseline {cc.COXA + cc.FEM + cc.TIB:.0f}); "
          f"foot {FOOT_X:.0f} mm out in the drawn pose (baseline {cc.XA:.0f})")
    # ---- weights
    rows = [("plate_bot", V("plate_bot"), 1), ("plate_top", V("plate_top"), 1), ("nose", V("nose") + V("rail_nose"), 1), ("spacer", V("spacers") / 5, 5),
            ("post", V("posts") / 4, 4), ("coxa", V("coxa"), 4), ("sleeve", V("sleeve"), 4), ("shin", V("shin") + V("rail_shin"), 4)]
    for n, v, k in rows:
        print(f"  {n:9s} {v:6.2f} cm3 = {v * NYLON:5.1f} g nylon (x{k})")
    leg_g = sum(v for n, v, k in rows if k == 4 and n in ("coxa", "sleeve", "shin")) * NYLON
    ch_g = sum(v * k for n, v, k in rows if n not in ("coxa", "sleeve", "shin")) * NYLON
    print(f"printed: {ch_g + 4 * leg_g:.0f} g solid nylon in {sum(k for _, _, k in rows)} pieces (chassis {ch_g:.0f} g in 12: 2 plates, 1 nose block, 9 plain tubes; "
          f"each leg {leg_g:.0f} g in 3; baseline 342 g in 14); 12 servos {12 * cc.SERVO_G:.0f} g")
    print("plates, not a tub: the hip bracket's C has to pass above and below the servo's outer end, so a tub could only grip the inner ends as the baseline does; "
          f"two flat plates lie on the full length of both large faces, weigh {ch_g:.0f} g against 98 g, print flat, and keep the chassis {chi[2] - clo[2]:.0f} mm thin. "
          "Cost: open sides (leads and battery visible) and nine loose tubes.")
    # ---- torque
    tq = lambda x: ROBOT_KG / 2 * x / 10
    arm = FOOT_X - COXA
    arm0 = foot_point(0, 0)[0] - COXA
    arm55 = arm - (FEM - cc.FEM) * math.cos(math.radians(A))
    print(f"knee torque: {tq(arm):.1f} kg.cm in the drawn pose (foot {arm:.0f} mm out from the knee axis) = {100 * tq(arm) / RATED:.0f} % of {RATED:.0f} kg.cm; "
          f"{tq(arm0):.1f} with the thigh level and the shin vertical ({arm0:.0f} mm)")
    print(f"   what the length costs: the same pose with a {cc.FEM:.0f} mm thigh would be {tq(arm55):.1f} kg.cm, so the extra {FEM - cc.FEM:.0f} mm adds {tq(arm) - tq(arm55):.1f}; "
          f"the baseline leg in its own drawn pose {tq(cc.XA - cc.COXA):.1f}. Ankle in the drawn pose: {tq(abs(FOOT_X - (COXA + FEM * math.cos(math.radians(A))))):.1f} kg.cm")
    # ---- clashes, drawn pose
    chassis = obst({n: s[n] for n in CHASSIS + ("battery",)})
    chassis["own hip servo"] = (place(s["hip"]),) + bb(place(s["hip"]))
    bad = pose_clashes(s, A, B, 0.0, chassis)
    body = CHASSIS + ("battery", "gripper", "gripper_servo")
    for i, a in enumerate(body):
        for b in body[i + 1:]:
            if {a, b} in ({"nose", "rail_nose"},) or "bolts" in (a, b) and {a, b} != {"bolts", "battery"}:
                continue
            if vol(s[a], s[b]) > 0.5:
                bad.append(f"{a}/{b}")
    for sx in (1, -1):
        for sy in (1, -1):
            bad += hits({f"hip{sx:+d}{sy:+d}": place(s["hip"], 0, sx, sy), f"horn_hip{sx:+d}{sy:+d}": place(s["horn_hip"], 0, sx, sy)},
                        obst({n: s[n] for n in CHASSIS + ("battery",) if n != "bolts"}))
    print("clashes in the drawn pose (one leg against itself and the chassis, chassis parts, four hip servos in the plates):", bad if bad else "none")
    if True:                                                               # the ranges and the crouch pose are needed for the pictures too
        TH, SH = uni([s[n] for n in G_THIGH]), uni([s[n] for n in G_SHIN])
        # knee: the thigh alone, against the hip bracket, hip servo and chassis
        kn_ob = dict(chassis)
        kn_ob["coxa"] = (place(s["coxa"]),) + bb(place(s["coxa"]))
        mk = lambda al: {"thigh": place(TH.rotate((COXA, 0, KZ), (COXA, 1, KZ), -al))}
        k_hi, k_hi_w = scan(mk, kn_ob, A, 1, 150)
        k_lo, k_lo_w = scan(mk, kn_ob, A, -1, 150)
        print(f"knee range: thigh clear from {k_lo:+.0f} to {k_hi:+.0f} deg from level ({k_hi - k_lo:.0f} deg; the servo turns 240). Stops up on {', '.join(k_hi_w) or 'nothing'}; "
              f"down on {', '.join(k_lo_w) or 'nothing'}. Thigh only: the shin is not in this test")
        # ankle: the shin, with the thigh at the drawn angle, against the thigh, hip bracket, hip servo and chassis
        an_ob = dict(kn_ob)
        th_d = place(TH.rotate((COXA, 0, KZ), (COXA, 1, KZ), -A))
        an_ob["thigh"] = (th_d,) + bb(th_d)
        ms = lambda ph: {"shin": place(SH.rotate((XA0, 0, KZ), (XA0, 1, KZ), -ph).rotate((COXA, 0, KZ), (COXA, 1, KZ), -A))}
        a_hi, a_hi_w = scan(ms, an_ob, B - A, 1, 200)
        a_lo, a_lo_w = scan(ms, an_ob, B - A, -1, 200)
        print(f"ankle range: shin clear from {a_lo:+.0f} to {a_hi:+.0f} deg ({a_hi - a_lo:.0f} deg; 0 = square to the thigh, +90 = straight on, -90 = folded flat under it). "
              f"Stops outward on {', '.join(a_hi_w) or 'nothing'}; inward on {', '.join(a_lo_w) or 'nothing'}. Thigh at the drawn {A:.0f} deg")
        # hip swing: the whole leg in the drawn pose
        p = posed(s, A, B)
        parts = dict(coxa=p["coxa"], thigh=uni([p[n] for n in G_THIGH]), shin=uni([p[n] for n in G_SHIN]))
        mh = lambda sw: {n: place(w, sw) for n, w in parts.items()}
        f_c, f_cw = scan(mh, chassis, 0, 1, 150)
        b_c, b_cw = scan(mh, chassis, 0, -1, 150)
        neigh = obst({f"{k} {n}": place(w, 0, sx, sy) for k, (sx, sy) in (("front right", (1, -1)), ("rear left", (-1, 1))) for n, w in parts.items()})
        f_n, f_nw = scan(mh, neigh, 0, 1, 150)
        b_n, b_nw = scan(mh, neigh, 0, -1, 150)
        grp = obst(dict(gripper=s["gripper"], gripper_servo=s["gripper_servo"]))
        f_g, f_gw = scan(mh, grp, 0, 1, 150)
        print(f"hip swing: front leg clear {min(f_c, f_n):.0f} deg forward and {min(-b_c, -b_n):.0f} deg backward of the drawn pose. Against the chassis: {f_c:.0f} forward "
              f"({', '.join(f_cw[:3]) or 'limit of the test'}), {-b_c:.0f} backward ({', '.join(b_cw[:3]) or 'limit of the test'}). Against a neighbour leg standing in the drawn pose: "
              f"{f_n:.0f} forward ({', '.join(f_nw[:2]) or 'limit of the test'}), {-b_n:.0f} backward ({', '.join(b_nw[:2]) or 'limit of the test'}). "
              f"With the example nose gripper fitted: {min(f_g, f_c, f_n):.0f} forward")
        # crouch and stand
        cr, st = grid(PTS, k_lo, k_hi, a_lo, a_hi, body_top)
        for label, r, what in (("lowest crouch", cr, "smallest overall height"), ("tallest stand", st, "largest belly height")):
            cb = pose_clashes(s, r["alpha"], r["beta"], 0.0, chassis)
            cx, cy = XH + r["fx"] * math.cos(a45), YH + r["fx"] * math.sin(a45)
            print(f"{label}: {r['h']:.1f} mm overall, belly {r['belly']:.1f} mm, at thigh {r['alpha']:+d} deg, shin {r['beta']:+d} deg from vertical (ankle {r['phi']:+d}); "
                  f"leg top {r['legtop']:.1f}, lowest hard leg point {r['low']:.1f} above the floor, feet {2 * cx:.0f} x {2 * cy:.0f} apart, knee torque {r['torque']:.1f} kg.cm. "
                  f"Clashes in this pose: {cb if cb else 'none'}")
        print("   how found: every knee and ankle angle inside the clear ranges in 1 deg steps, heights from the convex hulls of the parts; standing on the rubber tips with "
              "every other leg part at least 2 mm above the floor and the feet outside the knees; crouch also needs 5 mm under the bottom plate; ties go to the lower knee torque")
        print(f"   the crouch is set by the body, not the legs: bracket arm 2 mm above the floor + {body_top - ZB0:.1f} mm from there to the screw heads on the second board")
        worst = ROBOT_KG / 2 * (FEM + math.hypot(TIB, SOFF)) / 10
        print(f"   the stand is a stilt pose (thighs straight down, feet under the knees): torque does not limit it. With the leg stretched level the knee sees {worst:.1f} kg.cm, "
              f"so no pose in a trot passes half the rating ({RATED / 2:.1f})")
        # folding
        for label, al, ph, sw in (("folded flat, legs at 45 deg", 0, -90, 0.0), ("folded flat, legs swung 45 deg to lie fore and aft", 0, -90, 45.0),
                                  ("tucked upright, thighs up", int(k_hi), -90, 0.0)):
            if not (a_lo <= ph <= a_hi):
                print(f"fold: '{label}' needs ankle {ph}, outside the clear range")
                continue
            cb = pose_clashes(s, al, ph + al, sw, chassis)
            its = leg_items(al, ph + al, 0.0, 0.0, sw)
            flo, fhi = extent(PTS, [(n, (0.0, 0.0, 0.0)) for n in CHASSIS] + its)
            one_lo, one_hi = extent(PTS, [(n, pose(al, ph + al)[0 if n in G_THIGH else 1]) for n in G_THIGH + G_SHIN])
            print(f"fold: {label}: robot {fhi[0] - flo[0]:.0f} x {fhi[1] - flo[1]:.0f} x {fhi[2] - flo[2]:.0f} mm; thigh + shin of one leg {one_hi[0] - one_lo[0]:.0f} long x "
                  f"{one_hi[1] - one_lo[1]:.0f} wide x {one_hi[2] - one_lo[2]:.0f} thick, reaching {one_hi[0]:.0f} mm from the hip axis; clashes: {cb if cb else 'none'}")
        # the baseline leg gripper
        gb, a_empty = gripper_fit(s)
        print(f"gripper: {'yes' if not gb else 'NO: ' + ', '.join(gb[:6])}. Baseline leg gripper unchanged on the shin rail (stick {2 * COL:.0f} mm square, rail {RZ1 - RZ0:.0f} mm long from "
              f"{RZ0 - FL0:.1f} mm above the floor, all as the baseline); tested in the drawn pose, finger from {a_empty:.0f} deg (closed empty) to stowed in 5 deg steps. "
              "It blocks the flat fold on that leg (not tested how far).")
        print("joints held on both discs: hip, knee and ankle, all three. Nowhere single-sided.")
        np.save(os.path.join(TMP, "sdt_poses.npy"), np.array([cr["alpha"], cr["beta"], cr["floor"], cr["h"], cr["belly"], k_lo, k_hi, a_lo, a_hi, min(f_c, f_n), min(-b_c, -b_n)]))
    if "check" in sys.argv:
        raise SystemExit
    os.makedirs(os.path.join(HERE, "step"), exist_ok=True)
    one = lambda z: zc(0, 0, SR, 0, z).cut(zc(0, 0, 1.7, -1, z + 1))
    for n, sol in (("plate_bottom", s["plate_bot"]), ("plate_top", s["plate_top"]), ("nose_block", s["nose"].union(s["rail_nose"])), ("spacer", one(HC)),
                   ("board_post", one(BZ - HC - PT)), ("hip_bracket", s["coxa"]), ("thigh_sleeve", s["sleeve"]), ("shin", s["shin"].union(s["rail_shin"]))):
        cq.exporters.export(sol, os.path.join(HERE, "step", f"double_thigh_{n}.step"))

    def at(target, d, dist):
        d = np.asarray(d, float)
        return tuple(np.asarray(target, float) + dist * d / np.linalg.norm(d))
    TOOLS = [(n, Z) for n in ("gripper", "gripper_servo")]
    # 1: whole robot
    t = (8, 0, 46)
    r1 = lc.shot("sdt_r1.png", files, body_items + TOOLS + leg_items(), cam=at(t, (0.74, 0.50, 0.44), 1060), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    # 2: from the side, standing (left) and lowest crouch (right)
    DS, DC = -165.0, 165.0
    zc_ = -cr["floor"]
    two = ([(n, (DS, 0.0, -FLOOR)) for n in CHASSIS] + leg_items(dx=DS) + [(n, (DC, 0.0, zc_)) for n in CHASSIS] + leg_items(cr["alpha"], cr["beta"], zc_, DC))
    t = (0, 0, 44)
    r2 = lc.shot("sdt_r2.png", files, two, cam=at(t, (0.0, -1.0, 0.27), 1720), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    # 3: one leg, standing pose, and the same leg folded flat beside it
    K, S = pose(A, B)
    Kf, Sf = pose(0, -90)
    grp = lambda M0, K_, S_: [(n, M0) for n in HIPFIX + G_COXA] + [(n, M0 @ K_) for n in G_THIGH] + [(n, M0 @ S_) for n in G_SHIN]
    t = (-12, -20, -6)                                                     # (keep the camera clear of the key light panel in lc.shot)
    r3 = lc.shot("sdt_r3.png", files, grp(np.eye(4), K, S) + grp(Tr(-160, -40, 0), Kf, Sf), cam=at(t, (0.42, -0.80, 0.42), 900), target=t, fov=24, colours=COLOURS,
                 floor=FLOOR, spp=spp)
    # 4: chassis and one leg pulled apart
    lift = lambda n, dz: (n, (0.0, 0.0, -FLOOR + dz))
    M_fr = leg_mats(-FLOOR)[1][1]                                          # the front right leg is the one pulled apart
    hips = [(n, Tr(0, 0, 4.0) @ M) for _, M in leg_mats(-FLOOR) for n in HIPFIX]

    ex = dict(coxa=(34, 0), horn_knee=(34, 0), knee=(52, 0), sleeve=(86, 46), foot=(120, 0), horn_foot=(150, 0), shin=(150, 0), rail_shin=(150, 0), boot=(150, -16))
    leg4 = [(n, Tr(0, 0, 4.0) @ M_fr @ Tr(dx, 0, dz)) for n, (dx, dz) in ex.items()]
    t = (95, -95, 52)
    r4 = lc.shot("sdt_r4.png", files, [lift("plate_bot", -34), lift("spacers", 4), lift("nose", 4), lift("rail_nose", 4), lift("battery", 4), lift("plate_top", 46),
                                       lift("posts", 58), lift("board", 70), lift("pillars", 84), lift("board2", 100)] + hips + leg4,
                 cam=at(t, (0.60, 0.56, 0.57), 1280), target=t, fov=24, colours=COLOURS, floor=-30.0, spp=spp)
    lc.sheet(os.path.join(HERE, "sprawl_double_thigh.png"), "Round 2: double thigh. Knee and foot servos lie end to end in one sleeve; nothing but a stick below the ankle",
             [f"Twelve servos, three printed parts per leg. Standing {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2]:.0f} mm, feet {2 * fx:.0f} x {2 * fy:.0f} apart, belly {-PT - FLOOR:.0f}, "
              f"leg top {lhi[2]:.0f}, body top (second board) {body_top - FLOOR:.0f}. Lowest crouch {cr['h']:.0f} mm, set by the board stack.",
              f"Thigh {FEM:.0f} mm between axes: knee torque {tq(arm):.1f} of {RATED:.0f} kg.cm standing in a trot. Chassis: two flat plates, {ch_g:.0f} g. All printed parts {ch_g + 4 * leg_g:.0f} g. "
              "Servo sizes, holes and sockets are assumed."],
             [(r1, "Whole robot, review colours\nLegs turned out 45 degrees. Both boards on top; example gripper on the nose rail; a tool rail on every shin."),
              (r2, f"From the side: standing {hi[2]:.0f} mm (left), lowest crouch {cr['h']:.0f} mm (right)\nCrouch: thighs {cr['alpha']:+d} deg, shins {cr['beta']:+d} deg from vertical, {cr['belly']:.1f} mm under the bottom plate."),
              (r3, "One leg: standing (right), and folded flat (left)\nHip servo flat, shaft vertical. Knee and foot servos on their sides, shafts horizontal, back to back in the sleeve."),
              (r4, "Chassis and one leg pulled apart (battery and nose gripper are placeholders)\nEach servo slides into its own end of the sleeve; forks bolt to both discs of the knee and of the ankle.")],
             [("bottom plate", COLOURS["plate_bot"]), ("top plate", COLOURS["plate_top"]), ("spacers, posts", COLOURS["spacers"]), ("nose block", COLOURS["nose"]),
              ("tool rails", COLOURS["rail_nose"]), ("example tool", COLOURS["gripper"]), ("battery (placeholder)", COLOURS["battery"]),
              ("hip bracket", COLOURS["coxa"]), ("thigh sleeve", COLOURS["sleeve"]), ("shin", COLOURS["shin"]), ("servos", COLOURS["hip"]),
              ("main board", COLOURS["board"]), ("second board", COLOURS["board2"])], cols=2)
    print("sheet written")
