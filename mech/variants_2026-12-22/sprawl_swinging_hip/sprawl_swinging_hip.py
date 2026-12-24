"""Round-2 concept "the hip servo swings with the leg" (2026-12-22). FOR REVIEW ONLY: nothing here is fitted or ordered.

Idea (the owner's small robot, scaled up to the bus servo): the hip servo is not held in the chassis. Its OUTPUT disc
is bolted to a top plate and its IDLER disc to a bottom plate, so the chassis is two flat plates with the four hip
servos between them at the corners, and the hip servo's CASE turns and is the first link of the leg. There is no
hip bracket: one small printed adapter bolts the knee servo to the outer end of the hip servo's case.

Servo orientations (all Hiwonder LX-16A / HX-20L; sizes and every ASSUMPTION are the baseline's, see chassis_concept.py):
  hip    shaft vertical, case lying flat (45 x 25 footprint, 32 high) with its LONG end pointing out along the leg.
         Discs fixed to the two plates, case swings.
  knee   LYING ON ITS SIDE (25 high, 45 along the leg), shaft across the leg at the INNER end, long tail pointing
         outward. Case fixed to the hip servo's case by the adapter. Its two discs carry the thigh's fork, so the
         thigh's two side plates run either side of the knee servo and the servo is nested inside the thigh.
         Why not on end: standing, the knee would be 45 mm high (as tall as the whole chassis) for the same reach
         (knee axis 49.6 mm from the hip axis against 48.8 here). Why not shaft at the outer end: that puts the
         knee axis 72 mm out and the feet another 46 mm apart. The price of the nested tail is printed by `check`:
         the foot cannot be tucked in under the thigh.
  foot   shaft across the leg at the top of the shin, long end down. Its discs hang from the thigh's outer fork;
         its case is the upper shin (as round 1 `leg_servo_as_link`), with a cup, leg, tool rail and rubber tip below.

Boards: BETWEEN the plates, in the middle. The 41 mm gap the hip servo needs is enough for the main board, the
22 mm pillars and the second board, with 11.8 mm left above the second board; the top plate has a window over them.
On top of the plate they would add about 30 mm of height. The four board bolts are the plate spacers.

Printed parts: per leg adapter, thigh, foot piece (3). Chassis: bottom plate with four short posts and the nose block
and rail, top plate with four posts, and four plain 22 mm tubes between the boards (6).

NEW ASSUMPTIONS here: the servo case and its screw bosses can carry the leg's bending load (adapter screws); the bus
sockets are on the case's two long flanks near the long end; the hip lead is held on the inner end face of the case
by a cable tie or stick-on saddle that is NOT drawn. Leads other than the hip lead are not drawn. Screw heads are
not drawn. Main board 4 mm above the bottom plate.

Axes of one leg: x outward along the hip servo's case, y across, z up; hip axis = z axis, z = 0 = underside of the hip
servo's case. Thigh frame: knee axis at 0, u towards the ankle. Shin frame: ankle axis at 0, leg along -z.
Angles: knee = thigh above level; ankle = shin leaning outward from vertical; hip swing = degrees from the drawn
45 degree splay, + towards the nose for a front leg. Whole robot: X forward, Y left.
Run: SHELL_TMP=<dir> uv run --with cadquery --with mitsuba --with numpy --with scipy --with pillow python sprawl_swinging_hip.py [spp] [check]
  -> sprawl_swinging_hip.png, step/*.step"""
import sys, os, math
import numpy as np
import cadquery as cq
from scipy.spatial import ConvexHull
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "chassis_concept"))
sys.path.insert(0, os.path.join(HERE, "..", "..", "gripper_concept"))
import chassis_concept as cc
from chassis_concept import box, rbox, zc, yc, xc, lc, L, W, HC, OFF, HG, HT, HR, c, ARM0, HY, COL, RAIL_D, RAIL_F
TMP = lc.TMP
SLUG = "sprawl_swinging_hip"

# ---- leg ----
TA = 3.0                             # adapter plate and tab thickness
TC = 3.0                             # thigh side plate thickness
XAD0, XAD1 = L - OFF + c, L - OFF + c + TA           # adapter end plate, on the outer end of the hip servo's case
COXA = XAD1 + c + OFF                # hip axis -> knee axis: hip case, adapter, then the knee servo's short end
KZ = HC / 2                          # knee axis at the hip case's mid height
FEM = 62.0                           # knee -> ankle. The knee servo's tail (36.4 mm sweep) and the foot servo's short end (16.5) must both fit
TAB = 13.0                           # adapter tab length along a case
PY0, PY1 = HY + ARM0, HY + ARM0 + TC # thigh side plates, outside the discs
WEB0, WEB1 = 37.4, 43.0              # the web that joins the side plates: outside the tail's sweep, inside the foot servo's
WEBV = (-2.0, 11.0)                  # its height in the thigh frame: cut short underneath, where the foot piece's cup comes in
A, B = 20.0, 0.0                     # drawn pose: thigh this far above level, shin vertical
CUP_F, CUP_H, LIP, TAPER = 3.0, 15.0, 6.0, 6.0       # foot piece as round 1 leg_servo_as_link
WX, WY = W / 2 + c + 3.0, HY + c + 2.0
TIB = (L - OFF) + c + CUP_F + TAPER + 40.5           # ankle -> floor
TIP = 8.5                            # rubber tip radius
SZ0 = -(L - OFF) - c - CUP_F
CZ0, CZ1 = -TIB + 16.0, SZ0 - TAPER
RZ0, RZ1 = CZ0 + 1.5, CZ1 - 1.0      # shin tool rail, same height above the floor as the baseline's
# ---- chassis ----
XH, YH, SPLAY = 46.0, 51.0, 45.0     # hip axes. YH: the case's short end sweeps 16.5 mm and must pass the boards' long edge (30) with room for a lead
PT = 3.0                             # plate thickness
ZP0, ZP1 = -ARM0, HC + ARM0          # inner faces of the bottom and top plate = outer faces of the hip servo's discs
BELLY, TOP = ZP0 - PT, ZP1 + PT
LOBE = 13.0                          # plate radius round a hip axis
XE, YE = XH + LOBE, YH + LOBE        # plate outline
SC_X, SC_Y = XH - LOBE - 4.0, 37.0   # side scallop between the front and rear hips
BOARD = cc.BOARD
BZ = ZP0 + 4.0                       # underside of the main board
B2Z = BZ + 1.6 + 22.0                # underside of the second board
BOLTS = [(sx * BOARD[2] / 2, sy * BOARD[3] / 2) for sx in (1, -1) for sy in (1, -1)]
SR = 3.2                             # post and tube radius
NX0, NX = XE - 6.0, XE + 1.0         # nose block; its front face carries the tool rail
NW = 13.0
NBOLT = [(NX0 + 2.5, 9.0), (NX0 + 2.5, -9.0)]
ZL = HC / 2                          # nose rail lock screw height
WIN = (30.0, 17.0)                   # half size of the window in the top plate
# ---- hip lead (leg frame of a leg in the drawn pose) ----
LEAD_P = np.array([-OFF - 2.0, 0.0, 7.0])            # where the lead is tied to the case's inner end face
LEAD_Q = np.array([-29.5, -1.5, BZ + 1.6 + 2.5])     # PLACEHOLDER connector at the main board's long edge
NYLON = 1.01
RATED = 17.0                         # kg.cm at 6 V
MASS = 1.1                           # kg, whole robot

def knee_xy(a):
    return COXA + FEM * math.cos(math.radians(a)), KZ + FEM * math.sin(math.radians(a))

def floor_z(a, b):                   # leg frame height of the floor under the rubber tip
    return knee_xy(a)[1] - (TIB - TIP) * math.cos(math.radians(b)) - TIP

def foot_r(a, b):                    # hip axis -> where the tip touches the floor
    return knee_xy(a)[0] + (TIB - TIP) * math.sin(math.radians(b))

XA, ZA = knee_xy(A)
FLOOR = floor_z(A, B)

# ---------------------------------------------------------------- servos and discs
def servo_hip():                     # leg frame: shaft vertical, LONG end outward
    return box(-OFF, L - OFF, -W / 2, W / 2, 0, HC).union(zc(0, 0, 6.0, HC, HC + HG)).union(zc(0, 0, 6.0, -HG, 0))

def servo_knee():                    # leg frame: lying on its side, shaft along y at the inner end
    return (box(COXA - OFF, COXA + L - OFF, -HY, HY, KZ - W / 2, KZ + W / 2)
            .union(yc(COXA, KZ, 6.0, HY, HY + HG)).union(yc(COXA, KZ, 6.0, -HY - HG, -HY)))

def discs(x, z):
    return yc(x, z, HR, HY + HG, HY + ARM0).union(yc(x, z, HR, -HY - ARM0, -HY - HG))

def disc_holes_y(p, x, z, y0, y1):
    p = p.cut(yc(x, z, 4.0, y0, y1))
    for j in range(4):
        t = math.radians(45 + 90 * j)
        p = p.cut(yc(x + 7 * math.cos(t), z + 7 * math.sin(t), 1.15, y0, y1))
    return p

# ---------------------------------------------------------------- printed leg parts
def adapter():                       # leg frame. End plate between the two cases, two tabs onto each case
    z0, z1 = -c - TA, HC + c + TA
    p = box(XAD0, XAD1, -HY, HY, z0, z1)
    p = p.union(box(XAD0 - TAB, XAD0, -10, 10, HC + c, z1)).union(box(XAD0 - TAB, XAD0, -10, 10, z0, -c))            # onto the hip case, top and bottom
    kt = KZ + W / 2 + c
    p = p.union(box(XAD1, XAD1 + TAB, -12, 12, kt, kt + TA)).union(box(XAD1, XAD1 + TAB, -12, 12, 2 * KZ - kt - TA, 2 * KZ - kt))   # onto the knee case
    p = p.cut(rbox(XAD0 - 1, XAD1 + 1, -6, 6, KZ - 6, KZ + 6, 2.0, "|X"))                                            # the hip -> knee lead passes
    for y in (-6.0, 6.0):                                                  # ASSUMED: screws through the tabs into the two cases
        p = p.cut(zc(XAD0 - 7.0, y, 1.15, z0 - 1, z1 + 1))
        p = p.cut(zc(XAD1 + 7.5, y, 1.15, kt - 1, kt + TA + 1)).cut(zc(XAD1 + 7.5, y, 1.15, 2 * KZ - kt - TA - 1, 2 * KZ - kt + 1))
    return p

def link():                          # the thigh, thigh frame: a fork on the knee servo's discs and a fork on the foot servo's
    k = None
    for y0, y1 in ((PY0, PY1), (-PY1, -PY0)):
        s = yc(0, 0, 11.0, y0, y1).union(yc(FEM, 0, 11.0, y0, y1)).union(box(0, FEM, y0, y1, -11, 11))
        s = s.cut(rbox(14.0, WEB0 - 3.0, y0 - 1, y1 + 1, -6.5, 6.5, 3.0, "|Y"))                                       # lightening window
        s = disc_holes_y(disc_holes_y(s, 0, 0, y0 - 1, y1 + 1), FEM, 0, y0 - 1, y1 + 1)
        k = s if k is None else k.union(s)
    web = box(WEB0, WEB1, -PY1, PY1, WEBV[0], WEBV[1]).cut(rbox(WEB0 - 1, WEB1 + 1, -9, 9, 1.5, 7.5, 2.5, "|X"))        # the knee -> foot lead passes
    return k.union(web)

def shin():                          # foot piece, shin frame (round 1 leg_servo_as_link, unchanged)
    top = SZ0 + CUP_F + CUP_H
    s = rbox(-WX, WX, -WY, WY, SZ0, top, 3.0)
    s = s.cut(box(-W / 2 - c, W / 2 + c, -HY - c, HY + c, SZ0 + CUP_F, top + 1))
    s = s.cut(box(-W / 2 - c, W / 2 + c, -WY - 1, WY + 1, SZ0 + CUP_F + LIP, top + 1))
    taper = cq.Workplane("XY").workplane(offset=CZ1).rect(2 * COL, 2 * COL).workplane(offset=SZ0 - CZ1).rect(2 * WX, 2 * WY).loft()
    s = s.union(taper).union(box(-COL, COL, -COL, COL, CZ0, CZ1)).union(zc(0, 0, 5.5, -TIB + 6.0, CZ0))
    for y in (-8.0, 8.0):                                                  # ASSUMED: screws through each wall into the servo's case
        s = s.cut(xc(y, SZ0 + CUP_F + 9.0, 1.15, -WX - 1, WX + 1))
    zl = (RZ0 + RZ1) / 2                                                   # tool lock: M3 through the rail, captive nut slid in from the side
    return s.cut(xc(0, zl, 1.7, -2, COL + 1)).cut(box(1.5, 4.2, -COL - 1, 2.9, zl - 2.9, zl + 2.9))

def rail_shin():
    zl = (RZ0 + RZ1) / 2
    return cc.dovetail_x(COL, 0, RZ0, RZ1).cut(xc(0, zl, 1.7, COL - 1, COL + RAIL_D + 1))

def boot():
    f = -TIB
    return zc(0, 0, TIP, f + TIP, f + 17.0).union(cq.Workplane("XY").sphere(TIP).translate((0, 0, f + TIP))).cut(zc(0, 0, 5.7, f + 6.0, f + 18.0))

def lobes():                         # NOT a part: two pads standing for the plates, for the one-leg picture
    return zc(0, 0, LOBE, ZP1, TOP).union(zc(0, 0, LOBE, BELLY, ZP0))

# ---------------------------------------------------------------- chassis (robot axes, z as in the leg frame)
def outline(z0, z1):
    p = rbox(-XE, XE, -YE, YE, z0, z1, LOBE)
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * SC_Y, sy * (YE + 8.0)))
        p = p.cut(rbox(-SC_X, SC_X, y0, y1, z0 - 1, z1 + 1, 6.0))
    return p

def hip_holes(p, z0, z1):
    for sx in (1.0, -1.0):
        for sy in (1.0, -1.0):
            p = p.cut(zc(sx * XH, sy * YH, 4.0, z0, z1))
            for k in range(4):
                t = math.radians(45 + 90 * k)
                p = p.cut(zc(sx * XH + 7 * math.cos(t), sy * YH + 7 * math.sin(t), 1.15, z0, z1))
    return p

def pan():                           # bottom plate with four board posts and the nose block
    p = outline(BELLY, ZP0)
    for x, y in BOLTS:
        p = p.union(zc(x, y, SR, ZP0, BZ))
    p = p.union(rbox(NX0, NX, -NW, NW, BELLY, ZP1, 2.0))
    p = p.union(box(NX, NX + RAIL_D, -RAIL_F / 2, RAIL_F / 2, BELLY, BELLY + 3.5))               # stop under the nose rail
    p = hip_holes(p, BELLY - 1, ZP0 + 1)
    for x, y in BOLTS:
        p = p.cut(zc(x, y, 1.7, BELLY - 1, BZ + 1)).cut(cq.Workplane("XY").polygon(6, 6.5).extrude(2.6).translate((x, y, BELLY)))   # captive nut, flush in the belly
    for x, y in NBOLT:
        p = p.cut(zc(x, y, 1.7, BELLY - 1, ZP1 + 1)).cut(cq.Workplane("XY").polygon(6, 6.5).extrude(2.6).translate((x, y, BELLY)))
    p = p.cut(xc(0, ZL, 1.7, NX0 + 1.5, NX + 1)).cut(box(NX - 4.7, NX - 2.0, -2.9, 2.9, ZL - 2.9, ZP1 + 1))   # nose rail lock: M3 from the front, nut slot from above
    return p

def rail_nose():
    return cc.dovetail_x(NX, 0, BELLY + 3.5, ZP1).cut(xc(0, ZL, 1.7, NX - 1, NX + RAIL_D + 1))

def lid():                           # top plate with four posts down to the second board, and a window over the boards
    p = outline(ZP1, TOP)
    for x, y in BOLTS:
        p = p.union(zc(x, y, SR, B2Z + 1.6, ZP1))
    p = p.cut(rbox(-WIN[0], WIN[0], -WIN[1], WIN[1], ZP1 - 1, TOP + 1, 5.0))
    p = hip_holes(p, ZP1 - 1, TOP + 1)
    for x, y in BOLTS + NBOLT:
        z0 = B2Z + 1.6 if (x, y) in BOLTS else ZP1
        p = p.cut(zc(x, y, 1.7, z0 - 1, TOP + 1)).cut(cq.Workplane("XY").add(cq.Solid.makeCone(1.6, 3.2, 1.7, pnt=cq.Vector(x, y, TOP - 1.7))))   # countersunk, flush
    return p

def tubes():                         # four plain tubes between the boards
    s = None
    for x, y in BOLTS:
        t = zc(x, y, SR, BZ + 1.6, B2Z).cut(zc(x, y, 1.7, BZ, B2Z + 1))
        s = t if s is None else s.union(t)
    return s

def board(z):
    bl, bw, hx, hy = BOARD
    b = box(-bl / 2, bl / 2, -bw / 2, bw / 2, z, z + 1.6)
    for x, y in BOLTS:
        b = b.cut(zc(x, y, 1.6, z - 1, z + 3))
    return b

def bolts():                         # not printed: six M3 from the top plate to captive nuts in the belly
    s = None
    for x, y in BOLTS + NBOLT:
        t = zc(x, y, 1.45, BELLY + 0.3, TOP).union(cq.Workplane("XY").add(cq.Solid.makeCone(1.5, 3.1, 1.6, pnt=cq.Vector(x, y, TOP - 1.6))))
        s = t if s is None else s.union(t)
    return s

def lead_mesh():                     # hip lead, leg frame of a leg in the drawn pose: socket -> flank -> tie on the end face -> free loop -> board
    pts = [(24.0, -W / 2 - 0.5, 9.0), (18.0, -W / 2 - 1.8, 8.0), (-4.0, -W / 2 - 1.8, 7.0), (-OFF - 1.0, -W / 2 - 1.5, 7.0), (-OFF - 2.0, -5.0, 7.0), tuple(LEAD_P),
           (-OFF - 4.5, 4.0, 11.0), (-21.0, 4.5, 15.0), (-27.5, 1.0, 11.0), tuple(LEAD_Q)]
    return lc.tube_mesh(pts, 1.5)

# ---------------------------------------------------------------- assembly
G_FIX = ("horn_hip",)                                # bolted to the plates
G_HIP = ("hip", "coxa", "knee")                      # turn with the hip: hip case, adapter, knee case
G_THIGH = ("link", "horn_knee", "horn_foot")         # turn with the knee
G_SHIN = ("foot", "shin", "rail_shin", "boot")       # turn with the ankle
LEG = G_FIX + G_HIP + G_THIGH + G_SHIN
MOVING = G_HIP + G_THIGH + G_SHIN
CHASSIS = ("pan", "rail_nose", "lid", "tubes", "board", "board2", "bolts")
COLOURS = dict(cc.COLOURS, pan=cc.COLOURS["tub"], lid=cc.COLOURS["deck"], tubes="#5f7896", board2="#2c6b47", bolts="#c4c7cb", lead="#c7541e",
               lobes=cc.COLOURS["deck"])
lc.ROUGH.update(bolts=0.15, board2=0.3, lead=0.35)

def parts():
    """Every solid in its own frame: name -> (frame, solid)"""
    g, gs = cc.gripper().translate((NX - cc.NX, 0, 0)), cc.gripper_servo().translate((NX - cc.NX, 0, 0))
    return dict(horn_hip=("leg", cc.horns()[0]), hip=("leg", servo_hip()), coxa=("leg", adapter()), knee=("leg", servo_knee()), lobes=("leg", lobes()),
                link=("thigh", link()), horn_knee=("thigh", discs(0, 0)), horn_foot=("thigh", discs(FEM, 0)),
                foot=("shin", cc.servo_side(0.0, 0.0)), shin=("shin", shin()), rail_shin=("shin", rail_shin()), boot=("shin", boot()),
                pan=("robot", pan()), rail_nose=("robot", rail_nose()), lid=("robot", lid()), tubes=("robot", tubes()), board=("robot", board(BZ)),
                board2=("robot", board(B2Z)), bolts=("robot", bolts()), gripper=("robot", g), gripper_servo=("robot", gs))

def Rz(deg):
    t = math.radians(deg)
    return np.array([[math.cos(t), -math.sin(t), 0, 0], [math.sin(t), math.cos(t), 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.0]])

def Ry(deg):
    t = math.radians(deg)
    return np.array([[math.cos(t), 0, math.sin(t), 0], [0, 1, 0, 0], [-math.sin(t), 0, math.cos(t), 0], [0, 0, 0, 1.0]])

def Tr(x, y, z):
    M = np.eye(4)
    M[:3, 3] = (x, y, z)
    return M

def KM(a):                           # thigh frame -> leg frame
    return Tr(COXA, 0, KZ) @ Ry(-a)

def SM(a, b):                        # shin frame -> leg frame
    x, z = knee_xy(a)
    return Tr(x, 0, z) @ Ry(-b)

def frame_m(frame, a, b):
    return np.eye(4) if frame == "leg" else KM(a) if frame == "thigh" else SM(a, b)

def leg_frames(theta=SPLAY, d=(0.0, 0.0, 0.0)):
    return [(f"{fr} {side}", Tr(d[0] + sx * XH, d[1] + sy * YH, d[2]) @ np.diag([sx, sy, 1.0, 1.0]) @ Rz(theta))
            for sx, fr in ((1.0, "front"), (-1.0, "rear")) for sy, side in ((1.0, "left"), (-1.0, "right"))]

def leg_items(P, a=A, b=B, d=None, names=LEG, lead=True, skip=()):
    d = (0.0, 0.0, -floor_z(a, b)) if d is None else d
    items = []
    for name, M in leg_frames(SPLAY, d):
        if name in skip:
            continue
        items += [(n, M @ frame_m(P[n][0], a, b)) for n in names]
        if lead:
            items.append(("lead", M))
    return items

def mesh(sol, tol=0.03, ang=0.15):
    vs, ts = sol.val().tessellate(tol, ang)
    return np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts)

def mv(M, pts):
    return pts @ M[:3, :3].T + M[:3, 3]

# ---------------------------------------------------------------- solids in a pose, for the clash checks
def in_leg(P, n, a=A, b=B):
    frame, sol = P[n]
    if frame == "thigh":
        return sol.rotate((0, 0, 0), (0, 1, 0), -a).translate((COXA, 0, KZ))
    if frame == "shin":
        x, z = knee_xy(a)
        return sol.rotate((0, 0, 0), (0, 1, 0), -b).translate((x, 0, z))
    return sol

def on_robot(sol, theta=SPLAY, sx=1, sy=1):
    p = sol.rotate((0, 0, 0), (0, 0, 1), theta).translate((XH, YH, 0))
    if sy < 0:
        p = p.mirror("XZ")
    if sx < 0:
        p = p.mirror("YZ")
    return p

def to_leg_frame(sol):               # a chassis solid seen from the front left leg in the drawn pose
    return sol.translate((-XH, -YH, 0)).rotate((0, 0, 0), (0, 0, 1), -SPLAY)

def bb(sol):
    v = sol.val().BoundingBox()
    return (v.xmin, v.xmax, v.ymin, v.ymax, v.zmin, v.zmax)

def apart(p, q):
    return p[1] < q[0] or q[1] < p[0] or p[3] < q[2] or q[3] < p[2] or p[5] < q[4] or q[5] < p[4]

def vol(a, b):
    try:
        return a.intersect(b).val().Volume()
    except Exception:
        return 0.0

def static(d):
    return {n: (s, bb(s)) for n, s in d.items()}

def hits(moving, fixed, lim=0.5, first=True):
    out = []
    for a, sa in moving.items():
        ba = bb(sa)
        for b, (sb, bbx) in fixed.items():
            if not apart(ba, bbx) and vol(sa, sb) > lim:
                out.append(f"{a}/{b}")
                if first:
                    return out
    return out

def clear_range(test, start, lo, hi, step=5.0):
    """Walk out from `start` both ways until test(angle) names a clash; edges refined to 1 deg. -> (lo, why, hi, why)"""
    res = []
    for sgn, end in ((-1.0, lo), (1.0, hi)):
        t, why = start, None
        while sgn * (end - t) > 0:
            why = test(t + sgn * step)
            if why:
                break
            t += sgn * step
        if why:
            for _ in range(int(step) - 1):
                w = test(t + sgn)
                if w:
                    why = w
                    break
                t += sgn
        res += [t, ", ".join(why) if why else "end of the sweep"]
    return res

class Checker:
    def __init__(self, P):
        self.P = P
        body = {n: P[n][1] for n in ("pan", "rail_nose", "lid", "tubes", "board", "board2")}
        self.body = static(body)
        self.body_leg = static({n: to_leg_frame(s) for n, s in body.items()})
        self.hipg = static({n: P[n][1] for n in G_HIP + G_FIX})
        self.tools = static({n: P[n][1] for n in ("gripper", "gripper_servo")})
        rest = {}
        for key, sx, sy in (("front right", 1, -1), ("rear left", -1, 1)):
            for n in LEG:
                rest[f"{key} {n}"] = on_robot(in_leg(P, n), SPLAY, sx, sy)
        self.rest = static(rest)

    def pose_hits(self, a, b, first=True):
        """One leg at the drawn hip angle, knee a, ankle b: clashes inside the leg and with the chassis."""
        th = {n: in_leg(self.P, n, a, b) for n in G_THIGH}
        sh = {n: in_leg(self.P, n, a, b) for n in G_SHIN}
        out = hits(th, self.hipg, first=first)
        if not out or not first:
            out += hits(sh, self.hipg, first=first)
        if not out or not first:
            out += hits(sh, static(th), first=first)
        if not out or not first:
            out += hits(dict(th, **sh), self.body_leg, first=first)
        return out

    def knee(self):                  # thigh alone: the shin can always be put somewhere, see the ankle range
        return clear_range(lambda a: hits({n: in_leg(self.P, n, a, 0) for n in G_THIGH}, dict(self.hipg, **self.body_leg)), A, -150.0, 150.0)

    def knee_shin_vertical(self):
        return clear_range(lambda a: self.pose_hits(a, 0.0), A, -150.0, 150.0)

    def ankle(self, a=A):
        return clear_range(lambda b: self.pose_hits(a, b), B, -120.0, 120.0)

    def swing(self, names, fixed, lim=120.0):
        def test(s):
            return hits({n: on_robot(in_leg(self.P, n), SPLAY - s) for n in names}, fixed)
        return clear_range(test, 0.0, -lim, lim)

def gripper_fit(P):
    """The baseline leg gripper, unchanged, on this shin. Done in the BASELINE's leg frame: this leg is moved there."""
    import leg_gripper_concept as lg
    D = (cc.XA - XA, 0.0, cc.FLOOR - FLOOR)
    mine = {n: in_leg(P, n).translate(D) for n in ("knee", "coxa", "link", "horn_foot", "foot", "shin", "rail_shin")}
    g = dict(g_servo=lg.servo(), g_base=lg.base(), g_palm=lg.palm())
    a_empty = lg.close_on(g["g_palm"], 30, (g["g_base"], mine["shin"]))
    bad = []
    for a, sa in g.items():
        for b, sb in mine.items():
            if {a, b} == {"g_palm", "shin"}:
                continue
            v = vol(sa, sb)
            if v > 0.3:
                bad.append((a, b, round(v, 1)))
    for ang in range(int(a_empty), int(lg.STOW) + 1, 3):
        f = lg.finger(ang)
        for b, sb in mine.items():
            v = vol(f, sb)
            if v > 0.3:
                bad.append((f"finger at {ang}", b, round(v, 1)))
    return a_empty, bad

def lead_numbers(back, fwd):
    """The tie point on the case's end face against the fixed connector, over the clear hip swing."""
    r = math.hypot(LEAD_P[0], LEAD_P[1])
    d, wrap = {}, []
    for s in range(int(-back), int(fwd) + 1):
        R = Rz(-s)[:3, :3]
        p, n = R @ LEAD_P, R @ np.array([-1.0, 0.0, 0.0])
        d[s] = float(np.linalg.norm(LEAD_Q - p))
        if (LEAD_Q - p)[:2] @ n[:2] < 0:
            wrap.append(s)
    lo, hi = min(d.values()), max(d.values())
    inner = [s for s in wrap if s < 0], [s for s in wrap if s > 0]
    return dict(r=r, arc=r * math.radians(back + fwd), d0=d[0], lo=lo, hi=hi, free=1.15 * hi, slack=1.15 * hi - lo,
                wrap_back=max(inner[0]) if inner[0] else None, wrap_fwd=min(inner[1]) if inner[1] else None)

def search(PTS, ck, mode):
    """Grid search over knee (a) and ankle (b), 1 degree. mode 'crouch': smallest overall height, feet carrying, >= 5 mm
    under the belly and under every bracket, >= 1.5 mm under the foot piece above its tip. mode 'tall': largest belly
    height with the static trot torque of knee and ankle at or under half the rating. Candidates are then tried in
    order with the solid clash check until one is clear."""
    still_lo = BELLY
    still_hi = max(TOP, max(PTS[n][:, 2].max() for n in G_HIP))
    th = np.vstack([PTS[n] for n in G_THIGH])
    sh = np.vstack([PTS[n] for n in G_SHIN if n != "boot"])
    cand = []
    for a in range(-90, 91):
        K = KM(a)
        zt = mv(K, th)[:, 2]
        for b in range(-45, 91):
            S = SM(a, b)
            zs = mv(S, sh)[:, 2]
            floor = floor_z(a, b)
            arm_k = foot_r(a, b) - COXA
            arm_a = (TIB - TIP) * math.sin(math.radians(b))
            tq = (MASS / 2 * abs(arm_k) / 10, MASS / 2 * abs(arm_a) / 10)
            if min(still_lo, zt.min()) < floor + 5.0 or zs.min() < floor + 1.5:
                continue
            top = max(still_hi, zt.max(), zs.max())
            r = dict(a=a, b=b, floor=floor, h=top - floor, belly=still_lo - floor, legtop=max(zt.max(), zs.max()) - floor, tq=tq, reach=foot_r(a, b))
            if mode == "crouch":
                cand.append(((round(top - floor, 1), max(tq), abs(b)), r))
            elif max(tq) <= RATED / 2:
                cand.append(((-round(still_lo - floor, 1), max(tq)), r))
    cand.sort(key=lambda t: t[0])
    tried = 0
    for _, r in cand[:400]:
        tried += 1
        if not ck.pose_hits(r["a"], r["b"]):
            r["tried"] = tried
            return r
    return None

def extent(PTS, items):
    Q = np.vstack([mv(M if np.ndim(M) == 2 else Tr(*M), PTS[n]) for n, M in items if n in PTS])
    return Q.min(0), Q.max(0)

if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 64
    P = parts()
    V = lambda n: P[n][1].val().Volume() / 1000
    M_ = {n: mesh(s) for n, (_, s) in P.items()}
    PTS = {n: v[ConvexHull(v).vertices] for n, (v, _) in M_.items()}
    ck = Checker(P)
    a45 = math.radians(SPLAY)
    R0 = foot_r(A, B)
    fx, fy = XH + R0 * math.cos(a45), YH + R0 * math.sin(a45)
    Z = (0.0, 0.0, -FLOOR)
    body_items = [(n, Z) for n in CHASSIS]
    lo, hi = extent(PTS, body_items + leg_items(P, lead=False))
    clo, chi = extent(PTS, [(n, Z) for n in ("pan", "rail_nose", "lid")])
    llo, lhi = extent(PTS, [(n, frame_m(P[n][0], A, B)) for n in MOVING])
    leg_top = max(mv(frame_m(P[n][0], A, B), PTS[n])[:, 2].max() for n in MOVING) - FLOOR
    print(f"drawn pose: thigh {A:.0f} deg above level, shin vertical, legs turned out {SPLAY:.0f} deg. Hip axes at X +-{XH:.0f}, Y +-{YH:.0f}")
    print(f"hip axis -> knee axis {COXA:.1f} mm (hip case {L - OFF:.1f} + adapter {TA:.0f} + knee servo's short end {OFF:.0f}); knee -> ankle {FEM:.0f}; ankle -> floor {TIB:.0f}"
          f"   [baseline {cc.COXA:.0f} / {cc.FEM:.0f} / {cc.TIB:.0f}]")
    print(f"knee servo on its side: {W:.1f} mm high, knee axis {COXA:.1f} from the hip axis. Standing on end it would be {L:.1f} high with the axis at {XAD1 + c + W / 2:.1f};"
          f" on its side with the shaft at the outer end the axis would be at {XAD1 + c + L - OFF:.1f}")
    print(f"overall standing: {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2] - lo[2]:.0f} mm (length x width x height, no tools)")
    print(f"chassis: {chi[0] - clo[0]:.0f} x {chi[1] - clo[1]:.0f} x {chi[2] - clo[2]:.0f} mm (two plates {2 * XE:.0f} x {2 * YE:.0f}, {ZP1 - ZP0:.0f} mm apart, plus the nose rail)")
    print(f"stance: {2 * fx:.0f} x {2 * fy:.0f} mm (feet apart, length x width)   [baseline 209 x 209]")
    print(f"belly: {BELLY - FLOOR:.0f} mm")
    print(f"body top: {TOP - FLOOR:.0f} mm (top plate; boards are inside: main board top {BZ + 1.6 - FLOOR:.0f}, second board top {B2Z + 1.6 - FLOOR:.0f}, "
          f"{ZP1 - B2Z - 1.6:.1f} mm free above the second board, {B2Z - BZ - 1.6:.0f} mm between the boards)")
    print(f"leg top: {leg_top:.0f} mm (the thigh's ring round the ankle axis)")
    print(f"leg height: {lhi[2] - llo[2]:.0f} mm (one leg's moving parts, drawn pose; the hip case and knee servo are {HC + 2 * (c + TA):.0f} mm over the adapter, the knee servo alone {W:.1f})")
    # ---- weights
    leg_rows = [("adapter", V("coxa")), ("thigh", V("link")), ("foot piece + rail", V("shin") + V("rail_shin"))]
    ch_rows = [("bottom plate + posts + nose + rail", V("pan") + V("rail_nose"), 1), ("top plate + posts", V("lid"), 1), ("board tube", V("tubes") / 4, 4)]
    leg_g = sum(v for _, v in leg_rows) * NYLON
    ch_g = sum(v * k for _, v, k in ch_rows) * NYLON
    for n, v in leg_rows:
        print(f"  {n:34s} {v * NYLON:5.1f} g (x4)")
    for n, v, k in ch_rows:
        print(f"  {n:34s} {v * NYLON:5.1f} g (x{k})")
    vb = lambda f: f().val().Volume() / 1000 * NYLON
    b_leg = vb(cc.coxa) + vb(cc.link) + vb(cc.shin) + vb(cc.rail_shin)
    b_ch = vb(cc.tub) + vb(cc.rail_nose) + vb(cc.deck)
    total, b_total = 4 * leg_g + ch_g, 4 * b_leg + b_ch
    print(f"printed: {total:.0f} g solid nylon in {12 + sum(k for _, _, k in ch_rows)} pieces, whole robot; {leg_g:.1f} g in 3 pieces per leg; chassis {ch_g:.0f} g in {sum(k for _, _, k in ch_rows)} pieces")
    print(f"  baseline, recomputed here: {b_total:.0f} g in 14 pieces ({b_leg:.1f} g per leg, chassis {b_ch:.0f} g). SAVED: {b_total - total:.0f} g "
          f"({4 * (b_leg - leg_g):.0f} g in the legs, {b_ch - ch_g:.0f} g in the chassis). The adapter is {V('coxa') * NYLON:.1f} g against the baseline hip bracket's {vb(cc.coxa):.1f} g")
    print(f"  12 servos {12 * cc.SERVO_G:.0f} g")
    # ---- clashes in the drawn pose
    bad = ck.pose_hits(A, B, first=False)
    legs = {(sx, sy): {n: on_robot(in_leg(P, n), SPLAY, sx, sy) for n in LEG} for sx in (1, -1) for sy in (1, -1)}
    for k, leg in legs.items():
        bad += [f"{h} {k}" for h in hits({n: s for n, s in leg.items() if n != "horn_hip"}, ck.body, first=False)]
    keys = list(legs)
    for i, ka in enumerate(keys):
        for kb in keys[i + 1:]:
            bad += [f"{h} {ka}{kb}" for h in hits(legs[ka], static(legs[kb]), first=False)]
    names = ("pan", "lid", "tubes", "board", "board2", "gripper", "gripper_servo")
    for i, na in enumerate(names):
        bad += hits({na: P[na][1]}, static({nb: P[nb][1] for nb in names[i + 1:]}), first=False)
    bad += hits({n: P[n][1] for n in ("gripper", "gripper_servo")}, static(legs[(1, 1)]), first=False)
    print("clashes in the drawn pose (inside a leg, four legs against the chassis and each other, chassis parts, nose gripper):", bad if bad else "none")
    # ---- ranges
    k0, kw0, k1, kw1 = ck.knee()
    v0, vw0, v1, vw1 = ck.knee_shin_vertical()
    print(f"knee range: {k0:.0f} to {k1:+.0f} deg from level ({k1 - k0:.0f} deg), thigh alone at the drawn hip angle. Stops: {kw0} / {kw1}")
    print(f"  with the shin kept vertical: {v0:.0f} to {v1:+.0f} deg. Stops: {vw0} / {vw1}")
    b0, bw0, b1, bw1 = ck.ankle()
    print(f"ankle range: {b0:.0f} to {b1:+.0f} deg out from vertical at the drawn knee angle ({b1 - b0:.0f} deg). Stops: {bw0} / {bw1}")
    for a in (-30, 0):
        t0, tw0, t1, tw1 = ck.ankle(a)
        print(f"  at knee {a:+d}: {t0:.0f} to {t1:+.0f} deg. Stops: {tw0} / {tw1}")
    s0, sw0, s1, sw1 = ck.swing(MOVING, dict(ck.body, **ck.rest))
    print(f"hip swing: {s1:.0f} deg forward, {-s0:.0f} deg backward for the front left leg from the drawn pose, whole leg against chassis, boards and the two neighbour legs at rest."
          f" Stops: forward {sw1}; backward {sw0}")
    c0, cw0, c1, cw1 = ck.swing(G_HIP, ck.body)
    print(f"  hip case + adapter + knee servo alone against plates, posts, tubes, nose and boards: {c1:.0f} forward, {-c0:.0f} backward. Stops: forward {cw1}; backward {cw0}")
    h0, hw0, h1, hw1 = ck.swing(("hip",), ck.body)
    print(f"  hip case alone: {h1:.0f} forward, {-h0:.0f} backward. Stops: forward {hw1}; backward {hw0}")
    g0, gw0, g1, gw1 = ck.swing(MOVING, ck.tools)
    print(f"  with the example gripper on the nose rail: {g1:.0f} forward. Stop: {gw1}")
    print(f"  the case's short end sweeps {math.hypot(OFF, W / 2):.1f} mm; nearest board edge {YH - BOARD[1] / 2:.0f} mm and nearest board tube {math.hypot(XH - BOLTS[0][0], YH - BOLTS[0][1]) - SR:.1f} mm from the hip axis")
    ld = lead_numbers(min(-s0, 120), min(s1, 120))
    print(f"hip lead: tied to the case's inner end face {ld['r']:.0f} mm from the hip axis; over the clear swing that point travels {ld['arc']:.0f} mm of arc. "
          f"Distance to the board connector {ld['d0']:.0f} mm in the drawn pose, {ld['lo']:.0f} to {ld['hi']:.0f} over the swing: free lead {ld['free']:.0f} mm, "
          f"up to {ld['slack']:.0f} mm of slack to park in the {YH - BOARD[1] / 2 - math.hypot(OFF, W / 2):.1f} mm gap beside the boards (slack and pinching NOT modelled)")
    print(f"  the lead bends, it is not twisted. It starts to lie round the end face's corner beyond {ld['wrap_fwd']} deg forward / {-ld['wrap_back'] if ld['wrap_back'] is not None else None} deg backward"
          f" (None = never). Flexing leads per leg: 1 at the hip, 1 across knee and ankle; the hip -> knee lead does not move at all")
    # ---- torque, crouch, tall stand
    arm = R0 - COXA
    tq = MASS / 2 * arm / 10
    print(f"knee torque: {MASS / 2:.2f} kg x {arm:.1f} mm = {tq:.2f} kg.cm = {100 * tq / RATED:.0f} % of {RATED:.0f} kg.cm (static trot, drawn pose); ankle about zero, the foot is under the ankle")
    cr = search(PTS, ck, "crouch")
    tl = search(PTS, ck, "tall")
    clo_, chi_ = extent(PTS, body_items + leg_items(P, cr["a"], cr["b"], d=Z, lead=False))
    print(f"lowest crouch: {cr['h']:.0f} mm overall at knee {cr['a']:+d}, ankle {cr['b']:+d} deg (belly {cr['belly']:.0f} mm, leg top {cr['legtop']:.0f} mm, feet {foot_r(cr['a'], cr['b']):.0f} mm from the hip axes, "
          f"robot {chi_[0] - clo_[0]:.0f} x {chi_[1] - clo_[1]:.0f} mm). Trot torque there: knee {cr['tq'][0]:.1f}, ankle {cr['tq'][1]:.1f} kg.cm. "
          f"Found by a 1 deg grid over knee and ankle, then the solid clash check (candidate {cr['tried']} was clear)")
    print(f"tallest stand: belly {tl['belly']:.0f} mm at knee {tl['a']:+d}, ankle {tl['b']:+d} deg (overall {tl['h']:.0f} mm, trot torque knee {tl['tq'][0]:.1f}, ankle {tl['tq'][1]:.1f} kg.cm, limit {RATED / 2:.1f};"
          f" candidate {tl['tried']} was clear)")
    a_empty, gbad = gripper_fit(P)
    print(f"gripper: {'yes, unchanged' if not gbad else 'no: ' + str(gbad)}; the foot piece, rail and tip are the round-1 ones at the baseline's height. Finger closes empty at {a_empty:.0f} deg, checked every 3 deg to stowed")
    if "check" in sys.argv:
        raise SystemExit
    # ---- STEP, each part in its own frame
    os.makedirs(os.path.join(HERE, "step"), exist_ok=True)
    one = zc(0, 0, SR, 0, 22.0).cut(zc(0, 0, 1.7, -1, 23.0))
    for n, sol in (("adapter", P["coxa"][1]), ("thigh", P["link"][1]), ("foot_piece", P["shin"][1].union(P["rail_shin"][1])),
                   ("bottom_plate", P["pan"][1].union(P["rail_nose"][1])), ("top_plate", P["lid"][1]), ("board_tube", one)):
        cq.exporters.export(sol, os.path.join(HERE, "step", f"{SLUG}_{n}.step"))
    # ---- meshes
    files = {}
    for n, (v, f) in M_.items():
        files[n] = os.path.join(TMP, f"sh_{n}.ply")
        lc.write_flat(files[n], v, f)
    files["lead"] = os.path.join(TMP, "sh_lead.ply")
    lc.write_flat(files["lead"], *lead_mesh())

    def at(target, d, dist):
        d = np.asarray(d, float)
        return tuple(np.asarray(target, float) + dist * d / np.linalg.norm(d))
    # 1: whole robot
    t = (8, 0, 40)
    r1 = lc.shot("sh_1.png", files, body_items + [("gripper", Z), ("gripper_servo", Z)] + leg_items(P), cam=at(t, (0.74, 0.50, 0.46), 1040), target=t, fov=24,
                 colours=COLOURS, floor=0.0, spp=spp)
    # 2: from the front, standing (left) and lowest crouch (right)
    w_st, w_cr, gap = hi[1] - lo[1], chi_[1] - clo_[1], 50.0             # seen from the front, +Y is on the right of the picture
    y_st, y_cr = -(w_st + gap + w_cr) / 2 + w_st / 2, (w_st + gap + w_cr) / 2 - w_cr / 2
    st = [(n, (0.0, y_st, -FLOOR)) for n in CHASSIS] + leg_items(P, d=(0.0, y_st, -FLOOR))
    lw = [(n, (0.0, y_cr, -cr["floor"])) for n in CHASSIS] + leg_items(P, cr["a"], cr["b"], d=(0.0, y_cr, -cr["floor"]))
    t = (0, 0, 40)
    r2 = lc.shot("sh_2.png", files, st + lw, cam=at(t, (1.0, 0.0, 0.27), 2000), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    # 3: one leg, with pads standing for the plates
    t = (62, 0, -2)
    one_leg = [(n, frame_m(P[n][0], A, B)) for n in LEG] + [("lobes", None), ("lead", None)]
    r3 = lc.shot("sh_3.png", files, one_leg, cam=at(t, (0.40, -0.72, 0.58), 640), target=t, fov=24, colours=COLOURS, ghost=("lobes",), floor=FLOOR, spp=spp)
    # 4: chassis and the front right leg pulled apart (that leg's axis lies across this view)
    lift = lambda n, dz: (n, (0.0, 0.0, -FLOOR + dz))
    ex = [lift("pan", 0), lift("rail_nose", 0), lift("board", 0), lift("tubes", 0), lift("board2", 0), lift("bolts", 78), lift("lid", 62)]
    ex += leg_items(P, skip=("front right",))
    Mfl = leg_frames(SPLAY, Z)[1][1]
    pull = dict(horn_hip=(0, 0), hip=(0, 0), coxa=(22, 0), knee=(44, 0), horn_knee=(44, 0), link=(56, 56), horn_foot=(56, 56), foot=(100, 12), shin=(100, -12),
                rail_shin=(100, -12), boot=(100, -28))
    ex += [(n, Mfl @ Tr(dx, 0, dz) @ frame_m(P[n][0], A, B)) for n, (dx, dz) in pull.items()] + [("lead", Mfl)]
    t = (20, -45, 50)
    r4 = lc.shot("sh_4.png", files, ex, cam=at(t, (0.74, 0.50, 0.46), 1400), target=t, fov=24, colours=COLOURS, floor=-30.0, spp=spp)
    lc.sheet(os.path.join(HERE, f"{SLUG}.png"), "Round 2: the hip servo swings with the leg. Its two discs are bolted to two plates; its case is the first link",
             [f"No hip bracket: a {V('coxa') * NYLON:.0f} g adapter joins the knee servo to the hip servo's case. Printed {total:.0f} g in 18 pieces (baseline {b_total:.0f} g in 14). "
              f"Standing {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2] - lo[2]:.0f} mm, feet {2 * fx:.0f} x {2 * fy:.0f} apart, belly {BELLY - FLOOR:.0f} mm.",
              f"Both boards sit between the plates. Hip swing {s1:.0f} deg forward, {-s0:.0f} back; knee {k0:.0f} to {k1:+.0f}; ankle {b0:.0f} to {b1:+.0f} deg from vertical. "
              f"Case sizes, sockets and screw positions are assumed; only the hip lead is drawn."],
             [(r1, f"Whole robot, review colours, example gripper on the nose rail\nChassis {chi[0] - clo[0]:.0f} x {chi[1] - clo[1]:.0f} x {chi[2] - clo[2]:.0f} mm: two plates, the boards between them, seen through the window."),
              (r2, f"From the front: standing {hi[2] - lo[2]:.0f} mm (left), lowest crouch {cr['h']:.0f} mm (right)\nCrouch: knee {cr['a']:+d}, shin {cr['b']:+d} deg out, belly {cr['belly']:.0f} mm, still on its four feet."),
              (r3, "One leg. Hip: shaft vertical, case flat, long end out. Knee: on its side, shaft\nacross at the inner end, nested in the thigh. Foot: on end, long end down. Lead in orange."),
              (r4, "Chassis and the front right leg pulled apart\nPlates, nose and boards on tubes; hip case, adapter, knee servo, thigh, foot servo and foot piece.")],
             [("bottom plate", COLOURS["pan"]), ("top plate", COLOURS["lid"]), ("board tubes", COLOURS["tubes"]), ("adapter", COLOURS["coxa"]), ("thigh", COLOURS["link"]),
              ("foot piece", COLOURS["shin"]), ("tool rails", COLOURS["rail_nose"]), ("example tool", COLOURS["gripper"]), ("servos", COLOURS["hip"]),
              ("servo discs", COLOURS["horn_hip"]), ("boards", COLOURS["board"]), ("hip lead", COLOURS["lead"])], cols=2)
    print("sheet written")
