"""Print set "low_drawer_mg92b" (2026-12-23): the r4_low_drawer dustpan robot redrawn round the MG92B micro servo.

Idea kept: the robot sits on its belly, the drawer's lip lies on the floor like a dustpan, the front left leg sweeps bricks in with a
blade that is also the drawer's door, and the leg takes and leaves that blade by itself (tongue pointing up, socket on the shin).
What changes in kind, because the servo has ears and ONE shaft:
  hip     servo stands in a cradle that is part of the pan, shaft up, held by its two ears on two bosses (M2 x 12 down, nut in a slot).
          Far side: a printed 6 mm stub under the coxa's lower arm turns in a hole in the pan's floor tab, in line with the shaft,
          directly under the servo. The coxa's top is a separate cap (femur-plate fit: arm pocket 2.15 deep, 0.30 clearance).
  knee    servo lies flat in a cage that is part of the coxa (ring behind the ears, M2 x 12, nut pressed in behind the ring).
          Far side: the cage has a wall behind the servo's bottom with a 7 mm boss on the knee axis; the thigh's far plate turns
          on that boss, kept by an M3 x 6 screw and a 9 mm washer that clamp on the boss (nut captive behind the wall).
  ankle   the same cage is part of the thigh; the shin's fork turns on the horn and on the boss.
  horn    stock single-arm horn, in an arm-shaped pocket on the OUTER face of the fork plate (the horn goes on last, from outside).
Frames: chassis X forward, Y left, z = 0 = belly underside (= the floor when the robot sits). Leg frame: hip axis = z, x outward.
Thigh / shin local frames: origin on the knee / ankle axis, x along the link, y = leg y (horn side +), z across.
Angles: theta hip (0 = straight ahead, 90 = straight out, -90 = across the front), alpha thigh above level, beta shin leaning out
from plumb (90 = level). Left-hand parts are modelled; right-hand parts are their mirror images (the servo is symmetric about its
long mid-plane, so a mirrored bracket takes a real servo turned over).
Run: SHELL_TMP=<tmp> uv run -q --with cadquery --with mitsuba --with numpy --with scipy --with pillow python low_drawer_mg92b.py check | export | <spp>"""
import sys, os, math
import numpy as np
import cadquery as cq
from scipy.spatial import ConvexHull
from OCP.gp import gp_Trsf
HERE = os.path.dirname(os.path.abspath(__file__))
MECH = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
OUT = os.path.join(MECH, "print_sets", "low_drawer_mg92b")
TMP = os.environ.get("SHELL_TMP", "/tmp")
sys.path.insert(0, os.path.join(MECH, "variants_2026-12-22"))
import r4_common as r4
sys.path.insert(0, HERE)
import types
import tools6 as t6                  # the six tools of 2026-12-24 (same file in the three low_drawer sets)

# ---------------------------------------------------------------- MG92B, measured by the owner (hip_bracket.py, femur_plate/gen_plate.py)
SL, SW, SH = 22.5, 12.0, 25.0        # body length, thickness, bottom to case top
EO, EAR_T, EAR_DROP = 4.25, 2.0, 2.5 # ear past each end, ear thickness, ear top below the case top
HOLE_A, HOLE_B = -20.25, 7.75        # ear holes along the body, from the shaft (28 apart)
OFF = 5.0                            # shaft from the nearer end
TOWER_R, TOWER_H, SPL_R, SPL_TOP = 5.9, 4.0, 2.4, 9.0
HUB_R, HUB_H, ARM_T, HORN_LEN, ROOT_W, TIP_W, HUB_PROUD = 3.5, 5.0, 2.0, 16.5, 6.0, 3.5, 0.5
HUB_Z0 = SPL_TOP + 0.3 - HUB_H       # ASSUMED: the hub's outer face ends 0.3 above the spline tip -> hub 4.3 .. 9.3 above the case top
ARM_Z0 = HUB_Z0 + HUB_H - HUB_PROUD - ARM_T          # horn arm 6.8 .. 8.8 above the case top
HEAD_H = 1.5                         # ASSUMED: horn screw head height
BOSS2 = (-9.0, 0.0, 2.6)             # ASSUMED: the second gear's bump on the case top (x from, x to, half width), as high as the tower
SERVO_G, STALL = 13.8, 2.5           # g; kg.cm ("about 2-3" in the brief: 2.5 taken, 2.0 also printed)
FIT = 0.30                           # horn pocket clearance per side (the owner's rev C / rev D femur print fitted at 0.30)
c = 0.3                              # clearance to a servo case
M2, M25, M3 = 1.2, 1.45, 1.7         # clearance hole radii (2.4 / 2.9 / 3.4)
NYLON, TPU = 1.01, 1.20
BOARDS_G = r4.BOARDS_G               # both boards, ASSUMED 60 g
# ---------------------------------------------------------------- hip
XH, YH = 89.5, 70.0                  # hip axes
TAB_T = 1.6                          # pan floor and the tab under each hip
LA0, LA1 = 1.9, 4.3                  # coxa lower arm (0.3 above the tab)
SBOT = LA1 + c                       # hip servo bottom 4.6
ZCT = SBOT + SH                      # hip case top 29.6
EARZ = ZCT - EAR_DROP - EAR_T        # underside of the hip servo's ears = top of the cradle 25.1
CAPZ0 = ZCT + ARM_Z0 - 0.15          # cap underside 36.25
CAPZ1 = CAPZ0 + 3.2                  # cap top 39.45
ZTOP = ZCT + HUB_Z0 + HUB_H + HEAD_H # hip horn screw head: the highest point of the robot
WX0, WX1 = 13.0, 15.0                # coxa back wall (the cradle's front boss stays inside 12.5)
STUB_R = 3.0
# ---------------------------------------------------------------- knee / ankle cage and fork
YT = SH / 2                          # case top of a lying servo, leg y (the case is centred on the leg)
RY1 = YT - EAR_DROP - EAR_T          # ring face the ears sit on, 8.0
RY0 = RY1 - 3.4                      # ring back, 4.6 (1.7 nut pocket + 1.7)
FW1 = -YT - c                        # far wall behind the servo bottom, inner face -12.8
FW0 = FW1 - 3.4                      # outer face -16.2
BOSS_Y = FW0 - 1.9                   # boss end -18.1
CH = SW / 2 + c + 1.6                # half height of a cage, 7.9
HP0 = YT + TOWER_H + c               # fork horn plate, inner face 16.8
HP1 = YT + ARM_Z0 + ARM_T + 0.15     # outer face 21.45 (pocket floor 0.15 under the arm)
FP1, FP0 = FW0 - 0.4, FW0 - 2.8      # fork far plate -16.6 .. -19.0
RB0, RB1 = 13.5, 16.1                # fork bridge, from the joint axis (the cage's outer end stays inside 13.0)
COXA = WX1 + 23.0                    # hip axis -> knee axis 38
FEM = 41.0                           # knee axis -> ankle axis (the ankle servo's ear must pass the knee horn plate on its way in)
TIB = 45.0                           # ankle axis -> tip of the rubber foot
KZ = 24.5                            # knee axis above the belly
# ---------------------------------------------------------------- chassis
XF = 66.0                            # drawer mouth
XR = -67.0                           # back of the pan
WT = 1.6                             # pan walls
YW1 = 52.5; YW0 = YW1 - WT           # side wall
XC0, XC1 = -3.5, -1.9                # cross wall between boards and drawer
ZW = 35.8                            # top of the pan walls = lid underside
LID_T = 2.0
XBD = (XR + WT + XC0) / 2            # boards' centre
PZ = TAB_T + 5.0                     # main board underside (ASSUMED 5 mm for parts under it)
BZ1 = PZ; BZ2 = BZ1 + 1.6 + 22.0     # boards (22 mm pillars as on rev E)
POSTS = [(XBD + sx * 26.0, sy * 46.0) for sx in (1, -1) for sy in (1, -1)]
LIDSCR = [(sx * 56.0, sy * 56.4) for sx in (1, -1) for sy in (1, -1)]
# ---------------------------------------------------------------- drawer
DX0 = XC1 + 0.4
DWY = YW0 - 0.3                      # outer half width 50.6
DYI = DWY - 1.6                      # inner half width 49.0
DZ0 = TAB_T + 0.2                    # drawer floor underside
ZDF = DZ0 + 1.6                      # drawer inner floor 3.4
DTOP = ZW - 0.5
HDZ = 29.5                           # header underside
LIP = 9.0
PEG = (61.0, 0.0)
# ---------------------------------------------------------------- sweeper = door (drawn closed)
TH_P, AL_P, BE_W = -90.0, -9.0, 90.0 # leg pose with the door closed: hip, thigh, shin level
BX0, BX1 = XF - 3.6, XF - 1.6        # blade
BY = DYI - 1.7                       # blade half length
BZB, BZT = ZDF + 0.1, HDZ - 0.3
SK0 = -5.0                           # socket: against the shin stick
SK1 = SK0 - 5.6                      # socket mouth face
UC = 24.0                            # tongue centre along the shin from the ankle axis
RH, FH, DEP = 3.5, 5.5, 3.6          # dovetail: half width at the mouth, at the back, depth
TNG, TAP, GAP, YLEAD = 10.0, 0.20, 0.25, 2.0
VT = 3.0                             # tongue top above the ankle axis (shin level)
LIFT = 12.0
DOWN = ZDF + 0.1 - 0.4               # outside the drawer the blade is carried this much lower (0.4 above the floor)

# ---------------------------------------------------------------- helpers
def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))
def zc(x, y, r, z0, z1): return cq.Workplane("XY").center(x, y).circle(r).extrude(z1 - z0).translate((0, 0, z0))
def yc(x, z, r, y0, y1): return cq.Workplane("XZ").center(x, z).circle(r).extrude(-(y1 - y0)).translate((0, y0, 0))
def xc(y, z, r, x0, x1): return cq.Workplane("YZ").center(y, z).circle(r).extrude(x1 - x0).translate((x0, 0, 0))
def hexz(x, y, af, z0, z1): return cq.Workplane("XY").center(x, y).polygon(6, af / math.cos(math.pi / 6)).extrude(z1 - z0).translate((0, 0, z0))
def hexy(x, z, af, y0, y1): return cq.Workplane("XZ").center(x, z).polygon(6, af / math.cos(math.pi / 6)).extrude(-(y1 - y0)).translate((0, y0, 0))
def prism(pts, z0, z1): return cq.Workplane("XY").polyline(pts).close().extrude(z1 - z0).translate((0, 0, z0))
def prism_y(pts, y0, y1): return cq.Workplane("XZ").polyline(pts).close().extrude(-(y1 - y0)).translate((0, y0, 0))
def Tr(x, y, z): M = np.eye(4); M[:3, 3] = (x, y, z); return M
def Rz(d):
    a = math.radians(d); M = np.eye(4); M[0, 0] = M[1, 1] = math.cos(a); M[0, 1] = -math.sin(a); M[1, 0] = math.sin(a); return M
def Ry(d):                           # pitch: local x -> (cos, 0, sin)
    a = math.radians(d); M = np.eye(4); M[0, 0] = M[2, 2] = math.cos(a); M[0, 2] = -math.sin(a); M[2, 0] = math.sin(a); return M
RY_ = np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0], [0, 0, 0, 1.0]])      # servo frame (shaft z) -> lying (shaft +y)
def tf(sol, M):
    t = gp_Trsf(); t.SetValues(*[float(v) for v in np.asarray(M)[:3].ravel()])
    return cq.Workplane("XY").newObject([sol.val().moved(cq.Location(t))])
def mv(M, P): return P @ np.asarray(M)[:3, :3].T + np.asarray(M)[:3, 3]
def bb(s):
    b = s.val().BoundingBox(); return np.array([b.xmin, b.ymin, b.zmin]), np.array([b.xmax, b.ymax, b.zmax])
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
def keyhole(cl):                     # horn arm outline grown by cl, arm along +x (as femur_plate/gen_plate.py)
    r2 = TIP_W / 2 + cl; d = HORN_LEN + cl - r2; x0 = math.sqrt(HUB_R ** 2 - (ROOT_W / 2) ** 2) - 0.8
    pts = [(x0, -ROOT_W / 2 - cl)] + [(d + r2 * math.cos(a), r2 * math.sin(a)) for a in np.linspace(-math.pi / 2, math.pi / 2, 13)] + [(x0, ROOT_W / 2 + cl)]
    return pts

# ---------------------------------------------------------------- bought parts (for the fit and clash checks)
def servo():                         # shaft = z axis, case top z = 0, long end towards -x
    s = box(OFF - SL, OFF, -SW / 2, SW / 2, -SH, 0).union(box(OFF - SL - EO, OFF + EO, -SW / 2, SW / 2, -EAR_DROP - EAR_T, -EAR_DROP))
    for x in (HOLE_A, HOLE_B): s = s.cut(zc(x, 0, 1.0, -6, 0))
    return s.union(zc(0, 0, TOWER_R, 0, TOWER_H)).union(box(BOSS2[0], BOSS2[1], -BOSS2[2], BOSS2[2], 0, TOWER_H)).union(zc(0, 0, SPL_R, TOWER_H, SPL_TOP))
def ear_screws(n=12.0):              # M2 x 12 pan head, from the shaft side
    p = None
    for x in (HOLE_A, HOLE_B):
        k = zc(x, 0, 0.95, -EAR_DROP - n, -EAR_DROP).union(zc(x, 0, 1.9, -EAR_DROP, -EAR_DROP + 1.6)); p = k if p is None else p.union(k)
    return p
def horn():                          # stock single-arm horn with its screw head, arm along +x
    h = zc(0, 0, HUB_R, HUB_Z0, HUB_Z0 + HUB_H).union(prism(keyhole(0.0), ARM_Z0, ARM_Z0 + ARM_T)).cut(zc(0, 0, SPL_R + 0.05, 0, SPL_TOP + 0.05))
    return h.union(zc(0, 0, 2.3, HUB_Z0 + HUB_H, HUB_Z0 + HUB_H + HEAD_H))
def pivot_screw(xa):                 # M3 x 6 pan head + 9 mm washer on a cage boss (local frame)
    return yc(xa, 0, 4.5, BOSS_Y - 0.8, BOSS_Y).union(yc(xa, 0, 2.8, BOSS_Y - 2.8, BOSS_Y - 0.8)).union(yc(xa, 0, 1.45, BOSS_Y, FW1 - 0.2))

# ---------------------------------------------------------------- printed leg parts
def cage(xa, x0=None):
    """Holder for a lying servo, shaft along +y at (xa, 0), long end towards -x. Ring behind the ears, two rails, far wall with the pivot boss."""
    x0, x1 = (xa - 23.0 if x0 is None else x0), xa + 10.3
    p = box(x0, x1, RY0, RY1, -CH, CH).union(box(x0, x1, FW0, RY1, SW / 2 + c, CH)).union(box(x0, x1, FW0, RY1, -CH, -SW / 2 - c))
    p = p.cut(box(xa + OFF - SL - c, xa + OFF + c, RY0 - 1, RY1 + 1, -SW / 2 - c, SW / 2 + c))                # the servo goes in here, bottom first
    p = p.cut(box(xa + OFF + c, x1 + 1, FW0 - 1, -2.0, -CH - 1, CH + 1))                                      # lead door at the shaft end
    p = p.union(box(x0, xa, FW0, FW1, -CH, CH)).union(yc(xa, 0, 7.5, FW0, FW1))
    p = p.cut(box(xa, xa + 30, -40, 40, -30, 30).cut(yc(xa, 0, 13.0, -41, 41)))                               # outer end inside the fork's bridge
    p = p.union(yc(xa, 0, HUB_R, BOSS_Y, FW0 + 0.1))
    p = p.cut(hexy(xa, 0, 5.7, FW1 - 2.6, FW1 + 0.01)).cut(yc(xa, 0, M3, BOSS_Y - 1, FW1 + 1))                # M3 nut behind the servo bottom
    p = p.cut(box(xa - 15.0, xa - 2.0, -10.0, 2.0, -CH - 1, CH + 1))                                          # windows in both rails: weight, cable ties
    for x in (xa + HOLE_A, xa + HOLE_B):
        p = p.cut(yc(x, 0, M2, RY0 - 1, RY1 + 1)).cut(hexy(x, 0, 4.2, RY0 - 0.01, RY0 + 1.7))                 # M2 nut pressed in behind the ring
    return p

def fork(reach=18.7):
    """Two plates round a joint axis at (0, 0) and the bridge that joins them. Slots let it slide on from outside (towards -x)."""
    hp = box(0, reach, HP0, HP1, -7.5, 7.5).union(yc(0, 0, 7.5, HP0, HP1))
    hp = hp.cut(yc(0, 0, HUB_R + FIT, HP0 - 1, HP1 + 1)).cut(box(-8, 0, HP0 - 1, HP1 + 1, -SPL_R - 0.2, SPL_R + 0.2))
    fp = box(0, RB1, FP0, FP1, -7.5, 7.5).union(yc(0, 0, 7.5, FP0, FP1))
    fp = fp.cut(yc(0, 0, HUB_R + 0.2, FP0 - 1, FP1 + 1)).cut(box(-8, 0, FP0 - 1, FP1 + 1, -HUB_R - 0.2, HUB_R + 0.2))
    fp = fp.cut(yc(0, 0, 4.75, FP0 - 0.01, FP0 + 1.2))                                                        # the washer sits in this recess
    return hp.union(fp).union(box(RB0, RB1, FP0, HP1, -CH, CH)).cut(prism_y(keyhole(FIT), HP1 - (ARM_T + 0.3), HP1 + 0.01))   # arm pocket, open outwards

def coxa():
    p = zc(0, 0, 8.0, LA0, LA1).union(box(0, WX1, -7, 7, LA0, LA1)).union(zc(0, 0, STUB_R, 0.2, LA0 + 0.1))
    p = p.union(box(WX0, WX1 + 0.1, -11.0, 9.5, LA0, CAPZ0)).union(box(10.3, 17.5, -9.5, 9.5, KZ + CH - 0.1, CAPZ0))
    p = p.union(cage(COXA).translate((0, 0, KZ)))
    p = p.cut(box(WX0 - 1, WX1 + 0.2, -9.0, -2.0, KZ - 4, KZ + 4))                                            # lead window (lead leaving the long end)
    for y in (-5.5, 5.5):
        p = p.cut(zc(14.0, y, M2, KZ + CH - 1.4, CAPZ0 + 1)).cut(box(14.0 - 2.15, 17.6, y - 2.15, y + 2.15, CAPZ0 - 3.7, CAPZ0 - 1.8))
    return p

def cap():                           # on the hip horn; two M2 x 8 into the coxa's head
    p = zc(0, 0, 8.5, CAPZ0, CAPZ1).union(box(0, 19.5, -9.5, 9.5, CAPZ0, CAPZ1)).union(box(17.65, 19.5, -9.5, 9.5, CAPZ0 - 3.2, CAPZ0 + 0.1))
    p = p.cut(zc(0, 0, HUB_R + FIT, CAPZ0 - 1, CAPZ1 + 1)).cut(prism(keyhole(FIT), CAPZ0 - 0.01, CAPZ0 + ARM_T + 0.15))
    for y in (-5.5, 5.5): p = p.cut(zc(14.0, y, M2, CAPZ0 - 1, CAPZ1 + 1)).cut(zc(14.0, y, 2.1, CAPZ1 - 1.6, CAPZ1 + 1))
    return p

def thigh():
    return fork().union(cage(FEM, RB1 - 0.1)).cut(box(RB0 - 0.1, RB1 + 0.1, -9.0, -2.0, -4, 4))

def tongue(g=0.0, extra=0.0):
    """Dovetail pointing up (shin level, shin frame): narrow at the socket's mouth, wide inside, both flanks tapering towards the top."""
    def sec(k):
        t = TAP * (k - TNG)
        return [(UC - RH - t - g, SK1 - 0.5), (UC - FH - t - g, SK1 + DEP + g), (UC + FH + t + g, SK1 + DEP + g), (UC + RH + t + g, SK1 - 0.5)]
    p = cq.Workplane("XY", origin=(0, 0, VT - TNG - extra)).polyline(sec(TNG + extra)).close().workplane(offset=TNG + extra + g).polyline(sec(-g)).close().loft(ruled=True)
    if g: return p
    yi, zb = SK1 + DEP, VT - TNG
    return p.cut(cq.Workplane("YZ").polyline([(yi, zb), (yi + 3, zb), (yi + 3, VT + 1), (yi - YLEAD, VT + 1), (yi - YLEAD, VT)]).close().extrude(40).translate((UC - 20, 0, 0)))

def shin(tool=False):
    p = fork().union(box(RB1 - 0.1, 33.0, -5, 5, -5, 5)).union(prism([(RB1 - 0.1, 4.9), (RB1 - 0.1, 19.0), (28.0, 4.9)], -2, 2))
    p = p.union(xc(0, 0, 4.0, 32.9, 41.0)).union(xc(0, 0, 4.5, 39.0, 40.2))
    if not tool: return p.union(prism([(RB1 - 0.1, -4.9), (RB1 - 0.1, -17.0), (28.0, -4.9)], -2, 2))
    return p.union(box(RB1 - 0.1, 32.0, SK1, SK0 + 0.1, -7.5, 8.0).cut(tongue(GAP, 2.0)))

def foot():                          # TPU, pushed over the barbed peg
    return cq.Workplane("YZ").circle(6.5).extrude(11.8).faces(">X").edges().fillet(5.5).translate((33.2, 0, 0)).cut(xc(0, 0, 4.15, 33.0, 41.2)).cut(xc(0, 0, 4.65, 38.9, 40.3))

# ---------------------------------------------------------------- chassis
def pod():
    """Front left hip pod (chassis frame): gusset on the pan wall, cradle for the hip servo, floor tab with the pivot hole, lid post."""
    g = prism([(40.0, YW1 - 0.1), (64.5, YW1 - 0.1), (64.5, 78.3)], 0, 13.0).cut(prism([(50.0, 54.4), (62.5, 54.4), (62.5, 67.6)], TAB_T, 14.0))
    g = g.union(box(64.4, XH + OFF - SL - c, YH - 8.3, YH + 8.3, 0, EARZ))                                   # rear boss
    for sy in (1, -1):
        y0, y1 = sorted((YH + sy * (SW / 2 + c), YH + sy * 8.3))
        g = g.union(box(71.6, XH + OFF + c + 0.1, y0, y1, 6.5, EARZ)).union(box(71.6, 73.5, y0, y1, 0, EARZ))   # cradle walls, clear of the coxa's lower arm
    g = g.union(box(XH + OFF + c, XH + 10.25, YH - 8.3, YH + 8.3, 12.0, EARZ).intersect(zc(XH, YH, 12.5, 0, 40)))   # front boss
    g = g.union(box(64.4, XH, YW1 - 0.1, YH + 10.0, 0, TAB_T)).union(zc(XH, YH, 12.0, 0, TAB_T)).cut(zc(XH, YH, STUB_R + 0.15, -1, TAB_T + 1))
    g = g.cut(box(64.3, XH + OFF - SL, YH - 4.25, YH + 4.25, 3.5, 11.5))                                     # lead tunnel under the rear ear
    g = g.cut(zc(XH + HOLE_A, YH, M2, 14.5, EARZ + 1)).cut(box(XH + HOLE_A - 2.15, XH + OFF - SL, YH - 2.15, YH + 8.4, 17.0, 18.9))
    g = g.cut(zc(XH + HOLE_B, YH, M2, 14.5, EARZ + 1)).cut(box(XH + OFF + c - 0.1, XH + 11, YH - 2.15, YH + 2.15, 17.0, 18.9))
    x, y = LIDSCR[0]
    g = g.union(box(x - 4, x + 4, YW1 - 0.1, y + 4, 0, ZW)).cut(zc(x, y, M3, 22.0, ZW + 1)).cut(box(x - 2.85, x + 2.85, y - 2.85, y + 4.1, 28.0, 30.6))
    return g

def pan():
    p = box(XR, XF, -YW1, YW1, 0, TAB_T).union(box(XR, XR + WT, -YW1, YW1, 0, ZW)).union(box(XC0, XC1, -YW1, YW1, 0, ZW))
    for sy in (1, -1):
        s = lambda a, b: sorted((sy * a, sy * b))
        p = p.union(box(XR, XF, *s(YW0, YW1), 0, ZW))
        p = p.union(box(-40.0, 40.0, *s(YW1 - 0.1, 58.0), 11.4, 13.0)).union(box(-40.0, 40.0, *s(56.4, 58.0), 11.4, 16.0))   # lead gutter along the wall
        p = p.cut(box(-32.0, -18.0, *s(YW0 - 1, YW1 + 1), 14.0, 20.0))                                      # leads into the board bay
        p = p.cut(box(-58.0, -38.0, *s(YW0 - 1, YW1 + 1), 22.0, 30.0)).cut(box(8.0, 34.0, *s(YW0 - 1, YW1 + 1), 22.0, 30.0))   # weight windows
    p = p.cut(box(8.0, 56.0, -40.0, 40.0, -1, TAB_T + 1).edges("|Z").fillet(6.0))                               # the drawer's own floor closes this
    p = p.cut(box(XC0 - 1, XC1 + 1, -40.0, 40.0, 10.0, 30.0).edges("|X").fillet(4.0))
    fl = pod(); fr = fl.mirror("XZ")
    p = p.union(fl).union(fr).union(fl.mirror("YZ")).union(fr.mirror("YZ"))
    for x, y in POSTS:
        p = p.union(zc(x, y, 3.6, TAB_T - 0.1, PZ)).cut(zc(x, y, M25, -1, PZ + 1)).cut(zc(x, y, 2.7, -0.01, 2.1))   # M2.5 x 10 from below into the pillar
    for y0, y1 in ((-34, -14), (14, 34)): p = p.cut(box(XR - 1, XR + WT + 1, y0, y1, 10.0, 26.0))            # PLACEHOLDER cable windows at the back
    return p

def lid():
    f = box(XR, XF, -YW1, YW1, ZW, ZW + LID_T)
    for x, y in LIDSCR: f = f.union(box(x - 6, x + 6, *sorted((math.copysign(YW1 - 0.1, y), math.copysign(abs(y) + 5, y))), ZW, ZW + LID_T))
    f = f.cut(box(XC1 + 4.0, 55.0, -44.0, 44.0, ZW - 1, ZW + LID_T + 1).edges("|Z").fillet(5.0))             # see and reach into the drawer
    for k in range(8): f = f.cut(box(XBD - 16, XBD + 16, -36.5 + 10 * k, -33.5 + 10 * k, ZW - 1, ZW + LID_T + 1))
    for x, y in LIDSCR: f = f.cut(zc(x, y, M3, ZW - 1, ZW + LID_T + 1))
    return f.cut(zc(PEG[0], PEG[1], 2.6, ZW - 1, ZW + LID_T + 1))

def drawer():
    d = box(DX0, XF, -DWY, DWY, DZ0, DTOP).cut(box(DX0 + 1.6, XF + 1, -DYI, DYI, ZDF, DTOP + 1))
    d = d.union(box(XF - 10.0, XF, -DYI - 0.1, DYI + 0.1, HDZ, DTOP))                                        # header: ties the front, holds the door down
    d = d.union(prism_y([(XF - 0.2, ZDF), (XF - 0.2, DZ0), (XF + 0.3, DZ0), (XF + 0.3, 0.1), (XF + LIP, 0.1), (XF + LIP, 0.9)], -DWY, DWY))   # dustpan lip
    d = d.cut(zc(PEG[0], PEG[1], 2.6, HDZ + 1.0, DTOP + 1))
    for y in (-30, 0, 30): d = d.cut(box(DX0 - 1, DX0 + 2.6, y - 10, y + 10, 12.0, 24.0).edges("|X").fillet(3.0))
    return t6.nose_lock(d, CFG)                                                                               # nose mount: M3 hole and nut pocket in the header, beside the peg

def peg():                           # drops through the lid into the drawer's header: pull it out to slide the drawer forwards
    return zc(PEG[0], PEG[1], 5.0, ZW + LID_T, ZW + LID_T + 2.0).union(zc(PEG[0], PEG[1], 2.3, HDZ + 1.3, ZW + LID_T + 0.1))

def chain(al, be):                   # thigh and shin frames in the leg frame
    K = Tr(COXA, 0, KZ) @ Ry(al)
    return K, K @ Tr(FEM, 0, 0) @ Ry(be - 90.0 - al)
M_PARK = Tr(XH, YH, 0) @ Rz(TH_P)
S_PARK = M_PARK @ chain(AL_P, BE_W)[1]               # shin frame -> chassis, door closed
ZA_P = KZ + FEM * math.sin(math.radians(AL_P))       # ankle height, door closed
UA_P = COXA + FEM * math.cos(math.radians(AL_P))

def sweeper():                       # chassis frame, closed
    b = box(BX0, BX1, -BY, BY, BZB, BZT).union(box(BX0 - 6.0, BX0 + 0.1, -BY + 4.0, BY - 4.0, BZT - 1.6, BZT))          # blade and the flange under the header
    b = b.union(box(BX1 - 0.1, BX1 + 1.8, -BY, BY, 9.0, 11.0))                                                # stiffening rib
    for k in range(5): b = b.cut(box(BX0 - 1, BX1 + 1, -43.0 + 18.0 * k, -29.0 + 18.0 * k, 14.0, 24.0).edges("|X").fillet(3.0))
    plate = tf(box(UC - 7.0, UC + 7.0, SK1 - 2.8, SK1 - 0.3, VT - TNG - 3.0, VT).union(tongue()), S_PARK)
    yc_ = YH - (UA_P + UC)
    arm = box(BX1 - 0.1, XH + SK1 - 2.7, yc_ - 6.5, yc_ + 6.5, ZA_P + VT - TNG - 3.0, 13.0)
    return b.union(arm).union(plate)

# ---- the six tools (tools6.py). Leg tools are drawn in the shin frame with the shin level, like tongue().
MOPB = 12.5                          # belly height of the mop stance = the lowest crouch under half of stall (checked against the crouch found below)
CFG = types.SimpleNamespace(name="low_drawer_mg92b", tongue=tongue(), XS0=RB1 - 0.1, XS1=32.0, SK1=SK1, SK0=SK0, ZST=8.0, ZT0=VT - TNG, ZT1=VT, ZFL=-ZA_P,
                            TIP=45.0, TPT=4.3, YE1=-6.8, YEC=-10.1, XG=41.0, XA=0.0,   # YE1: the ear clears the 13 mm rubber foot on its way up; so its nut slot opens sideways
                            XF=XF, HDZ=HDZ, HTOP=DTOP, YL=14.0, XLK=XF - 5.0, ZF=0.0, ZB=0.0, LIPX=LIP, LIPZ=ZDF, MOPB=MOPB, MY=DYI - 2.0, BOSS=None, TZ=HDZ, LOCKLEN=8.0)
def board(z): return box(XBD - 30, XBD + 30, -50, 50, z, z + 1.6)
def pillars():
    p = None
    for x, y in POSTS:
        k = hexz(x, y, 5.0, BZ1 + 1.6, BZ2).union(zc(x, y, 2.5, BZ2 + 1.6, BZ2 + 3.6)); p = k if p is None else p.union(k)
    return p
def lid_screws():
    p = None
    for x, y in LIDSCR:
        k = zc(x, y, 1.5, ZW + LID_T - 10, ZW + LID_T).union(zc(x, y, 2.8, ZW + LID_T, ZW + LID_T + 2.0)); p = k if p is None else p.union(k)
    return p

# ---------------------------------------------------------------- assembly
LEGS = {"FL": (1, 1), "FR": (1, -1), "RL": (-1, 1), "RR": (-1, -1)}
BODY = ("pan", "lid", "drawer", "peg", "board", "board2", "pillars", "lid_screws")
G = dict(coxa=("coxa", "cap", "horn_hip", "servo_knee", "scr_knee", "piv_knee"), thigh=("thigh", "horn_knee", "servo_ankle", "scr_ankle", "piv_ankle"),
         shin=("shin", "horn_ankle", "foot"))
PRINTED0 = (("pan", 1), ("lid", 1), ("drawer", 1), ("drawer_peg", 1), ("drawer_door", 1), ("hip_cap", 4), ("coxa_L", 2), ("coxa_R", 2), ("thigh_L", 2), ("thigh_R", 2),
            ("shin_tool_L", 1), ("shin_L", 1), ("shin_R", 2), ("tpu_foot", 4))
PRINTED = PRINTED0 + t6.NEW          # the robot's mass counts PRINTED0 only: tools are added where a check says so
def hand(name): return "L" if LEGS[name][0] * LEGS[name][1] > 0 else "R"
def base(name, th):
    sx, sy = LEGS[name]
    return Tr(sx * XH, sy * YH, 0) @ Rz({(1, 1): th, (1, -1): -th, (-1, 1): 180 - th, (-1, -1): 180 + th}[(sx, sy)])
def leg_names(name, grp):
    h = hand(name)
    return [("shin_tool" if (n == "shin" and name == "FL") else n) + "_" + h for n in G[grp]]
def leg_mats(name, pose):
    th, al, be = pose; B = base(name, th); K, S = chain(al, be)
    return dict(coxa=B, thigh=B @ K, shin=B @ S)
def items(legs, tool=None, at=(0, 0, 0), body=BODY, drawer_dx=0.0, skip=()):
    """legs: {name: (theta, alpha, beta)}; tool: 4x4 of the sweeper (None = closed in the drawer)."""
    P = Tr(*at); out = [(n, P @ Tr(drawer_dx, 0, 0) if n in ("drawer", "peg") else P) for n in body if n not in skip]
    if "sweeper" not in skip: out.append(("sweeper", P @ (Tr(drawer_dx, 0, 0) if tool is None else tool)))
    for name, pose in legs.items():
        out += [(f"servo_hip_{name}", P), (f"scr_hip_{name}", P)]
        m = leg_mats(name, pose)
        for g in G: out += [(q, P @ m[g]) for q in leg_names(name, g)]
    return out
def placed(s, name, pose, groups=("coxa", "thigh", "shin"), fixed=False):
    m = leg_mats(name, pose); out = [(f"{name}:servo_hip", s[f"servo_hip_{name}"]), (f"{name}:scr_hip", s[f"scr_hip_{name}"])] if fixed else []
    for g in groups: out += [(f"{name}:{q[:-2]}", tf(s[q], m[g])) for q in leg_names(name, g)]
    return out
def tool_M(th, al, be=BE_W):         # closed chassis coordinates -> chassis, sweeper held by the front left leg in this pose
    return base("FL", th) @ chain(al, be)[1] @ np.linalg.inv(S_PARK)

def build(mesh=True):
    sv, es, hn = servo(), ear_screws(), horn()
    L = dict(coxa=coxa(), cap=cap(), horn_hip=hn.translate((0, 0, ZCT)), servo_knee=tf(sv, Tr(COXA, YT, KZ) @ RY_), scr_knee=tf(es, Tr(COXA, YT, KZ) @ RY_),
             piv_knee=pivot_screw(COXA).translate((0, 0, KZ)), thigh=thigh(), horn_knee=tf(hn, Tr(0, YT, 0) @ RY_), servo_ankle=tf(sv, Tr(FEM, YT, 0) @ RY_),
             scr_ankle=tf(es, Tr(FEM, YT, 0) @ RY_), piv_ankle=pivot_screw(FEM), shin=shin(), shin_tool=shin(True), horn_ankle=tf(hn, Tr(0, YT, 0) @ RY_), foot=foot())
    s = {}
    for n, v in L.items(): s[n + "_L"] = v; s[n + "_R"] = v.mirror("XZ")
    for name, (sx, sy) in LEGS.items():
        M = Tr(sx * XH, sy * YH, ZCT) @ Rz(0 if sx > 0 else 180)
        s[f"servo_hip_{name}"] = tf(sv, M); s[f"scr_hip_{name}"] = tf(es, M)
    s.update(pan=pan(), lid=lid(), drawer=drawer(), peg=peg(), sweeper=sweeper(), board=board(BZ1), board2=board(BZ2), pillars=pillars(), lid_screws=lid_screws(),
             brick_r=r4.brick(), brick_y=r4.brick(), brick_b=r4.brick(), small=r4.small_brick(), cap_o=r4.cap(), wrapper=r4.wrapper())
    global TOOLS
    TOOLS = t6.build(CFG, r4.brick()); s.update({n: TOOLS[n] for n, _ in t6.NEW})
    files, info, pts = {}, {}, {}
    for n, sol in s.items():
        vs, ts = sol.val().tessellate(0.04, 0.2)
        V, F = np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts)
        cen = sol.val().Center()
        info[n] = (sol.val().Volume(), V.min(0), V.max(0), np.array([cen.x, cen.y, cen.z])); pts[n] = V[ConvexHull(V).vertices]; files[n] = (V, F)
    return s, files, info, pts
EXPORT = dict({n: n for n, _ in t6.NEW}, pan="pan", lid="lid", drawer="drawer", drawer_peg="peg", drawer_door="sweeper", hip_cap="cap_L", coxa_L="coxa_L", coxa_R="coxa_R", thigh_L="thigh_L",
              thigh_R="thigh_R", shin_tool_L="shin_tool_L", shin_L="shin_L", shin_R="shin_R", tpu_foot="foot_L")

# ---------------------------------------------------------------- numbers and checks
FAST = dict(M2x12=(24, 0.36), M2x8=(8, 0.27), M2nut=(32, 0.10), M3x6=(8, 0.50), M3x10=(4, 0.70), M3nut=(12, 0.35), M3washer9=(8, 0.30), M25x10=(4, 0.50), M25x6=(4, 0.35),
            pillar22=(4, 1.6))      # (count, g each): weights ASSUMED from catalogue values
class Hts:
    """Heights of a leg pose from the parts' hull points (left-hand leg; the others are mirror images)."""
    def __init__(self, pts, info):
        self.thigh = np.vstack([pts[n + "_L"] for n in G["thigh"]]); self.shin = np.vstack([pts[n] for n in ("shin_tool_L", "horn_ankle_L")]); self.foot = pts["foot_L"]
        self.body = max(info[n][2][2] for n in BODY); self.still = max(self.body, ZTOP)
    def at(self, al, be):
        K, S = chain(al, be); zt, zs, F = mv(K, self.thigh)[:, 2], mv(S, self.shin)[:, 2], mv(S, self.foot)
        f = F[:, 2].min(); fx = F[F[:, 2] < f + 0.05, 0].mean(); ax = COXA + FEM * math.cos(math.radians(al))
        return dict(al=al, be=be, floor=f, foot=fx, belly=-f, thigh=zt.min() - f, shin=zs.min() - f, legtop=max(zt.max(), zs.max()) - f, h=max(self.still, zt.max(), zs.max()) - f,
                    knee_arm=fx - COXA, ankle_arm=fx - ax)
def torque(r, kg, feet=2): return kg / feet * abs(r["knee_arm"]) / 10, kg / feet * abs(r["ankle_arm"]) / 10
def search(H, kg, mode, lim_k, lim_a, feet=2):
    best = None
    for al in np.arange(max(lim_k[0], -60.0), min(lim_k[1], 60.0) + .1, 1.0):
        for be in np.arange(-40, 91, 1.0):
            if not lim_a[0] <= be - 90 - al <= lim_a[1]: continue
            r = H.at(al, be)
            if r["belly"] < 5.0 or r["thigh"] < 3.0 or r["shin"] < 1.5: continue
            tk, ta = torque(r, kg, feet)
            if max(tk, ta) > STALL / 2: continue
            k = (round(r["h"], 1), tk) if mode == "low" else (-r["belly"], tk)
            if best is None or k < best[0]: best = (k, r)
    return best[1] if best else None
def sit_pose(H):
    for be in np.arange(40, 91, 0.5):
        r = H.at(0.0, be)
        if r["floor"] >= 0.3: return r
def down(th): return DOWN * min(1.0, max(0.0, (th - TH_P - 25.0) / 10.0))
def al_at(z): return math.degrees(math.asin((z - KZ) / FEM))
def al_sweep(th): return al_at(ZA_P - down(th))
def al_lift(d): return al_at(ZA_P + d)
def surface(x): return ZDF if x < XF else max(0.0, 0.9 + (ZDF - 0.9) * (XF + LIP - x) / LIP) if x < XF + LIP else 0.0
def obj_on_blade(y, th, depth):
    """Object lying against the blade's inner face (closed coordinates y), carried round with the blade, on whatever is under it."""
    T = tool_M(th, al_sweep(th)); q = T @ np.array([BX0 - 0.6 - depth / 2, y, 0, 1.0])
    return Tr(q[0], q[1], surface(q[0]) + 0.05) @ Rz(th - TH_P + 90)

def mass(info):
    pr = {n: info[EXPORT[n]][0] / 1000 * (TPU if n.startswith("tpu") else NYLON) for n, _ in PRINTED}
    printed = sum(pr[n] * k for n, k in PRINTED0); fast = sum(k * g for k, g in FAST.values())
    return pr, printed, fast, printed + fast + 12 * SERVO_G + BOARDS_G

def pose_check(s, legs, tool=None, objs=(), tol=0.2, movers=None):
    bad = []; T = np.eye(4) if tool is None else tool
    body = boxed([(n, s[n]) for n in BODY]); tl = boxed([("sweeper", tf(s["sweeper"], T))])
    bad += hits([(n, p) for n, p, _, _ in tl], body, tol) + hits(list(objs), tl, tol)
    sets = {n: placed(s, n, p, fixed=True) for n, p in legs.items()}; names = list(sets)
    for i, n in enumerate(names):
        if movers is None or n in movers: bad += hits(sets[n], body + tl + boxed(list(objs)), tol)
        for k in names[i + 1:]:
            if movers is None or n in movers or k in movers: bad += hits(sets[n], boxed(sets[k]), tol)
        if movers is not None and n not in movers: continue
        for a in range(len(sets[n])):
            for b in range(a + 1, len(sets[n])): bad += hits([sets[n][a]], boxed([sets[n][b]]), tol)
    return sorted(set(bad))
def rng(at, a, step, lim):
    stop = []
    while abs(a - lim) > 0.1:
        stop = at(a + step)
        if stop: break
        a += step
    return a, sorted(set(h.split(":")[-1] for h in stop))
def path(label, moving, static, vec, travel, n=12, tol=0.05):
    """Move `moving` from `travel` back to 0 along vec; any overlap with `static` on the way is a failed assembly step."""
    bad = []; st = boxed(static); v = np.asarray(vec, float)
    for k in range(n, -1, -1):
        d = travel * k / n; bad += [f"{d:.1f}:{h}" for h in hits([(nm, p.translate(tuple(v * d))) for nm, p in moving], st, tol)]
    print(f"  assemble: {label}: {'clear over %.0f mm' % travel if not bad else 'CLASH ' + str(bad[:4])}")
    return not bad

def check(s, info, PTS):
    P = print; H = Hts(PTS, info); pr, printed, fast, m = mass(info); kg = m / 1000; ok = True
    body = boxed([(n, s[n]) for n in BODY])
    # ---- ranges (solids), front left leg standing in the drawn pose, door away
    ALs, BEs = STAND_A
    own = lambda name: boxed([(f"{name} hip servo", s[f"servo_hip_{name}"]), (f"{name} ear screws", s[f"scr_hip_{name}"])])
    def hip_at(name, extra=()):
        st = body + own(name) + boxed(list(extra))
        return lambda th: hits(placed(s, name, (th, ALs, BEs)), st)
    R = {}
    for lab, name, extra in (("front left, door off", "FL", ()), ("front left, door closed", "FL", [("door", s["sweeper"])]), ("front right, door closed", "FR", [("door", s["sweeper"])]), ("rear left", "RL", ())):
        f = hip_at(name, extra); assert not f(45.0), f(45.0)
        a, wa = rng(f, 45.0, -3, -102); b, wb = rng(f, 45.0, 3, 150); R[lab] = (a, b)
        P(f"hip swing: {lab}: {45-a:.0f} forward / {b-45:.0f} backward of 45 ({a:.0f} to {b:.0f}); stops {wa} / {wb}")
    B = base("FL", 45.0); stc = body + own("FL") + boxed([(n, tf(s[n], B)) for n in leg_names("FL", "coxa")])
    kf = lambda al: hits([(n, tf(s[n], B @ chain(al, 90 + al)[0])) for n in leg_names("FL", "thigh")], stc)
    k0, w0 = rng(kf, 0.0, -3, -150); k1, w1 = rng(kf, 0.0, 3, 150); P(f"knee range: {k0:+.0f} to {k1:+.0f} from level; stops {w0} / {w1}")
    K = B @ chain(0.0, 90.0)[0]; sta = stc + boxed([(n, tf(s[n], K)) for n in leg_names("FL", "thigh")])
    af = lambda g: hits([(n, tf(s[n], B @ chain(0.0, 90.0 + g)[1])) for n in leg_names("FL", "shin")], sta)
    a0, w0 = rng(af, 0.0, -3, -150); a1, w1 = rng(af, 0.0, 3, 150); P(f"ankle range: {a0:+.0f} to {a1:+.0f} (0 = shin in line with the thigh, - = foot down); stops {w0} / {w1}")
    # ---- stances
    st = H.at(ALs, BEs); cr = search(H, kg, "low", (k0, k1), (a0, a1)); ta = search(H, kg, "tall", (k0, k1), (a0, a1)); se = sit_pose(H)
    c3 = search(H, kg, "low", (k0, k1), (a0, a1), 3); geo = None
    for al in np.arange(k0, k1 + .1, 1.0):
        for be in np.arange(-40, 91, 1.0):
            r = H.at(al, be)
            if a0 <= be - 90 - al <= a1 and r["belly"] >= 5.0 and r["thigh"] >= 3.0 and r["shin"] >= 1.5 and (geo is None or r["h"] < geo["h"] - 1e-6): geo = r
    STAND = {n: (45.0, ALs, BEs) for n in LEGS}; CROUCH = {n: (45.0, cr["al"], cr["be"]) for n in LEGS}; TALL = {n: (45.0, ta["al"], ta["be"]) for n in LEGS}
    SIT = {n: (45.0, se["al"], se["be"]) for n in LEGS}
    work = lambda th, al: dict(SIT, FL=(th, al, BE_W))
    ext = lambda its: (lambda Q: (Q.min(0), Q.max(0)))(np.vstack([mv(np.asarray(M), PTS[n]) for n, M in its]))
    lo, hi = ext(items(STAND)); d = st["foot"] * math.sqrt(.5)
    P(f"overall standing: {hi[0]-lo[0]:.0f} x {hi[1]-lo[1]:.0f} x {st['h']:.1f} mm, door closed; stance {2*(XH+d):.0f} x {2*(YH+d):.0f} mm; belly {st['belly']:.1f} mm")
    lo, hi = ext([(n, np.eye(4)) for n in BODY]); P(f"chassis: {hi[0]-lo[0]:.0f} x {hi[1]-lo[1]:.0f} x {hi[2]-lo[2]:.1f} mm; hip axes {2*XH:.0f} x {2*YH:.0f}; coxa {COXA:.0f}, thigh {FEM:.0f}, shin {TIB:.0f} mm")
    P(f"working height (sitting on its belly, sweeping): {ZTOP:.1f} mm = hip stack: floor tab {TAB_T} + gap 0.3 + coxa arm {LA1-LA0:.1f} + gap 0.3 + servo case {SH:.0f} + tower and horn hub {HUB_Z0+HUB_H:.1f} + horn screw head {HEAD_H} (ASSUMED)")
    P(f"    printed top of the hip (cap) {CAPZ1:.2f}; body top (lid screws) {H.body:.1f}, lid {ZW+LID_T:.1f} = floor {TAB_T} + {PZ-TAB_T:.0f} under the board (ASSUMED) + board 1.6 + pillars 22 + board 1.6 + {ZW-BZ2-1.6:.1f} over it + lid {LID_T}")
    P(f"    the legs lie lower than that: sitting pose thigh {se['al']:+.0f} shin {se['be']:.1f}: leg top {se['legtop']+se['floor']:.1f}, feet {se['floor']:.2f} above the floor, {se['foot']:.0f} mm from the hip axis")
    tk, tka = torque(cr, kg); tg = torque(geo, kg)
    P(f"lowest crouch on its feet with the knee under half of stall: {cr['h']:.1f} mm (belly {cr['belly']:.1f}, thigh {cr['al']:+.0f}, shin {cr['be']:+.0f}, feet {cr['foot']:.0f} from the hip axis, knee {tk:.2f}, ankle {tka:.2f} kg.cm)")
    P(f"    lowest by geometry alone: {geo['h']:.1f} mm (thigh {geo['al']:+.0f}, shin {geo['be']:+.0f}), knee {tg[0]:.2f}, ankle {tg[1]:.2f} kg.cm in a trot")
    t3 = torque(c3, kg, 3); P(f"    creeping with three feet down: {c3['h']:.1f} mm (thigh {c3['al']:+.0f}, shin {c3['be']:+.0f}), knee {t3[0]:.2f}, ankle {t3[1]:.2f} kg.cm")
    ts = torque(st, kg); tt = torque(ta, kg)
    P(f"standing (drawn): {st['h']:.1f} mm overall, belly {st['belly']:.1f}, thigh {ALs:+.0f}, shin {BEs:+.0f}; knee {ts[0]:.2f}, ankle {ts[1]:.2f} kg.cm in a trot (two feet down) against {STALL/2:.2f} = half of {STALL} stall (half of 2.0: 1.00)")
    P(f"tallest stand under half of stall: {ta['h']:.1f} mm overall, belly {ta['belly']:.1f}, thigh {ta['al']:+.0f}, shin {ta['be']:+.0f}, knee {tt[0]:.2f} kg.cm")
    t4 = torque(se, kg, 4); P(f"getting up from sitting, four feet: knee {t4[0]:.2f} kg.cm, ankle {t4[1]:.2f} (feet {se['foot']:.0f} mm out)")
    for n, k in PRINTED: P(f"    {n:12s} x{k} {pr[n]:5.1f} g  {' x '.join('%.0f' % q for q in info[EXPORT[n]][2]-info[EXPORT[n]][1])}")
    P(f"printed: {printed:.0f} g on the robot without the six new tool pieces ({sum(pr[n] * k for n, k in t6.NEW):.0f} g more), {sum(k for _, k in PRINTED)} pieces, {len(PRINTED)} files; fasteners about {fast:.0f} g; mass: {m:.0f} g with 12 servos ({12*SERVO_G:.0f} g), boards ({BOARDS_G:.0f} g ASSUMED), empty drawer, no battery")
    Lx, Wy = BX0 - (DX0 + 1.6), 2 * DYI; b = r4.basket_numbers(Lx, Wy, BZT - ZDF)
    P(f"basket (drawer): {Lx:.0f} x {Wy:.0f} x {BZT-ZDF:.0f} mm to the top of the door, {b['ml']} ml, {b['bricks']} bricks loose (volume x 0.45 / 5.73); pulled out forwards after lifting the peg, emptied by hand")
    full = (m + b["bricks"] * 2.3) / 1000; P(f"    with the drawer full ({b['bricks']} bricks, {b['bricks']*2.3:.0f} g): standing knee {torque(st, full)[0]:.2f} kg.cm")
    # ---- poses
    for lab, legs in (("standing", STAND), ("crouch", CROUCH), ("tallest", TALL), ("sitting", SIT)):
        bad = pose_check(s, legs); ok &= not bad; P(f"clashes {lab}, door closed:", bad or "none")
    out = []
    for dx in range(0, 81, 8): out += [f"{dx}:{h}" for h in hits([(n, s[n].translate((dx, 0, 0))) for n in ("drawer", "sweeper")], boxed([(n, s[n]) for n in BODY if n not in ("drawer", "peg")] + [q for n in STAND for q in placed(s, n, STAND[n], fixed=True)]))]
    ok &= not out; P("drawer pulled 0..80 mm forward with its door, standing, peg out:", out or "clear")
    # ---- sweep
    worst = 0.0
    for th in (25, 10, -5, -20, -35, -50, -60, -68, -74, -78, -82, -86, int(TH_P)):
        al = al_sweep(th); T = tool_M(th, al); Mb = obj_on_blade(-20.0, th, 15.8); o = [("brick", tf(s["brick_r"], Mb))]
        bad = pose_check(s, work(th, al), T, objs=o, movers=('FL',)) + (hits(o, body, 0.3) if th == TH_P else []); ok &= not bad
        lowz = mv(T, PTS["sweeper"])[:, 2].min(); legz = min(mv(leg_mats("FL", (th, al, BE_W))[g], PTS[n])[:, 2].min() for g in ('thigh', 'shin') for n in leg_names("FL", g))
        P(f"  sweep hip {th:+4.0f} thigh {al:+.1f}: brick at X {Mb[0,3]:.0f} Y {Mb[1,3]:.0f}, blade {lowz:.1f} and leg {legz:.1f} above the floor; clashes {bad or 'none'}")
    for nm, dep, sol in (("small brick", 15.8, s["small"]), ("cap", 30.0, s["cap_o"]), ("wrapper", 35.0, s["wrapper"])):
        bad = []
        for th in (10, -20, -50, -68, -78, -86, TH_P):
            o = [("obj", tf(sol, obj_on_blade(-10.0, th, dep)))]; T = tool_M(th, al_sweep(th))
            bad += hits(o, boxed([("sweeper", tf(s["sweeper"], T))]), 0.3) + hits(placed(s, "FL", (th, al_sweep(th), BE_W)), boxed(o)) + (hits(o, body, 0.3) if th == TH_P else [])
        ok &= not bad; P(f"  {nm}: {sorted(set(bad)) or 'clear at 7 poses'}")
    bad = []
    for k in np.arange(0, 45.1, 0.5):
        th = TH_P + k; bad += [f"{k}:{h}" for h in hits([("sweeper", tf(s["sweeper"], tool_M(th, al_sweep(th))))], body + own("FL") + own("FR"), 0.2)]
    ok &= not bad; P("door swung out / in, every 0.5 deg over 45 deg, against drawer, pan and hips:", bad or "clear")
    # sweeping force and torque
    rb = math.hypot(BX0 - XH, -BY - YH); door_g = pr["drawer_door"]; leg_g = pr["thigh_L"] + pr["shin_tool_L"] + pr["tpu_foot"] + SERVO_G
    hold = (leg_g * (FEM * 0.6) + door_g * 0) / 1000 / 10          # the door stands on the floor; the knee carries the thigh, ankle servo and shin, level
    P(f"sweep: blade {2*BY:.0f} mm long, its far end {rb:.0f} mm from the hip axis. Hip at half of stall ({STALL/2:.2f} kg.cm) gives {STALL/2/(rb/10)*1000:.0f} gf at the far end, {STALL/2/((rb+25)/20)*1000:.0f} gf at mid blade")
    for lab, g, mu in (("12 bricks at once", 12 * 2.3, 0.5), ("a full drawer load at once", b["bricks"] * 2.3, 0.5), ("the door alone dragging on the floor", door_g, 0.5)):
        P(f"    {lab}: {g*mu:.0f} gf of friction (mu {mu} ASSUMED) -> hip {g*mu/1000*rb/10:.2f} kg.cm if all of it acted at the far end")
    P(f"    knee holding the outstretched leg level while it sweeps: about {hold:.2f} kg.cm; a 50 gf push down on the door through the socket adds {0.05*(FEM+UC)/10:.2f}")
    # ---- swap
    okd = True
    for dmm in range(int(LIFT), -1, -1):
        al = al_lift(dmm); side = abs(FEM * (math.cos(math.radians(al)) - math.cos(math.radians(AL_P)))); tol = GAP + TAP * dmm if dmm <= TNG else None
        bad = pose_check(s, work(TH_P, al), movers=('FL',)); okd &= not bad and (tol is None or side <= tol)
        P(f"  dock {dmm:2d} mm to go: thigh {al:+.1f}, along the leg {side:.2f} mm, tilt 0 (ankle keeps the shin level); lead-in {'not engaged yet' if tol is None else '%.2f' % tol}; clashes {bad or 'none'}")
    up = tool_M(TH_P, al_lift(1.0)); held = hits([("sweeper", tf(s["sweeper"], up))], boxed([("drawer", s["drawer"])]), 0.2)
    P("held down? door raised 1 mm with the leg, against the drawer header:", held or "NOT held")
    bad = []
    for k in range(0, 14): bad += pose_check(s, work(TH_P + 10 * k, al_lift(LIFT)), movers=('FL',))
    P(f"empty leg arriving {LIFT:.0f} mm above the door, hip {TH_P+130:.0f} to {TH_P:.0f}:", sorted(set(bad)) or "clear")
    X = np.vstack([mv(np.asarray(M), PTS[n]) for n, M in items(work(TH_P, al_lift(LIFT)))]); P(f"highest point while docking: {X[:,2].max():.1f} mm above the floor")
    rs = UA_P + UC
    P(f"tool swap: by itself {'yes on paper' if okd and held and not bad else 'FAILS'}; lead-in at entry {GAP+TAP*TNG:.2f} mm along the leg, {YLEAD:.1f} mm across it (the hip's direction); "
      f"socket {rs:.0f} mm from the hip axis, so 1 deg of hip error is {math.radians(1)*rs:.2f} mm: the hip must repeat within {math.degrees((YLEAD-0.4)/rs):.1f} deg")
    ok &= okd and bool(held) and not bad
    # ---- assembly, front left leg, proved with solids
    B = base("FL", 60.0); pl = lambda n, M=B: (n, tf(s[n + "_L"], M)); K, S = chain(20.0, 60.0); u = lambda M: (M[:3, 0])
    pan_ = [("pan", s["pan"])]; hs = [("hip servo", s["servo_hip_FL"])]
    a = path("coxa slid in under the cradle 1.9 mm high (hip servo not in yet)", [(n, p.translate((0, 0, 1.9))) for n, p in [pl("coxa")]], pan_, u(B), 26.0)
    a &= path("coxa lowered: its stub drops into the floor tab", [pl("coxa")], pan_, (0, 0, 1), 1.9, 4)
    a &= path("hip servo lowered into the cradle (lead first through the tunnel)", hs, pan_ + [pl("coxa")], (0, 0, 1), 34.0)
    a &= path("hip ear screws from above", [("ear screws", s["scr_hip_FL"])], pan_ + hs + [pl("coxa")], (0, 0, 1), 20.0, 8)
    a &= path("3 mm driver on the hip ear screws, coxa turned to 60", [("driver", zc(XH + x, YH, 1.5, ZCT - EAR_DROP + 1.7, ZCT + 60))  for x in (HOLE_A, HOLE_B)], pan_ + hs + [pl("coxa")] + [("lid", s["lid"])], (0, 0, 1), 0.0, 1)
    a &= path("hip horn pressed on the spline", [pl("horn_hip")], hs + [pl("coxa")], (0, 0, 1), 8.0, 8)
    a &= path("cap lowered over the horn", [pl("cap")], hs + [pl("coxa"), pl("horn_hip")], (0, 0, 1), 12.0)
    a &= path("knee servo pushed into its cage, bottom first", [pl("servo_knee")], [pl("coxa"), pl("cap")] + pan_, u(B @ Rz(90)), 28.0)
    a &= path("knee ear screws", [pl("scr_knee")], [pl("coxa"), pl("cap"), pl("servo_knee")], u(B @ Rz(90)), 16.0, 8)
    a &= path("thigh slid on from outside along its own length (horn not on yet)", [pl("thigh", B @ K)], [pl("coxa"), pl("cap"), pl("servo_knee"), pl("scr_knee")], u(B @ K), 9.0, 18)
    a &= path("knee horn through the plate onto the spline", [pl("horn_knee", B @ K)], [pl("thigh", B @ K), pl("servo_knee")], u(B @ Rz(90)), 8.0, 8)
    a &= path("knee pivot screw and washer from the far side", [pl("piv_knee")], [pl("thigh", B @ K), pl("coxa")], -u(B @ Rz(90)), 10.0, 5)
    a &= path("ankle servo pushed into the thigh's cage", [pl("servo_ankle", B @ K)], [pl("thigh", B @ K), pl("coxa"), pl("servo_knee")], u(B @ Rz(90)), 28.0)
    a &= path("ankle ear screws", [pl("scr_ankle", B @ K)], [pl("thigh", B @ K), pl("servo_ankle", B @ K)], u(B @ Rz(90)), 16.0, 8)
    sh = lambda n="shin_tool": pl(n, B @ S)
    a &= path("shin slid on from outside along its own length", [sh()], [pl("thigh", B @ K), pl("servo_ankle", B @ K), pl("scr_ankle", B @ K)], u(B @ S), 9.0, 18)
    a &= path("ankle horn through the plate onto the spline", [pl("horn_ankle", B @ S)], [sh(), pl("servo_ankle", B @ K)], u(B @ Rz(90)), 8.0, 8)
    a &= path("ankle pivot screw and washer", [pl("piv_ankle", B @ K)], [sh(), pl("thigh", B @ K)], -u(B @ Rz(90)), 10.0, 5)
    a &= path("rubber foot pushed on", [pl("foot", B @ S)], [sh()], u(B @ S), 10.0, 5, tol=30.0)
    ok &= a; P("assembly order proved with solids:", "yes" if a else "NO")
    P("ALL CHECKS", "PASS" if ok else "FAIL")
    return dict(H=H, st=st, cr=cr, ta=ta, se=se, geo=geo, STAND=STAND, CROUCH=CROUCH, SIT=SIT, TALL=TALL, work=work, kg=kg, pr=pr, printed=printed, fast=fast, m=m, basket=b, Lx=Lx, Wy=Wy,
                c3=c3, t3=t3, tg=tg, R=R, knee=(k0, k1), ankle=(a0, a1), ok=ok, ts=ts, tk=(tk, tka), t4=t4, tt=tt, rb=rb)
STAND_A = (-30.0, 5.0)

class Host:
    """What tools6 needs to know about this robot."""
    FL = "FL"; FEM = FEM; AL_P = AL_P; XM = XF; DIST = 880
    def __init__(self, s, info, q):
        import pictures
        self.s, self.info, self.q, self.cfg, self.col = s, info, q, CFG, pictures.colour
        self.SIT, self.MOP, self.STAND, self.work = q["SIT"], q["CROUCH"], q["STAND"], q["work"]
        self.work_h, self.mop_h = ZTOP, q["cr"]["h"]; self.C_DRAWER = pictures.COL["drawer"]; cr = q["cr"]
        self.mop_note = f"the lowest crouch with the knee under half of stall: belly {cr['belly']:.1f} mm up (thigh {cr['al']:+.0f}, shin {cr['be']:+.0f}), {cr['h']:.1f} mm overall."
        self.P_BASKET = (XF - 32.0, -20.0, DTOP); self.P_LIP = (XF + 5.0, -30.0, 2.0)
    def body(self): return [(n, self.s[n]) for n in BODY]
    def door(self): return [("sweeper", self.s["sweeper"])]
    def legs(self, poses): return [x for n, p in poses.items() for x in placed(self.s, n, p, fixed=True)]
    def al_lift(self, d): return al_lift(d)
    def tool_M(self, th, al): return base("FL", th) @ chain(al, BE_W)[1]
    def _tq(self, r, extra):
        kg = self.q["kg"] + extra / 1000; a, b = torque(r, kg); full = torque(r, kg + self.q["basket"]["bricks"] * 0.0023)[0]
        return dict(kg=kg, knee=a, ankle=b, knee_full=full, stall_knee=STALL, stall_ankle=STALL)
    def torque(self, extra): return self._tq(self.q["st"], extra)
    def mop_torque(self, extra): return self._tq(self.q["cr"], extra)
    def scene(self, legs, door=None, at=(0, 0, 0)):
        return [(n, self.s[n], M, self.col(n)) for n, M in items(legs, at=at, skip=() if door else ("sweeper",))]
    def scene_sweep(self):
        th = -38.0; al = al_sweep(th); T = tool_M(th, al); its = items(self.q["work"](th, al), T); rng_ = np.random.default_rng(3)
        for ix in range(3):
            for iy in range(3):
                its.append((("brick_r", "brick_y", "brick_b")[(ix + iy) % 3], Tr(DX0 + 14 + 19 * ix, -32 + 32 * iy, ZDF + 0.1) @ Rz(90 + rng_.uniform(-6, 6))))
        its += [("brick_r", obj_on_blade(-22.0, th, 15.8)), ("brick_y", obj_on_blade(14.0, th, 15.8)), ("brick_b", Tr(205, -30, 0) @ Rz(30)), ("brick_y", Tr(190, 40, 0) @ Rz(-20))]
        dc = (T @ np.array([BX0, 0.0, BZT, 1.0]))[:3]
        lab = [("basket (drawer)", self.P_BASKET, (-250, -60)), ("scoop (drawer lip)", self.P_LIP, (-270, 110)), ("drawer door", dc, (150, -140))]
        return [(n, self.s[n], M, self.col(n)) for n, M in its], lab
    FLAT_T = (215, -150, 0); FLAT_D = 1500
    FLAT_CAP = "One of each STEP file, laid flat\nFront row: the new tool files. Behind: pan, lid, drawer (basket + scoop lip), door, peg / coxa L R, hip cap, thigh L R, shins, TPU foot."
    def scene_flat(self, T):
        info = self.info; lay = []; x = 0.0; row_y = 0.0; rowh = 0.0
        for n in ("pan", "lid", "drawer", "sweeper", "peg", "coxa_L", "coxa_R", "cap_L", "thigh_L", "thigh_R", "shin_tool_L", "shin_L", "shin_R", "foot_L"):
            lo, hi = info[n][1], info[n][2]; w, h = hi[0] - lo[0], hi[1] - lo[1]
            if x + w > 470: x = 0.0; row_y -= rowh + 14; rowh = 0.0
            lay.append((n, self.s[n], Tr(x - lo[0], row_y - hi[1], -lo[2]), self.col(n)))
            if n == "drawer": dl = (x + w / 2, row_y - h / 2, 36.0)
            if n == "sweeper": sl = (x + w / 2, row_y - h / 2, 26.0)
            x += w + 14; rowh = max(rowh, h)
        its, lab = t6.flat_tools(T, 10.0, row_y - rowh - 75.0, 22.0)
        lab += [("basket + scoop", dl, (0, -120)), ("drawer door", sl, (60, -100))]
        return lay + its, lab

if __name__ == "__main__":
    s, files, info, PTS = build()
    import pickle
    QF = os.path.join(TMP, "ldm_q.pkl")
    if "pic" in sys.argv:            # pictures only, from the numbers of the last full run
        q = pickle.load(open(QF, "rb")); q["work"] = lambda th, al: dict(q["SIT"], FL=(th, al, BE_W))
    else:
        q = check(s, info, PTS)
        pickle.dump({k: v for k, v in q.items() if k not in ("work", "H")}, open(QF, "wb"))
    HO = Host(s, info, q)
    print(f"mop stance: crouch belly {q['cr']['belly']:.1f} mm, shoe drawn for {MOPB} (pad pressed {MOPB + 1.0 - q['cr']['belly']:.1f} mm)", flush=True)
    L2 = []
    def P2(*a):
        t = " ".join(str(x) for x in a); L2.append(t); print(t, flush=True)
    if "pic" not in sys.argv:
        NT = t6.check(HO, TOOLS, P2); pickle.dump((NT, L2), open(QF + "t", "wb"))
        if "check" in sys.argv: raise SystemExit
        import deliver
        deliver.export(sys.modules[__name__], s, info, q, HO, NT, L2)
    else:
        NT, L2 = pickle.load(open(QF + "t", "rb"))
    spp = next((int(a) for a in sys.argv[1:] if a.isdigit()), 0)
    if spp:
        import pictures
        pictures.render(sys.modules[__name__], HO, TOOLS, q, NT, spp)
