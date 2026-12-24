"""Print set "mini_mg92b" (2026-12-23): the r4_mini idea redrawn round the MG92B micro servo, as printable parts.

Kept from r4_mini: the smallest robot the two 100 x 60 boards allow, hip servo flat in the chassis with the knee servo on its
side on top of it, claw front legs (thumb inboard = the foot, finger outboard so a brick falls free over the basket),
tool holsters whose slot is an arc round the hip axis, lift-off basket.

MG92B has ears and ONE shaft. How every joint is carried (same answer for all four legs):
  hip     horn side: the stock single-arm horn clamped in a pocket of the coxa's top plate by a 2 mm cap and 2 x M2 flat
          head + nuts (the femur_plate rev D fit). Far side: a printed boss under the servo cradle of the tub, and a
          separate arm screwed to the coxa's web (2 x M2) that turns on it.
  knee    horn side: the same clamp in the thigh's plate. Far side: a printed top-hat bush on an M2 x 12 screw into a
          nut trapped between the coxa's back wall and the servo's underside; the thigh's second plate turns on the bush.
  ankle   as the knee, mirrored: horn on the other side of the leg, bush on a wall of the thigh behind the foot servo.
  finger  horn side only (clamp as above). No far-side pivot: it would widen the leading side of the claw.
Every servo is held by its two ears with M2 x 12 + nut on a 5 mm tab, as hip_bracket rev C.

Frames: leg x outward, z up, hip axis = z axis, z = 0 the hip servo's case top. Chassis X forward, Y left, same z.
Servo frame S: shaft along +z at the origin, case top z = 0, long end towards -x.
theta hip (0 ahead, 45 drawn), alpha thigh above level, gamma shin from the plumb-to-thigh line (plumb: gamma = -alpha),
phi finger (0 shut on the thumb, PHI_B on a brick).
Run: SHELL_TMP=<dir> uv run -q --with cadquery --with mitsuba --with numpy --with scipy --with pillow python mini_mg92b.py [check | spp]"""
import sys, os, math
import numpy as np
import cadquery as cq
from scipy.spatial import ConvexHull
from OCP.gp import gp_Trsf
HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.abspath(os.path.join(HERE, "..", "..", "mini_mg92b"))
MECH = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
TMP = os.environ.get("SHELL_TMP", "/tmp")
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(MECH, "variants_2026-12-22"))
import nose_tools as nt             # the three nose-rail tools, shared by the three mini sets
from scipy.optimize import fsolve

# ---- MG92B, measured by the owner 2026-12-02 (hip_bracket.py) ----
L, W, HC, OFF = 22.5, 12.0, 25.0, 5.0
EO, EAR_T, EAR_DROP = 4.25, 2.0, 2.5             # ear overhang, thickness, top face below the case top
HOLE_X = (OFF - L / 2 + 14.0, OFF - L / 2 - 14.0)  # ear holes 28 apart: 7.75 and -20.25 from the shaft
CAS_R, CAS_H, SPL_R, SPL_H = 5.9, 4.0, 2.4, 9.0  # round casing and spline tip above the case top
BUMP_X, BUMP_R = -6.3, 2.9                       # ASSUMED: the second, small gear bump on the case top
SERVO_G, STALL_LO, STALL_HI = 13.8, 2.0, 3.0     # kg.cm "about 2-3"
# ---- stock single-arm horn, measured 2026-11-18 / 12-02 / 12-09 (femur_plate/gen_plate.py) ----
HUB_D, HORN_L, ROOT_W, TIP_W, ARM_T = 7.0, 16.5, 6.0, 3.5, 2.0
ARM_Z0 = 7.0                                     # ASSUMED (leg_concept.py): arm's near face above the case top
FITC = 0.30                                      # horn pocket clearance per side: the fit that worked in PLA
PT, PT_COXA, CAP_T = 3.2, 4.5, 2.0               # horn plate (as the femur cover), coxa plate, cap
LOBE0, LOBE1, LOBE_W, RING, CSX, CSY = 5.0, 13.0, 9.2, 7.6, 10.0, 5.9
# ---- fits ----
c = 0.3
M2, M25, M3 = 1.2, 1.45, 1.7                     # clearance hole radii 2.4 / 2.9 / 3.4
NUT2, NUT2_T, NUT25, NUT25_T, NUT3, NUT3_T = 4.2, 1.7, 5.2, 2.2, 5.7, 2.6   # slot width, slot thickness
TAB = 5.0                                        # tab behind a servo ear
SPL_ENG = 4.7                                    # travel needed to push a clamped horn on the spline = far-side gap
BW, BP = 2.8, 2.6                                # wall behind a servo that carries the bush; the plate that turns on it
BUSH_OD, BUSH_FL, BUSH_FT = 6.0, 10.0, 1.6
HY = HC / 2
YH0, YH1 = HY + ARM_Z0, HY + ARM_Z0 + PT         # horn plate layer, 19.5 .. 22.7 from the leg's mid plane
YB0 = HY + c + BW                                # outer face of a back wall, 15.6
YK0, YK1 = YB0 + SPL_ENG, YB0 + SPL_ENG + BP     # far-side plate layer, 20.3 .. 22.9
# ---- leg ----
XK, FEM, TIB = 9.0, 36.0, 66.0
KZ = ARM_Z0 + PT_COXA + c + W / 2                # knee axis above the hip case top, 17.8
A0, SPLAY = -15.0, 45.0                          # stance: thigh 15 deg below level, shin plumb
ANG_HIP, ANG_SHIN, ANG_FING = 12.0, -20.0, 33.0  # horn arm directions in the driven part
WEB0, WEB1, FOOT1, FOOTZ = 14.5, 18.0, 21.0, -17.0
CRZ0, CRZ1 = -HC - c - 2.0, -HC - c              # cradle floor under the hip servo
BOSS_R, ARMZ0, ARMZ1 = 3.3, CRZ0 - 0.4 - 3.0, CRZ0 - 0.4
BRV0, BRV1 = W / 2 + c, W / 2 + c + 2.2          # thigh bridge, above the foot servo
BARZ0, BARZ1 = -19.2, -13.2                      # shin cross bar (thigh's ear tab sweeps 12.0, bridge end 13.1)
SOLE_X = -12.0                                   # foot contact, inboard of the ankle axis: shortens the knee lever
# ---- claw (shin frame) ----
PZC = -37.0                                      # finger pivot = claw servo shaft
XT = -8.0                                        # thumb's grip face
BRICK = 15.8
PHI_B, PHI_T, PHI_OPEN = 32.0, 10.0, 75.0
JW = 8.0
HT0, HT1 = -63.5, -56.5                          # tool handle band
TON0, TON1, TONT, TONH = 11.1, 21.5, 3.0, 5.8    # tongue from / to (along the arc), thickness, height (TON0 was 10.7: the handle cheeks are now 1.6 thick, not 1.2)
FIT, LEAD, MOUTH, NUB = 0.5, 2.0, 3.5, 0.8
AD, THD = 40.0, 132.0                            # docking pose: thigh angle, hip angle; shin plumb
# ---- chassis ----
XI, YI, XO, YW = 50.5, 30.5, 52.7, 32.7
XH, YH = XO + 1.6 + W / 2 + c, 34.0              # 60.6, 34
ZB, ZFL = -32.5, -30.5                           # belly, floor top
B1Z, PILLAR = -27.5, 22.0
B2Z = B1Z + 1.6 + PILLAR
ZT, LIDT = B2Z + 1.6 + 4.0, 2.4                  # tub top: 4 mm above the second board (ASSUMED enough)
POSTS = [(sx * 46.0, sy * 26.0) for sx in (1, -1) for sy in (1, -1)]
LIDS = [(XO + 3.7, 0.0), (-XO - 3.7, 0.0), (0.0, YW + 3.4), (0.0, -YW - 3.4)]
NOSE1 = 60.0
XR, ZR0, ZR1 = 16.0, -31.0, -16.0                # holster rail on each side wall (placed after the first check)
WIN = (27.0, 19.0)
BL, BWI, BD, BT, BR = 72.0, 56.0, 30.0, 1.5, 15.0
NYLON, TPU_D = 1.01, 1.21
BOARDS_G = 60.0                                  # ASSUMED, as r4_common

# ================================================================= helpers
def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))

def rbox(x0, x1, y0, y1, z0, z1, r, axis="|Z"):
    return box(x0, x1, y0, y1, z0, z1).edges(axis).fillet(r)

def zc(x, y, r, z0, z1):
    return cq.Workplane("XY").circle(r).extrude(z1 - z0).translate((x, y, z0))

def yc(x, z, r, y0, y1):
    return cq.Workplane("XZ").circle(r).extrude(-(y1 - y0)).translate((x, y0, z))

def xc(y, z, r, x0, x1):
    return cq.Workplane("YZ").circle(r).extrude(x1 - x0).translate((x0, y, z))

def circ(x, z, r, n=40):
    return [(x + r * math.cos(t), z + r * math.sin(t)) for t in np.linspace(0, 2 * math.pi, n, endpoint=False)]

def hull(*P):
    P = np.vstack([np.array(p, float).reshape(-1, 2) for p in P])
    return [tuple(map(float, P[i])) for i in ConvexHull(P).vertices]

def pxy(poly, z0, z1):
    return cq.Workplane("XY").polyline(poly).close().extrude(z1 - z0).translate((0, 0, z0))

def pxz(poly, y0, y1):               # outline in (x, z), from y0 to y1
    return cq.Workplane("XZ").polyline(poly).close().extrude(-(y1 - y0)).translate((0, y0, 0))

def Rz(deg):
    a = math.radians(deg)
    return np.array([[math.cos(a), -math.sin(a), 0, 0], [math.sin(a), math.cos(a), 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.0]])

def Ry_up(deg):                      # turn about y so that +x rises towards +z
    a = math.radians(deg)
    return np.array([[math.cos(a), 0, -math.sin(a), 0], [0, 1, 0, 0], [math.sin(a), 0, math.cos(a), 0], [0, 0, 0, 1.0]])

def Rx(deg):
    a = math.radians(deg)
    return np.array([[1, 0, 0, 0], [0, math.cos(a), -math.sin(a), 0], [0, math.sin(a), math.cos(a), 0], [0, 0, 0, 1.0]])

def Ry(deg):
    return Ry_up(-deg)

def Tr(x, y, z):
    M = np.eye(4)
    M[:3, 3] = (x, y, z)
    return M

def frame(xi, yi, zi, o=(0, 0, 0)):
    M = np.eye(4)
    M[:3, 0], M[:3, 1], M[:3, 2], M[:3, 3] = xi, yi, zi, o
    return M

MY, MX = np.diag([1.0, -1.0, 1.0, 1.0]), np.diag([-1.0, 1.0, 1.0, 1.0])

def tf(sol, M):                      # a solid moved by a 4 x 4 matrix; a mirroring matrix mirrors the solid first
    M = np.asarray(M, float)
    if np.linalg.det(M[:3, :3]) < 0:
        sol, M = sol.mirror("XZ"), M @ MY
    t = gp_Trsf()
    t.SetValues(*[float(v) for v in M[:3].ravel()])
    return cq.Workplane(obj=sol.val().moved(cq.Location(t)))

def mvp(M, p):
    return (np.asarray(M) @ np.array([p[0], p[1], p[2], 1.0]))[:3]

def hexz(x, y, z0, z1, af):          # hexagonal prism along z, flats facing +-y
    return cq.Workplane("XY").polygon(6, af / math.cos(math.pi / 6)).extrude(z1 - z0).translate((x, y, z0))

def vol(a, b):
    try:
        return a.intersect(b).val().Volume()
    except Exception:
        return 0.0

def bbx(sol):
    b = sol.val().BoundingBox()
    return np.array([b.xmin, b.ymin, b.zmin]), np.array([b.xmax, b.ymax, b.zmax])

SIDE_P = frame((1, 0, 0), (0, 0, -1), (0, 1, 0))      # servo on its side: shaft +y, long end -x
SIDE_N = frame((1, 0, 0), (0, 0, 1), (0, -1, 0))      # shaft -y, long end -x
END_N = frame((0, 0, -1), (1, 0, 0), (0, -1, 0))      # standing on end: shaft -y at the lower end
MS_KNEE = Tr(XK, HY, KZ) @ SIDE_P                     # in the leg frame
MS_FOOT = Tr(FEM, -HY, 0) @ SIDE_N                    # in the thigh frame
MS_CLAW = Tr(0, -HY, PZC) @ END_N                     # in the shin frame
MH_THIGH, MH_SHIN = Tr(0, HY, 0) @ SIDE_P, Tr(0, -HY, 0) @ SIDE_N   # the driving servo's frame seen from the driven part

def M_thigh(a):
    return Tr(XK, 0, KZ) @ Ry_up(a)

def M_shin(a, g):
    return M_thigh(a) @ Tr(FEM, 0, 0) @ Ry_up(g)

def M_fing(phi):                     # finger is modelled in the brick pose
    return Tr(0, 0, PZC) @ Ry_up(phi - PHI_B) @ Tr(0, 0, -PZC)

# ================================================================= servo, horn, clamp (frame S)
def servo():
    s = box(-(L - OFF), OFF, -W / 2, W / 2, -HC, 0).edges("|Z").fillet(0.6)
    e = box(-(L - OFF) - EO, OFF + EO, -W / 2, W / 2, -EAR_DROP - EAR_T, -EAR_DROP)
    for x in HOLE_X:
        e = e.cut(zc(x, 0, 1.0, -6, 0))
    return s.union(e).union(zc(0, 0, CAS_R, 0, CAS_H)).union(zc(BUMP_X, 0, BUMP_R, 0, CAS_H)).union(zc(0, 0, SPL_R, 0, SPL_H))

def lead_stubs():                    # ASSUMED: the lead leaves an end face at the bottom; which end is not recorded, so both are kept free
    return box(OFF, OFF + 3.0, -2.5, 2.5, -HC + 0.5, -HC + 3.0).union(box(-(L - OFF) - 3.0, -(L - OFF), -2.5, 2.5, -HC + 0.5, -HC + 3.0))

def arm_outline(cl):
    r2 = TIP_W / 2 + cl
    d = HORN_L + cl - r2
    x0 = math.sqrt((HUB_D / 2) ** 2 - (ROOT_W / 2) ** 2) - 0.8
    return hull([(x0, ROOT_W / 2 + cl), (x0, -ROOT_W / 2 - cl)], circ(d, 0, r2, 48))

def horn(ang):
    h = zc(0, 0, HUB_D / 2, ARM_Z0 - 2.5, ARM_Z0 + ARM_T + 0.5).union(pxy(arm_outline(0.0), ARM_Z0, ARM_Z0 + ARM_T))
    return h.union(zc(0, 0, 2.0, ARM_Z0 + ARM_T + 0.5, ARM_Z0 + ARM_T + 2.0)).rotate((0, 0, 0), (0, 0, 1), ang)   # with its screw head

def lobe(ang, r=RING, w=LOBE_W):     # outline of a horn plate / cap: ring round the hub, wider round the two clamp screws
    a = math.radians(ang)
    d, n = np.array([math.cos(a), math.sin(a)]), np.array([-math.sin(a), math.cos(a)])
    return circ(0, 0, r) + [tuple(u * d + s * w * n) for u in (LOBE0, LOBE1) for s in (1, -1)]

def clamp_xy(ang):                   # the two clamp screws
    a = math.radians(ang)
    d, n = np.array([math.cos(a), math.sin(a)]), np.array([-math.sin(a), math.cos(a)])
    return [tuple(CSX * d + s * CSY * n) for s in (1, -1)]

def horn_cut(pt, ang):               # what the horn clamp removes from a plate lying at z = ARM_Z0 .. ARM_Z0 + pt
    k = pxy(arm_outline(FITC), ARM_Z0 - 0.01, ARM_Z0 + ARM_T + 0.15).union(zc(0, 0, HUB_D / 2 + FITC, ARM_Z0 - 3, ARM_Z0 + pt + 1))
    k = k.rotate((0, 0, 0), (0, 0, 1), ang)
    for x, y in clamp_xy(ang):
        k = k.union(zc(x, y, M2, ARM_Z0 - 3, ARM_Z0 + pt + 1))
        k = k.union(hexz(0, 0, ARM_Z0 + 1.5, ARM_Z0 + pt + 0.1, NUT2).rotate((0, 0, 0), (0, 0, 1), ang).translate((x, y, 0)))
    return k

def horn_cap(ang):                   # 2 mm plate on the servo side of the arm, as the femur base; countersunk from the servo side
    k = pxy(hull(lobe(ang)), ARM_Z0 - CAP_T, ARM_Z0).cut(zc(0, 0, HUB_D / 2 + FITC, ARM_Z0 - 3, ARM_Z0 + 1))
    for x, y in clamp_xy(ang):
        k = k.cut(zc(x, y, M2, ARM_Z0 - 3, ARM_Z0 + 1))
        k = k.cut(cq.Workplane("XY").circle(2.1).workplane(offset=0.9).circle(M2).loft().translate((x, y, ARM_Z0 - CAP_T - 0.01)))
    return k

def bush():                          # top-hat bush, axis +z, seat at z = 0, flange outside
    b = zc(0, 0, BUSH_OD / 2, 0, SPL_ENG + BP + 0.3).union(zc(0, 0, BUSH_FL / 2, SPL_ENG + BP + 0.3, SPL_ENG + BP + 0.3 + BUSH_FT))
    return b.cut(zc(0, 0, M2, -1, 20))
BUSH_LEN = SPL_ENG + BP + 0.3 + BUSH_FT

# fasteners: (kind, point under the head, unit direction of travel, in which group frame)
SCREWS = []
SPEC = {"M2x12": (1.0, 12.0, 1.9, 1.6), "M2x5F": (1.0, 5.0, 2.0, 0.0), "M2.5x10": (1.25, 10.0, 2.3, 1.9), "M2.5x6": (1.25, 6.0, 2.3, 1.9), "M3x8": (1.5, 8.0, 2.8, 2.2)}

def scr(group, kind, p, d, note=""):
    d = np.asarray(d, float)
    SCREWS.append((group, kind, np.asarray(p, float), d / np.linalg.norm(d), note))

def screw_solid(kind, p, d):
    r, ln, hr, hh = SPEC[kind]
    s = zc(0, 0, r - 0.05, 0, ln)
    if hh:
        s = s.union(zc(0, 0, hr, -hh, 0))
    z = np.asarray(d, float)
    x = np.cross(z, (1, 0, 0)) if abs(z[0]) < 0.9 else np.cross(z, (0, 1, 0))
    x /= np.linalg.norm(x)
    return tf(s, frame(x, np.cross(z, x), z, p))

def driver(kind, p, d, ln=30.0):     # the room a screwdriver needs behind the head
    r, _, hr, hh = SPEC[kind]
    z = np.asarray(d, float)
    x = np.cross(z, (1, 0, 0)) if abs(z[0]) < 0.9 else np.cross(z, (0, 1, 0))
    x /= np.linalg.norm(x)
    return tf(zc(0, 0, max(hr, 2.0) + 0.1, -ln, -max(hh, 0.05)), frame(x, np.cross(z, x), z, p))

def ear_screws(group, MS):           # two M2 x 12 through the ears of a servo placed by MS (frame S -> group)
    for x in HOLE_X:
        scr(group, "M2x12", mvp(MS, (x, 0, -EAR_DROP)), MS[:3, :3] @ np.array([0, 0, -1.0]), "ear")

def clamp_screws(group, MH, ang):
    for x, y in clamp_xy(ang):
        scr(group, "M2x5F", mvp(MH, (x, y, ARM_Z0 - CAP_T)), MH[:3, :3] @ np.array([0, 0, 1.0]), "clamp")

# ================================================================= leg parts
def coxa():                          # leg frame, hand L (knee horn at +y)
    x0, x1 = XK - (L - OFF) - 2.75 - 2.5, XK + OFF + 2.75 + 2.5           # ends of the two ear tabs, -13.75 and 19.25
    z0, z1 = ARM_Z0, ARM_Z0 + PT_COXA
    p = rbox(x0, x1, -YB0, HY, z0, z1, 2.0)
    kt = KZ + W / 2
    p = p.union(box(x0, XK - (L - OFF) - c, HY - EAR_DROP - EAR_T - TAB, HY - EAR_DROP - EAR_T, z1, kt))                  # tab behind the inner ear
    p = p.union(box(XK + OFF + c, x1, HY - EAR_DROP - EAR_T - TAB, HY - EAR_DROP - EAR_T, z1, kt))                        # and the outer ear
    p = p.union(box(XK - 8.0, XK + OFF, -YB0, -HY - c, z1, kt + c))                                                      # back wall: carries the knee bush
    p = p.union(box(WEB0, WEB1, -1.5, 5.5, ARMZ1, z0 + 0.5)).union(box(WEB0, FOOT1, -7.0, 7.0, ARMZ1, FOOTZ))             # web and foot, outside the cradle's 13 mm circle
    ty = HY - EAR_DROP - EAR_T - TAB
    for xh in (XK + HOLE_X[0], XK + HOLE_X[1]):
        p = p.cut(yc(xh, KZ, M2, ty - 1, HY)).cut(box(xh - 5.2, xh + 5.2, ty - 0.01, ty + NUT2_T, KZ - NUT2 / 2, KZ + NUT2 / 2))   # ear screw, nut slot on the back of the tab
    p = p.cut(yc(XK, KZ, M2, -YB0 - 1, -HY)).cut(tf(hexz(0, 0, 0, NUT2_T + 0.01, NUT2), frame((1, 0, 0), (0, 0, 1), (0, -1, 0), (XK, -HY - c + 0.01, KZ))))   # bush screw, nut trapped by the servo
    p = p.cut(horn_cut(PT_COXA, ANG_HIP))
    for sy in (1.0, -1.0):                                                 # arm screws from below, nut slots open to the outside
        p = p.cut(zc(WEB0 + 3.3, sy * 4.5, M2, ARMZ1 - 1, FOOTZ + 1)).cut(box(WEB0 + 3.3 - NUT2 / 2, FOOT1 + 1, sy * 4.5 - NUT2 / 2, sy * 4.5 + NUT2 / 2, ARMZ1 + 2.0, ARMZ1 + 2.0 + NUT2_T + 0.2))
    trim = box(XK, 40, -8.6, -2.6, z0 - 0.1, 40).cut(yc(XK, KZ, 12.6, -9, -2))   # the thigh's inner ear tab passes here when the thigh points down
    p = p.cut(trim)
    return p.cut(box(x0 - 1, x0 + 2.5, -YB0 + 2.5, -YB0 + 7.5, z0 - 1, z1 + 1))                                         # lead notch at the inboard edge

def coxa_arm():                      # turns on the boss under the hip cradle; same part for all four legs
    a = pxy(hull(circ(0, 0, 6.5), [(WEB0, -7.0), (WEB0, 7.0), (FOOT1, -7.0), (FOOT1, 7.0)]), ARMZ0, ARMZ1).cut(zc(0, 0, BOSS_R + 0.2, ARMZ0 - 1, ARMZ1 + 1))
    for sy in (1.0, -1.0):
        a = a.cut(zc(WEB0 + 3.3, sy * 4.5, M2, ARMZ0 - 1, ARMZ1 + 1))
    return a

U_FULL, U_K = 27.5, 19.5             # the thigh's bridge is full width up to here; shorter on the far-plate side, where the shin's horn plate swings up
def thigh():                         # thigh frame: knee axis at the origin, u = x along the thigh, v = z; hand L
    hp = [(x, -y) for x, y in lobe(0.0)]
    P = pxz(hull(hp, [(U_FULL, BRV1), (U_FULL, 3.5), (14.0, BRV1)]), YH0, YH1)
    K = pxz(hull(circ(0, 0, 6.5), [(U_K, BRV1), (U_K, 2.0), (14.0, BRV1)]), -YK1, -YK0)
    ue = FEM + OFF + 2.75 + 2.5
    t = P.union(K).union(box(14.0, U_K, -YK1, YH1, BRV0, BRV1)).union(box(14.0, U_FULL, -YH0 + 2.3, YH1, BRV0, BRV1)).union(box(U_FULL - 0.01, ue, -YH0 + 2.3, YB0, BRV0, BRV1))
    ty0, ty1 = -HY + EAR_DROP + EAR_T, -HY + EAR_DROP + EAR_T + TAB        # tabs behind the foot servo's ears, -8 .. -3
    t = t.union(box(FEM + HOLE_X[1] - 2.5, FEM - (L - OFF) - c, ty0, ty1, -W / 2, BRV0 + 0.01)).union(box(FEM + OFF + c, ue, ty0, ty1, -W / 2, BRV0 + 0.01))
    t = t.union(box(FEM - 8.0, FEM + OFF + c, HY + c, YB0, -W / 2 - c, BRV0 + 0.01))                                      # wall behind the foot servo: carries the ankle bush
    t = t.cut(pxz([(ue - 1.2, BRV1 + 0.01), (ue + 0.01, BRV1 + 0.01), (ue + 0.01, BRV1 - 1.2)], -YH0, YB0 + 1))   # so the shin's cross bar can pass over the end
    t = t.cut(tf(horn_cut(PT, 0.0), MH_THIGH))
    t = t.cut(yc(0, 0, BUSH_OD / 2 + 0.2, -YK1 - 1, -YK0 + 1))
    for xh in (FEM + HOLE_X[0], FEM + HOLE_X[1]):
        t = t.cut(yc(xh, 0, M2, -HY, ty1 + 1)).cut(box(xh - 5.2, xh + 5.2, ty1 - NUT2_T, ty1 + 0.01, -NUT2 / 2, NUT2 / 2))
    t = t.cut(yc(FEM + HOLE_X[1], 0, 2.3, -YK1 - 1, -YK0 + 1))            # driver hole for the inner ear screw
    for x, y in clamp_xy(0.0):                                             # driver holes for the clamp screws, through the far plate
        t = t.cut(yc(x, -y, 2.3, -YK1 - 1, -YK0 + 1))
    for y in (2.0, 8.0):                                                   # two slots for a small cable tie round the leads
        t = t.cut(box(30.0, 33.0, y, y + 1.6, BRV0 - 1, BRV1 + 1))
    t = t.cut(yc(FEM, 0, M2, HY, YB0 + 1)).cut(tf(hexz(0, 0, 0, NUT2_T + 0.01, NUT2), frame((1, 0, 0), (0, 0, -1), (0, 1, 0), (FEM, HY + c - 0.01, 0))))
    return t

def fork():                          # shin frame: ankle axis at the origin, z up the shin; horn at -y, bush at +y
    hp = [(x, y) for x, y in lobe(ANG_SHIN)]
    s = pxz(hull(hp, [(-RING, BARZ0), (RING, BARZ0)]), -YH1, -YH0)
    s = s.union(pxz(hull(circ(0, 0, 6.5), [(-6.5, BARZ0), (6.5, BARZ0)]), YK0, YK1))
    s = s.union(box(-6.5, 6.5, -YH1, YK1, BARZ0, BARZ1))
    s = s.cut(tf(horn_cut(PT, ANG_SHIN), MH_SHIN)).cut(yc(0, 0, BUSH_OD / 2 + 0.2, YK0 - 1, YK1 + 1))
    for x, y in clamp_xy(ANG_SHIN):
        s = s.cut(yc(x, y, 2.3, YK0 - 1, YK1 + 1))
    return s

def shin():                          # rear legs: fork, leg, peg for the rubber boot
    s = fork()
    col = (cq.Workplane("XY").workplane(offset=-52.0).center(SOLE_X, 0).circle(4.2).workplane(offset=52.0 + BARZ0 + 0.3).center(-SOLE_X, 0).rect(13.0, 16.0).loft())
    s = s.union(col).union(zc(SOLE_X, 0, 4.0, -TIB + 1.7, -51.9)).union(zc(SOLE_X, 0, 4.6, -TIB + 4.5, -TIB + 6.0))
    return s

def boot():
    b = zc(SOLE_X, 0, 6.2, -TIB + 2.0, -TIB + 9.5).union(cq.Workplane("XY").sphere(6.2).translate((SOLE_X, 0, -TIB + 6.2)).intersect(box(-40, 40, -40, 40, -TIB, -TIB + 6.2)))
    b = b.intersect(box(-40, 40, -40, 40, -TIB, -TIB + 9.5))
    return b.cut(zc(SOLE_X, 0, 4.1, -TIB + 1.7, -TIB + 10)).cut(zc(SOLE_X, 0, 4.7, -TIB + 4.4, -TIB + 6.1))

TH0, TH1 = -14.8, -10.0              # thumb core, x
def cshin():                         # front legs: fork, frame for the claw servo (in from the outboard side), thumb
    s = fork()
    eb = HY - EAR_DROP - EAR_T                                            # ears' back face at y = -8
    s = s.union(box(-8.5, -W / 2 - c, -eb - 2.3, YB0 - 0.8, -47.5, BARZ0 + 0.01))                                         # spine, inboard of the servo
    s = s.union(box(-8.5, W / 2 + c, HY + c, YB0 - 0.8, -47.5, BARZ0 + 0.01))                                             # plate behind the servo's underside
    zl = PZC - OFF - 2.75                                                  # lower ear screw
    s = s.union(box(-W / 2 - c - 0.01, W / 2, -eb, -eb + TAB, zl - 2.5, PZC - OFF - c))                                   # tab behind the lower ear
    s = s.union(box(TH0, -W / 2 - c, -7.0, 7.0, -52.0, -44.0)).union(box(TH0, TH1, -7.0, 7.0, -TIB + 2.0, -51.9))        # thumb
    zu = PZC + (L - OFF) + 2.75                                            # upper ear screw, inside the cross bar
    s = s.cut(box(-W / 2 - c, 7.0, -eb - EAR_T - c, -eb + 0.01, BARZ0 - 0.1, PZC + (L - OFF) + EO + c))                    # the upper ear slides into the bar
    s = s.cut(yc(0, zu, M2, -eb - 1, 2.5)).cut(box(-NUT2 / 2, 7.0, -eb + 3.3, -eb + 3.3 + NUT2_T + 0.2, zu - NUT2 / 2, zu + NUT2 / 2))
    s = s.cut(yc(0, zu, 2.3, -YH1 - 1, -eb - EAR_T + 0.01)).cut(box(-2.3, 2.3, -YH0 - 0.01, -eb - EAR_T + 0.01, BARZ0 - 0.1, zu))                                                                        # driver hole through the horn plate
    s = s.cut(yc(0, zl, M2, -eb - 1, -eb + TAB + 1)).cut(box(-7, 7, -eb + TAB - NUT2_T, -eb + TAB + 0.01, zl - NUT2 / 2, zl + NUT2 / 2))
    s = s.cut(box(-3.0, 7.0, 8.5, HY + c + 0.01, BARZ0 - 0.1, BARZ1 + 0.1))                                              # lead notch up through the bar
    for x in (-4.0, 2.4):                                                  # two slots for a cable tie round the claw lead
        s = s.cut(box(x, x + 1.6, HY, YB0, -31.0, -28.0))
    for sy in (1.0, -1.0):                                                 # groove for the shoe's bead
        s = s.cut(box(TH0 - 1, TH1 + 1, sy * 7.0 - 0.6, sy * 7.0 + 0.6, -57.0, -55.5))
    return s

def shoe():                          # TPU: sole and grip face of the thumb; groove for the tools' rib
    o = box(-16.4, XT, -JW - 0.7, JW + 0.7, -TIB, -53.0)
    try:
        o = o.edges("|Y and <Z").fillet(2.0)
    except Exception:
        pass
    o = o.cut(box(TH0 - 0.1, TH1 + 0.1, -7.1, 7.1, -TIB + 1.9, -50))
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * 7.1, sy * 6.6))
        o = o.union(box(TH0 - 0.1, TH1 + 0.1, y0, y1, -56.9, -55.6))
    return o.cut(yc(XT + 0.3, (HT0 + HT1) / 2, 1.3, -JW - 1, JW + 1))

PAD_X = XT + BRICK                   # finger's grip face in the brick pose
def finger():                        # shin frame, BRICK pose (grip face plumb); on the claw servo's horn only
    lp = [(y, PZC - x) for x, y in lobe(ANG_FING)]                         # S (x, y) -> shin (x = S y, z = PZC - S x)
    sec = [(PAD_X + 1.2, -48.5), (PAD_X + 4.2, -48.5), (PAD_X + 4.2, -53.0), (PAD_X + 1.2, -53.0)]
    f = pxz(hull(lp, sec), -YH1, -YH0)
    f = f.union(box(PAD_X + 1.2, PAD_X + 4.2, -YH1, JW, -53.0, -48.5)).union(box(PAD_X + 1.2, PAD_X + 4.2, -JW, JW, -63.0, -52.9))
    return f.cut(tf(horn_cut(PT, ANG_FING), MS_CLAW))

def fpad():                          # TPU sock on the finger's paddle
    return box(PAD_X, PAD_X + 5.4, -JW - 1.2, JW + 1.2, -64.0, -53.3).cut(box(PAD_X + 1.1, PAD_X + 4.3, -JW - 0.1, JW + 0.1, -63.1, -50))

# ================================================================= tools (shin frame, as held; hand L: tongue towards +y)
RA_D = XK + FEM * math.cos(math.radians(AD))      # hip axis to ankle axis at the dock
def face_x(z):                       # finger's grip face at PHI_T, x at height z
    P = [mvp(M_fing(PHI_T), (PAD_X, 0, zz)) for zz in (-64.0, -53.3)]
    return P[0][0] + (z - P[0][2]) * (P[1][0] - P[0][0]) / (P[1][2] - P[0][2])
TX = (XT + face_x((HT0 + HT1) / 2)) / 2           # middle of the handle
RT = RA_D + TX                                    # tongue radius round the hip axis
TZ0, TZ1 = HT0 + 0.6, HT0 + 0.6 + TONH

def arc_band(half, y0, y1, z0, z1):  # curved bar round the hip axis, which stands at x = -RA_D in this frame
    return zc(-RA_D, 0, RT + half, z0, z1).cut(zc(-RA_D, 0, RT - half, z0 - 1, z1 + 1)).intersect(box(-RA_D, 60, y0, y1, z0 - 1, z1 + 1))

def handle():
    h = pxz([(XT + 0.05, HT0), (face_x(HT0) - 0.05, HT0), (face_x(HT1) - 0.05, HT1), (XT + 0.05, HT1)], -JW - 1.6, JW + 1.6)
    h = h.union(yc(XT + 0.3, (HT0 + HT1) / 2, 1.1, -JW - 1.6, JW + 1.6))                 # rib: sits in the thumb's groove, sets the height
    for y0, y1 in ((JW + 1.5, TON0), (-TON0, -JW - 1.5)):                               # cheeks either side of the jaws
        h = h.union(box(XT - 4.0, face_x(HT1) + 3.0, y0, y1, HT0, HT1))
    h = h.union(arc_band(TONT / 2, TON0 - 0.5, TON1, TZ0, TZ1))
    return h.union(arc_band(TONT / 2, TON1 - 3.0, TON1, TZ0 - NUB, TZ0 + 0.1))           # nub that drops into the holster's pit

# ---- tool set of 2026-12-24: duster (left claw / left holster) and leg mop (right claw / right holster), both on the wedge handle
PAD_T = 3.0                                       # ASSUMED: hook tape plus microfibre pad, pressed
def neck(y0, z0=-62.0):              # low bar under the finger's horn plate and cross bar
    return box(-7.0, 3.0, y0, -TON0 + 0.1, z0, HT1)

DU0, DU1 = -62.0, -25.0                           # duster paddle, beyond the finger's horn plate (which ends at y = -22.7); flat and low, under the finger's cross bar
def duster():                        # flat paddle with three slots: a microfibre strip is woven through them (or a chenille sleeve pulled over it)
    bl = rbox(-9.0, 6.5, DU0, DU1, -62.0, -59.2, 3.0)
    for y in (DU0 + 7.0, (DU0 + DU1) / 2, DU1 - 7.0):
        bl = bl.cut(box(-6.5, 4.0, y - 1.3, y + 1.3, -70, -50))
    return handle().union(neck(DU1 - 3.0)).union(bl)

def cloth():                         # bought soft part, picture only: the strip on the paddle, its tail beyond the tip
    return box(-6.0, 3.5, DU0 - 24.0, DU1 - 4.0, -62.9, -58.3).cut(box(-10, 8, DU0 - 0.2, DU1, -62.1, -59.1))

MPY0, MPY1 = -54.0, -24.0                         # leg mop plate
def mop_leg():                       # drawn as a LEFT tool (exported mirrored): pad plate beside the sole, its pad on the floor with the foot
    return handle().union(neck(MPY1 - 3.0, -TIB + PAD_T)).union(rbox(-14.0, 8.0, MPY0, MPY1, -TIB + PAD_T, -TIB + PAD_T + 2.4, 3.0))

def mlpad():                         # bought, picture only
    return box(-14.0, 8.0, MPY0, MPY1, -TIB, -TIB + PAD_T)

def M_dock():
    return Tr(XH, YH, 0) @ Rz(THD) @ M_shin(AD, -AD)

YM = TON0 + 0.3                      # the holster's mouth plane, in the docking shin frame
def holster():                       # chassis frame, left side
    Md = M_dock()
    hx, zf = TONT / 2 + FIT, TZ0 - NUB - 0.3                             # slot floor: the nub clears it by 0.3 on the way in
    zt = TZ1 + FIT
    ys = np.linspace(YM, TON1 + 1.0, 12)
    pts = np.array([mvp(Md, (-RA_D + math.sqrt(RT ** 2 - y ** 2) + s, y, 0)) for y in ys for s in (-hx - 2.4, hx + 2.4)])
    z0, z1 = mvp(Md, (0, 0, zf - 1.0 - 2.0))[2], mvp(Md, (0, 0, zt + 2.0))[2]
    blk = box(pts[:, 0].min(), pts[:, 0].max(), YW + 0.25, pts[:, 1].max(), z0, z1)
    blk = blk.union(box(XR - 9.5, XR + 13.0, YW + 0.25, YW + 7.0, ZR0 + 0.0, z1))                                        # spine on the rail, with a skirt for the lock screw
    keep = tf(box(-200, 200, YM, 300, -200, 200), Md)
    blk = blk.intersect(keep.union(box(XR - 9.5, XR + 13.0, YW, YW + 7.0, -100, 100)))
    slot = arc_band(hx, YM - 1, TON1 + 1.0, zf, zt).union(arc_band(hx, TON1 - 3.4, TON1 + 1.0, zf - 1.0, zf + 0.1))       # slot and the pit for the nub
    xm = lambda y: -RA_D + math.sqrt(RT ** 2 - y ** 2)
    zm, hz = (zf + zt) / 2, (zt - zf) / 2
    lead = (cq.Workplane("XZ").center(xm(YM), zm).rect(2 * (hx + LEAD), 2 * (hz + LEAD)).workplane(offset=-MOUTH).center(xm(YM + MOUTH) - xm(YM), 0).rect(2 * hx, 2 * hz).loft().translate((0, YM - 0.01, 0)))
    blk = blk.cut(tf(slot.union(lead), Md))
    blk = blk.cut(rail_y(XR, ZR0 - 1, ZR1 + 0.2, 0.25))
    zs = ZR0 + 4.5
    return blk.cut(yc(XR, zs, M3, YW, YW + 8))

def rail_y(x, z0, z1, g=0.0):        # house dovetail (9 root, 14 face, 4 deep) standing on the left side wall
    pts = [(x - 4.5 - g, YW - 0.01), (x - 7.0 - g, YW + 4.0 + g), (x + 7.0 + g, YW + 4.0 + g), (x + 4.5 + g, YW - 0.01)]
    return pxy(pts, z0, z1)

def rail_x(z0, z1):                  # the same on the nose
    pts = [(NOSE1 - 0.01, -4.5), (NOSE1 + 4.0, -7.0), (NOSE1 + 4.0, 7.0), (NOSE1 - 0.01, 4.5)]
    return pxy(pts, z0, z1)

# ================================================================= chassis
MS_HIP = Tr(XH, YH, 0) @ Rz(90.0)                                          # front left hip servo in the chassis
def four(sol):
    return [sol, sol.mirror("XZ"), sol.mirror("YZ"), sol.mirror("XZ").mirror("YZ")]

def cradle():                        # front left: what is added to the tub, and what is cut
    y0, y1 = YH - (L - OFF) - 2.75 - 2.75, YH + OFF + 2.75 + 2.5        # 11.0 .. 43.5: inside 13 mm of the hip axis where the coxa's web passes
    add = box(XO - 0.01, XH + 8.5, y0, y1, CRZ0, -EAR_DROP - EAR_T).union(zc(XH, YH, BOSS_R, ARMZ0 + 0.2, CRZ0 + 0.01))
    cut = box(XH - W / 2 - c, XH + W / 2 + c, YH - (L - OFF) - c, YH + OFF + c, CRZ1, 5)
    cut = cut.union(box(XO, XH - W / 2 - c + 0.1, YH - 20.8, YH + 8.3, CRZ1, -19.0))                                    # lead channel along the tub's end wall
    cut = cut.union(box(XO, XH + 3.0, YH + OFF + c - 0.1, YH + 8.3, CRZ1, -21.0)).union(box(XO, XH + 3.0, YH - 20.8, YH - (L - OFF) - c + 0.1, CRZ1, -21.0))
    cut = cut.union(box(XI - 0.1, XO + 0.1, YH - 15.0, YH - 5.0, CRZ1, -19.0))                                          # port into the tub, above the main board
    for yh, ya, yb in ((YH + HOLE_X[0], YH + HOLE_X[0] - NUT2 / 2, y1 + 1), (YH + HOLE_X[1], y0 - 1, YH + HOLE_X[1] + NUT2 / 2)):
        cut = cut.union(zc(XH, yh, M2, -16.0, 0)).union(box(XH - NUT2 / 2, XH + NUT2 / 2, ya, yb, -EAR_DROP - EAR_T - 3.3 - NUT2_T - 0.2, -EAR_DROP - EAR_T - 3.3))
    return add, cut

def tub():
    t = rbox(-XO, XO, -YW, YW, ZB, ZT, 3.0)
    add, cut = cradle()
    for s in four(add):
        t = t.union(s)
    for sx in (1.0, -1.0):                                                 # nose blocks, front and back: tool rail, lid screw
        x0, x1 = sorted((sx * (XO - 0.01), sx * NOSE1))
        t = t.union(box(x0, x1, -6.0, 6.0, -20.0, ZT))
        r = rail_x(-18.0, -2.0)
        t = t.union(r if sx > 0 else r.mirror("YZ"))
    for sy in (1.0, -1.0):                                                 # side bosses for the lid, holster rails
        y0, y1 = sorted((sy * (YW - 0.01), sy * (YW + 6.9)))
        t = t.union(box(-4.5, 4.5, y0, y1, -9.0, ZT))
        r = rail_y(XR, ZR0, ZR1)
        t = t.union(r if sy > 0 else r.mirror("XZ"))
    t = t.cut(box(-XI, XI, -YI, YI, ZFL, ZT + 1))
    for x, y in POSTS:                                                     # board posts; M2.5 x 10 from below into the 22 mm standoffs
        t = t.union(zc(x, y, 4.5, ZFL - 0.01, B1Z)).cut(zc(x, y, M25, ZB - 1, B1Z + 1)).cut(zc(x, y, 2.7, ZB - 1, ZFL))
    for s in four(cut):
        t = t.cut(s)
    for sx in (1.0, -1.0):
        xl = sx * (XO + 3.7)
        t = t.cut(zc(xl, 0, M25, -8.0, ZT + 1)).cut(box(xl - NUT25 / 2, xl + NUT25 / 2, -NUT25 / 2, 7.0, -5.9, -5.9 + NUT25_T))            # lid nut, in from the side
        t = t.cut(xc(0, -12.0, M3, sx * (XO + 1.0) if sx > 0 else -NOSE1 - 5, NOSE1 + 5 if sx > 0 else -XO - 1.0))
        x0, x1 = sorted((sx * (XO + 2.4), sx * (XO + 2.4 + NUT3_T)))
        t = t.cut(box(x0, x1, -NUT3 / 2, 7.0, -12.0 - NUT3 / 2, -12.0 + NUT3 / 2))                                                       # rail lock nut
        t = t.cut(rbox(sx * 25 - 14, sx * 25 + 14, -18, 18, ZB - 1, ZFL + 1, 4.0))                                                       # belly openings
    for sy in (1.0, -1.0):
        yl = sy * (YW + 3.4)
        y0, y1 = sorted((yl - sy * NUT25 / 2, sy * (YW + 8)))
        t = t.cut(zc(0, yl, M25, -8.0, ZT + 1)).cut(box(-NUT25 / 2, NUT25 / 2, y0, y1, -5.9, -5.9 + NUT25_T))
        zs = ZR0 + 4.5                                                     # holster lock: M3 from outside, nut in from under the rail
        y0, y1 = sorted((sy * (YW + 0.9), sy * (YW + 0.9 + NUT3_T)))
        t = t.cut(yc(XR, zs, M3, *sorted((sy * (YW - 0.6), sy * (YW + 5))))).cut(box(XR - NUT3 / 2, XR + NUT3 / 2, y0, y1, ZR0 - 1, zs + NUT3 / 2))
        y0, y1 = sorted((sy * (YI - 1), sy * (YW + 1)))
        for sx in (1.0, -1.0):                                             # lead notches under the lid, one near each hip
            t = t.cut(box(*sorted((sx * 36.0, sx * 47.0)), y0, y1, ZT - 4.5, ZT + 1))
        t = t.cut(rbox(-42, -12, y0, y1, -23.0, -8.0, 3.0, "|Y"))         # connector window, position ASSUMED
    return t.cut(box(XI - 1, XO + 1, 7.0, 16.0, ZT - 4.5, ZT + 1))        # nose gripper's lead: notch under the lid in the front wall, beside the nose block

def lid():
    d = rbox(-XO, XO, -YW, YW, ZT, ZT + LIDT, 3.0).union(rbox(-4.5, 4.5, -YW - 6.9, YW + 6.9, ZT, ZT + LIDT, 2.0)).union(rbox(-NOSE1, NOSE1, -6.0, 6.0, ZT, ZT + LIDT, 2.0))
    d = d.cut(rbox(-WIN[0], WIN[0], -WIN[1], WIN[1], ZT - 1, ZT + LIDT + 1, 4.0))
    for x, y in LIDS:
        d = d.cut(zc(x, y, M25, ZT - 1, ZT + LIDT + 1))
    for sy in (1.0, -1.0):
        for sx in (1.0, -1.0):
            d = d.cut(box(*sorted((sx * 36.0, sx * 47.0)), *sorted((sy * (YI - 1), sy * (YW + 1))), ZT - 1, ZT + LIDT + 1))
    return d.cut(box(XI - 1, XO + 1, 7.0, 16.0, ZT - 1, ZT + LIDT + 1))    # nose gripper's lead

LZ = ZT + LIDT
def basket():
    x, y = BL / 2 + BT, BWI / 2 + BT
    b = rbox(-x, x, -y, y, LZ, LZ + BT + BD, BR + BT)
    b = b.cut(rbox(-BL / 2, BL / 2, -BWI / 2, BWI / 2, LZ + BT, LZ + BT + BD + 1, BR))
    for i in range(-2, 3):
        b = b.cut(box(i * 7.6 - 2.2, i * 7.6 + 2.2, -y - 1, y + 1, LZ + 5, LZ + BT + BD - 6))
    for i in range(-1, 2):
        b = b.cut(box(-x - 1, x + 1, i * 7.6 - 2.2, i * 7.6 + 2.2, LZ + 5, LZ + BT + BD - 6))
    rim = rbox(-x - 1.0, x + 1.0, -y - 1.0, y + 1.0, LZ + BT + BD - 3, LZ + BT + BD, BR + BT + 1.0).cut(rbox(-BL / 2, BL / 2, -BWI / 2, BWI / 2, LZ, LZ + BT + BD + 1, BR))
    g = 0.4
    plug = rbox(-WIN[0] + g, WIN[0] - g, -WIN[1] + g, WIN[1] - g, LZ - 2.2, LZ + 0.1, 3.6).cut(rbox(-WIN[0] + g + 1.6, WIN[0] - g - 1.6, -WIN[1] + g + 1.6, WIN[1] - g - 1.6, LZ - 3, LZ + 0.1, 2.0))
    return b.union(rim).union(plug)

def boards():
    b = box(-50, 50, -30, 30, B1Z, B1Z + 1.6).union(box(-50, 50, -30, 30, B2Z, B2Z + 1.6))
    for x, y in POSTS:
        b = b.cut(zc(x, y, 1.6, B1Z - 1, B2Z + 3))
    return b

def pillars():
    p = None
    for x, y in POSTS:
        k = hexz(x, y, B1Z + 1.6, B2Z, 5.0)
        p = k if p is None else p.union(k)
    return p

# ================================================================= groups
def register_screws():
    SCREWS.clear()
    ear_screws("coxa", MS_KNEE)
    ear_screws("thigh", MS_FOOT)
    ear_screws("cshin", MS_CLAW)
    clamp_screws("coxa", np.eye(4), ANG_HIP)
    clamp_screws("thigh", MH_THIGH, 0.0)
    clamp_screws("shin", MH_SHIN, ANG_SHIN)
    clamp_screws("finger", MS_CLAW, ANG_FING)
    scr("thigh@coxa", "M2x12", (XK, -YB0 - BUSH_LEN, KZ), (0, 1, 0), "knee bush")
    scr("shin@thigh", "M2x12", (FEM, YB0 + BUSH_LEN, 0), (0, -1, 0), "ankle bush")
    for sy in (1.0, -1.0):
        scr("coxa", "M2x12", (WEB0 + 3.3, sy * 4.5, ARMZ0), (0, 0, 1), "coxa arm")
    ear_screws("body", MS_HIP)

def build():
    S = dict(tub=tub(), lid=lid(), basket=basket(), boards=boards(), pillars=pillars(), holster=holster(),
             coxa=coxa(), coxa_arm=coxa_arm(), thigh=thigh(), shin=shin(), boot=boot(), cshin=cshin(), shoe=shoe(), finger=finger(), fpad=fpad(),
             duster=duster(), mop_leg=mop_leg(), cloth=cloth(), mlpad=mlpad(), servo=servo(), leads=lead_stubs(), bush=bush())
    gf, gm = NTP.gripper_screws()
    S.update(gripper_body=NTP.gripper_body(), gripper_finger=NTP.gripper_finger(), gripper_cap=NTP.gripper_cap(), gservo=NTP.servo(), ghorn=NTP.horn(), gs_fix=gf, gs_mov=gm,
             lockscrew=NTP.lock_screw(), lockrod=NTP.lock_rod(), scoop=NTP.scoop(), mop_chassis=NTP.mop(), mop_pad=NTP.mop_pad())
    S["cap_hip"], S["horn_hip"] = horn_cap(ANG_HIP), horn(ANG_HIP)
    S["cap_knee"], S["horn_knee"] = tf(horn_cap(0.0), MH_THIGH), tf(horn(0.0), MH_THIGH)
    S["cap_foot"], S["horn_foot"] = tf(horn_cap(ANG_SHIN), MH_SHIN), tf(horn(ANG_SHIN), MH_SHIN)
    S["cap_fing"], S["horn_fing"] = tf(horn_cap(ANG_FING), MS_CLAW), tf(horn(ANG_FING), MS_CLAW)
    S["s_knee"], S["l_knee"] = tf(S["servo"], MS_KNEE), tf(S["leads"], MS_KNEE)
    S["s_foot"], S["l_foot"] = tf(S["servo"], MS_FOOT), tf(S["leads"], MS_FOOT)
    S["s_claw"], S["l_claw"] = tf(S["servo"], MS_CLAW), tf(S["leads"], MS_CLAW)
    S["bush_k"] = tf(S["bush"], frame((1, 0, 0), (0, 0, 1), (0, -1, 0), (XK, -YB0, KZ)))          # leg frame, on the coxa
    S["bush_a"] = tf(S["bush"], frame((1, 0, 0), (0, 0, -1), (0, 1, 0), (FEM, YB0, 0)))           # thigh frame
    register_screws()
    return S

# rigid groups of one leg, each in its own frame
G_COXA = ("coxa", "coxa_arm", "cap_hip", "horn_hip", "s_knee", "l_knee", "bush_k")
G_THIGH = ("thigh", "cap_knee", "horn_knee", "s_foot", "l_foot", "bush_a")
G_SHIN = ("shin", "boot", "cap_foot", "horn_foot")
G_CSHIN = ("cshin", "shoe", "cap_foot", "horn_foot", "s_claw", "l_claw")
G_FING = ("finger", "fpad", "cap_fing", "horn_fing")
PRINTED = ("tub", "lid", "basket", "holster", "coxa", "coxa_arm", "thigh", "shin", "boot", "cshin", "shoe", "finger", "fpad", "duster", "mop_leg", "gripper_body", "gripper_finger", "gripper_cap", "scoop", "mop_chassis",
           "cap_hip", "cap_knee", "cap_foot", "cap_fing", "bush_k", "bush_a")
LEGS = dict(fl=np.eye(4), fr=MY, rl=MX, rr=MX @ MY)
STANCE = dict(theta=SPLAY, alpha=A0, gamma=-A0, phi=PHI_B)

def leg_items(k, theta=SPLAY, alpha=A0, gamma=-A0, phi=PHI_B, tool=None):
    B = LEGS[k] @ Tr(XH, YH, 0) @ Rz(theta)
    it = [(n, B) for n in G_COXA] + [(n, B @ M_thigh(alpha)) for n in G_THIGH]
    Ms = B @ M_shin(alpha, gamma)
    if k in ("fl", "fr"):
        it += [(n, Ms) for n in G_CSHIN] + [(n, Ms @ M_fing(phi)) for n in G_FING]
        if tool:
            it += [(tool, Ms)]
    else:
        it += [(n, Ms) for n in G_SHIN]
    return it

def body_items(left="duster", right="mop_leg"):  # the tool parked in the left holster and the one in the right (drawn left-handed, placed mirrored)
    it = [(n, np.eye(4)) for n in ("tub", "lid", "basket", "boards", "pillars")]
    it += [("holster", np.eye(4)), ("holster", MY)]
    for k, M in LEGS.items():
        it += [("servo", M @ MS_HIP), ("leads", M @ MS_HIP)]
    park = Tr(0, 0, -NUB - 0.3)                                           # a parked tool has dropped into the pit
    if left:
        it += [(left, park @ M_dock())]
    if right:
        it += [(right, MY @ park @ M_dock())]
    return it

# ---- nose rail: z -18 .. -2 on the nose block at x = NOSE1, lock M3 at z -12, nut 2.3 .. 4.9 behind the face; the hip cradles stand 9.1 mm proud either side
FLOOR_Z = KZ + FEM * math.sin(math.radians(A0)) - TIB
NTP = nt.NT(RL=16.0, ZL=6.0, H=-18.0 - FLOOR_Z, SQ=10.0, NUTX=4.9, NECK_X=XH + 8.5 - NOSE1 + 0.6, MOPCH=10.0)
M_NOSE = Tr(NOSE1, 0, -18.0)
NOSE = dict(gripper=("gripper_body", "gservo", "gs_fix", "lockscrew"), scoop=("scoop", "lockscrew"), mop=("mop_chassis", "lockscrew"))
GFING = ("gripper_finger", "gripper_cap", "ghorn", "gs_mov")
def M_gf(ang):                       # the nose gripper's finger group at an opening angle
    return M_NOSE @ Tr(NTP.PX, nt.PY, 0) @ Rz(ang) @ Tr(-NTP.PX, -nt.PY, 0)

def nose_items(tool, ang=0.0):
    if not tool:
        return []
    return [(n, M_NOSE) for n in NOSE[tool]] + ([(n, M_gf(ang)) for n in GFING] if tool == "gripper" else [])

def leg_ik(r, z, guess=(A0, -A0)):   # sole at radius r from the hip axis and height z (leg frame) -> thigh and shin angles
    def f(q):
        p = mvp(M_shin(q[0], q[1]), (SOLE_X, 0, -TIB))
        return [p[0] - r, p[2] - z]
    q, info, ok, msg = fsolve(f, guess, full_output=True)
    if ok != 1 or max(abs(v) for v in f(q)) > 1e-3:
        raise ValueError("out of reach")
    return float(q[0]), float(q[1])

def squat_angles(dz):                # body lowered by dz, feet where they stand
    p = mvp(M_shin(A0, -A0), (SOLE_X, 0, -TIB))
    return leg_ik(p[0], p[2] + dz)

class Scene:                         # placed solids with bounding boxes, for clash checks
    def __init__(s, S, items, tag=""):
        s.it = []
        for n, M in items:
            sol = tf(S[n], M)
            s.it.append((tag + n, sol) + bbx(sol))

def hits(A, B, skip=(), tol=0.3):
    out = []
    for a, sa, alo, ahi in A.it:
        for b, sb, blo, bhi in B.it:
            if a == b and sa is sb:
                continue
            if any((x in a and y in b) or (x in b and y in a) for x, y in skip):
                continue
            if not (np.all(alo < bhi - 0.01) and np.all(blo < ahi - 0.01)):
                continue
            v = vol(sa, sb)
            if v > tol:
                out.append(f"{a}/{b} {v:.1f}")
    return out

def self_hits(A, skip=(), tol=0.3):
    out = []
    for i, (a, sa, alo, ahi) in enumerate(A.it):
        for b, sb, blo, bhi in A.it[i + 1:]:
            if any((x in a and y in b) or (x in b and y in a) for x, y in skip):
                continue
            if not (np.all(alo < bhi - 0.01) and np.all(blo < ahi - 0.01)):
                continue
            v = vol(sa, sb)
            if v > tol:
                out.append(f"{a}/{b} {v:.1f}")
    return out

HORN_OK = (("horn", "s_"), ("horn", "servo"), ("horn_", "cap_"), ("l_", "s_"), ("leads", "servo"), ("boards", "pillars"), ("gs_fix", "gservo"), ("lockscrew", "lockrod"))   # a horn sits on its spline; stubs touch their servo


# ================================================================= part list, export
UP, FLIP, ON_HORN = np.eye(4), Rx(180.0), Rx(90.0)
def part_list(S):
    """file name -> (solid in its modelling frame, quantity, material, what it is, matrix to the printing position, how to print)"""
    m = lambda sol: sol.mirror("XZ")
    cap = horn_cap(0.0)
    hand = "front left and rear right legs"
    hand2 = "front right and rear left legs (mirror image)"
    P = [
        ("tub", S["tub"], 1, "nylon", "chassis lower half: board bay, four hip servo cradles with pivot bosses, two nose rails, two holster rails, lid nuts", UP, "open side up, as modelled"),
        ("lid", S["lid"], 1, "nylon", "chassis lid with the window the basket drops into", UP, "flat"),
        ("basket", S["basket"], 1, "nylon", "lift-off basket; its plug sits in the lid's window", UP, "open side up"),
        ("holster_L", S["holster"], 1, "nylon", "tool holster for the left side rail; arc slot round the front left hip axis", UP, "as fitted (rail slot upright)"),
        ("holster_R", m(S["holster"]), 1, "nylon", "tool holster for the right side rail", UP, "as fitted"),
        ("coxa_L", S["coxa"], 2, "nylon", "hip-to-knee bracket, " + hand + ": horn plate, knee servo tabs, bush wall, web and foot for the arm", FLIP, "upside down: knee servo seat on the bed, web standing up"),
        ("coxa_R", m(S["coxa"]), 2, "nylon", "hip-to-knee bracket, " + hand2, FLIP, "upside down"),
        ("coxa_arm", S["coxa_arm"], 4, "nylon", "lower hip arm: turns on the boss under the cradle, screwed to the coxa's foot", Tr(0, 0, 0), "flat"),
        ("thigh_L", S["thigh"], 2, "nylon", "knee-to-ankle link, " + hand + ": knee horn plate, bush plate, foot servo tabs and ankle bush wall", FLIP, "bridge on the bed, plates standing up"),
        ("thigh_R", m(S["thigh"]), 2, "nylon", "knee-to-ankle link, " + hand2, FLIP, "bridge on the bed"),
        ("shin_rear_R", S["shin"], 1, "nylon", "rear right shin: ankle fork and leg with a peg for the boot", ON_HORN, "horn plate on the bed, pocket up"),
        ("shin_rear_L", m(S["shin"]), 1, "nylon", "rear left shin (mirror image)", ON_HORN @ MY, "horn plate on the bed, pocket up"),
        ("claw_shin_L", S["cshin"], 1, "nylon", "front left shin: ankle fork, frame for the claw servo, thumb", ON_HORN, "horn plate on the bed, pocket up"),
        ("claw_shin_R", m(S["cshin"]), 1, "nylon", "front right shin (mirror image)", ON_HORN @ MY, "horn plate on the bed, pocket up"),
        ("finger_L", S["finger"], 1, "nylon", "front left finger: horn plate, cross bar, paddle", ON_HORN, "horn plate on the bed, pocket up"),
        ("finger_R", m(S["finger"]), 1, "nylon", "front right finger (mirror image)", ON_HORN @ MY, "horn plate on the bed, pocket up"),
        ("horn_cap", cap, 14, "nylon", "2 mm cap that clamps a servo horn into its pocket (every joint and both fingers)", FLIP, "flat, countersinks up"),
        ("pivot_bush", S["bush"], 8, "nylon", "top-hat bush for the far side of each knee and ankle", FLIP, "flange on the bed"),
        ("tool_duster_L", S["duster"], 1, "nylon", "DUSTER (leg): wedge handle and tongue, flat slotted paddle for a microfibre strip; left claw, parks in the left holster", UP, "paddle flat on the bed"),
        ("tool_mop_leg_R", m(S["mop_leg"]), 1, "nylon", "MOP_LEG: wedge handle and tongue, pad plate beside the sole; right claw, parks in the right holster", UP, "plate down"),
        ("tool_gripper_chassis", S["gripper_body"], 1, "nylon", "GRIPPER_CHASSIS body: rail shoe, frame for one MG92B (shaft down), fixed jaw", UP, "as fitted, rail slot upright"),
        ("tool_gripper_chassis_finger", S["gripper_finger"], 1, "nylon", "GRIPPER_CHASSIS moving jaw: plate with the horn pocket, jaw", FLIP, "plate down (turned over), jaw up"),
        ("tool_gripper_chassis_cap", S["gripper_cap"], 1, "nylon", "GRIPPER_CHASSIS cap: clamps the servo horn into the finger's pocket", UP, "flat"),
        ("tool_scoop", S["scoop"], 1, "nylon", "SCOOP (chassis): dustpan on the nose rail, floor tilted 10 deg", UP, "as fitted, rail slot upright"),
        ("tool_mop_chassis", S["mop_chassis"], 1, "nylon", "MOP_CHASSIS: pad plate on the nose rail, ski tip; hook tape and microfibre pad underneath", UP, "as fitted, plate down"),
        ("tpu_boot", S["boot"], 2, "TPU", "rear foot tip, pushed on the shin's peg (bead in groove)", UP, "sole down"),
        ("tpu_shoe", S["shoe"], 2, "TPU", "thumb sole and grip face, pushed on the thumb (bead in groove)", UP, "sole down"),
        ("tpu_finger_pad", S["fpad"], 2, "TPU", "sock on the finger's paddle", UP, "open end up"),
    ]
    return P

def printing(sol, M):
    M = np.asarray(M, float)
    if np.linalg.det(M[:3, :3]) < 0:                                       # the solid is already the mirrored hand: undo the mirror in the matrix
        M = M @ MY
    s = tf(sol, M)
    lo, hi = bbx(s)
    return s.translate((-(lo[0] + hi[0]) / 2, -(lo[1] + hi[1]) / 2, -lo[2]))

def export(S):
    os.makedirs(OUT, exist_ok=True)
    for f in os.listdir(OUT):
        if f.endswith(".step"):
            os.remove(os.path.join(OUT, f))
    rows, flat = [], {}
    for name, sol, qty, mat, what, M, how in part_list(S):
        s = printing(sol, M)
        path = os.path.join(OUT, name + ".step")
        cq.exporters.export(s, path)
        r = cq.importers.importStep(path).val()
        n = len(r.Solids())
        ok = r.isValid() and n == 1 and r.Volume() > 0
        lo, hi = bbx(s)
        rows.append(dict(name=name, qty=qty, mat=mat, what=what, how=how, vol=r.Volume(), size=hi - lo, ok=ok, n=n))
        flat[name] = s
    return rows, flat

# ================================================================= checks
def brick_held():                    # LEGO 2x4 on the floor between thumb and finger, long side across the claw
    return box(XT, PAD_X, -15.9, 15.9, -TIB, -TIB + 11.4)

def foot_xy(k, theta=SPLAY, alpha=A0, gamma=-A0):
    return mvp(LEGS[k] @ Tr(XH, YH, 0) @ Rz(theta) @ M_shin(alpha, gamma), (SOLE_X, 0, -TIB))

STOPS = {}
def clean_span(vals, bad, start, name=None):    # the stretch of clash-free values round `start`; bad[i] is the list of clashes there
    i = min(range(len(vals)), key=lambda j: abs(vals[j] - start))
    if bad[i]:
        STOPS[name] = (bad[i], bad[i])
        return None
    a = b = i
    while a > 0 and not bad[a - 1]:
        a -= 1
    while b < len(vals) - 1 and not bad[b + 1]:
        b += 1
    STOPS[name] = (bad[a - 1][:3] if a > 0 else "end of the sweep", bad[b + 1][:3] if b < len(vals) - 1 else "end of the sweep")
    return vals[a], vals[b]

def check(S, verbose=True):
    R = {}
    SK = HORN_OK
    body = Scene(S, body_items())
    FLOOR = foot_xy("fl")[2]
    R["floor"] = FLOOR
    # ---- A: everything in the stance
    bad = self_hits(body, SK)
    legs = {k: Scene(S, leg_items(k), k + ".") for k in LEGS}
    for k, sc in legs.items():
        bad += self_hits(sc, SK) + hits(sc, body, SK)
    ks = list(legs)
    for i, a in enumerate(ks):
        for b in ks[i + 1:]:
            bad += hits(legs[a], legs[b], SK)
    R["stance"] = bad
    # ---- B: hip range, front left leg (stance thigh and shin) against the body with both tools parked
    th = list(range(-40, 181, 4))
    hb = []
    for t in th:
        sc = Scene(S, leg_items("fl", theta=t), "fl.")
        hb.append(hits(sc, body, SK))
    R["hip"] = clean_span(th, hb, SPLAY, "hip")
    bare = Scene(S, body_items(left=None, right=None))
    R["hip_bare"] = clean_span(th, [hits(Scene(S, leg_items("fl", theta=t), "fl."), bare, SK) for t in th], SPLAY, "hip_bare")
    # ---- D: ankle range at a level thigh, against the thigh and coxa groups
    B = Tr(XH, YH, 0) @ Rz(SPLAY)
    gs = list(range(-120, 181, 4))
    gb = []
    for g in gs:
        up = Scene(S, [(n, B) for n in G_COXA] + [(n, B @ M_thigh(0)) for n in G_THIGH])
        lo = Scene(S, [(n, B @ M_shin(0, g)) for n in G_CSHIN] + [(n, B @ M_shin(0, g) @ M_fing(PHI_B)) for n in G_FING])
        gb.append(hits(lo, up, SK))
    R["ankle"] = clean_span(gs, gb, 0, "ankle")
    gb2 = []
    for g in gs:
        up = Scene(S, [(n, B) for n in G_COXA] + [(n, B @ M_thigh(0)) for n in G_THIGH])
        lo = Scene(S, [(n, B @ M_shin(0, g)) for n in G_SHIN])
        gb2.append(hits(lo, up, SK))
    R["ankle_rear"] = clean_span(gs, gb2, 0, "ankle_rear")
    g0, g1 = R["ankle"] if R["ankle"] else (0, 0)
    # ---- C: knee range, shin kept plumb where the ankle allows, against the coxa group and the body
    al = list(range(-70, 161, 4))
    ab = []
    for a in al:
        g = max(g0, min(g1, -a))
        lo = Scene(S, [(n, B @ M_thigh(a)) for n in G_THIGH] + [(n, B @ M_shin(a, g)) for n in G_CSHIN] + [(n, B @ M_shin(a, g) @ M_fing(PHI_B)) for n in G_FING])
        up = Scene(S, [(n, B) for n in G_COXA])
        low = min(q[2][2] for q in lo.it)
        ab.append(hits(lo, up, SK) + hits(lo, body, SK))
    R["knee"] = clean_span(al, ab, A0, "knee")
    # ---- E: finger range against the claw shin
    ph = list(range(0, 91, 3))
    pb = []
    sh = Scene(S, [(n, np.eye(4)) for n in G_CSHIN])
    for p in ph:
        fi = Scene(S, [(n, M_fing(p)) for n in G_FING])
        pb.append(hits(fi, sh, SK + (("fpad", "shoe"),), tol=0.3))
    R["finger"] = clean_span(ph, pb, PHI_B, "finger")
    R["finger_shut"] = hits(Scene(S, [(n, M_fing(0)) for n in G_FING]), sh, SK, tol=0.05)
    # ---- F: docking, for the duster and for the leg mop (the mop checked as its left-hand mirror image). The tool in the left claw, hip turning
    #         the last 30 deg, 1 mm steps over the last 15 mm; then leaving: claw lowered so the nub is in the pit, finger open, thumb backs off
    #         inboard, the claw lifts (over the duster's blade), the hip swings away
    step = math.degrees(1.0 / RT)
    dn = Tr(0, 0, -NUB - 0.3)
    R["dock"], R["leave"], R["parked"] = [], [], []
    LIFT = dict(duster=15.0, mop_leg=15.0)
    for tname in ("duster", "mop_leg"):
        nob = Scene(S, body_items(left=None))
        for i in list(range(0, 16)) + [20, 25, 30, 40, 50]:
            t = THD - i * step
            sc = Scene(S, leg_items("fl", theta=t, alpha=AD, gamma=-AD, phi=PHI_T, tool=tname), "fl.")
            h = hits(sc, nob, SK, tol=0.05)
            if h:
                R["dock"].append((tname, round(i * 1.0, 1), h))
        parked = Scene(S, body_items(left=tname))
        lf = LIFT[tname]
        seq = [(0, 0, 0), (0.5, 0, 0), (1.0, 0, 0), (1.5, 0, 0), (2.0, 0, 0)] + [(2.0, lf * f, 0) for f in (0.15, 0.3, 0.5, 0.75, 1.0)] + [(2.0, lf, d) for d in (6, 12, 20, 35, 50)]
        for dx, dz, dth in seq:
            B_ = Tr(XH, YH, 0) @ Rz(THD - dth)
            Ms = B_ @ Tr(-dx, 0, dz) @ dn @ M_shin(AD, -AD)
            sc = Scene(S, [(n, Ms) for n in G_CSHIN] + [(n, Ms @ M_fing(PHI_OPEN)) for n in G_FING], "fl.")
            h = hits(sc, parked, SK, tol=0.05)
            if h:
                R["leave"].append((tname, (dx, dz, dth), h))
        pk_ = Scene(S, [(tname, dn @ M_dock())], "parked.")
        R["parked"] += [(tname, h) for h in [hits(pk_, legs[k], SK, tol=0.05) for k in LEGS] if h]
    R["lift"] = LIFT
    held = Scene(S, [(n, np.eye(4)) for n in G_CSHIN] + [(n, M_fing(PHI_T)) for n in G_FING])
    R["held"] = [hits(Scene(S, [(t, np.eye(4))]), held, SK, tol=0.05) for t in ("duster", "mop_leg")]
    # ---- G: pick to basket, front left leg
    S["brick"] = brick_held()
    grip = Scene(S, [(n, np.eye(4)) for n in G_CSHIN] + [(n, M_fing(PHI_B)) for n in G_FING])
    R["brick_grip"] = hits(Scene(S, [("brick", np.eye(4))]), grip, SK, tol=0.05)
    rim = LZ + BT + BD
    best, cand = None, []
    k0, k1 = R["knee"] if R["knee"] else (0, 0)
    for t in range(0, 61, 5):
        for a in range(60, int(k1) - 3, 4):
            for g in range(int(g0), int(min(g1, g0 + 170)) + 1, 4):
                M = Tr(XH, YH, 0) @ Rz(t) @ M_shin(a, g)
                C = np.array([mvp(M, (x, y, z)) for x in (XT, PAD_X) for y in (-15.9, 15.9) for z in (-TIB, -TIB + 11.4)])
                if np.abs(C[:, 0]).max() > BL / 2 - 1 or np.abs(C[:, 1]).max() > BWI / 2 - 1 or C[:, 2].min() < rim + 2.0:
                    continue
                if (M[:3, :3] @ np.array([1.0, 0, 0]))[2] > -0.5:        # finger must be underneath
                    continue
                cand.append((C[:, 2].max(), t, a, g))
    for cnd in sorted(cand)[:60]:
        _, t, a, g = cnd
        Ms = Tr(XH, YH, 0) @ Rz(t) @ M_shin(a, g)
        sc = Scene(S, leg_items("fl", theta=t, alpha=a, gamma=g, phi=PHI_B) + [("brick", Ms)], "fl.")
        op = Scene(S, leg_items("fl", theta=t, alpha=a, gamma=g, phi=PHI_OPEN), "fl.")
        if not (hits(sc, body, SK, tol=0.05) + self_hits(sc, SK + (("brick", "fpad"), ("brick", "shoe")), tol=0.3) + hits(op, body, SK, tol=0.05)):
            best = cnd
            break
    R["drop"], R["drop_candidates"] = best, len(cand)
    pk = []
    if best:
        _, t1, a1, g1d = best
        via = [(SPLAY, A0, -A0), (SPLAY, 40.0, 0.0), (SPLAY, 90.0, 60.0), (t1, a1, g1d)]
        poses = []
        for (ta, aa, ga), (tb, ab_, gb_) in zip(via, via[1:]):
            for f in (0.0, 1 / 3, 2 / 3):
                poses.append((ta + f * (tb - ta), aa + f * (ab_ - aa), ga + f * (gb_ - ga)))
        poses.append(via[-1])
        for t, a, g in poses:
            Ms = Tr(XH, YH, 0) @ Rz(t) @ M_shin(a, g)
            sc = Scene(S, leg_items("fl", theta=t, alpha=a, gamma=g, phi=PHI_B) + [("brick", Ms)], "fl.")
            h = hits(sc, body, SK, tol=0.05) + self_hits(sc, SK + (("brick", "fpad"), ("brick", "shoe")), tol=0.3)
            lowest = min(q[2][2] for q in sc.it)
            if h or lowest < FLOOR - 0.6:
                pk.append(((round(t), round(a), round(g)), h, round(lowest - FLOOR, 1)))
        R["pick_poses"] = len(poses)
        drop = Scene(S, leg_items("fl", theta=t1, alpha=a1, gamma=g1d, phi=PHI_OPEN), "fl.")
        R["drop_open"] = hits(drop, body, SK, tol=0.05)
    R["pick"] = pk
    # ---- H: can it be put together? Each servo slid along its way in, each link along its way on
    asm = {}
    tubs = Scene(S, [("tub", np.eye(4))])
    asm["hip servo down into its cradle"] = [d for d in range(0, 31, 3) if hits(Scene(S, [("servo", Tr(0, 0, d) @ MS_HIP)]), tubs, tol=0.05)]
    fixed = Scene(S, [("tub", np.eye(4)), ("servo", MS_HIP), ("leads", MS_HIP)])
    asm["coxa (horn and cap clamped in) down on the hip spline"] = [d for d in (0, 1, 2, 3, 4.7, 8, 15, 30) if hits(Scene(S, [(n, Tr(0, 0, d) @ B) for n in ("coxa", "cap_hip")]), fixed, SK, tol=0.05)]
    asm["coxa arm up on the boss"] = [d for d in (0, 1, 2, 3.5, 6, 12) if hits(Scene(S, [("coxa_arm", Tr(0, 0, -d) @ B)]), Scene(S, [("tub", np.eye(4)), ("coxa", B)]), tol=0.05)]
    cx = Scene(S, [("coxa", np.eye(4)), ("cap_hip", np.eye(4)), ("horn_hip", np.eye(4))])
    asm["knee servo down into the coxa"] = [d for d in range(0, 25, 2) if hits(Scene(S, [("s_knee", Tr(0, 0, d))]), cx, tol=0.05)]
    cxs = Scene(S, [("coxa", np.eye(4)), ("s_knee", np.eye(4)), ("l_knee", np.eye(4))])
    th_in = [("in from outboard %d mm, lifted off the spline" % d, Tr(d, SPL_ENG - 0.1, 0)) for d in (40, 30, 20, 10, 5, 0)] + [("pushed on %0.1f mm to go" % d, Tr(0, d, 0)) for d in (3.5, 2.0, 1.0, 0.0)]
    asm["thigh (horn and cap clamped in) on the knee"] = [lab for lab, Mo in th_in if hits(Scene(S, [(n, Mo @ M_thigh(0)) for n in ("thigh", "cap_knee")]), cxs, SK, tol=0.05)]
    ths = Scene(S, [("thigh", np.eye(4)), ("cap_knee", np.eye(4)), ("horn_knee", np.eye(4))])
    asm["foot servo up into the thigh from below"] = [d for d in range(0, 31, 3) if hits(Scene(S, [("s_foot", Tr(0, 0, -d))]), ths, tol=0.05)]
    thf = Scene(S, [("thigh", np.eye(4)), ("s_foot", np.eye(4)), ("l_foot", np.eye(4))])
    for nm, part in (("claw shin", "cshin"), ("rear shin", "shin")):
        sh_in = [("up from below %d mm, off the spline" % d, Tr(0, -(SPL_ENG - 0.1), -d)) for d in (50, 35, 20, 10, 5, 0)] + [("pushed on %0.1f mm to go" % d, Tr(0, -d, 0)) for d in (3.5, 2.0, 1.0, 0.0)]
        asm[nm + " (horn and cap clamped in) on the ankle"] = [lab for lab, Mo in sh_in if hits(Scene(S, [(n, Tr(FEM, 0, 0) @ Mo) for n in (part, "cap_foot")]), thf, SK, tol=0.05)]
    cs = Scene(S, [("cshin", np.eye(4)), ("cap_foot", np.eye(4)), ("horn_foot", np.eye(4))])
    asm["claw servo into the shin from the outboard side"] = [d for d in range(0, 31, 3) if hits(Scene(S, [("s_claw", Tr(d, 0, 0))]), cs, tol=0.05)]
    css = Scene(S, [("cshin", np.eye(4)), ("s_claw", np.eye(4)), ("shoe", np.eye(4))])
    asm["finger (horn and cap clamped in) pushed on the claw spline"] = [d for d in (20, 10, 4.7, 3, 1, 0) if hits(Scene(S, [(n, Tr(0, -d, 0) @ M_fing(PHI_OPEN)) for n in ("finger", "cap_fing", "fpad")]), css, SK, tol=0.05)]
    R["asm"] = asm
    # ---- I: screws: does each one pass through anything, and is there room for the driver
    ctx = {"coxa": ([(n, np.eye(4)) for n in G_COXA], "coxa"), "thigh": ([(n, np.eye(4)) for n in G_THIGH], "thigh"),
           "shin": ([(n, np.eye(4)) for n in G_SHIN] + [("cshin", np.eye(4)), ("shoe", np.eye(4)), ("s_claw", np.eye(4))], "shin"),
           "cshin": ([(n, np.eye(4)) for n in G_CSHIN], "cshin"),
           "finger": ([(n, np.eye(4)) for n in G_FING], "finger"),
           "thigh@coxa": ([(n, np.eye(4)) for n in G_COXA] + [(n, M_thigh(0)) for n in G_THIGH], "thigh@"),
           "shin@thigh": ([(n, np.eye(4)) for n in G_THIGH] + [(n, Tr(FEM, 0, 0)) for n in G_CSHIN] + [("shin", Tr(FEM, 0, 0))], "shin@"),
           "body": ([("tub", np.eye(4)), ("servo", MS_HIP)], "tub")}
    drv_with = {"coxa": ("coxa",), "thigh": ("thigh",), "shin": ("shin", "cshin"), "cshin": ("cshin",), "finger": ("finger",), "thigh@coxa": ("thigh", "coxa"),
                "shin@thigh": ("thigh", "cshin", "shin"), "body": ("tub",)}
    sb, db = [], []
    scenes = {g: Scene(S, it) for g, (it, _) in ctx.items()}
    for g, kind, p, d, note in SCREWS:
        s = screw_solid(kind, p, d)
        dr = driver(kind, p, d)
        for n, sol, lo, hi in scenes[g].it:
            if n.startswith("horn") and note == "clamp":
                continue
            v = vol(s, sol)
            if v > 0.3:
                sb.append(f"{g} {note} {kind} through {n} {v:.1f}")
            if n in drv_with[g] and not (note == "coxa arm" and n == "coxa_arm"):
                v = vol(dr, sol)
                if v > 0.3:
                    db.append(f"{g} {note}: driver meets {n} {v:.1f}")
    R["screws"], R["drivers"] = sb, db
    # ---- J: the three nose tools, each fitted, in the walking stance and in the squat stance (body SQ lower, feet where they stand)
    import r4_common as r4
    SQ = NTP.SQ
    sqa, sqg = squat_angles(SQ)
    R["squat_pose"] = (sqa, sqg)
    legs_sq = {k: Scene(S, leg_items(k, alpha=sqa, gamma=sqg), k + ".") for k in LEGS}
    R["squat"] = sum((self_hits(sc, SK) + hits(sc, body, SK) for sc in legs_sq.values()), [])
    th2 = list(range(-40, 91, 3))
    NR = {}
    rod = Scene(S, [("lockrod", M_NOSE)])
    for tool, work in (("gripper", "squat"), ("scoop", "squat"), ("mop", "walk")):
        N = Scene(S, nose_items(tool), "nose.")
        r = dict(work=work)
        r["clash"] = self_hits(N, SK) + hits(N, body, SK) + sum((hits(N, legs[k], SK) for k in LEGS), [])
        r["clash_squat"] = sum((hits(N, legs_sq[k], SK) for k in LEGS), [])
        r["lock"] = hits(rod, N, SK, tol=0.05) + hits(rod, body, SK, tol=0.05) + sum((hits(rod, legs[k], SK, tol=0.05) for k in LEGS), [])
        zmin = min(q[2][2] for q in N.it)
        r["floor_walk"], r["floor_squat"] = zmin - FLOOR, zmin - FLOOR - SQ
        hw = []
        for t in th2:
            sc = Scene(S, leg_items("fl", theta=t), "fl.")
            hw.append(hits(sc, N, SK) + hits(sc, body, SK))
        r["hip_walk"] = clean_span(th2, hw, SPLAY, "hip_" + tool)
        r["ok"] = not (r["clash"] or r["lock"] or (work == "squat" and r["clash_squat"])) and r["floor_" + work] > -0.01
        NR[tool] = r
    R["nose"] = NR
    GC = NTP.grip_check(r4.brick())
    S["gbrick"] = NTP.brick_at(r4.brick())
    Bk = Scene(S, [("gbrick", M_NOSE)])
    Nop = Scene(S, nose_items("gripper", GC["open"]), "nose.")
    GC["brick_robot"] = hits(Bk, body, SK, tol=0.05) + sum((hits(Bk, legs_sq[k], SK, tol=0.05) for k in LEGS), [])
    GC["open_robot"] = hits(Nop, body, SK) + sum((hits(Nop, legs_sq[k], SK) + hits(Nop, legs[k], SK) for k in LEGS), [])
    GC["brick_floor"] = Bk.it[0][2][2] - FLOOR - SQ
    GC["ok"] = GC["gap_open"] >= 35.0 and not GC["brick_robot"] and not GC["open_robot"] and GC["brick_in_body"] < 0.05 and abs(GC["brick_floor"]) < 0.01
    R["grip_nose"] = GC
    Ns = Scene(S, nose_items("scoop"), "nose.")
    SWP = []
    for ty in (30.0, 20.0, 10.0):
        tx = NOSE1 + nt.SCD + 16.0
        try:
            a_, g_ = leg_ik(math.hypot(tx - XH, ty - YH), FLOOR + SQ + 1.0, (sqa, sqg))
            th_ = math.degrees(math.atan2(ty - YH, tx - XH))
            sc = Scene(S, leg_items("fl", theta=th_, alpha=a_, gamma=g_), "fl.")
            SWP.append((ty, round(th_), hits(sc, Ns, SK) + hits(sc, body, SK) + hits(sc, legs_sq["fr"], SK)))
        except ValueError:
            SWP.append((ty, None, ["out of reach"]))
    R["sweep"] = SWP
    R["scoop_lip"] = NR["scoop"]["floor_squat"]
    R["mop_plate"] = min(q[2][2] for q in Scene(S, [("mop_chassis", M_NOSE)]).it) - FLOOR
    # leg tools held in the stance, against the robot and each nose tool
    HELD = {}
    for tname in ("duster", "mop_leg"):
        sc = Scene(S, leg_items("fl", phi=PHI_T, tool=tname), "fl.")
        h = hits(sc, Scene(S, body_items(left=None)), SK) + hits(sc, legs["fr"], SK) + hits(sc, legs["rl"], SK)
        for tool in NOSE:
            h += hits(sc, Scene(S, nose_items(tool), "nose."), SK)
        HELD[tname] = h
    R["held_stance"] = HELD
    R["stops"] = dict(STOPS)
    return R

# ================================================================= numbers
CLOTH_G, PADL_G, PADC_G = 1.5, 1.5, 4.0           # ASSUMED: duster strip, leg mop pad, chassis mop pad (bought soft parts)
NOSE_FILES = dict(gripper=("tool_gripper_chassis", "tool_gripper_chassis_finger", "tool_gripper_chassis_cap"), scoop=("tool_scoop",), mop=("tool_mop_chassis",))
FAST = {"M2x8": 0.25, "M2x6": 0.20, "M3x12": 1.0, "M2x12": 0.33, "M2x5F": 0.15, "M2 nut": 0.12, "M2.5x10": 0.50, "M2.5x6": 0.35, "M2.5 nut": 0.20, "M3x8": 0.80, "M3 nut": 0.35, "standoff": 3.0}
def bom():
    n12 = 4 * (2 + 2 + 2 + 1 + 1) + 4 * 2 + 2 * 2       # per leg: knee ears, foot ears, coxa arm, two bushes; hip ears; claw ears
    n5 = 4 * 6 + 2 * 2                                   # horn clamps: hip, knee, ankle of each leg, two fingers
    return {"M2x12": n12, "M2x5F": n5, "M2 nut": n12 + n5 + 4, "M2x8": 2, "M2x6": 2, "M2.5x10": 8, "M2.5x6": 4, "M2.5 nut": 4, "M3x8": 3, "M3x12": 1, "M3 nut": 4, "standoff": 4}

def numbers(S, rows):
    N = {}
    g = {r["name"]: r["vol"] / 1000.0 * (TPU_D if r["mat"] == "TPU" else NYLON) for r in rows}
    N["g"] = g
    N["nylon_g"] = sum(g[r["name"]] * r["qty"] for r in rows if r["mat"] != "TPU")
    N["tpu_g"] = sum(g[r["name"]] * r["qty"] for r in rows if r["mat"] == "TPU")
    N["files"], N["pieces"] = len(rows), sum(r["qty"] for r in rows)
    b = bom()
    N["fast_g"] = sum(FAST[k] * v for k, v in b.items())
    N["nose_g"] = {k: sum(g[f] for f in fs) + (SERVO_G if k == "gripper" else PADC_G if k == "mop" else 0.0) for k, fs in NOSE_FILES.items()}
    N["legtool_g"] = dict(duster=g["tool_duster_L"] + CLOTH_G, mop_leg=g["tool_mop_leg_R"] + PADL_G)
    N["nose_print_g"] = sum(g[f] for fs in NOSE_FILES.values() for f in fs)
    N["mass"] = 14 * SERVO_G + BOARDS_G + N["nylon_g"] - N["nose_print_g"] + N["tpu_g"] + N["fast_g"] + CLOTH_G + PADL_G      # duster and leg mop parked, nothing on the nose
    N["knee_lever"] = FEM * math.cos(math.radians(A0)) + SOLE_X
    N["ankle_lever"] = abs(SOLE_X)
    N["knee_t"] = N["mass"] / 2000.0 * N["knee_lever"] / 10.0
    N["ankle_t"] = N["mass"] / 2000.0 * N["ankle_lever"] / 10.0
    N["mass_half_stall"] = 2000.0 * (STALL_LO / 2) / (N["knee_lever"] / 10.0)      # g at which the knee is at half of the low stall figure, in a trot
    N["lever_level"] = FEM + SOLE_X
    feet = np.array([foot_xy(k) for k in LEGS])
    N["floor"] = feet[0][2]
    N["stance"] = (feet[:, 0].max() - feet[:, 0].min(), feet[:, 1].max() - feet[:, 1].min())
    allp = [tf(S[n], M) for k in LEGS for n, M in leg_items(k)] + [tf(S[n], M) for n, M in body_items()]
    lo = np.min([bbx(s)[0] for s in allp], axis=0)
    hi = np.max([bbx(s)[1] for s in allp], axis=0)
    N["overall"] = hi - lo
    allg = allp + [tf(S[n], M) for n, M in nose_items("gripper")]
    N["overall_gripper"] = np.max([bbx(s)[1] for s in allg], axis=0) - np.min([bbx(s)[0] for s in allg], axis=0)
    N["belly"] = ZB - N["floor"]
    N["bodytop"] = ZT + LIDT - N["floor"]
    N["baskettop"] = LZ + BT + BD - N["floor"]
    N["legtop"] = max(bbx(tf(S[n], M))[1][2] for n, M in leg_items("fl")) - N["floor"]
    inner = rbox(-BL / 2, BL / 2, -BWI / 2, BWI / 2, 0, BD, BR)
    N["basket_ml"] = inner.val().Volume() / 1000.0
    N["bricks"] = int(N["basket_ml"] * 0.45 / 5.73)
    # heaviest tool combination: nose gripper with its servo + duster + leg mop (already in "mass") + full basket
    N["mass_heavy"] = N["mass"] + N["nose_g"]["gripper"] + N["bricks"] * 2.3
    N["com_heavy"] = N["nose_g"]["gripper"] * (NOSE1 + NTP.PX) / N["mass_heavy"]        # mm ahead of the middle (everything else taken as centred)
    N["share_heavy"] = 0.5 + N["com_heavy"] / N["stance"][0]
    N["knee_heavy"] = N["mass_heavy"] * N["share_heavy"] / 1000.0 * N["knee_lever"] / 10.0
    N["knee_tools_only"] = (N["mass"] + N["nose_g"]["gripper"]) * (0.5 + N["nose_g"]["gripper"] * (NOSE1 + NTP.PX) / (N["mass"] + N["nose_g"]["gripper"]) / N["stance"][0]) / 1000.0 * N["knee_lever"] / 10.0
    # balance with the front left leg in the air: support is the other three feet
    tri = [foot_xy(k)[:2] for k in ("fr", "rl", "rr")]
    def margin(cxy):
        f = np.array(tri)
        mid = f.mean(0)
        f = f[np.argsort(np.arctan2(f[:, 1] - mid[1], f[:, 0] - mid[0]))]
        return min((b[0] - a[0]) * (cxy[1] - a[1]) / math.hypot(*(b - a)) - (b[1] - a[1]) * (cxy[0] - a[0]) / math.hypot(*(b - a)) for a, b in zip(f, np.roll(f, -1, axis=0)))
    u = -np.array(foot_xy("fl")[:2]) / np.linalg.norm(foot_xy("fl")[:2])
    N["margin0"] = margin(np.zeros(2))
    N["shift"] = next((s for s in range(0, 41) if margin(s * u) >= 10.0), None)
    return N


# ================================================================= PARTS.md
def span(v, unit=" deg"):
    return "none clean" if v is None else f"{v[0]:+.0f} to {v[1]:+.0f}{unit}"

def problems(R):
    out = []
    for k in ("stance", "squat", "dock", "leave", "parked", "pick", "brick_grip", "drop_open", "screws", "drivers", "finger_shut"):
        if R.get(k):
            out.append((k, R[k]))
    for k, v in R["asm"].items():
        if v:
            out.append(("assembly: " + k, v))
    for i, t in enumerate(("duster", "mop_leg")):
        if R["held"][i]:
            out.append(("held " + t, R["held"][i]))
        if R["held_stance"][t]:
            out.append(("held in the stance " + t, R["held_stance"][t]))
    for tool, r in R["nose"].items():
        if not r["ok"]:
            out.append(("nose tool " + tool, [r["clash"], r["clash_squat"], r["lock"], r["floor_walk"], r["floor_squat"]]))
    if not R["grip_nose"]["ok"]:
        out.append(("gripper_chassis grip", {k: v for k, v in R["grip_nose"].items()}))
    if R.get("drop") is None:
        out.append(("pick", "no drop pose over the basket found"))
    return out

def write_parts_md(rows, N, R):
    b = bom()
    bad = [r["name"] for r in rows if not r["ok"]]
    pr = problems(R)
    L_ = []
    A = L_.append
    A("# mini_mg92b: printable part set\n")
    A("The r4_mini idea redrawn round the MG92B micro servo (ears, one shaft). Generated by `_src/mini_mg92b/mini_mg92b.py`; every number below is printed by that script.\n")
    A(f"STEP files: {N['files']} files, {N['pieces']} printed pieces. Re-import check (valid, one solid, volume > 0): {'all pass' if not bad else 'FAILED: ' + ', '.join(bad)}.")
    A(f"Clash, range and assembly checks: {'all pass' if not pr else 'NOT all pass, see the end of this file'}.\n")
    A("Each STEP is already turned to the suggested printing position (lowest face on z = 0). For powder-bed nylon (MJF / SLS PA12) the orientation does not matter and no support is needed; the column is for a filament printer.")
    A("The three `tpu_` files are rubber-like and must NOT be ordered in PA12: order them in TPU, or print them at home.\n")
    A("## Parts\n")
    A("| File | Qty | Material | Size mm | g each | What it is | Print orientation |")
    A("|---|---|---|---|---|---|---|")
    for r in rows:
        A(f"| `{r['name']}.step` | {r['qty']} | {r['mat']} | {r['size'][0]:.0f} x {r['size'][1]:.0f} x {r['size'][2]:.0f} | {N['g'][r['name']]:.1f} | {r['what']} | {r['how']} |")
    A(f"\nPrinted weight: nylon {N['nylon_g']:.0f} g (PA12 at {NYLON} g/cm3, solid; {N['nose_print_g']:.0f} g of that is the three nose tools, of which one is fitted at a time), TPU {N['tpu_g']:.0f} g.")
    A("Hands: `_L` coxa and thigh fit the front left AND rear right legs, `_R` the front right and rear left (the rear legs are the front legs turned half a turn). Shins, fingers, holsters and tools are named for the side of the robot they go on.\n")
    A("## Fasteners and bought parts\n")
    A("| Item | Qty | Where |")
    A("|---|---|---|")
    A(f"| M2 x 12 pan head machine screw | {b['M2x12']} | servo ears 2 per servo (28), knee and ankle bushes (8), coxa arms (8) |")
    A(f"| M2 x 5 flat head machine screw | {b['M2x5F']} | horn clamps, 2 per horn (14 horns) |")
    A(f"| M2 x 8 pan head machine screw | {b['M2x8']} | nose gripper: its servo's ears, from below into nuts in slots |")
    A(f"| M2 x 6 pan head machine screw | {b['M2x6']} | nose gripper: finger and cap clamped round the horn, nuts in the hexagon pockets under the finger |")
    A(f"| M2 hex nut, 4 mm across flats | {b['M2 nut']} | one per M2 screw |")
    A("| M2.5 x 10 machine screw | 8 | 4 from under the tub through post and main board into the standoffs; 4 for the lid |")
    A("| M2.5 x 6 machine screw | 4 | second board onto the standoffs |")
    A("| M2.5 hex nut, 5 mm across flats, STEEL | 4 | lid (slots in the nose blocks and side bosses) |")
    A("| M2.5 standoff, 22 mm, female-female, metal | 4 | between the boards |")
    A(f"| M3 x 8 pan head + M3 nut | 2 + 2 (3 + 3 with the tail rail) | holster lock screws; the tail rail carries no tool in this set |")
    A(f"| M3 x {NTP.lock_len} pan head + M3 nut | 1 + 1 | nose rail lock: holds whichever nose tool is fitted (gripper_chassis, scoop or mop_chassis) |")
    A("| microfibre cloth strip, about 12 x 150 mm (or a chenille duster sleeve about 25 mm wide) | 1 | duster: woven through the paddle's three slots, tail left free |")
    A("| self-adhesive hook tape (hook side), 25 mm wide | about 150 mm | under the chassis mop plate and the leg mop plate (22 x 30) |")
    A("| microfibre pad, cut to the two plates | 1 + 1 | the mop pads; they grip the hook tape |")
    A("| cable tie, 2.5 mm | about 8 | leads on the thighs and claw shins |")
    A("| MG92B servo with its stock single-arm horn and horn screw | 15 | 12 leg joints + 2 claw fingers + 1 in the nose gripper (only when it is fitted) |")
    A(f"\nFasteners weigh about {N['fast_g']:.0f} g (estimate). Servo count: 14 x MG92B on the robot plus 1 in the nose gripper (PWM, one 3-wire lead each to the board); no other servo type.\n")
    A("## How each joint is carried\n")
    A("| Joint | Horn side | Far side |")
    A("|---|---|---|")
    A("| hip | stock horn in a pocket of the coxa plate, 2 mm cap, 2 x M2 x 5 flat head + nuts (the femur plate rev D fit, 0.30 mm per side) | printed 6.6 mm boss under the tub's cradle; the separate coxa arm turns on it and is screwed to the coxa's foot with 2 x M2 x 12 |")
    A("| knee | same clamp in the thigh's plate | printed top-hat bush (6 mm) on an M2 x 12 into a nut trapped between the coxa's back wall and the servo's underside |")
    A("| ankle | same clamp in the shin's plate (other side of the leg) | the same bush on a wall of the thigh behind the foot servo |")
    A("| finger | same clamp in the finger's plate | NONE: horn side only |")
    A("\nEvery servo is held by its two ears: M2 x 12 through the ear and a 5 mm tab, nut in an open slot on the back of the tab (M2 x 8 also fits and leaves no tail).\n")
    A("## Assembly order\n")
    for i, t in enumerate((
        "Horn clamps on the bench, 14 times: lay the horn in its pocket (coxa, thigh, shin, finger), put the cap on, two M2 x 5 flat head from the cap side, nuts in the hexagon pockets on the far face. The thigh and the shins have holes in the opposite plate for the screwdriver.",
        "Tub: push an M2 nut into each of the eight ear-nut slots (from the outside at the outer ears, from the middle well at the inner ears). Drop the four hip servos in from above, lead along the channel beside the servo and through the port into the tub, two M2 x 12 each from above.",
        "Boards: main board on the four posts, M2.5 x 10 from under the tub into the 22 mm standoffs; second board on top with M2.5 x 6.",
        "Each coxa: turn the hip servo to mid travel, press the coxa (horn clamped in) down on the spline, drive the horn screw through the hub hole. Then the coxa arm from below on the boss, two M2 x 12 up into the nuts slid into the foot's slots.",
        "Knee servo: M2 nut in the hexagon pocket of the coxa's back wall (the servo traps it), servo down into the coxa, two M2 x 12 from the horn side, nuts in the tab slots. This covers the hip horn screw: to re-zero the hip, take the knee servo out again.",
        "Foot servo up into the thigh from below (nut for the ankle bush in the wall's pocket first), two M2 x 12 from the horn side; the inner one goes through the hole in the thigh's far plate.",
        "Thigh on the knee: slide it over the knee servo from outboard, press the horn on the spline (4.7 mm of travel is left free on the far side), horn screw, then push the bush through the far plate against the coxa's wall and fasten it with M2 x 12.",
        "Claw shins: claw servo in from the outboard side, the upper ear into the slot of the cross bar; upper screw through the hole in the horn plate, nut in the side slot; lower screw and nut. Push the shoe on the thumb.",
        "Shin on the ankle: from below, press the horn on the spline, horn screw, bush and M2 x 12 as at the knee. Rear shins the same; push the boots on.",
        "Finger: sock on the paddle, press the finger (horn clamped in) on the claw servo's spline with the claw open, horn screw.",
        "Leads: tie them to the thigh (two slots) and the claw shin (two slots), through the notch at the coxa's inboard edge, into the tub through the notch under the lid next to each hip.",
        "Lid: M2.5 nuts into the four side slots, lid on, four M2.5 x 10. Holsters: M3 nut up into the slot under each side rail, slide the holster down the rail, M3 x 8 from outside. Basket: drops into the lid's window, lifts off. Duster and leg mop: pushed into their holsters by hand the first time, or handed to the claw.",
        f"Nose gripper: M2 nuts into the two slots of its frame, MG92B up into the frame from below (lead first), two M2 x 8 from below through the ears; lay the horn in the finger's pocket, cap on, two M2 x 6 from the cap side into the nuts under the finger; press the horn on the spline, horn screw from below through the finger's hole. Any nose tool: slide it down the nose rail onto its stop, M3 x {NTP.lock_len} from the front into the rail's nut. Gripper lead: over the body, through the notch under the lid beside the nose block.")):
        A(f"{i + 1}. {t}")
    A("\n## Headline numbers\n")
    o = N["overall"]
    A(f"- Standing size: {o[0]:.0f} x {o[1]:.0f} x {o[2]:.0f} mm with the basket, duster and leg mop parked ({N['overall_gripper'][0]:.0f} long with the nose gripper on); feet {N['stance'][0]:.0f} x {N['stance'][1]:.0f} mm apart; belly {N['belly']:.0f} mm, lid {N['bodytop']:.0f} mm, basket rim {N['baskettop']:.0f} mm, highest leg part {N['legtop']:.0f} mm above the floor.")
    A(f"- Chassis: {2 * (XH + 8.5):.0f} x {2 * (YH + 9.5):.0f} mm over the hip cradles; hip axes {2 * XH:.0f} x {2 * YH:.0f} mm apart. Links: hip to knee {XK:.0f}, knee to ankle {FEM:.0f}, ankle to floor {TIB:.0f} mm, sole {abs(SOLE_X):.0f} mm inboard of the ankle.")
    A(f"- Mass: {N['mass']:.0f} g with duster and leg mop parked and nothing on the nose = 14 servos {14 * SERVO_G:.0f} + boards {BOARDS_G:.0f} (ASSUMED) + nylon {N['nylon_g'] - N['nose_print_g']:.0f} + TPU {N['tpu_g']:.0f} + fasteners {N['fast_g']:.0f} + soft parts {CLOTH_G + PADL_G:.0f}. No battery (tethered, as the concept).")
    A(f"- Tools: nose gripper {N['nose_g']['gripper']:.1f} g with its MG92B, scoop {N['nose_g']['scoop']:.1f} g, chassis mop {N['nose_g']['mop']:.1f} g with its pad; duster {N['legtool_g']['duster']:.1f} g, leg mop {N['legtool_g']['mop_leg']:.1f} g with their soft parts (soft parts ASSUMED {CLOTH_G}, {PADL_G}, {PADC_G} g).")
    A(f"- HEAVIEST combination (nose gripper + duster + leg mop + full basket): {N['mass_heavy']:.0f} g, centre of mass {N['com_heavy']:.1f} mm ahead of the middle, so in a trot the front foot of the pair carries {100 * N['share_heavy']:.0f} %: knee {N['knee_heavy']:.2f} kg.cm = {100 * N['knee_heavy'] / STALL_LO:.0f} % of a {STALL_LO:.0f} kg.cm stall ({100 * N['knee_heavy'] / STALL_HI:.0f} % of {STALL_HI:.0f}). Under half of stall: {'yes' if N['knee_heavy'] < STALL_LO / 2 else 'NO'}. With an empty basket: {N['knee_tools_only']:.2f} kg.cm = {100 * N['knee_tools_only'] / STALL_LO:.0f} %. The same in the squat stance (the feet do not move).")
    A(f"- Knee torque, standing in a trot (two feet carry everything, thigh {abs(A0):.0f} deg below level, shin plumb, lever {N['knee_lever']:.0f} mm): {N['knee_t']:.2f} kg.cm = {100 * N['knee_t'] / STALL_LO:.0f} % of a {STALL_LO:.0f} kg.cm stall, {100 * N['knee_t'] / STALL_HI:.0f} % of {STALL_HI:.0f} kg.cm. Under half of stall: {'yes' if N['knee_t'] < STALL_LO / 2 else 'NO'}.")
    A(f"- Ankle torque in the same stance (lever {N['ankle_lever']:.0f} mm): {N['ankle_t']:.2f} kg.cm = {100 * N['ankle_t'] / STALL_LO:.0f} % of {STALL_LO:.0f} kg.cm.")
    A(f"- With the thigh level the knee lever is {N['lever_level']:.0f} mm: {N['mass'] / 2000 * N['lever_level'] / 10:.2f} kg.cm.")
    A(f"- What it can carry: the knee reaches half of the {STALL_LO:.0f} kg.cm figure at {N['mass_half_stall']:.0f} g all-up in this stance, so about {N['mass_half_stall'] - N['mass']:.0f} g on top of the robot by that sum. That is a static sum on catalogue torque, not a test: plan on a fraction of it and on short walks. The basket is the real limit for bricks.")
    A(f"- Basket: inside {BL:.0f} x {BWI:.0f} x {BD:.0f} mm, {N['basket_ml']:.0f} ml, {N['bricks']} LEGO 2x4 bricks loose (volume x 0.45 / 5.73 ml) = {N['bricks'] * 2.3:.0f} g. Emptied by hand: it lifts off.")
    A(f"- Ranges, clash-checked with solids on the front left leg: hip {span(R['hip'])} with the duster parked and {span(R['hip_bare'])} with the holsters empty (0 = straight ahead, 4 deg steps, standing height; with the thigh raised {AD:.0f} deg it reaches the dock at {THD:.0f}), knee {span(R['knee'])} above level, ankle {span(R['ankle'])} claw shin and {span(R['ankle_rear'])} rear shin (0 = square to the thigh, + = foot outward), finger {span(R['finger'])} (0 = shut). The servo itself turns about 180 deg: index the ankle horn so that its travel runs from about {R['ankle'][0]:+.0f} to {R['ankle'][0] + 170:+.0f} deg, because dropping into the basket needs the shin folded far outward and over. Stops: hip {R['stops']['hip'][0]} / {R['stops']['hip'][1]}; knee {R['stops']['knee'][0]} / {R['stops']['knee'][1]}; ankle inward {R['stops']['ankle'][0]}.")
    A(f"- Claw: opens {BRICK:.1f} mm at {PHI_B:.0f} deg with the two faces parallel; pad covers {min(-53.3, -TIB + 11.4) - (-64.0):.1f} mm of a brick's 11.4 mm height.")
    if R.get("drop"):
        A(f"- Pick to basket (front left): drop pose hip {R['drop'][1]} deg, thigh {R['drop'][2]} deg, ankle {R['drop'][3]:+d} deg, finger underneath; {R['pick_poses']} poses from the floor to the drop checked. On three feet the centre of the body lies {N['margin0']:.0f} mm from the edge of the support triangle; it must shift {N['shift']} mm away from the lifted leg for a 10 mm margin (centre of mass taken at the middle of the chassis).")
    A(f"- Tool swap: holster slot is an arc of radius {RT:.1f} mm round the hip axis, so the hip servo alone pushes the tongue in (thigh {AD:.0f} deg up, shin plumb, hip to {THD:.0f} deg). Slot clearance {FIT} mm per side, mouth opened by {LEAD} mm per side over {MOUTH} mm. The tongue's {NUB} mm nub drops into a pit when the claw lets go; the claw leaves by lifting {R['lift']['duster']:.0f} mm and then swinging the hip away over the parked tool.\n")
    GC, NR = R["grip_nose"], R["nose"]
    sw, swb, sd, sh = NTP.scoop_inside()
    A("## Tools (set of 2026-12-24: exactly these six)\n")
    A("| Tool | Files | Where it mounts | How fitted | Self-swapped | Checked on solids |")
    A("|---|---|---|---|---|---|")
    A("| gripper_leg | `claw_shin_L/R`, `finger_L/R`, `tpu_shoe`, `tpu_finger_pad`, 2 of the `horn_cap` | both front legs ARE grippers (thumb inboard = the foot, finger outboard on an MG92B) | part of the leg | always on | grip on a brick, pick to basket, finger range |")
    A(f"| gripper_chassis | `tool_gripper_chassis`, `_finger`, `_cap` | nose rail | slides down the dovetail onto its stop, one M3 x {NTP.lock_len} into the rail's nut; one MG92B, shaft down | no, by hand | fitted in walking and squat stance, lock driver, opens {GC['gap_open']:.0f} mm, closes on a 2x4 brick on the floor in the SQUAT stance |")
    A(f"| scoop | `tool_scoop` | nose rail | as above, one M3 | no, by hand | fitted in both stances, lip {R['scoop_lip']:.1f} mm above the floor squatting. {'A front foot sweeps across in front of it' if not any(c_ for _, _, c_ in R['sweep']) else 'LIMIT: a front foot can NOT sweep in front of it (the hip bracket meets the scoop); the robot has to push the lip into the pile'} |")
    A("| basket | `basket` | lid window | drops in, lifts off | no, by hand | drop from the claw, clashes |")
    A("| duster | `tool_duster_L` + bought strip | left claw closes on its wedge handle; parks in the left holster | held by the claw | YES, by the left front leg | held in the stance, parking, letting go, lifting, leaving |")
    A(f"| mop_chassis | `tool_mop_chassis` + hook tape + pad | nose rail | as above, one M3 | no, by hand | fitted, plate {R['mop_plate']:.1f} mm above the floor in the WALKING stance (= the pad, ASSUMED {NTP.PAD:.0f} mm); must come off before squatting |")
    A("| mop_leg | `tool_mop_leg_R` + hook tape + pad | right claw closes on its wedge handle; parks in the right holster | held by the claw | YES, by the right front leg (checked as the left-hand mirror image) | held in the stance, parking, leaving |")
    A(f"\nOnly one nose tool at a time: the three share the one nose rail and its one M3. The hip cradles stand 9 mm proud either side of the rail, so every nose tool has a 21 mm wide neck and the gripper's servo sits ahead of the cradles. The SQUAT stance lowers the body {NTP.SQ:.0f} mm with the feet where they stand (thigh {R['squat_pose'][0]:+.0f} deg, shin {R['squat_pose'][1]:+.0f} deg from square); gripper_chassis and scoop work there and are carried {NTP.SQ:.0f} mm clear of the floor when the robot stands up to walk.")
    A(f"- gripper_chassis: jaws 2 to 10 mm above the floor in the squat; finger at {GC['closed']:+.1f} deg on a 16 mm brick (0 = jaws parallel), opens to {GC['open']:+.0f} deg = {GC['gap_open']:.1f} mm between the jaw tips, shuts to {GC['shut']:+.0f} deg; pinch at the tip {GC['pinch'] / 3:.1f} N at a third of 2 kg.cm; the finger is held on the horn side only. Lead: from the servo's upper end back over the body, through the notch under the lid in the front wall beside the nose block (y 7 to 16).")
    A(f"- scoop: {sw:.0f} mm wide at the lip, {swb:.0f} at the back, {sd:.0f} deep inside, floor tilted {nt.TILT:.0f} deg, lip edge 1.0 mm thick (bevelled). Foot sweep 16 mm ahead of the lip at y = +30, +20, +10 (hip angle, clashes): {[(a, b, c_ or 'clear') for a, b, c_ in R['sweep']]}. With the scoop on, the front hip swings {R['nose']['scoop']['hip_walk'][0]:.0f} .. {R['nose']['scoop']['hip_walk'][1]:.0f} deg only (hip axes stand level with the nose on this set), so the feet cannot reach in front of the pan: NOT a working sweep here.")
    A(f"- Front hip swing left with a nose tool on (walking stance, 0 = straight ahead, 3 deg steps): gripper {span(NR['gripper']['hip_walk'])}, scoop {span(NR['scoop']['hip_walk'])}, mop {span(NR['mop']['hip_walk'])}; lowest point above the floor walking: gripper {NR['gripper']['floor_walk']:.1f}, scoop {NR['scoop']['floor_walk']:.1f}, mop {NR['mop']['floor_walk']:.1f} mm.")
    A(f"- duster: paddle {DU1 - DU0:.0f} x 15.5 x 2.8 mm with three 2.6 x 10.5 slots, reaching {-DU0 - JW:.0f} mm beyond the claw's side ({-DU0 - JW + 24:.0f} with the strip's tail). leg mop: plate 22 x {MPY1 - MPY0:.0f} mm, {PAD_T:.0f} mm above the sole plane = the pad (ASSUMED).")
    A("- Thinnest sections of the new tool parts: 2.0 mm (gripper frame walls, scoop walls), 1.8 mm beyond the gripper's nut slots, 1.6 mm under the horn hub in the gripper finger and in the handle cheeks, 2.2 mm cap, 2.4 mm mop plates, 2.8 mm duster paddle, 1.0 mm at the scoop lip's bevelled edge. Each is at least 2 x 2 x 10 mm overall.\n")
    A("## Assumed (not measured)\n")
    for t in (
        f"Horn arm's near face {ARM_Z0} mm above the case top (from leg_concept.py). It sets where every horn plate sits: MEASURE one servo with its horn on before ordering.",
        f"The small second gear bump on the case top ({BUMP_R * 2:.1f} mm at {abs(BUMP_X)} mm from the shaft, {CAS_H} mm high).",
        "Where the lead leaves the case: both end faces are kept free at the bottom, so either is fine.",
        f"Stall torque {STALL_LO}-{STALL_HI} kg.cm; servo {SERVO_G} g with lead and horn; both boards {BOARDS_G:.0f} g; fastener weights.",
        "4 mm between the second board and the lid, 22 mm between the boards, 3 mm under the main board; connector window position.",
        "Horn spline engagement: 4.7 mm of free travel is left to push a clamped horn on.",
        "TPU parts hold by a 0.5 mm bead in a groove; glue if loose.",
        "A servo's two halves are taken as mirror images about the plane through the shaft and the long axis, so mirrored parts fit."):
        A(f"- {t}")
    A("\n## Checked by the script\n")
    for t in (
        "Every STEP re-imported: valid, one solid, volume > 0.",
        "No overlap between any two printed parts, servos, horns, lead stubs, boards and standoffs in the standing pose, all four legs, tools parked.",
        "The joint ranges above, by sampling.",
        "Docking: duster and leg mop (as a left-hand mirror image) held in the left claw, the last 15 mm in 1 mm steps and five poses before; leaving with the finger open: back off, lift, swing away; both tools seated in the claw, held in the stance, and parked against the standing legs.",
        "Each nose tool fitted: against chassis, parked tools and all four legs in the walking and squat stance, the lock screw's driver, the floor, front hip swing with it on; the nose gripper's closing on a brick and its opening; a foot sweeping in front of the scoop.",
        "Pick to basket: the poses from floor to drop, and the open claw over the basket.",
        "Assembly paths with solids: hip servo into the cradle, coxa on the spline, arm on the boss, knee servo into the coxa, thigh over the knee and on the spline, foot servo into the thigh, both shins on the ankle, claw servo into the shin, finger on its spline.",
        f"Every modelled screw ({len(SCREWS)} on one front leg and one hip) against everything in its group, and a 30 mm screwdriver path behind each head against the parts present when it is driven."):
        A(f"- {t}")
    A("\n## Not checked\n")
    for t in (
        "Nothing has been printed or fitted. Strength, stiffness and wear of the printed boss and bushes are not calculated.",
        "Walking, the gait, servo heating and the real torque of these servos.",
        "The right-hand tool swap and the rear legs' ranges are taken as the mirror image of the left front leg.",
        "Lead lengths and the lead paths in motion (slots and notches are drawn, the leads are not).",
        "Nuts are not modelled as solids; walls round nut slots are by construction.",
        "Thin places NOT redrawn in this change: 1.1 mm of plastic under the two bush nuts per leg, 1.1 mm TPU walls on shoe and pad. A print service may flag them.",
        "Grip friction of the nose gripper's bare nylon jaws; whether the scoop's 1 mm lip lets a brick slide in; mop pad pressure (set by body height); how well a woven strip dusts. The nose gripper's lead is not drawn, only its notch.",
        "Leaving a parked tool is checked with the claw moved straight up and the hip turned, not with the knee's true arc."):
        A(f"- {t}")
    if pr:
        A("\n## FAILED CHECKS\n")
        for k, v in pr:
            A(f"- {k}: {v}")
    open(os.path.join(OUT, "PARTS.md"), "w").write("\n".join(L_) + "\n")

# ================================================================= picture
COL = dict(tub="#c9c5bc", lid="#b5b0a6", basket="#7fb2e5", holster="#e8b830", coxa="#e88a2a", coxa_arm="#c9731c", thigh="#2a9d8f", shin="#8a63d2", cshin="#8a63d2",
           finger="#e9e4d8", boot="#141416", shoe="#141416", fpad="#141416", tool="#d9407a", duster="#d9407a", mop_leg="#d9407a", gripper_body="#d9407a", gripper_finger="#f08ab0", gripper_cap="#a82c60", scoop="#d9407a", mop_chassis="#d9407a",
           cloth="#f2d21a", mlpad="#38b6e8", mop_pad="#38b6e8", gservo="#2f5fc0", ghorn="#101012", gs_fix="#b9bcc0", gs_mov="#b9bcc0", lockscrew="#b9bcc0", gbrick="#c81e14", servo="#24262b", leads="#24262b",
           boards="#1d4a31", pillars="#8d9095", bush="#f2f2f0", bush_k="#f2f2f0", bush_a="#f2f2f0", horn_cap="#d8d0bd", pivot_bush="#f2f2f0",
           brick_r="#c81e14", brick_y="#f0b80c", brick_b="#1040c0")
def colour_of(n):
    for k in ("cap_", "horn_cap"):
        if n.startswith(k):
            return "#d8d0bd"
    if n.startswith("horn_"):
        return "#f2f2f0"
    if n.startswith(("s_", "l_")):
        return COL["servo"]
    if n.startswith("tpu_"):
        return "#141416"
    for k in ("claw_shin", "shin", "coxa_arm", "coxa", "thigh", "finger", "holster", "tool", "tub", "lid", "basket", "pivot_bush"):
        if n.startswith(k):
            if n.startswith("tool_gripper_chassis_"):
                return COL["gripper_finger"] if n.endswith("finger") else COL["gripper_cap"]
            return {"claw_shin": COL["cshin"]}.get(k, COL.get(k, "#999999"))
    return COL.get(n, "#999999")

TOOLOF = dict(basket="BASKET", claw_shin_L="GRIPPER_LEG", claw_shin_R="GRIPPER_LEG", finger_L="GRIPPER_LEG", finger_R="GRIPPER_LEG", tool_duster_L="DUSTER", tool_mop_leg_R="MOP_LEG",
              tool_gripper_chassis="GRIPPER_CHASSIS", tool_gripper_chassis_finger="GRIPPER_CHASSIS", tool_gripper_chassis_cap="GRIPPER_CHASSIS", tool_scoop="SCOOP", tool_mop_chassis="MOP_CHASSIS")
def render(S, flat, N, R, rows, spp):
    sys.path.insert(0, os.path.join(MECH, "leg_concept"))
    import leg_concept as lc
    import r4_common as r4
    from PIL import Image, ImageDraw
    files, colours = {}, {}
    for cn in ("brick_r", "brick_y", "brick_b"):
        S[cn] = r4.brick()
    def mesh(key, sol):
        if key not in files:
            vs, ts = sol.val().tessellate(0.04, 0.2)
            files[key] = os.path.join(TMP, f"pm_{key}.ply")
            lc.write_flat(files[key], np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts))
            colours[key] = colour_of(key)
        return key
    def at(target, d, dist):
        d = np.asarray(d, float)
        return tuple(np.asarray(target, float) + dist * d / np.linalg.norm(d))
    SQ = NTP.SQ
    sqa, sqg = R["squat_pose"]
    park = Tr(0, 0, -NUB - 0.3)
    FL0 = N["floor"]
    def shinM(k, a, g):
        return LEGS[k] @ Tr(XH, YH, 0) @ Rz(SPLAY) @ M_shin(a, g)
    def scene(nose=None, ang=0.0, left="duster", right="mop_leg", sq=False, fl=None, fr=None, extra=()):
        a, g = (sqa, sqg) if sq else (A0, -A0)
        it = body_items(left=left, right=right) + nose_items(nose, ang)
        if left == "duster":
            it.append(("cloth", park @ M_dock()))
        if right == "mop_leg":
            it.append(("mlpad", MY @ park @ M_dock()))
        for k in LEGS:
            kw = dict(alpha=a, gamma=g)
            kw.update((fl or {}) if k == "fl" else (fr or {}) if k == "fr" else {})
            it += leg_items(k, **kw)
        bz = LZ + BT
        it += [(cn, Tr(x, y, bz + z) @ Rz(rz)) for cn, x, y, z, rz in (("brick_r", -14, -8, 0, 10), ("brick_y", 16, 9, 0, 80), ("brick_b", 4, -12, 10, -25), ("brick_r", -18, 12, 0, 95), ("brick_y", -4, 6, 10, 40))]
        return [(mesh(n, S[n]), M) for n, M in it + list(extra)], (FL0 + SQ if sq else FL0), (a, g)
    PW, PH, W1, H2 = 890, 640, 1800, 1000
    F1 = lc.font(22, True)
    wpt = lambda M, p: (np.asarray(M) @ np.array([p[0], p[1], p[2], 1.0]))[:3]
    def panel(name, sc, cdir, dist, tgt, labels, fov=30):
        items, floor, _ = sc
        cam = at(tgt, cdir, dist)
        im_ = Image.open(lc.shot(name, files, items, cam=cam, target=tgt, fov=fov, colours=colours, floor=floor, spp=spp, size=(PW, PH))).convert("RGB")
        for txt, p in labels:
            a_ = nt.project(p, cam, tgt, fov, (PW, PH))
            v_ = np.array([a_[0] - PW / 2, a_[1] - PH * 0.52])
            v_ = v_ / np.linalg.norm(v_) if np.linalg.norm(v_) > 30 else np.array([0.0, -1.0])
            nt.label(im_, F1, txt, a_, (a_[0] + v_[0] * 160, a_[1] + v_[1] * 130))
        return im_
    zsq = FL0 + SQ
    tA = (12, 0, FL0 + 34)
    bask = (-10, 0, LZ + BT + BD)
    scA = scene(nose="gripper", sq=True, fr=dict(phi=PHI_OPEN), extra=[("gbrick", M_NOSE), ("brick_y", Tr(128, -60, zsq) @ Rz(-50))])
    pA = panel("pm_A.png", scA, (0.80, 0.52, 0.50), 560, tA, [
        ("gripper_chassis", wpt(M_NOSE, (NTP.PX, nt.PY, NTP.cf + 12))),
        ("gripper_leg (both front legs)", wpt(shinM("fl", sqa, sqg), (-4, 0, -45))),
        ("gripper_leg", wpt(shinM("fr", sqa, sqg), (-4, 0, -45))),
        ("basket", bask),
        ("duster (parked)", wpt(park @ M_dock(), (-1, -45, -59)))])
    Msl = shinM("fl", sqa, sqg)
    scB = scene(nose="scoop", sq=True, left=None, fl=dict(phi=PHI_T, tool="duster"), extra=[("cloth", Msl),
                ("brick_y", M_NOSE @ Tr(NTP.xin() + 14, 6, NTP.zbot(NTP.xin() + 14) + nt.SCT + 0.3) @ Ry_up(nt.TILT) @ Rz(75)), ("brick_b", Tr(NOSE1 + 72, 22, zsq) @ Rz(25))])
    pB = panel("pm_B.png", scB, (0.72, 0.62, 0.50), 560, tA, [
        ("scoop", wpt(M_NOSE, (36, -22, NTP.zbot(36) + 4))),
        ("duster (in the left claw)", wpt(Msl, (-1, -52, -59))),
        ("basket", bask)])
    Msr = shinM("fr", A0, -A0)
    scC = scene(nose="mop", right=None, fr=dict(phi=PHI_T, tool="mop_leg"), extra=[("mlpad", Msr), ("mop_pad", M_NOSE)])
    pC = panel("pm_C.png", scC, (0.76, -0.58, 0.50), 560, (12, 0, FL0 + 30), [
        ("mop_chassis", wpt(M_NOSE, (36, 10, NTP.zw + NTP.PAD + 3))),
        ("mop_leg (in the right claw)", wpt(Msr, (-3, -40, -61))),
        ("gripper_leg", wpt(shinM("fl", A0, -A0), (-4, 0, -45))),
        ("basket", bask)])
    tD = tuple(wpt(M_NOSE, (NTP.x0 + 20, 0, NTP.zf + 16)))
    pD = panel("pm_D.png", scA, (0.55, -0.72, 0.42), 330, tD, [
        ("gripper_chassis: MG92B, shaft down", wpt(M_NOSE, (NTP.XS0 + 8, nt.YS0, NTP.cf + 14))),
        ("moving jaw", wpt(M_NOSE, (NTP.PX + 28, nt.PY - 2, NTP.zf + 13))),
        ("fixed jaw", wpt(M_NOSE, (NTP.PX + 20, nt.FY0, NTP.zf + 7)))])
    # parts laid out flat, one of each file, tool parts first
    order = sorted(flat, key=lambda n: (n not in TOOLOF, -(bbx(flat[n])[1][0] - bbx(flat[n])[0][0]) * (bbx(flat[n])[1][1] - bbx(flat[n])[0][1])))
    qty = {r["name"]: r["qty"] for r in rows}
    x = y = rowh = 0.0
    fit, labels = [], []
    for n in order:
        lo, hi = bbx(flat[n])
        w, d = hi[0] - lo[0], hi[1] - lo[1]
        if x + max(w, 62.0) > 760 and x > 0:
            x, y, rowh = 0.0, y + rowh + 34, 0.0
        slot_ = max(w, 88.0 if n in TOOLOF and len(n) > 14 else 62.0)
        fit.append((mesh("flat_" + n, flat[n]), Tr(x + slot_ / 2, -(y + d / 2), 0)))
        colours["flat_" + n] = colour_of(n)
        labels.append((n, (x + slot_ / 2, -(y + d) - 5, 0)))
        x, rowh = x + slot_ + 14, max(rowh, d)
    ymin = -(y + rowh)
    xmax = max(p_[0] for _, p_ in labels) + 50.0
    tgt = (xmax / 2 - 5, (ymin - 24.0) / 2 + 4, 0)
    k36 = 2 * math.tan(math.radians(18))
    dist = 1.04 * max(xmax / k36, (24.0 - ymin) * W1 / H2 / k36 / 0.94)
    cam = at(tgt, (0.0, -0.34, 0.94), dist)
    hi_light = {"key": {"type": "rectangle", "to_world": lc.T().look_at(origin=[tgt[0] + 300, tgt[1] - 500, 2600], target=[float(v) for v in tgt], up=[0, 1, 0]) @ lc.T().scale([900, 900, 1]),
                        "emitter": {"type": "area", "radiance": {"type": "rgb", "value": [4.6, 4.5, 4.3]}}},
                "fill": {"type": "rectangle", "to_world": lc.T().look_at(origin=[tgt[0] - 500, tgt[1] + 300, 2600], target=[float(v) for v in tgt], up=[0, 1, 0]) @ lc.T().scale([500, 500, 1]),
                         "emitter": {"type": "area", "radiance": {"type": "rgb", "value": [1.2, 1.2, 1.2]}}}}
    P2 = Image.open(lc.shot("pm_flat.png", files, fit, cam=cam, target=tgt, fov=36, colours=colours, floor=0.0, spp=spp, size=(W1, H2), extra=hi_light)).convert("RGB")
    d2 = ImageDraw.Draw(P2)
    F2, F2b = lc.font(15), lc.font(17, True)
    for n, p in labels:
        px, py = nt.project(p, cam, tgt, 36, (W1, H2))
        txt = f"{n}  x{qty[n]}"
        w = d2.textlength(txt, font=F2)
        tool_ = TOOLOF.get(n)
        if tool_:
            wt_ = d2.textlength(tool_, font=F2b)
            d2.rectangle((px - max(w, wt_) / 2 - 5, py - 3, px + max(w, wt_) / 2 + 5, py + 44), fill="#fffdf6", outline="#c01060", width=2)
            d2.text((px - wt_ / 2, py), tool_, fill="#c01060", font=F2b)
            d2.text((px - w / 2, py + 21), txt, fill="#161616", font=F2)
        else:
            d2.rectangle((px - w / 2 - 4, py - 2, px + w / 2 + 4, py + 22), fill="#f6f4f0")
            d2.text((px - w / 2, py), txt, fill="#161616", font=F2)
    CAPH = 34
    o = N["overall"]
    im = Image.new("RGB", (W1 + 40, 150 + 2 * (PH + CAPH) + 40 + H2 + 40), "#f6f4f0")
    d = ImageDraw.Draw(im)
    d.text((20, 14), "mini_mg92b: the mini robot on MG92B servos, printed set with the six tools of 2026-12-24", fill="#161616", font=lc.font(32, True))
    d.text((20, 60), f"{o[0]:.0f} x {o[1]:.0f} x {o[2]:.0f} mm standing, {N['mass']:.0f} g without a battery and without a nose tool. {N['files']} STEP files, {N['pieces']} printed pieces. Basket {N['basket_ml']:.0f} ml.", fill="#444", font=lc.font(20))
    d.text((20, 88), f"Heaviest set-up (nose gripper + duster + leg mop + full basket) {N['mass_heavy']:.0f} g: knee {100 * N['knee_heavy'] / STALL_LO:.0f} % of a {STALL_LO:.0f} kg.cm stall in a trot. Nose tools: by hand, one M3. Duster, leg mop: self-parked.", fill="#444", font=lc.font(20))
    d.text((20, 116), "Tools: gripper_leg, gripper_chassis, scoop, basket, duster, mop_chassis, mop_leg. Yellow = bought duster strip, light blue = bought mop pads. Leads are not drawn.", fill="#444", font=lc.font(20))
    caps = ["A  squat stance: gripper_chassis shut on a 2x4 brick on the floor; both front legs are grippers (right one open)", "B  squat stance: scoop on the nose rail, lip on the floor; duster held by the left claw",
            "C  walking stance: mop_chassis on the nose rail, mop_leg held by the right claw; duster parked on the far side", "D  gripper_chassis close up: one MG92B, fixed and moving jaw, brick between them"]
    for k_, (pim, cp) in enumerate(zip((pA, pB, pC, pD), caps)):
        px_, py_ = 20 + (k_ % 2) * (PW + 20), 150 + (k_ // 2) * (PH + CAPH)
        im.paste(pim, (px_, py_))
        d.text((px_ + 4, py_ + PH + 5), cp, fill="#222", font=lc.font(16))
    d.text((24, 150 + 2 * (PH + CAPH) + 8), "Every STEP file once, in its printing position (x = pieces to print). Tool parts first, boxed and named in red. Black = TPU, not nylon.", fill="#222", font=lc.font(18))
    im.paste(P2, (20, 150 + 2 * (PH + CAPH) + 40))
    im.save(os.path.join(OUT, "assembly.png"))
    im.resize((1100, int(im.size[1] * 1100 / im.size[0]))).save(os.path.join(TMP, "assembly_small.png"))

if __name__ == "__main__":
    S = build()
    rows, flat = export(S)
    N = numbers(S, rows)
    for r in rows:
        print(f"  {r['name']:20s} x{r['qty']:<2d} {r['mat']:5s} {r['size'][0]:6.1f} x {r['size'][1]:5.1f} x {r['size'][2]:5.1f} mm  {N['g'][r['name']]:5.1f} g  {'ok' if r['ok'] else 'BAD (%d solids)' % r['n']}")
    R = check(S)
    o = N["overall"]
    print(f"files {N['files']}, pieces {N['pieces']}; nylon {N['nylon_g']:.0f} g, TPU {N['tpu_g']:.0f} g; mass {N['mass']:.0f} g")
    print(f"overall standing {o[0]:.0f} x {o[1]:.0f} x {o[2]:.0f} mm; stance {N['stance'][0]:.0f} x {N['stance'][1]:.0f}; belly {N['belly']:.1f}; lid {N['bodytop']:.1f}; basket rim {N['baskettop']:.1f}; leg top {N['legtop']:.1f}")
    print(f"knee torque {N['knee_t']:.2f} kg.cm (lever {N['knee_lever']:.1f} mm), ankle {N['ankle_t']:.2f}; half of {STALL_LO} kg.cm reached at {N['mass_half_stall']:.0f} g")
    print(f"basket {N['basket_ml']:.0f} ml, {N['bricks']} bricks; three-leg margin {N['margin0']:.1f} mm, shift for 10 mm: {N['shift']}")
    print(f"ranges: hip {span(R['hip'])} (holsters empty {span(R['hip_bare'])}), knee {span(R['knee'])}, ankle {span(R['ankle'])} (rear {span(R['ankle_rear'])}), finger {span(R['finger'])}")
    print(f"drop pose {R.get('drop')}, poses {R.get('pick_poses')}")
    print(f"mass {N['mass']:.0f} g (parked duster and leg mop, no nose tool); tools {N['nose_g']} {N['legtool_g']}; heaviest {N['mass_heavy']:.0f} g, com +{N['com_heavy']:.1f}, front share {N['share_heavy']:.2f}, knee {N['knee_heavy']:.2f} kg.cm = {100 * N['knee_heavy'] / STALL_LO:.0f} % of {STALL_LO}; empty basket {N['knee_tools_only']:.2f}")
    print(f"squat pose {R['squat_pose']}, clashes {R['squat']}")
    for k, r in R["nose"].items():
        print(f"nose {k}: ok {r['ok']}, clash {r['clash']}, squat {r['clash_squat']}, lock {r['lock']}, floor walk {r['floor_walk']:.1f} squat {r['floor_squat']:.1f}, hip {r['hip_walk']} stops {R['stops'].get('hip_' + k)}")
    print("grip_nose", {k: (round(v, 2) if isinstance(v, float) else v) for k, v in R["grip_nose"].items()})
    print("sweep", R["sweep"], "lip", R["scoop_lip"], "mop plate", R["mop_plate"])
    print("dock", R["dock"], "leave", R["leave"], "parked", R["parked"], "held", R["held"], R["held_stance"])
    pr = problems(R)
    print("CHECKS:", "all pass" if not pr and all(r["ok"] for r in rows) else "FAILED")
    for k, v in pr:
        print("  ", k, v)
    write_parts_md(rows, N, R)
    if len(sys.argv) > 1 and sys.argv[1].isdigit():
        render(S, flat, N, R, rows, int(sys.argv[1]))
        print("picture written")
