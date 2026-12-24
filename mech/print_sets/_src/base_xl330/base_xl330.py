"""SHARED BASE for the `xl330` print sets (2026-12-23): the stacked-knee chassis and the claw leg, redrawn round the
Dynamixel XL330 / XC330 case and made printable. Design scripts import this module; importing builds nothing.

Layout (as variants_2026-12-22/sprawl_stacked_knee + stack_leg_claw):
  hip    XL330 flat in a tub pocket, shaft vertical at the outer end, HORN UP, idler down.
  knee   strong X330 on its side on top of the hip servo, body inward, shaft level, horn on +y, idler on -y.
  foot   XL330 on its side along the thigh, shaft level at the outer end, horn on +y, idler on -y.
  claw   (front legs) MG92B-size micro servo on its side in the shin's head, one moving finger.
Every joint is held on BOTH sides: horn on one side, the ROBOTIS X330 idler horn on the other (ASSUMED fitted, 12 sets).
On the idler side the printed plate stands IDL_GAP = 5 mm off the case on a 2 mm boss, so a plugged lead can turn
in the gap (the two connectors are on the idler face, 4-14 mm from the axis).

Frames. Leg: x outward, y across the leg, z up, hip axis = z axis, z = 0 = underside of the hip servo's case.
Thigh: knee axis at the origin, u (= x) along the thigh, v (= z) up. Shin: ankle axis at the origin, stick along -z.
Chassis: X forward, Y left, z as in the leg frame. Pictures: Z up from the floor.
Angles. theta: hip, 0 = straight ahead for a front leg, 90 = straight out (drawn 45). alpha: thigh above level
(drawn -10). psi: shin from the thigh's line, 0 = straight on, 90 = square to it on the under side (drawn 80).
phi: finger opening, 0 = shut.
Hands. The drawn leg is the FRONT LEFT one = hand "L"; it also fits REAR RIGHT. Its mirror image (hand "R") fits
front right and rear left. The XL330 case is symmetric about its length axis, so a mirrored part fits a real servo.
Run: SHELL_TMP=<dir> uv run -q --with cadquery --with mitsuba --with numpy --with scipy --with pillow python base_xl330.py [spp] [check]
  -> check prints numbers and runs clash, range and assembly checks; without `check` also step/*.step and base_xl330.png"""
import sys, os, math
import numpy as np
import cadquery as cq
from scipy.spatial import ConvexHull
from OCP.gp import gp_Trsf
HERE = os.path.dirname(os.path.abspath(__file__))
MECH = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
sys.path.insert(0, os.path.join(MECH, "chassis_concept"))
import chassis_concept as cc         # helpers and the tool-rail standard only; none of its servo sizes are used here
from chassis_concept import box, rbox, zc, yc, xc, dovetail_x, slot_x, RAIL_D, RAIL_F, RAIL_R, COL
lc = cc.lc
TMP = lc.TMP
SLUG, PRE = "base_xl330", "bx"

# ================================================================= XL330 / XC330, from the ROBOTIS drawing and STEP
# Sources: [D] drawing "X330", 28-May-20, XL,XC-330.pdf (e-manual xl330-m077 #drawings, download no=1986)
#          [S] ROBOTIS STEP XL,XC-330.stp (download no=1987), measured with cadquery
#          [H] drawing "XL330/XC330 Horn" 2022.08.22 (download no=2129)   [E] e-manual xl330-m077 / xl330-m288 pages
L, W = 34.0, 20.0                    # [D] case length and width (the face the shaft comes out of is 20 x 34)
HC = 23.0                            # [D] case depth = distance between horn face and idler face ("23"; 26 with horn, 29 with idler)
OFF = 9.5                            # [D] shaft centre from the nearer short end, on the centre line of the 20 mm width
HG, HT, HR = 0.0, 3.0, 8.0           # [D][H] no gap; horn and idler stand 3 mm proud; both are 16 mm discs
PCD_R = 6.0                          # [D][H] 4 x 1.6 mm holes on a 12 mm circle, 3.0 deep max, M2 tapping screw (horn AND idler)
CASE_HX, CASE_H0, CASE_H1 = 8.0, 7.5, -22.5   # [D][S] case screw holes: 16 mm apart across, 30 apart along; from the shaft: +7.5 and -22.5
CASE_CB_HORN, CASE_CB_IDL = 3.5, 4.5 # [D] detail A / B: 2.0 mm clearance bore this deep on the horn face / idler face, then 1.6 mm for the M2 tapping thread
CASE_THREAD = 4.0                    # ASSUMED: usable depth of the 1.6 mm part (not dimensioned on the drawing)
CON_Y0, CON_Y1 = -14.0, -4.0         # [S] the two JST EH 3-pin headers: this far from the shaft along the case (towards the long end) ...
CON_X0, CON_X1 = 6.1, 9.9            # [S] ... this far either side of the centre line, in notches open to the IDLER face (plug goes in from that face)
CON_DEPTH = 3.1                      # [S] header mouth this far inside the idler face
HORN_BORE = 2.0                      # hole we leave over the horn's centre screw (M2 head, [H] 5.6 mm counterbore in the horn)
SERVO_G, STRONG_G = 18.0, 23.0       # [E] XL330 18 g; XC330 23 g
RATED_KNEE = 5.3                     # kg.cm stall at 5 V, XL330-M288 ([E] 0.52 N.m). An XC330-M288 gives 9.5 ([E] 0.93 N.m): then every knee ratio below improves
RATED_M077 = 2.19                    # kg.cm stall at 5 V, XL330-M077 ([E] 0.215 N.m): hips and ankles
RATED = RATED_KNEE                   # name kept from the concept scripts
ROBOT_KG = 0.70                      # design mass for the torque numbers (brief: 600-700 g with a basket)
c = 0.3                              # clearance printed part -> servo case
T = 3.0                              # plate on a horn (ROBOTIS: 3 mm plate + PHS M2x6 tapping screw)
IDL_GAP, IDL_BOSS = 5.0, 2.0         # idler-side plate: inner face this far off the case; boss on the idler
M2, M2H, M2HH = 1.2, 2.2, 1.7        # M2 clearance radius (2.4), head counterbore radius, head height allowed
M3 = 1.7
HY = HC / 2                          # knee and foot servos are centred on y = 0
ARM0 = HG + HT                       # outer face of a horn disc above the case face
NYLON, TPU = 1.01, 1.21
# ---- micro servo, MG92B as measured by the owner (stack_leg_claw.py) ----
mL, mW, mH = 22.5, 12.0, 25.0
mEO, mET, mED = 4.25, 2.0, 2.5
mOFF, mHOLE = 5.0, 28.0
MICRO_G, MTQ = 13.4, 2.0

# ================================================================= leg layout
XK = 7.5                             # knee axis outboard of the hip axis: centres the knee servo's 34 mm over the hip shaft
ZTB = HC + HT                        # top of the hip horn
ZT0 = ZTB + 1.0                      # underside of the platform (1 mm boss on the horn keeps it clear of the deck)
ZT1 = ZT0 + 3.9                      # top of the platform (hip horn screws counterbored 1.7: 3.2 under the head)
ZB1, ZB0 = -IDL_GAP, -IDL_GAP - T    # coxa bottom arm (on a 2 mm boss on the hip idler)
XW1 = XK + OFF                       # web outer face = platform nose
XW0, WEB = XW1 - 2.7, 9.0            # web inner face (the hip servo's corner sweeps 13.8); half width
KZ = ZT1 + c + W / 2                 # knee axis height
PW = HY + c + 2.5                    # half width of the cradle
PN = HY - 0.3                        # half width of the platform's nose: the thigh's pads straddle it
TAILX = XK - (L - OFF) - c - 3.0     # inner end of the cradle
ZW = KZ + W / 2 + 1.5                # top of the cradle walls
CRH, CRI = XK - 9.0, XK - 17.0       # cradle walls end here: horn side (clear of the horn), idler side (clear of the connectors)
FEM, TIB = 46.0, 70.0                # knee axis -> ankle axis, ankle axis -> floor
A0 = -10.0                           # drawn pose: thigh 10 deg below level, shin plumb
PSI0 = 90.0 + A0
PY0, PY1 = HY + ARM0, HY + ARM0 + T  # HORN-side plate of thigh and shin (+y): 14.5 .. 17.5
PI0, PI1 = HY + IDL_GAP, HY + IDL_GAP + T            # IDLER-side plate (-y): 16.5 .. 19.5; boss from HY + HT to PI0
RING = 9.5                           # plate radius round a horn
U0 = FEM - (L - OFF) - c - 3.0       # thigh cross bar, between the knee servo's sweep (13.8) and the foot servo's inner end
UE = FEM - 17.5                      # horn-side plate and pad stop here (4.5 mm past the case screws): the claw's cheek and the finger's hub turn beyond
UT, UEH = FEM - 20.0, 6.0            # both plates: full height up to UT, then chamfered to +-UEH at their ends
UI = FEM - 17.0                      # idler-side plate and pad stop here: clear of the foot servo's connectors
NECK = 6.0
BAR0, BAR1, TAPER = 14.5, 18.0, 14.0 # shin cross bar below the ankle axis (the foot servo's end sweeps 13.8), V below it
CZ0, CZ1 = -TIB + 16.0, -BAR1 - TAPER
RZ0, RZ1 = -TIB + 17.5, -TIB + 37.5  # shin rail (20 mm; the standard section)
ZA0 = KZ + FEM * math.sin(math.radians(A0))
XA0 = XK + FEM * math.cos(math.radians(A0))
FLOOR = ZA0 - TIB                    # drawn pose, leg frame
# ================================================================= chassis layout
XI = 50.5                            # half length of the board bay (board 100 + 0.5 each end)
XO = XI + 4.0                        # bay end wall = bay-side wall of a hip pocket
XH = XO + c + W / 2                  # hip axes at +-XH
XE = XH + W / 2 + c + 3.0            # front and back faces of the tub
NX = XE + 7.0                        # front face of the nose
YH = 36.0                            # hip axes from the centre line
YG = YH - 10.5                       # the pockets end here: the bracket arms turn outside
YIN = YH - (L - OFF)                 # inner end of a hip servo
YB = 30.5
YW = YB + 2.5
ZF0, FLR = -13.0, 2.0                # belly pan under the bay (5 mm below the brackets' underside); thickness
BZ = -7.0                            # underside of the main board (4 mm of lead space under it)
PILLAR = 22.0
B2Z = BZ + 1.6 + PILLAR
DZ0, DZ1 = HC, HC + 2.5              # deck: lies on the hip servos
WINX, WINY = 40.0, 20.0
SPLAY = 45.0
POSTS = [(sx * 46.0, sy * 26.0) for sx in (1, -1) for sy in (1, -1)]
TOPSCREWS = [(XE - 6.5, 0.0), (-(XE - 6.5), 0.0), (0.0, YW + 3.5), (0.0, -(YW + 3.5))]
LEADX = XO + 5.5                     # deck lead holes at X = +-LEADX, Y = 0
NUTZ = 14.5                          # underside of the deck-screw nut slots (M3 x 10 countersunk reaches 15.5)
# ================================================================= claw layout, shin frame (names as stack_leg_claw.py)
YT = PY0 - 0.3 - 4.4 - 4.3           # micro servo's case top face (shaft towards +y, the horn side)
PX = -6.0                            # finger pivot: the housing is centred under the ankle (best ankle travel)
PZ = -BAR0 - 2.0 - mW / 2 - 0.3      # finger pivot = micro servo shaft
XS0, XS1 = PX - mOFF, PX - mOFF + mL
YB0 = YT - mH
HX0, HX1 = XS0 - mEO - 2.3, XS1 + mEO + 2.3
HZ0, HZ1 = PZ - mW / 2 - 2.3, -BAR0
HY0, HY1 = YB0 - 0.3, YT + 1.6
CAPT = 2.2
JW = 13.0
XFJ, XT1, XM, RP = -1.5, 8.0, -3.0, 1.5
ZPT, ZPF = HZ0 - 5.0, HZ0 - 9.0
XSH, ZSH, RS, RSI = 9.5, -TIB + 14.0, 6.0, 2.0
RA = 15.5
XB = -11.5
ZTD = -TIB + 3.5
YR0, YR1 = YT + 4.3, PY0 - 0.3
HUB_R, BOSS_R = 7.0, 4.0
JOUR = 2.5                           # the journal stands this far out of the finger's root (0.3 gap + 2.2 in the cheek)
PHI_OPEN = 95.0
CAPS_AT = (3.25, HZ0 - 4.0)
CRZ0, CRZ1 = -TIB + 17.5, HZ0 - 1.5  # claw rail on the thumb's outer face
SOLE_X = (XM + RSI + XSH - RS) / 2

# ---------------------------------------------------------------- matrices and small helpers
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

def Rd(phi):                         # finger frame -> shin frame (positive opens)
    return Tr(PX, 0, PZ) @ Ry_up(-phi) @ Tr(-PX, 0, -PZ)

def mv(M, P):
    return P @ M[:3, :3].T + M[:3, 3]

def tf(sol, M):                      # a solid moved by a rigid 4 x 4 matrix
    t = gp_Trsf()
    t.SetValues(*[float(v) for v in np.asarray(M, float)[:3].ravel()])
    return cq.Workplane(obj=sol.val().moved(cq.Location(t)))

def mirror_y(sol):                   # the other hand of a leg part (leg, thigh and shin frames all mirror in y)
    return sol.mirror("XZ")

def hull_plate(corners, cx, cz, r, y0, y1):
    P = np.array(list(corners) + [(cx + r * math.cos(t), cz + r * math.sin(t)) for t in np.linspace(0, 2 * math.pi, 48, endpoint=False)])
    pts = [tuple(map(float, P[i])) for i in ConvexHull(P).vertices]
    return cq.Workplane("XZ").polyline(pts).close().extrude(-(y1 - y0)).translate((0, y0, 0)).union(yc(cx, cz, r, y0, y1))

def hexz(x, y, af, z0, z1):          # hexagon pocket, across flats af, axis z
    return cq.Workplane("XY").polygon(6, af / math.cos(math.radians(30))).extrude(z1 - z0).translate((x, y, z0))

def disc_holes_y(p, x, z, y0, y1, bore=HORN_BORE):   # four horn screws on the 12 mm circle (on the axes, as the horn's own holes) and the centre
    p = p.cut(yc(x, z, bore, y0, y1))
    for j in range(4):
        a = math.radians(90 * j)
        p = p.cut(yc(x + PCD_R * math.cos(a), z + PCD_R * math.sin(a), M2, y0, y1))
    return p

def ext(poly, y0, y1):               # an x-z outline extruded from y0 to y1
    return cq.Workplane("XZ").polyline([tuple(p) for p in poly]).close().extrude(-(y1 - y0)).translate((0, y0, 0))

# ---------------------------------------------------------------- servos, horns, plugs (bought parts, for checks and pictures)
def servo_hip():                     # hip frame: x outward (body inward), horn up; the connector notches are in the underside
    s = box(-(L - OFF), OFF, -W / 2, W / 2, 0, HC)
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * CON_X0, sy * (W / 2 + 0.1)))
        s = s.cut(box(CON_Y0, CON_Y1, y0, y1, -0.1, CON_DEPTH))
    return s

def horn_hip():
    return zc(0, 0, HR, HC, HC + HT).union(zc(0, 0, HR, -HT, 0))

def _side(x, z):                     # case on its side: shaft along y at (x, z), body towards -x, horn +y, connector notches on the -y face
    s = box(x - (L - OFF), x + OFF, -HY, HY, z - W / 2, z + W / 2)
    for sz in (1.0, -1.0):
        z0, z1 = sorted((z + sz * CON_X0, z + sz * (W / 2 + 0.1)))
        s = s.cut(box(x + CON_Y0, x + CON_Y1, -HY - 0.1, -HY + CON_DEPTH, z0, z1))
    return s

def servo_knee():                    # leg frame
    return _side(XK, KZ)

def servo_foot():                    # thigh frame
    return _side(FEM, 0.0)

def discs_y(x, z):
    return yc(x, z, HR, HY, HY + HT).union(yc(x, z, HR, -HY - HT, -HY))

def plug_hip():                      # KEEP-OUT: the ONE lead used at a hip, on the bay side, leaving sideways under the case into the bay (hip frame; +y = bay side)
    return box(CON_Y0, CON_Y1, W / 2 - 3.5, W / 2 + 4.2, 0.2, CON_DEPTH)

def _plug_side(x, z):                # KEEP-OUT: the upper lead leaves the idler face inside the 5 mm gap and turns up past the case
    return box(x + CON_Y0, x - 10.0, -HY - IDL_GAP + 2.2, -HY + CON_DEPTH - 0.2, z + CON_X0 + 0.3, z + W / 2 + 3.0)

def plug_knee():
    z0 = KZ - W / 2 + 0.2                                                   # the lower lead cannot go down (platform): it runs inward along the case
    return (_plug_side(XK, KZ)
            .union(box(CRI + 0.3, XK - 10.0, -HY - IDL_GAP + 2.2, -HY + CON_DEPTH - 0.2, z0, KZ - CON_X0 - 0.3)))

def plug_foot():
    return _plug_side(FEM, 0.0)

def micro():                         # shin frame: case, ears, tower, spline
    s = box(XS0, XS1, YB0, YT, PZ - mW / 2, PZ + mW / 2)
    s = s.union(box(XS0 - mEO, XS1 + mEO, YT - mED - mET, YT - mED, PZ - mW / 2, PZ + mW / 2))
    return s.union(yc(PX, PZ, 5.9, YT, YT + 4.0)).union(yc(PX, PZ, 2.4, YT + 4.0, YT + 4.3))

def heads_y(pts, y, sgn):            # M2 pan heads standing on a face at y, pointing sgn * y
    h = None
    for x, z in pts:
        y0, y1 = sorted((y, y + sgn * 1.6))
        k = yc(x, z, 1.9, y0, y1)
        h = k if h is None else h.union(k)
    return h

def pcd(x, z):
    return [(x + PCD_R * math.cos(math.radians(90 * j)), z + PCD_R * math.sin(math.radians(90 * j))) for j in range(4)]

def screws_coxa():                   # heads that stand proud on the hip bracket: knee case screws, bottom arm screws
    pts = [(XK + CASE_H1, KZ + s * CASE_HX) for s in (1, -1)]
    h = heads_y(pts, PW, 1.0).union(heads_y(pts, -PW, -1.0))
    for j in range(4):
        a = math.radians(90 * j)
        h = h.union(zc(PCD_R * math.cos(a), PCD_R * math.sin(a), 1.9, ZB0 - 1.6, ZB0))
    return h

def screws_link():                   # thigh frame: horn and idler screws of the knee
    return heads_y(pcd(0, 0), PY1, 1.0).union(heads_y(pcd(0, 0), -PI1, -1.0))

def screws_shin():                   # shin frame: horn and idler screws of the ankle
    return heads_y(pcd(0, 0), PY1, 1.0).union(heads_y(pcd(0, 0), -PI1, -1.0))

# ---------------------------------------------------------------- printed leg parts
def coxa():                          # leg frame. Hand L as drawn
    plat = rbox(TAILX, CRH + 3.0, -PW, PW, ZT0, ZT1, 3.0).union(box(CRH, XW1, -PN, PN, ZT0, ZT1))     # platform: wide under the cradle, narrow nose
    p = plat.union(zc(0, 0, HR + 0.5, ZTB, ZT0))                                                    # boss on the hip horn
    p = p.union(zc(0, 0, RING, ZB0, ZB1)).union(box(0, XW1, -WEB, WEB, ZB0, ZB1)).union(zc(0, 0, HR, ZB1, -HT))   # bottom arm + boss on the idler
    p = p.union(box(XW0, XW1, -WEB, WEB, ZB0, ZT0))                                                 # web
    p = p.union(box(TAILX, CRH, HY + c, PW, ZT1, ZW)).union(box(TAILX, CRI, -PW, -HY - c, ZT1, ZW))   # cradle walls
    p = p.union(box(TAILX, TAILX + 3.0, -PW, PW, ZT1, ZW))                                          # end wall
    p = p.cut(box(TAILX - 1, TAILX + 4, -PW + 2.5, -PW + 8.5, KZ - 4.0, ZW + 1))                    # LEAD: notch for the knee servo's two leads, over the tail
    p = p.cut(box(CRI - 4.0, CRI + 0.1, -PW - 1, -HY, ZT1 + 0.01, KZ - W / 2 + 4.5))                # LEAD: the lower lead passes under the idler-side wall's end
    p = p.cut(zc(0, 0, HORN_BORE, ZTB - 1, ZT1 + 1)).cut(zc(0, 0, 1.8, ZB0 - 1, 0))
    for k in range(4):
        a = math.radians(90 * k)
        x, y = PCD_R * math.cos(a), PCD_R * math.sin(a)
        p = p.cut(zc(x, y, M2, ZTB - 1, ZT1 + 1)).cut(zc(x, y, M2H, ZT1 - M2HH, ZT1 + 1))           # hip horn: M2x6 tapping, head sunk under the knee servo
        p = p.cut(zc(x, y, M2, ZB0 - 1, 0))                                                         # hip idler: M2x8 tapping from below
    for sz in (1.0, -1.0):                                                                          # knee case screws, M2x10 tapping from both sides
        p = p.cut(yc(XK + CASE_H1, KZ + sz * CASE_HX, M2, -PW - 1, PW + 1))
    return p

def link():                          # thigh frame. Hand L as drawn
    end = [(UT, -W / 2), (UE, -UEH), (UE, UEH), (UT, W / 2)]                                        # horn side: full height round the case screws, tapered towards the ankle
    k = hull_plate(end, 0, 0, RING, PY0, PY1)                                                       # horn-side plate
    endi = [(UT, -W / 2), (UI, -UEH), (UI, UEH), (UT, W / 2)]
    k = k.union(hull_plate(endi, 0, 0, RING, -PI1, -PI0)).union(yc(0, 0, HR, -PI0, -HY - HT))      # idler-side plate + boss
    k = k.union(ext([(U0, -W / 2)] + end + [(U0, W / 2)], HY + c, PY0)).union(ext([(U0, -W / 2)] + endi + [(U0, W / 2)], -PI0, -HY - c))   # pads against the foot servo's case
    k = k.union(box(U0, U0 + 3.0, -PI1, PY1, -3.0, W / 2))                                          # cross bar (upper part only)
    k = k.cut(box(U0 - 1, U0 + 4, -HY + 1.0, -HY + 7.0, W / 2 - 3.0, W / 2 + 1))                    # LEAD: slot for the knee-to-foot lead over the bar
    k = disc_holes_y(k, 0, 0, HY, PY1 + 1)
    k = disc_holes_y(k, 0, 0, -PI1 - 1, -HY, bore=1.8)
    for sv in (1.0, -1.0):                                                                          # foot servo case: M2x10 (horn side), M2x12 (idler side), 3 mm under the head
        u, v = FEM + CASE_H1, sv * CASE_HX
        k = k.cut(yc(u, v, M2, HY, PY1 + 1)).cut(yc(u, v, M2H, HY + c + 3.0, PY1 + 1))
        k = k.cut(yc(u, v, M2, -PI1 - 1, -HY)).cut(yc(u, v, M2H, -PI1 - 1, -HY - c - 3.0))
    return k

def _fork(s, ybar=PY1):              # the shin's two plates on the foot servo's horn and idler + cross bar (up to y = ybar); shin frame
    s = s.union(box(-NECK, NECK, -PI1, ybar, -BAR1, -BAR0))
    s = s.union(yc(0, 0, RING, PY0, PY1)).union(box(-NECK, NECK, PY0, PY1, -BAR1, 0))
    s = s.union(yc(0, 0, RING, -PI1, -PI0)).union(box(-NECK, NECK, -PI1, -PI0, -BAR1, 0)).union(yc(0, 0, HR, -PI0, -HY - HT))
    return s

def _fork_holes(s):
    s = disc_holes_y(s, 0, 0, HY, PY1 + 1)
    return disc_holes_y(s, 0, 0, -PI1 - 1, -HY, bore=1.8)

def shin():                          # stock shin (rear legs); shin frame. Hand L as drawn
    yc0 = (PY1 - PI1) / 2
    vee = cq.Workplane("XY").workplane(offset=CZ1).rect(2 * COL, 2 * COL).workplane(offset=-BAR1 - CZ1).center(0, yc0).rect(2 * NECK, PY1 + PI1).loft()
    s = _fork(vee.union(box(-COL, COL, -COL, COL, CZ0, CZ1)).union(zc(0, 0, 5.5, -TIB + 6.0, CZ0)))
    s = _fork_holes(s).union(dovetail_x(COL, 0, RZ0, RZ1))
    zl = (RZ0 + RZ1) / 2                                                   # tool lock: M3 through the rail, nut slides in from the side
    return s.cut(xc(0, zl, M3, -2, COL + RAIL_D + 1)).cut(box(1.5, 4.2, -2.9, COL + 1, zl - 2.9, zl + 2.9))

def boot():                          # TPU tip pushed on the stock shin's peg; shin frame
    return (zc(0, 0, 8.5, -TIB + 8.5, -TIB + 17.0).union(cq.Workplane("XY").sphere(8.5).translate((0, 0, -TIB + 8.5)))
            .cut(zc(0, 0, 5.7, -TIB + 6.0, -TIB + 18.0)).cut(box(-COL - 2, COL + 2, -COL - 2, COL + 2, CZ0, CZ0 + 5)))

# ---------------------------------------------------------------- claw: 2D outlines in the shin's x-z plane
def arcpts(cx, cz, r, a0, a1, n=10):
    return [(cx + r * math.cos(t), cz + r * math.sin(t)) for t in np.radians(np.linspace(a0, a1, n))]

def circ(cx, cz, r, n=36):
    return np.array(arcpts(cx, cz, r, 0, 360, n + 1)[:-1])

def rect(x0, x1, z0, z1):
    return np.array([(x0, z0), (x1, z0), (x1, z1), (x0, z1)])

def hull2(*P):
    P = np.vstack(P)
    return P[ConvexHull(P).vertices]

def clean(pts):
    out = []
    for p in pts:
        if not out or math.dist(p, out[-1]) > 1e-3:
            out.append(tuple(map(float, p)))
    if math.dist(out[0], out[-1]) < 1e-3:
        out.pop()
    return np.array(out)

def zarc(x):
    return PZ - math.sqrt(RA ** 2 - (x - PX) ** 2)

def poly_thumb():                    # thumb + shoe + pad, outer outline
    return clean([(XFJ, HZ0), (XFJ, ZPT), (XM, ZPT), (XM, -TIB + RSI)] + arcpts(XM + RSI, -TIB + RSI, RSI, 180, 270, 6) + arcpts(XSH - RS, -TIB + RS, RS, 270, 360)
                 + [(XSH, ZSH), (XT1, ZSH), (XT1, HZ0)])

def poly_core():                     # the printed thumb inside the shoe
    return clean([(XFJ, HZ0), (XFJ, -TIB + 6.0)] + arcpts(XFJ + 4, -TIB + 6.0, 4.0, 180, 270) + arcpts(XT1 - 4, -TIB + 6.0, 4.0, 270, 360) + [(XT1, HZ0)])

def poly_finger():                   # closed
    a0 = math.degrees(math.atan2(zarc(XB) - PZ, XB - PX))
    a1 = math.degrees(math.atan2(zarc(XM) - PZ, XM - PX))
    return clean([(XM, zarc(XM)), (XM, ZTD + 1.0), (XM - RP, ZTD), (-8.5, ZTD + 1.0), (XB, ZTD + 4.0)] + arcpts(PX, PZ, RA, a0, a1, 8))

def poly_root():                     # the finger's arm from the hub down to the blade; kept left of x = -4 so that it passes the thumb
    return clean(arcpts(PX, PZ, HUB_R, 0, 180, 19) + [(XB, PZ), (XB, ZPF - 4.0), (-4.0, ZPF - 4.0), (-4.0, PZ - HUB_R + 1.0)] + arcpts(PX, PZ, HUB_R, 285, 360, 9)[1:])

def poly_cheek():
    return hull2(circ(0, 0, RING), circ(PX, PZ, HUB_R), rect(2.0, XT1, PZ - 3.0, -BAR0))

def poly_housing():
    return clean(arcpts(HX0 + 4, HZ0 + 4, 4, 180, 270, 5) + arcpts(HX1 - 4, HZ0 + 4, 4, 270, 360, 5) + arcpts(HX1 - 4, HZ1 - 4, 4, 0, 90, 5) + arcpts(HX0 + 4, HZ1 - 4, 4, 90, 180, 5))

def cshin():                         # claw shin (front legs); shin frame. Hand L as drawn
    s = _fork(ext(poly_housing(), HY0, HY1), HY1)                                    # servo housing under the fork; the bar stops at HY1 (the finger's hub turns beyond)
    s = s.union(ext(poly_core(), -JW, JW))                                           # thumb
    if HY0 < -JW:
        s = s.union(box(XFJ, XT1, HY0, -JW + 0.1, HZ0 - 8.0, HZ0 + 0.1))                 # shoulder under the housing, beside the thumb: carries the cap screw and its nut
    s = s.union(ext(poly_cheek(), PY0, PY1))                                         # cheek with the finger's journal
    s = s.union(box(2.0, XT1, HY1 - 1.0, PY0 + 0.5, PZ - 3.0, -BAR0))                # standoff: housing to cheek, outside the finger's sweep (the hub reaches x = PX + HUB_R)
    s = s.union(dovetail_x(XT1, 0, CRZ0, CRZ1))                                      # tool rail
    s = _fork_holes(s)
    s = s.cut(box(XS0 - 0.3, XS1 + 0.3, HY0 - 1, YT + 0.3, PZ - mW / 2 - 0.3, PZ + mW / 2 + 0.3))                              # servo pocket, open on -y
    s = s.cut(box(XS0 - mEO - 0.3, XS1 + mEO + 0.3, HY0 - 1, YT - mED + 0.3, PZ - mW / 2 - 0.3, PZ + mW / 2 + 0.3))            # ear slots
    s = s.cut(yc(PX, PZ, 6.2, HY0 - 1, HY1 + 1)).cut(yc(PX, PZ, BOSS_R + 0.3, PY0 - 1, PY1 + 1))                               # tower channel (the tower passes along it going in), journal bore
    xh = (XS0 + XS1) / 2
    for x in (xh - mHOLE / 2, xh + mHOLE / 2):                                       # ear screws: M2x10 from +y, nut under the ear (reached through the open pocket)
        s = s.cut(yc(x, PZ, M2, YT - mED - mET - 1, HY1 + 1))
    s = s.cut(box(XS1 - 0.1, HX1 + 1, HY0 - 1, HY0 + 5.0, PZ - 2.5, PZ + 2.5))       # LEAD: the micro servo's lead leaves the outer end of the pocket
    s = s.cut(box(1.2, 5.3, -JW - 1, JW + 1, -TIB + 7.0, -TIB + 24.0))               # window through the thumb
    zl = (CRZ0 + CRZ1) / 2                                                           # rail lock: M3 through the rail, nut slot open to the shaft side
    s = s.cut(xc(0, zl, M3, 1.0, XT1 + RAIL_D + 1)).cut(box(2.2, 4.9, -2.9, JW + 1, zl - 2.9, zl + 2.9))
    s = s.cut(yc(CAPS_AT[0], CAPS_AT[1], M2, HY0 - 1, HY0 + 8.0))                    # cap screw: M2x8 into a nut ...
    return s.cut(box(CAPS_AT[0] - 2.1, CAPS_AT[0] + 2.1, HY0 + 3.0, HY0 + 4.8, HZ0 - 8.1, CAPS_AT[1] + 2.3))                  # ... in a slot open downwards, beside the thumb

def cap():                           # closes the servo pocket, with a tab down over the thumb's root
    p = ext(poly_housing(), HY0 - CAPT, HY0).union(box(XFJ, XT1, HY0 - CAPT, HY0, HZ0 - 8.0, HZ0 + 1.0))
    p = p.cut(box(XS1 + 1.0, HX1 + 1, HY0 - CAPT - 1, HY0 + 1, PZ - 2.5, PZ + 2.5))  # LEAD: matching notch
    return p.cut(yc(CAPS_AT[0], CAPS_AT[1], M2, HY0 - CAPT - 1, HY0 + 1))

def shoe():                          # TPU: sole and thumb pad
    return ext(poly_thumb(), -JW, JW).cut(ext(poly_core(), -JW - 1, JW + 1))

def finger():                        # closed. ASSUMED horn fit: single-arm horn in a 1.8 mm recess on the servo side, centre screw through the journal
    f = ext(poly_finger(), -JW, JW).cut(box(XM - RP, XM + 1, -JW - 1, JW + 1, ZTD + 1.0, ZPF + 0.01))
    f = f.union(ext(poly_root(), YR0, YR1))                                          # the root lies inside the jaw's width here (YR0 < JW)
    if YR0 + 0.5 > JW - 0.5:
        f = f.union(box(XB, -4.0, JW - 0.5, YR0 + 0.5, ZPF - 4.0, ZPF))
    f = f.union(yc(PX, PZ, BOSS_R, YR1 - 0.5, YR1 + JOUR))                           # journal in the cheek
    f = f.cut(yc(PX, PZ, 2.1, YR0 - 1, YR1 + JOUR + 1))                              # horn screw and driver, from the cheek side
    return f.cut(yc(PX, PZ, 3.7, YR0 - 0.1, YR0 + 1.8)).cut(box(PX - 2.6, PX + 2.6, YR0 - 0.1, YR0 + 1.8, PZ - 14.0, PZ))

def fpad():
    return box(XM - RP, XM, -JW + 0.5, JW - 0.5, ZTD + 1.0, ZPF)

# ---------------------------------------------------------------- chassis
def tub():
    t = rbox(-XO, XO, -YW, YW, ZF0, HC, 5.0).cut(box(-XI, XI, -YB, YB, ZF0 + FLR, HC + 1))    # board bay
    for sx in (1.0, -1.0):
        x0, x1 = sorted((sx * (XO - 1.0), sx * XE))
        t = t.union(rbox(x0, x1, -YG, YG, -3.0, 0.0, 4.0))                                    # pocket floor (between the idler and the case underside level)
        x0, x1 = sorted((sx * (XE - 3.0), sx * XE))
        t = t.union(box(x0, x1, -YG, YG, 0, HC))                                              # outer pocket wall
        x0, x1 = sorted((sx * XO, sx * (XE - 3.0)))
        for sy in (1.0, -1.0):                                                                # end stops for the two servos
            y0, y1 = sorted((sy * (YIN - c - 3.0), sy * (YIN - c)))
            t = t.union(box(x0, x1, y0, y1, 0, HC))
        x0, x1 = sorted((sx * (XE - 10.0), sx * (XE - 3.0)))
        t = t.union(box(x0, x1, -4.5, 4.5, 0, HC))                                            # column for a deck screw
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * (YW - 0.5), sy * (YW + 7.0)))
        t = t.union(box(-4.5, 4.5, y0, y1, 6.0, HC))                                          # boss for a deck screw
    t = t.union(rbox(XE - 1, NX, -15, 15, -3.0, DZ1, 2.0))                                    # nose
    t = t.union(box(NX, NX + RAIL_D, -RAIL_F / 2, RAIL_F / 2, -3.0, 0.5))                     # stop under the nose rail
    t = t.union(dovetail_x(NX, 0, 0.5, DZ1))                                                  # nose rail
    for x, y in POSTS:
        t = t.union(zc(x, y, 3.5, ZF0 + FLR - 0.1, BZ))                                       # board posts
    for x, y in POSTS:                                                                        # M3 x 8 from below into the 22 mm standoff; head sunk in the belly
        t = t.cut(zc(x, y, M3, ZF0 - 1, BZ + 1)).cut(zc(x, y, 3.1, ZF0 - 1, ZF0 + 2.2))
    for sx in (1.0, -1.0):
        for sy in (1.0, -1.0):
            x0, x1 = sorted((sx * (XI - 1), sx * (XO + 1)))                                   # LEAD: hip lead into the bay, between the boards
            y0, y1 = sorted((sy * (YH + CON_Y0 - 1.0), sy * (YW + 1)))
            t = t.cut(box(x0, x1, y0, y1, -0.2, 8.0))
            y0, y1 = sorted((sy * (YH + CON_Y0 - 1.0), sy * (YG + 0.1)))
            xa, xb = sorted((sx * (XH - CON_X0 + 0.5), sx * (XH - W / 2 - 0.4)))              # the plug goes in from below: floor notched under the bay-side header
            t = t.cut(box(xa, xb, y0, y1, -3.1, 0.1))
            for sc in (1.0, -1.0):
                x, y = sx * XH + sc * CASE_HX, sy * (YH + CASE_H1)                            # hip case screws: 2 x M2x10 tapping from below, head sunk 1.2
                t = t.cut(zc(x, y, M2, -4, 1)).cut(zc(x, y, M2H, -4, -1.8))
        x = sx * (XE - 6.5)                                                                   # deck screw: clearance hole + nut slot open to the space between the hips
        x0, x1 = sorted((x + sx * 2.9, x - sx * 5.0))
        t = t.cut(zc(x, 0, M3, NUTZ - 3.0, HC + 1)).cut(box(x0, x1, -2.9, 2.9, NUTZ, NUTZ + 2.7))
        x0, x1 = sorted((sx * (XI - 1), sx * (XO + 1)))
        t = t.cut(box(x0, x1, -(YIN - c - 3.0), YIN - c - 3.0, 4.0, HC - 5.0))                # LEAD: the two knee leads leave the bay here, then go up through the deck's hole
    for sy in (1.0, -1.0):
        y = sy * (YW + 3.5)
        y0, y1 = sorted((y - sy * 2.9, y + sy * 5.0))
        t = t.cut(zc(0, y, M3, NUTZ - 3.0, HC + 1)).cut(box(-2.9, 2.9, y0, y1, NUTZ, NUTZ + 2.7))   # nut slot open to the outside
        for x in (-26.0, 26.0):                                                               # PLACEHOLDER: connector windows between the boards (also lighter)
            y0, y1 = sorted((sy * (YB - 1), sy * (YW + 1)))
            t = t.cut(rbox(x - 16.0, x + 16.0, y0, y1, -4.0, 14.0, 3.0, "|Y"))
    zl = HC / 2 + 1                                                                           # nose rail lock: M3 from the front, nut slot from above
    return t.cut(xc(0, zl, M3, XE + 1, NX + RAIL_D + 1)).cut(box(NX - 4.7, NX - 2.0, -2.9, 2.9, zl - 2.9, DZ1 + 1))

def rail_nose():                     # kept as a name: the nose rail is part of the tub here (empty marker solid for pictures)
    return dovetail_x(NX, 0, 0.5, DZ1).cut(xc(0, HC / 2 + 1, M3, NX - 1, NX + RAIL_D + 1))

def deck():
    d = rbox(-XO, XO, -YW, YW, DZ0, DZ1, 5.0).union(rbox(-XE, XE - 1.3, -YG, YG, DZ0, DZ1, 4.0))
    d = d.union(rbox(-4.5, 4.5, -YW - 7.0, YW + 7.0, DZ0, DZ1, 2.0))
    d = d.cut(rbox(-WINX, WINX, -WINY, WINY, DZ0 - 1, DZ1 + 1, 5.0))                          # window over the second board
    for sx in (1.0, -1.0):                                                                    # LEAD: hole for the two knee leads, between the hips (their loops swing above the deck)
        d = d.cut(rbox(sx * LEADX - 4.0, sx * LEADX + 4.0, -6.0, 6.0, DZ0 - 1, DZ1 + 1, 2.0))
    for x, y in TOPSCREWS:                                                                    # countersunk M3 x 10: nothing may stand above the deck
        d = d.cut(zc(x, y, M3, DZ0 - 1, DZ1 + 1)).cut(cq.Workplane("XY").circle(3.2).workplane(offset=-1.6).circle(M3).loft().translate((x, y, DZ1 + 0.01)))
    return d

def board(z):
    b = box(-50, 50, -30, 30, z, z + 1.6)
    for x, y in POSTS:
        b = b.cut(zc(x, y, 1.5, z - 1, z + 3))
    return b

def pillars():
    p = None
    for x, y in POSTS:
        k = cq.Workplane("XY").polygon(6, 6.0).extrude(PILLAR).translate((x, y, BZ + 1.6))
        p = k if p is None else p.union(k)
    return p

# ---------------------------------------------------------------- assembly
GROUPS_S = dict(fixed=("hip", "horn_hip", "plug_hip"), coxa=("coxa", "knee", "horn_knee", "plug_knee", "screws_coxa"),
                thigh=("link", "foot", "horn_foot", "plug_foot", "screws_link"), shin=("shin", "boot", "screws_shin"))
GROUPS_C = dict(GROUPS_S, shin=("cshin", "cap", "shoe", "micro", "finger", "fpad", "screws_shin"))       # claw closed
GROUPS = GROUPS_C                                                                   # the leg the helpers below work on; switch with use()
CLAW_FIXED = ("cshin", "cap", "shoe", "micro", "screws_shin")
CLAW_MOVING = ("finger", "fpad")
BODY = ("tub", "deck", "board", "board2", "pillars")
BOUGHT = ("hip", "horn_hip", "plug_hip", "knee", "horn_knee", "plug_knee", "foot", "horn_foot", "plug_foot", "micro", "board", "board2", "pillars",
          "screws_coxa", "screws_link", "screws_shin")
LEGS = (("front left", 1.0, 1.0), ("front right", 1.0, -1.0), ("rear left", -1.0, 1.0), ("rear right", -1.0, -1.0))
STEEL = "#8d9095"
COLOURS = dict(cc.COLOURS, board2="#3f7d58", pillars=STEEL, cshin=cc.COLOURS["shin"], cap="#a183dc", shoe="#141416", fpad="#141416", micro="#2f5fc0",
               finger="#e9e4d8", plug_hip="#c8372d", plug_knee="#c8372d", plug_foot="#c8372d", screws_coxa=STEEL, screws_link=STEEL, screws_shin=STEEL)
lc.ROUGH.update(pillars=0.15, board2=0.3, shoe=0.5, fpad=0.5, screws_coxa=0.15, screws_link=0.15, screws_shin=0.15)
# skip list for clash checks: bought things that touch or sit in each other by design
SKIP = tuple(frozenset(p) for p in (("hip", "plug_hip"), ("knee", "plug_knee"), ("foot", "plug_foot"), ("cshin", "shoe"), ("finger", "fpad"),
                                    ("shin", "boot"), ("board", "pillars"), ("board2", "pillars")))

def use(groups):
    global GROUPS
    GROUPS = groups

def leg_mats(theta, alpha, psi, phi=0.0):
    """Front left leg, group -> chassis-coordinate matrix."""
    H = Tr(XH, YH, 0)
    Mc = H @ Rz(theta)
    m = dict(fixed=H @ Rz(90.0), coxa=Mc, thigh=Mc @ M_thigh(alpha), shin=Mc @ M_shin(alpha, psi))
    m["finger"] = m["shin"] @ Rd(phi)
    return m

def leg_items(S, pose, groups):
    th, al, ps = pose[:3]
    m = leg_mats(th, al, ps, pose[3] if len(pose) > 3 else 0.0)
    it = []
    for g, names in groups.items():
        it += [(n, S @ (m["finger"] if n in CLAW_MOVING else m[g])) for n in names]
    return it

WALK = (SPLAY, A0, PSI0, 0.0)
def robot_items(fl=WALK, fr=WALK, rear=(SPLAY, A0, PSI0), dx=0.0, dz=None, body=BODY):
    """The base robot: claw legs in front, stock shins behind."""
    P = Tr(dx, 0, -FLOOR if dz is None else dz)
    items = [(n, P) for n in body]
    items += leg_items(P, fl, GROUPS_C) + leg_items(P @ np.diag([1.0, -1.0, 1.0, 1.0]), fr, GROUPS_C)
    items += leg_items(P @ np.diag([-1.0, 1.0, 1.0, 1.0]), rear, GROUPS_S) + leg_items(P @ np.diag([-1.0, -1.0, 1.0, 1.0]), rear, GROUPS_S)
    return items

def solids():
    return dict(hip=servo_hip(), horn_hip=horn_hip(), plug_hip=plug_hip(), coxa=coxa(), knee=servo_knee(), horn_knee=discs_y(XK, KZ), plug_knee=plug_knee(),
                screws_coxa=screws_coxa(), link=link(), foot=servo_foot(), horn_foot=discs_y(FEM, 0), plug_foot=plug_foot(), screws_link=screws_link(),
                shin=shin(), boot=boot(), screws_shin=screws_shin(), cshin=cshin(), cap=cap(), shoe=shoe(), micro=micro(), finger=finger(), fpad=fpad(),
                tub=tub(), deck=deck(), board=board(BZ), board2=board(B2Z), pillars=pillars())

def meshes(s, pre=PRE):
    """Solids -> (ply files, info, hull points) for pictures and sizes. A design script calls this with its own prefix."""
    files, info, pts = {}, {}, {}
    for name, sol in s.items():
        vs, ts = sol.val().tessellate(0.03, 0.15)
        V, F = np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts)
        files[name] = os.path.join(TMP, f"{pre}_{name}.ply")
        lc.write_flat(files[name], V, F)
        cen = sol.val().Center()
        info[name] = (sol.val().Volume(), V.min(0), V.max(0), np.array([cen.x, cen.y, cen.z]))
        pts[name] = V[ConvexHull(V).vertices]
    return files, info, pts

def build():
    s = solids()
    return (s,) + meshes(s)

def extent(pts, items):
    P = np.vstack([mv(M, pts[n]) for n, M in items])
    return P.min(0), P.max(0)

# printed parts of the base robot: file name -> (solid name, hand, quantity, material). Hand "R" is the mirror image.
PRINTED = (("tub", "tub", None, 1, "nylon"), ("deck", "deck", None, 1, "nylon"),
           ("coxa_L", "coxa", "L", 2, "nylon"), ("coxa_R", "coxa", "R", 2, "nylon"), ("link_L", "link", "L", 2, "nylon"), ("link_R", "link", "R", 2, "nylon"),
           ("shin_L", "shin", "L", 1, "nylon"), ("shin_R", "shin", "R", 1, "nylon"), ("cshin_L", "cshin", "L", 1, "nylon"), ("cshin_R", "cshin", "R", 1, "nylon"),
           ("cap_L", "cap", "L", 1, "nylon"), ("cap_R", "cap", "R", 1, "nylon"), ("finger_L", "finger", "L", 1, "nylon"), ("finger_R", "finger", "R", 1, "nylon"),
           ("tpu_shoe_L", "shoe", "L", 1, "TPU"), ("tpu_shoe_R", "shoe", "R", 1, "TPU"), ("tpu_fpad", "fpad", None, 2, "TPU"), ("tpu_boot", "boot", None, 2, "TPU"))

def export_step(sol, path):
    """Write one STEP, read it back, check it. -> (ok, solids, volume mm3)"""
    cq.exporters.export(sol, path)
    r = cq.importers.importStep(path)
    n = len(r.solids().vals())
    v = sum(x.Volume() for x in r.solids().vals())
    return (n == 1 and v > 0 and all(x.isValid() for x in r.solids().vals())), n, v

# ---------------------------------------------------------------- clash and range helpers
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
            if a == b or {a, b} in skip or frozenset((a, b)) in SKIP or not (np.all(alo < bhi) and np.all(blo < ahi)):
                continue
            if vol(sa, sb) > 0.5:
                out.append(f"{a}/{b}")
    return out

def leg_placed(s, theta, alpha, psi, phi=0.0, groups=("fixed", "coxa", "thigh", "shin")):
    m = leg_mats(theta, alpha, psi, phi)
    return {g: boxed({n: tf(s[n], m["finger"] if n in CLAW_MOVING else m[g]) for n in GROUPS[g]}) for g in groups}

PAIRS = (("fixed", "coxa"), ("fixed", "thigh"), ("fixed", "shin"), ("coxa", "thigh"), ("coxa", "shin"), ("thigh", "shin"))
def pose_hits(s, body, theta, alpha, psi, others=None, only=None, phi=0.0):
    """What the front left leg (the GROUPS chosen with use()) touches at this pose: its own other groups, the chassis, `others`."""
    g = leg_placed(s, theta, alpha, psi, phi)
    out = []
    for a, b in only or PAIRS:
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

def foot_xz(alpha, psi, x=0.0):      # floor contact point in the leg frame (x: its offset in the shin frame; SOLE_X for the claw)
    p = M_shin(alpha, psi) @ np.array([x, 0, -TIB, 1.0])
    return p[0], p[2]

def torque(alpha, psi, kg=ROBOT_KG, x=0.0):
    """Static, trot (two feet share the robot). -> (knee, ankle) in kg.cm"""
    fx = foot_xz(alpha, psi, x)[0]
    ax = (M_thigh(alpha) @ np.array([FEM, 0, 0, 1.0]))[0]
    return kg / 2 * abs(fx - XK) / 10.0, kg / 2 * abs(fx - ax) / 10.0

def finger_hits(s, phi):
    """Finger and pad against the fixed parts of its own claw, shin frame."""
    return hits(boxed({n: tf(s[n], Rd(phi)) for n in CLAW_MOVING}), boxed({n: s[n] for n in CLAW_FIXED}))

def slide_check(s, moving, M0, direction, fixed, steps=(2, 5, 9, 14, 20, 27, 35)):
    """ASSEMBLY proof: the named solids (placed by M0) are pulled back along `direction` and must touch none of `fixed`
    (name -> placed solid) at any step, nor when home. -> list of clashes"""
    F = boxed(fixed)
    d = np.asarray(direction, float)
    bad = []
    for k in (0,) + tuple(steps):
        A = boxed({n: tf(s[n], Tr(*(k * d)) @ M0) for n in moving})
        bad += [f"{h} at {k} mm" for h in hits(A, F)]
    return bad

def assembly_check(s):
    """Hip, knee and ankle of the front left leg, in the order of the README. Leg frame at theta = 90 is used for the hip
    (the bracket goes on from straight outside)."""
    I = np.eye(4)
    out = []
    Hm = Tr(XH, YH, 0) @ Rz(90.0)
    chassis = dict(tub=s["tub"])
    out.append(("1 hip servo (with idler, without horn screws) down into its tub pocket", slide_check(s, ("hip", "horn_hip"), Hm, (0, 0, 1), chassis)))
    Mc = Tr(XH, YH, 0) @ Rz(90.0)
    fixed = dict(chassis, hip=tf(s["hip"], Hm), horn_hip=tf(s["horn_hip"], Hm), plug_hip=tf(s["plug_hip"], Hm), deck=s["deck"])
    out.append(("2 hip bracket slid on from outside, over horn and idler (hip at 90 deg; deck may already be on)", slide_check(s, ("coxa",), Mc, (0, 1, 0), fixed)))
    out.append(("3 knee servo (horn and idler on) down into the cradle", slide_check(s, ("knee", "horn_knee"), I, (0, 0, 1), dict(coxa=s["coxa"]))))
    fixed = dict(coxa=s["coxa"], knee=s["knee"], horn_knee=s["horn_knee"], plug_knee=s["plug_knee"])
    out.append(("4 thigh slid on along its own line over the knee's horn and idler (thigh level)", slide_check(s, ("link",), M_thigh(0.0), (1, 0, 0), fixed)))
    out.append(("5 foot servo (horn and idler on) down between the thigh's pads", slide_check(s, ("foot", "horn_foot"), I, (0, 0, 1), dict(link=s["link"]))))
    fixed = dict(link=s["link"], foot=s["foot"], horn_foot=s["horn_foot"], plug_foot=s["plug_foot"])
    for n in ("shin", "cshin"):
        out.append((f"6 {n} pushed up over the ankle's horn and idler (shin square to the thigh)", slide_check(s, (n,), Tr(FEM, 0, 0), (0, 0, -1), fixed)))
    fixed = dict(cshin=s["cshin"])
    out.append(("7 finger moved sideways into the cheek (journal first), before the micro servo", slide_check(s, ("finger",), I, (0, -1, 0), fixed, steps=(0.5, 1.0, 1.5, 2.0, JOUR + 0.1))))
    fixed = dict(cshin=s["cshin"], finger=s["finger"])
    out.append(("8 micro servo into its pocket from the open side", slide_check(s, ("micro",), I, (0, -1, 0), fixed)))
    return out

def driver_check(s):
    """A 3.2 mm driver shaft 45 mm long standing on each screw head must touch nothing that is in place when the screw goes in."""
    def rod(p, d, M=np.eye(4)):
        d = np.asarray(d, float)
        w = cq.Workplane(cq.Plane(origin=tuple(p), normal=tuple(d))).circle(1.6).extrude(45.0)
        return tf(w, M)
    I = np.eye(4)
    Hm = Tr(XH, YH, 0) @ Rz(SPLAY)
    out = []
    def run(label, rods, fixed):
        bad = []
        F = boxed(fixed)
        for i, r in enumerate(rods):
            bad += [f"{h} (screw {i + 1})" for h in hits(boxed({"driver": r}), F)]
        out.append((label, bad))
    cox = dict(coxa=s["coxa"])
    run("hip horn screws, from above through the platform (before the knee servo)", [rod((PCD_R * math.cos(a), PCD_R * math.sin(a), ZT1 - M2HH), (0, 0, 1)) for a in np.radians([0, 90, 180, 270])], cox)
    run("hip idler screws, from below", [rod((PCD_R * math.cos(a), PCD_R * math.sin(a), ZB0), (0, 0, -1)) for a in np.radians([0, 90, 180, 270])],
        dict(coxa=s["coxa"], tub=tf(s["tub"], np.linalg.inv(Hm)), deck=tf(s["deck"], np.linalg.inv(Hm))))
    body = dict(coxa=s["coxa"], knee=s["knee"], tub=tf(s["tub"], np.linalg.inv(Hm)), deck=tf(s["deck"], np.linalg.inv(Hm)))
    run("knee case screws, from both sides of the cradle (hip at the drawn 45 deg)",
        [rod((XK + CASE_H1, sy * PW, KZ + sz * CASE_HX), (0, sy, 0)) for sy in (1, -1) for sz in (1, -1)], body)
    Mt = M_thigh(A0)
    leg = dict(coxa=s["coxa"], knee=s["knee"], link=tf(s["link"], Mt), foot=tf(s["foot"], Mt), tub=body["tub"], deck=body["deck"])
    run("knee horn and idler screws through the thigh's plates", [rod((x, PY1, z), (0, 1, 0), Mt) for x, z in pcd(0, 0)] + [rod((x, -PI1, z), (0, -1, 0), Mt) for x, z in pcd(0, 0)], leg)
    run("foot case screws through the thigh's plates and pads", [rod((FEM + CASE_H1, HY + c + 3.0, sv * CASE_HX), (0, 1, 0), Mt) for sv in (1, -1)]
        + [rod((FEM + CASE_H1, -HY - c - 3.0, sv * CASE_HX), (0, -1, 0), Mt) for sv in (1, -1)], dict(leg, link=tf(s["link"].cut(box(U0, FEM, -40, 40, -11, 11).cut(box(U0, FEM, -HY - c - 3.0, HY + c + 3.0, -11, 11))), Mt)))
    Ms = M_shin(A0, PSI0)
    for n in ("shin", "cshin"):
        run(f"ankle horn and idler screws through the {n}'s plates", [rod((x, PY1, z), (0, 1, 0), Ms) for x, z in pcd(0, 0)] + [rod((x, -PI1, z), (0, -1, 0), Ms) for x, z in pcd(0, 0)],
            dict(leg, **{n: tf(s[n], Ms)}))
    run("hip case screws, from below through the pocket floor", [rod((sx * XH + sc * CASE_HX, sy * (YH + CASE_H1), -1.8), (0, 0, -1)) for sx in (1, -1) for sy in (1, -1) for sc in (1, -1)], dict(tub=s["tub"]))
    run("deck screws, from above", [rod((x, y, DZ1), (0, 0, 1)) for x, y in TOPSCREWS], dict(tub=s["tub"], deck=s["deck"]))
    return out

def at(target, d, dist):
    d = np.asarray(d, float)
    return tuple(np.asarray(target, float) + dist * d / np.linalg.norm(d))

def grams(info):
    g, rows = 0.0, []
    for fname, n, hand, k, mat in PRINTED:
        v, lo, hi = info[n][:3]
        m = v / 1000 * (TPU if mat == "TPU" else NYLON)
        g += k * m
        rows.append((fname, k, mat, m, hi - lo))
    return g, rows

if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 24
    s, files, info, PTS = build()
    body = boxed({n: s[n] for n in BODY})
    lo, hi = extent(PTS, robot_items())
    blo, bhi = extent(PTS, [(n, Tr(0, 0, -FLOOR)) for n in BODY])
    a = math.radians(SPLAY)
    fx, fy = XH + XA0 * math.cos(a), YH + XA0 * math.sin(a)
    print(f"XL330 as drawn: case {W:.0f} x {L:.0f} x {HC:.0f}, shaft {OFF} from the end, horn and idler {2 * HR:.0f} mm discs {HT:.0f} proud, 4 x M2 tapping on a {2 * PCD_R:.0f} mm circle; "
          f"case holes {2 * CASE_HX:.0f} x {CASE_H0 - CASE_H1:.0f} on both faces")
    print(f"leg: knee axis {XK} mm outboard of the hip axis and {KZ:.1f} above the hip servo's underside; thigh {FEM:.0f}, ankle to floor {TIB:.0f}")
    print(f"hips at X +-{XH:.1f}, Y +-{YH:.1f}; chassis {bhi[0] - blo[0]:.0f} x {2 * (YH + OFF):.0f} x {DZ1 - ZF0:.1f} mm (length with nose rail; width over the hip servos; belly pan to deck)")
    print(f"overall standing: {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2]:.0f} mm; stance {2 * fx:.0f} x {2 * fy:.0f} mm; belly {ZF0 - FLOOR:.1f} mm; deck top {DZ1 - FLOOR:.1f}; knee servo top {KZ + W / 2 - FLOOR:.1f}")
    print(f"boards: main board underside {BZ - ZF0 - FLR:.1f} above the pan, second board {PILLAR:.0f} above it, {DZ0 - B2Z - 1.6:.1f} mm from its top to the lid")
    g, rows = grams(info)
    for fname, k, mat, m, d in rows:
        print(f"    {fname:11s} x{k} {mat:5s} {m:5.1f} g  {d[0]:.0f} x {d[1]:.0f} x {d[2]:.0f} mm")
    bought = 8 * SERVO_G + 4 * SERVO_G + 2 * MICRO_G
    print(f"printed: {g:.0f} g solid in {sum(r[1] for r in rows)} pieces ({len(rows)} files); 12 servos {12 * SERVO_G:.0f} g (XL330; {8 * SERVO_G + 4 * STRONG_G:.0f} with XC330 knees), 2 micro servos {2 * MICRO_G:.0f} g")
    tk, ta = torque(A0, PSI0)
    tkc, tac = torque(A0, PSI0, x=SOLE_X)
    reach = math.hypot(fx - XH, fy - YH)
    print(f"torque standing in a trot, {ROBOT_KG} kg, two feet down: knee {tk:.2f} kg.cm = {100 * tk / RATED_KNEE:.0f} % of {RATED_KNEE} (XL330-M288 stall, 5 V); "
          f"ankle {ta:.2f} (stock shin, plumb), {tac:.2f} kg.cm = {100 * tac / RATED_M077:.0f} % of {RATED_M077} on the claw's sole ({SOLE_X:.1f} mm off the shin line)")
    print(f"    hip (M077): a foot {reach:.0f} mm from the hip axis pushing sideways with 0.3 of its load needs {ROBOT_KG / 2 * 0.3 * reach / 10:.2f} kg.cm = {100 * ROBOT_KG / 2 * 0.3 * reach / 10 / RATED_M077:.0f} % of stall")
    print(f"    the knee stays under half of stall while the foot is within {RATED_KNEE / 2 / (ROBOT_KG / 2) * 10:.0f} mm of the knee axis (seen from above); the ankle while the sole is within {RATED_M077 / 2 / (ROBOT_KG / 2) * 10:.0f} mm of the ankle axis")
    # --- clashes in the drawn pose
    bad = []
    for name, groups in (("claw", GROUPS_C), ("stock", GROUPS_S)):
        use(groups)
        g0 = leg_placed(s, SPLAY, A0, PSI0)
        flat = {n: v for gg in g0.values() for n, v in gg.items()}
        b = sorted(set("/".join(sorted(h.split("/"))) for h in hits(flat, flat)))
        bad += [f"{name}: {h}" for h in b + hits(flat, body)]
    bad += sorted(set("/".join(sorted(h.split("/"))) for h in hits(body, body)))
    print("clashes in the drawn pose (each leg pair by pair incl. servos, plugs and screw heads; leg against chassis and boards; chassis parts):", bad if bad else "none")
    # --- ranges
    for name, groups in (("claw leg", GROUPS_C), ("stock leg", GROUPS_S)):
        use(groups)
        h = sweep(lambda t: pose_hits(s, body, t, A0, PSI0), SPLAY)
        k = sweep(lambda x: pose_hits(s, body, SPLAY, x, 90.0), A0)
        j = sweep(lambda x: pose_hits(s, body, SPLAY, 20.0, x, only=(("thigh", "shin"),)), PSI0, span=235)
        d = sweep(lambda x: pose_hits(s, body, SPLAY, A0, x), PSI0, span=235)
        print(f"{name}: hip theta {h[0]:+.0f} to {h[1]:+.0f} (stops: {', '.join(h[2]) or 'none'} | {', '.join(h[3]) or 'none'})")
        print(f"    knee alpha {k[0]:+.0f} to {k[1]:+.0f} with the shin square (stops: {', '.join(k[2]) or 'none'} | {', '.join(k[3]) or 'none'})")
        print(f"    ankle psi {j[0]:+.0f} to {j[1]:+.0f} against its own thigh (stops: {', '.join(j[2]) or 'none'} | {', '.join(j[3]) or 'none'}); with the thigh as drawn {d[0]:+.0f} to {d[1]:+.0f} "
              f"(stops: {', '.join(d[2]) or 'none'} | {', '.join(d[3]) or 'none'})")
    use(GROUPS_C)
    own = finger_hits(s, 0.0)
    fo = 0.0
    while fo < 150.0 and not finger_hits(s, fo + 5.0):
        fo += 5.0
    print(f"finger: shut on the thumb {'clear' if not own else own}; opens {fo:.0f} deg against its own claw (5 deg steps, 150 = not stopped)")
    for al, ps, what in ((A0, PSI0, "drawn stance"), (30.0, 90.0, "thigh 30 up, shin square")):
        f = 0.0
        stop = []
        while f < fo:
            stop = pose_hits(s, body, SPLAY, al, ps, phi=f + 5.0)
            if stop:
                break
            f += 5.0
        print(f"    opens {f:.0f} deg in the {what} (stops: {', '.join(stop) or 'its own claw'})")
    # --- assembly and driver paths
    for label, b in assembly_check(s):
        print(f"assembly {label}: {'clear' if not b else b}")
    for label, b in driver_check(s):
        print(f"driver {label}: {'clear' if not b else b}")
    # --- one solid each
    for fname, n, hand, k, mat in PRINTED:
        ns = len(s[n].solids().vals())
        if ns != 1 or not s[n].val().isValid():
            print(f"NOT ONE VALID SOLID: {fname} ({ns} solids)")
    if "check" in sys.argv:
        raise SystemExit
    os.makedirs(os.path.join(HERE, "step"), exist_ok=True)
    okall = True
    for fname, n, hand, k, mat in PRINTED:
        sol = mirror_y(s[n]) if hand == "R" else s[n]
        ok, ns, v = export_step(sol, os.path.join(HERE, "step", f"{SLUG}_{fname}.step"))
        okall &= ok
        if not ok:
            print(f"STEP FAILED: {fname}: {ns} solids, {v:.0f} mm3")
    print(f"STEP: {len(PRINTED)} files written and read back, {'all one valid solid' if okall else 'SOME FAILED'}")
    t = (0, 0, 40)
    r1 = lc.shot(f"{PRE}_r1.png", files, robot_items(fl=(SPLAY, A0, PSI0, 60.0)), cam=at(t, (0.74, 0.50, 0.46), 900), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    use(GROUPS_C)
    Md = dict(coxa=np.eye(4), thigh=M_thigh(A0), shin=M_shin(A0, PSI0))
    out = lambda g, dx, dz: Tr(dx, 0, dz) @ Md[g]
    P = Tr(0, 0, -FLOOR)
    apart = [("hip", P), ("horn_hip", P), ("plug_hip", P), ("coxa", P @ Tr(34, 0, 0)), ("screws_coxa", P @ Tr(34, 0, 0)), ("knee", P @ Tr(34, 0, 34)), ("horn_knee", P @ Tr(34, 0, 34)), ("plug_knee", P @ Tr(34, 0, 34)),
             ("link", P @ out("thigh", 74, 34)), ("screws_link", P @ out("thigh", 74, 34)), ("foot", P @ out("thigh", 74, 66)), ("horn_foot", P @ out("thigh", 74, 66)), ("plug_foot", P @ out("thigh", 74, 66)),
             ("cshin", P @ out("shin", 110, 20)), ("screws_shin", P @ out("shin", 110, 20)), ("shoe", P @ out("shin", 110, 2)), ("micro", P @ out("shin", 110, 20) @ Tr(0, -34, 0)), ("cap", P @ out("shin", 110, 20) @ Tr(0, -60, 0)),
             ("finger", P @ out("shin", 110, 20) @ Tr(-30, -10, 0)), ("fpad", P @ out("shin", 110, 20) @ Tr(-38, -10, 0)), ("shin", P @ out("shin", 160, 20)), ("boot", P @ out("shin", 160, 4))]
    t = (95, 0, 62)
    r2 = lc.shot(f"{PRE}_r2.png", files, apart, cam=at(t, (0.20, -0.86, 0.40), 760), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    lc.sheet(os.path.join(HERE, f"{SLUG}.png"), "Shared base, XL330: stacked-knee chassis and claw leg, printable",
             [f"Standing {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2]:.0f} mm, belly {ZF0 - FLOOR:.0f}. Thigh {FEM:.0f}, ankle to floor {TIB:.0f}. Printed {g:.0f} g. Knee {tk:.2f} kg.cm in a trot at {ROBOT_KG} kg ({100 * tk / RATED_KNEE:.0f} % of stall).",
              "Every joint on horn + ROBOTIS idler (assumed fitted). Red blocks: keep-out for the plugged leads. Claw legs in front, stock shins behind."],
             [(r1, "Whole base robot\nHips turned out 45 deg, left claw open 60 deg."),
              (r2, "One leg pulled apart (front view)\nHip servo, bracket, knee servo, thigh, foot servo, finger, claw shin, micro servo, cap; stock shin.")],
             [("tub", COLOURS["tub"]), ("deck", COLOURS["deck"]), ("hip bracket", COLOURS["coxa"]), ("thigh", COLOURS["link"]), ("shin / claw shin", COLOURS["shin"]),
              ("finger", COLOURS["finger"]), ("cap", COLOURS["cap"]), ("servos", COLOURS["hip"]), ("micro servo", COLOURS["micro"]), ("lead keep-out", COLOURS["plug_hip"]), ("TPU", COLOURS["shoe"])], cols=2)
    print("sheet written")
