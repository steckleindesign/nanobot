"""Print set "mini_xl330" (2026-12-23): the r4_mini concept redrawn round the Dynamixel XL330 case, as a COMPLETE set of printable parts.

Idea kept from r4_mini: the smallest robot the two 100 x 60 boards allow; hip servo flat with the knee servo stacked on top of it;
both front shins are claws with the thumb inboard (the robot walks on it) and the finger OUTBOARD, so a brick falls free when the leg
is swung over the basket; tool holsters whose slot is an arc round the hip axis, so one hip servo docks a tool; a lift-off basket.

SERVO GEOMETRY. Read from the ROBOTIS solid models "Robotis_DYNAMIXEL_XL330_M288_T.STEP" / "..._M077_T.STEP" and the idler horn model
"Robotis_FPX330_H101.STEP", as redistributed in https://github.com/jess-moss/koch-v1-1 (hardware/follower/STEP, hardware/leader/STEP);
the two servo models are the same shape. Measured from those models with cadquery (cylinder axes and plane positions):
  case 34.0 x 20.0 x 23.0 mm; the catalogue's 26.0 is the case plus the 3 mm output horn
  shaft centred in the 20 mm width, 9.5 mm from the nearer end (24.5 from the far end)
  output horn 16 mm dia, 2.9 thick, four 1.6 mm holes on a 12 mm circle (on the axes at zero), centre screw sunk
  idler horn (rear, same axis) 16 mm dia, 2.9 thick, the same four 1.6 holes on a 12 mm circle, cap and screw sunk
  frame holes: four per face on a 30 x 16 mm rectangle (2 mm in from each case edge), on the horn face AND the rear face;
    2.0 dia for 3.5 mm (front) / 4.5 mm (rear), then 1.6 dia right through the case
  two 3-pin connectors in notches at the two long sides of the REAR half: 3.8 to 14.3 mm from the shaft towards the far end,
    4 mm in from each side, 9.3 mm deep from the rear face; the plug goes in from the rear, parallel to the shaft
Read from the ROBOTIS e-manual https://emanual.robotis.com/docs/en/dxl/x/xl330-m077/ (text and its two assembly pictures):
  20 x 34 x 26 mm, 18 g; M077 stall 0.215 N.m at 5.0 V (0.228 at 6 V); connectors JST B3B-EH-A, plug EHR-03
  frame and horn screws are M2 TAPPING screws into the servo's own plastic; "PHS M2x6 TAP" through a 3 mm frame into the horn
  (M2x8 there hits the case); idler horn + idler cap + M2.6x6 tapping screw
  The drawing files linked there (XL330.pdf / .stp, robotis.com/service/download.php?no=1986 / 1987) refused an automatic download.
ASSUMED: the strong servo is an XL330-M288 (0.52 N.m = 5.3 kg.cm stall at 5 V, same case, 18 g; from memory of the e-manual, NOT
re-read today); the plug's top is about level with the rear face and its lead can bend within 2.8 mm of that face; the horn stands
0.1 mm off the case; the idler horn sets are bought (not known to be in the servo's box); horn zero puts the holes on the axes.
Finger servo: MG92B as measured by the owner (22.5 x 12 x 25, ears 31 x 2, 2.5 below the case top, holes 28 apart, shaft 5 from the
end) with the measured single-arm horn (hub 7 dia x 5, arm 2 thick, 6 -> 3.5 wide, 16.5 long). ASSUMED: the horn arm's underside
sits 7 mm above the case top. An XL330 is not better there: it is 20 mm wide against 12 and would widen the claw.

Frames as r4_mini: leg x outward, z up, hip axis = z, z = 0 underside (rear face) of the hip servo; chassis X forward, Y left;
theta hip (0 ahead, 45 drawn), alpha thigh above level, psi shin from the thigh's line (psi = 90 + alpha is plumb); phi finger opening.
The claw is drawn for the FRONT LEFT leg; right-hand parts are mirror images (the XL330 is symmetric across its width and takes a
frame on either face, and the MG92B is symmetric across its width, so a mirrored bracket fits a real servo turned over).
Run: SHELL_TMP=<dir> uv run -q --with cadquery --with mitsuba --with numpy --with scipy --with pillow python mini_xl330.py [check | spp]"""
import sys, os, math, json
import numpy as np
import cadquery as cq
from scipy.spatial import ConvexHull
from OCP.gp import gp_Trsf
HERE = os.path.dirname(os.path.abspath(__file__))
MECH = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
OUT = os.path.join(MECH, "print_sets", "mini_xl330")
sys.path.insert(0, os.path.join(MECH, "variants_2026-12-22"))
sys.path.insert(0, os.path.join(MECH, "chassis_concept"))
import r4_common as r4
sys.path.insert(0, HERE)
import nose_tools as nt             # the three nose-rail tools, shared by the three mini sets
import chassis_concept as cc           # only for the picture helpers (cc.lc.shot, write_flat) and the standard tool rail
lc = cc.lc
TMP = lc.TMP

# ---- XL330 (from the ROBOTIS model, see above) ----
SL, SW, SD, OFF = 34.0, 20.0, 23.0, 9.5           # case length, width, depth along the shaft; shaft from the nearer end
HR, HT, HGAP, PCD = 8.0, 2.9, 0.1, 6.0            # horn radius, thickness, gap to the case, screw circle radius
FXN, FXF, FY = OFF - 2.0, OFF - 32.0, 8.0         # frame holes: x near the shaft, x at the far end, +-y
CX0, CX1, CY0, CZ1 = -14.3, -3.8, 6.0, 9.3        # connector notch: x range, inner y, depth from the rear face
STUB = 2.8                                        # ASSUMED room the plug and the bent lead need behind the rear face
SERVO_G, IDLER_G = 18.0, 1.0
STALL_KNEE, STALL_M077 = 5.3, 2.19                # kg.cm at 5.0 V: M288 ASSUMED, M077 0.215 N.m published
# ---- MG92B (measured) and its horn (measured) ----
mL, mW, mH, mEO, mET, mED, mOFF, mHOLE = 22.5, 12.0, 25.0, 4.25, 2.0, 2.5, 5.0, 28.0
MICRO_G, MTQ = 13.4, 2.0
HUB_R, HUB_T, ARM_T, ARM_L, ARM_W0, ARM_W1, ARM_UP = 3.5, 5.0, 2.0, 16.5, 6.0, 3.5, 7.0   # ARM_UP: arm underside above the case top, ASSUMED
# ---- fits ----
T, c = 3.0, 0.3                                   # plate on a horn (M2x6 tapping, as ROBOTIS shows); clearance to a servo case
R2, R25, R3 = 1.2, 1.45, 1.7                      # clearance hole radii M2 / M2.5 / M3
HY = SD / 2
PY0, PY1 = HY + HT + HGAP + 0.1, HY + HT + HGAP + 0.1 + T      # side plates on the knee and ankle horns: 14.6 to 17.6
RR = 9.0                                          # ring round a horn: 1.8 mm outside the horn screws' holes (wall rule 1.6)
# ---- leg ----
XK, FEM, TIB = 12.0, 43.0, 68.0
ZT0 = SD + HT + HGAP + 0.1
ZT1, ZB1 = ZT0 + T, -(HT + HGAP + 0.1)
ZB0 = ZB1 - T
RAIL = 1.8                                        # the knee servo sits on two rails so the hip horn's screw heads fit under it
KZ = ZT1 + RAIL + 0.1 + SW / 2
XW0, XW1, WEB = 14.4, 17.4, 6.0                   # web of the hip bracket; the hip case's corner sweeps 13.8
CH0, CH1 = HY + 0.2, HY + 2.8                     # cheeks that take the knee servo's frame screws
XT, RSW, ZC1 = XK - (SL - OFF) - 2.5, 19.0, KZ + SW / 2 + 0.9   # cradle tail; everything on the bracket stays inside RSW of the hip axis
BK0, BK1, PD1 = 14.4, FEM - (SL - OFF) - 0.3, FEM - (SL - OFF) + 6.1    # thigh: bulkhead from / to, pads to
PDY0, PDY1 = HY + 0.2, HY + 2.9                   # pads on the ankle servo's tail (inboard of the shin's plates)
BAR0, BAR1, BARX = 14.4, 17.4, 4.0                # shin cross bar (the ankle case's corner sweeps 13.8) and its half width: narrow, so the shin can fold 30 deg under the thigh
A0, SPLAY = -5.0, 45.0
PSI0 = 90.0 + A0
ZA0 = KZ + FEM * math.sin(math.radians(A0))
FLOOR = ZA0 - TIB
# ---- claw, shin frame, FRONT LEFT: thumb inboard (x < 0), finger outboard (x > 0); MG92B on end, shaft along -y, shaft end down ----
YT = -8.0                                         # the servo's case top (shaft side) is at this y; its body runs to YT + mH
MZ1 = -BAR1 - 6.0                                 # upper end of the servo body
MZ0 = MZ1 - mL
PZ = MZ0 + mOFF                                   # finger pivot (0, PZ)
HX, HZ0 = mW / 2 + c + 1.8, MZ0 - 6.6             # head half width, underside
HYF, HYB = YT + mED + mET, YT + mH + c + 1.6      # head: face the ears sit on, back
EZ = ((MZ0 + MZ1) / 2 - mHOLE / 2, (MZ0 + MZ1) / 2 + mHOLE / 2)
JW, TIPZ, TOE = 8.0, -65.3, 32.0
SX = -4.2                                         # middle of the sole
AY0, AY1 = YT - ARM_UP - ARM_T - 1.75, YT - ARM_UP + 0.15      # finger's arm plate (the horn lies in a pocket in it)
AEND = (7.4, -55.4)                               # the horn arm points from the pivot to here
PHI_REST = 3.0
# ---- tools ----
PHI_T = 14.0
HT0, HT1 = -65.0, -57.8
AD, THD = 22.0, 150.0                             # docking pose: thigh angle, hip angle (shin plumb)
TON0, TON1, TONT = 8.3, 19.0, 3.0
FIT, LEAD, MOUTH = 0.5, 2.5, 3.5
TX = 3.4
RA_D = XK + FEM * math.cos(math.radians(AD))
RT = RA_D + TX
# ---- chassis ----
XI, YB, XO, YW = 50.5, 30.5, 52.5, 32.5
XH, YH = XO + c + SW / 2, 37.0
XE = XH + SW / 2 + c + 2.5
SPY = YH - (SL - OFF) - c                         # spine between the two hip servos' tails
SEAT1 = YH - 17.8                                 # seat blocks under the tails end here (the bracket's lower arm sweeps 17.4)
BZ, PILLAR = -3.0, 22.0
B2Z = BZ + 1.6 + PILLAR
ZF0, FLR = -8.2, 2.0
DZ0, DZ1 = SD, SD + 3.0
RDK = RSW + 0.8                                   # the lid is cut back to this radius round each hip axis
POSTS = [(sx * 46.0, sy * 26.0) for sx in (1, -1) for sy in (1, -1)]
TOPS = [(XH, 0.0), (-XH, 0.0), (-30.0, YW + 3.5), (-30.0, -YW - 3.5)]
BL, BWI, BD, BT, BR = 78.0, 62.0, 30.0, 1.6, 17.0
WIN = (31.0, 21.0)
NYLON, TPU = 1.01, 1.21
FAST_G, WIRE_G = 30.0, 25.0                       # ASSUMED: screws, nuts, pillars; leads
CLOTH_G, PADL_G, PADC_G = 1.5, 1.5, 4.0           # ASSUMED: duster strip, leg mop pad, chassis mop pad (bought soft parts)

# ---------------------------------------------------------------- helpers
def box(x0, x1, y0, y1, z0, z1):
    x0, x1 = sorted((x0, x1)); y0, y1 = sorted((y0, y1)); z0, z1 = sorted((z0, z1))
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))

def rbox(x0, x1, y0, y1, z0, z1, r, axis="|Z"):
    return box(x0, x1, y0, y1, z0, z1).edges(axis).fillet(r)

def zc(x, y, r, z0, z1):
    return cq.Workplane("XY").circle(r).extrude(z1 - z0).translate((x, y, z0))

def yc(x, z, r, y0, y1):
    return cq.Workplane("XZ").circle(r).extrude(-(y1 - y0)).translate((x, y0, z))

def xc(y, z, r, x0, x1):
    return cq.Workplane("YZ").circle(r).extrude(x1 - x0).translate((x0, y, z))

def ext(poly, y0, y1):               # polygon in x-z, from y0 to y1
    return cq.Workplane("XZ").polyline([tuple(map(float, p)) for p in poly]).close().extrude(-(y1 - y0)).translate((0, y0, 0))

def extz(poly, z0, z1):
    return cq.Workplane("XY").polyline([tuple(map(float, p)) for p in poly]).close().extrude(z1 - z0).translate((0, 0, z0))

def circ(x, z, r, n=40):
    return [(x + r * math.cos(t), z + r * math.sin(t)) for t in np.linspace(0, 2 * math.pi, n, endpoint=False)]

def hull(*P):
    P = np.vstack([np.array(p, float) for p in P])
    return P[ConvexHull(P).vertices]

def hexz(x, y, z0, z1, af):
    return cq.Workplane("XY").polygon(6, af / math.cos(math.pi / 6)).extrude(z1 - z0).translate((x, y, z0))

def hexy(x, z, y0, y1, af):          # flats top and bottom
    return cq.Workplane("XZ").polygon(6, af / math.cos(math.pi / 6)).extrude(-(y1 - y0)).rotate((0, 0, 0), (0, 1, 0), 30).translate((x, y0, z))

def Rz(deg):
    a = math.radians(deg)
    return np.array([[math.cos(a), -math.sin(a), 0, 0], [math.sin(a), math.cos(a), 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.0]])

def Ry_up(deg):                      # turn about y so that +x rises towards +z
    a = math.radians(deg)
    return np.array([[math.cos(a), 0, -math.sin(a), 0], [0, 1, 0, 0], [math.sin(a), 0, math.cos(a), 0], [0, 0, 0, 1.0]])

def Rx(deg):
    a = math.radians(deg)
    return np.array([[1, 0, 0, 0], [0, math.cos(a), -math.sin(a), 0], [0, math.sin(a), math.cos(a), 0], [0, 0, 0, 1.0]])

def Tr(x, y, z):
    M = np.eye(4)
    M[:3, 3] = (x, y, z)
    return M

MIR = np.diag([1.0, -1.0, 1.0, 1.0])

def mv(M, P):
    return np.asarray(P, float) @ M[:3, :3].T + M[:3, 3]

def tf(sol, M):                      # rigid move; a mirrored placement mirrors the solid first
    M = np.asarray(M, float)
    if np.linalg.det(M[:3, :3]) < 0:
        sol, M = sol.mirror("XZ"), M @ MIR
    t = gp_Trsf()
    t.SetValues(*[float(v) for v in M[:3].ravel()])
    return cq.Workplane(obj=sol.val().moved(cq.Location(t)))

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

LIMIT = 0.2                          # mm3 of overlap that counts as a clash
def hits(A, B, skip=()):
    out = []
    for a, (sa, alo, ahi) in A.items():
        for b, (sb, blo, bhi) in B.items():
            if a == b or (a, b) in skip or (b, a) in skip or not (np.all(alo < bhi) and np.all(blo < ahi)):
                continue
            if vol(sa, sb) > LIMIT:
                out.append(f"{a}/{b}")
    return out

def short(hs):
    cl = lambda q: q.split("#")[0].split(":")[-1]
    return sorted(set("/".join(sorted(cl(q) for q in h.split("/"))) for h in hs))

def sweep(test, start, span=175, big=5):
    """Clear range of one angle about `start`: 5 degree steps, refined to 1 degree. -> [low, high, stop low, stop high]"""
    assert not test(start), test(start)
    ends = []
    for step in (-1, 1):
        x, stop = start, []
        while abs(x - start) < span:
            stop = test(x + big * step)
            if stop:
                break
            x += big * step
        if stop:
            for _ in range(big - 1):
                h = test(x + step)
                if h:
                    stop = h
                    break
                x += step
        ends.append((x, short(stop)))
    return [float(ends[0][0]), float(ends[1][0]), ends[0][1], ends[1][1]]

# ---------------------------------------------------------------- bought parts (for the checks and the picture)
def xl330():                         # shaft along z at the origin, rear face z = 0, horn face z = SD, body towards -x
    s = rbox(-(SL - OFF), OFF, -SW / 2, SW / 2, 0, SD, 1.0)
    for sy in (1, -1):
        s = s.cut(box(CX0, CX1, sy * CY0, sy * (SW / 2 + 1), -1, CZ1))
        for x in (FXN, FXF):
            s = s.cut(zc(x, sy * FY, 0.8, -1, SD + 1))
    return s

def horns():
    return zc(0, 0, HR, SD + HGAP, SD + HGAP + HT).union(zc(0, 0, HR, -HGAP - HT, -HGAP))

WX0, WX1, WY0, WY1 = -12.4, -5.6, 6.6, 9.5        # where the three wires leave a plug (pins 2.5 apart, centred in the header)
def plugs():                         # both connectors with a plug in each, and the room the leads need behind the rear face
    p = None
    for sy in (1, -1):
        k = box(CX0 + 0.2, CX1 - 0.2, sy * (CY0 + 0.1), sy * (SW / 2 - 0.1), 0.0, CZ1 - 0.2).union(box(WX0, WX1, sy * WY0, sy * WY1, -STUB, 0.1))
        p = k if p is None else p.union(k)
    return p

def on_side(sol, x, z):              # shaft along y, body towards -x, horn at +y, rear face (connectors) at -y
    return sol.translate((0, 0, -HY)).rotate((0, 0, 0), (1, 0, 0), -90).translate((x, 0, z))

def mg92b():                         # shin frame
    s = box(-mW / 2, mW / 2, YT, YT + mH, MZ0, MZ1)
    e = box(-mW / 2, mW / 2, YT + mED, YT + mED + mET, MZ0 - mEO, MZ1 + mEO)
    for z in EZ:
        e = e.cut(yc(0, z, 1.0, YT, YT + mH))
    return s.union(e).union(yc(0, PZ, 5.9, YT - 4.0, YT)).union(yc(0, PZ, 2.4, YT - 4.3, YT - 4.0))

AANG = math.atan2(AEND[1] - PZ, AEND[0])
def arm_poly(g=0.0, extra=0.0):      # outline of the horn arm, pivot to tip, grown by g
    u, n = np.array([math.cos(AANG), math.sin(AANG)]), np.array([-math.sin(AANG), math.cos(AANG)])
    o, tip = np.array([0.0, PZ]), np.array([0.0, PZ]) + (ARM_L - ARM_W1 / 2 + extra) * np.array([math.cos(AANG), math.sin(AANG)])
    return hull(circ(0, PZ, HUB_R + g), [o + n * (ARM_W0 / 2 + g), o - n * (ARM_W0 / 2 + g)], circ(tip[0], tip[1], ARM_W1 / 2 + g))

def chorn():                         # the MG92B's own single-arm horn
    return yc(0, PZ, HUB_R, YT - ARM_UP - ARM_T - 0.5, YT - ARM_UP - ARM_T - 0.5 + HUB_T).union(ext(arm_poly(), YT - ARM_UP - ARM_T, YT - ARM_UP))

def screw_solid(p, d, grip, head=(1.9, 1.5), r=1.0):
    """Pan head screw: p = point under the head, d = unit vector from the head into the hole, grip = shank length drawn."""
    d = np.array(d, float)
    k = cq.Workplane("XY").circle(head[0]).extrude(head[1]).translate((0, 0, -head[1])).union(cq.Workplane("XY").circle(r).extrude(grip))
    z = np.array([0, 0, 1.0])
    ax = np.cross(z, d)
    if np.linalg.norm(ax) > 1e-9:
        k = k.rotate((0, 0, 0), tuple(ax), math.degrees(math.acos(float(np.clip(z @ d, -1, 1)))))
    elif d[2] < 0:
        k = k.rotate((0, 0, 0), (1, 0, 0), 180)
    return k.translate(tuple(p))

def screws(lst):
    s = None
    for p, d, g in lst:
        k = screw_solid(p, d, g)
        s = k if s is None else s.union(k)
    return s

AXES4 = [(PCD, 0.0), (-PCD, 0.0), (0.0, PCD), (0.0, -PCD)]
# screw lists, each (point under the head, direction into the hole, shank drawn); frames as the part they sit on
S_FIX = [((FXF, sy * FY, -T), (0, 0, 1), T) for sy in (1, -1)] + [((FXF, sy * FY, DZ1), (0, 0, -1), T) for sy in (1, -1)]      # hip servo frame: seat (from below), lid (from above)
S_COXA = [((x, y, ZT1), (0, 0, -1), T) for x, y in AXES4] + [((x, y, ZB0), (0, 0, 1), T) for x, y in AXES4] \
    + [((XK + FXF, sy * CH1, KZ + sz * FY), (0, -sy, 0), CH1 - CH0) for sy in (1, -1) for sz in (1, -1)]
S_THIGH = [((u, sy * PY1, v), (0, -sy, 0), T) for u, v in AXES4 for sy in (1, -1)] + [((FEM + FXF, sy * PDY1, sv * FY), (0, -sy, 0), PDY1 - PDY0) for sy in (1, -1) for sv in (1, -1)]
S_SHIN = [((x, sy * PY1, z), (0, -sy, 0), T) for x, z in AXES4 for sy in (1, -1)]
S_CSHIN = S_SHIN + [((0.0, YT + mED, z), (0, 1, 0), mET + 3.5) for z in EZ]
S_FINGER = [((0.0, YT - ARM_UP - ARM_T - 0.5, PZ), (0, 1, 0), 3.0)]

# ---------------------------------------------------------------- leg parts
def coxa():                          # leg frame. One piece: C over the hip servo's horn and idler, cradle for the knee servo on top
    lim = zc(0, 0, RSW, ZB0 - 1, ZC1 + 1)
    top = box(XT, 4.0, -CH1, CH1, ZT0, ZT1).union(extz([(4.0, -CH1), (XW1, -WEB), (XW1, WEB), (4.0, CH1)], ZT0, ZT1))
    crad = box(XT, XK - 16.0, -CH1, CH1, ZT1, ZC1).cut(box(XT + 2.2, XK, -CH0, CH0, ZT1, ZC1 + 1))
    p = top.union(crad)
    for sy in (1, -1):
        p = p.union(box(XT + 2.0, 8.0, sy * 8.2, sy * CH0, ZT1, ZT1 + RAIL))                  # rails under the knee servo's long edges
    p = p.intersect(lim)
    p = p.union(zc(0, 0, RR, ZB0, ZB1)).union(box(0, XW1, -WEB, WEB, ZB0, ZB1)).union(box(XW0, XW1, -WEB, WEB, ZB0, ZT0 + 0.5))
    for z0, z1 in ((ZT0 - 1, ZT1 + 1), (ZB0 - 1, ZB1 + 1)):
        p = p.cut(zc(0, 0, 1.6, z0, z1))
        for x, y in AXES4:
            p = p.cut(zc(x, y, R2, z0, z1))
    for sz in (1, -1):                                                                      # knee servo frame screws, through both cheeks
        p = p.cut(yc(XK + FXF, KZ + sz * FY, R2, -CH1 - 1, CH1 + 1))
    p = p.cut(box(XT - 1, XT + 3.2, -3.0, 3.0, ZC1 - 5.0, ZC1 + 1))                           # lead notch in the tail wall
    return p.cut(box(XW0 - 1, XW1 + 1, -2.0, 2.0, 6.0, 17.0))                                # tie slot in the web for the hip-to-knee lead

def plate_holes(p):                  # along y at the origin of the part: centre and four horn screws
    p = p.cut(yc(0, 0, 1.6, -PY1 - 1, PY1 + 1))
    for x, z in AXES4:
        p = p.cut(yc(x, z, R2, -PY1 - 1, PY1 + 1))
    return p

def side_plate(corners, y0, y1):
    P = hull(circ(0, 0, RR, 48), corners)
    return ext(P, y0, y1)

TH2 = 10.9                                        # thigh half height: 1.7 mm outside the ankle servo's frame screws
def thigh():                         # thigh frame (u along the thigh from the knee axis, v up): fork on the knee horns, pads on the ankle servo's tail
    k = box(BK0, BK1, -PY1, PY1, -TH2, TH2).cut(box(BK0 - 1, BK1 + 1, -9.0, 9.0, -6.5, 6.5))     # bulkhead with a window (the leads go through it)
    for sy in (1.0, -1.0):
        k = k.union(side_plate([(BK1, -TH2), (BK1, TH2)], *sorted((sy * PY0, sy * PY1))))
        k = k.union(box(BK1 - 0.1, PD1, sy * PDY0, sy * PDY1, -TH2, TH2))
    k = plate_holes(k)
    for sv in (1, -1):
        k = k.cut(yc(FEM + FXF, sv * FY, R2, -PDY1 - 1, PDY1 + 1))
    return k

def fork():                          # shin frame: rings on the ankle servo's horns and the cross bar under them
    s = box(-BARX, BARX, -PY1, PY1, -BAR1, -BAR0)
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * PY0, sy * PY1))
        s = s.union(yc(0, 0, RR, y0, y1)).union(box(-5.5, 5.5, y0, y1, -BAR1, 0))
    return s

def shin():                          # rear legs
    s = fork().union(cq.Workplane("XY").workplane(offset=-34.0).rect(9, 9).workplane(offset=34.0 - BAR1 + 0.2).rect(2 * BARX, 2 * PY1).loft())
    s = s.union(box(-4.5, 4.5, -4.5, 4.5, -TIB + 14, -33.5)).union(zc(0, 0, 4.0, -TIB + 5, -TIB + 14.5)).union(zc(0, 0, 4.35, -TIB + 6.8, -TIB + 8.8))
    s = s.union(cc.dovetail_x(4.5, 0, -TIB + 15, -TIB + 34))
    z = -TIB + 24.5
    s = s.cut(xc(0, z, R3, -2.5, 10)).cut(box(-0.5, 2.2, -2.9, 6, z - 2.9, z + 2.9))          # rail lock: M3, nut slot open to the side
    return plate_holes(s)

def boot():                          # TPU, snaps over the collar on the shin's pin
    b = zc(0, 0, 6.5, -TIB + 6.5, -TIB + 14.0).union(cq.Workplane("XY").sphere(6.5).translate((0, 0, -TIB + 6.5)))
    return b.cut(zc(0, 0, 4.1, -TIB + 4.8, -TIB + 15)).cut(zc(0, 0, 4.45, -TIB + 6.6, -TIB + 9.0))      # 2.05 mm of TPU outside the collar's groove

TW = 2.05                                         # TPU wall of the shoe and the finger pad (rule 2.0)
CORE = [(-8.3 + TW, HZ0 + 0.5), (-TW, HZ0 + 0.5), (-TW, -65.5), (-5.55, -65.5), (-8.3 + TW, -64.8)]
GRZ = (HT0 + HT1) / 2                             # the tools' rib and the shoe's groove for it
BEAD = (GRZ - 2.5, GRZ + 2.6)                     # band where the core steps back: the shoe is thicker behind its groove and snaps in here
CW = JW - TW                                     # half width of the thumb's core
def cshin():                         # front left: fork, head round the finger servo, thumb core
    s = fork().union(ext(hull(circ(-HX + 2, -BAR1 - 2, 2), circ(HX - 2, -BAR1 - 2, 2), [(-BARX, -BAR0 - 1), (BARX, -BAR0 - 1)], circ(HX - 5.8, HZ0 + 5.8, 5.8), circ(-HX + 2.0, HZ0 + 2.0, 2.0)), HYF, HYB))
    s = s.union(ext(CORE, -CW, CW).cut(box(-3.3, 1.0, -CW - 1, CW + 1, *BEAD)))
    s = s.cut(box(-mW / 2 - c, mW / 2 + c, HYF - 1, YT + mH + c, MZ0 - c, MZ1 + c))                                  # servo pocket, open on the shaft side
    for z, z0, z1 in ((EZ[0], EZ[0] - 2.15, MZ0 - c + 0.01), (EZ[1], MZ1 + c - 0.01, EZ[1] + 2.15)):
        s = s.cut(yc(0, z, R2, HYF - 1, HYF + 7.0))                                                                 # ear screws M2x8
        s = s.cut(box(-R2, R2, HYF - 1, HYF + 7.0, *sorted((z, z1 if z < (MZ0 + MZ1) / 2 else z0))))    # ... in a U slot open to the pocket (the hole is 2.75 from the case end: no wall to keep)
        s = s.cut(box(-HX - 1, 2.4, HYF + 3.5, HYF + 5.4, z0, z1))                                                  # nut slots from the inboard side, open to the pocket: the servo's end holds the nut in
    s = s.union(box(-5.7, 5.7, PY0, PY1, -BAR1, -13.0))
    s = s.cut(box(-4.1, 4.1, YT + mH - 5.0, YT + mH + c, MZ1, -BAR1)).cut(box(-4.1, 4.1, YT + mH - 5.0, HYB + 1, -BAR1 - 0.01, -BAR0 + 1))   # lead: up through the head's top, then a notch open at the back through bar and plate
    return plate_holes(s)

def shoe():                          # TPU: sole and grip face, a sleeve over the thumb's core; its inner bead snaps into the core's band (no pin)
    p = [(0, HZ0 - 0.4), (0, -TIB + 1.5), (-1.5, -TIB), (-6.0, -TIB), (-8.3, -TIB + 2.3), (-8.3, HZ0 - 0.4)]
    s = ext(p, -JW, JW).cut(ext([(CORE[0][0], HZ0 + 1)] + [(CORE[1][0], HZ0 + 1)] + CORE[2:], -CW, CW).cut(box(-3.3, 1.0, -CW - 1, CW + 1, *BEAD)))
    return s.cut(yc(0.4, GRZ, 1.5, -JW - 1, JW + 1))                                                                # groove for the tools' rib

def face(s, off=0.0):                # a point on the shut finger's grip face, s mm up from the tip, off mm behind it
    a = math.radians(TOE)
    return (s * math.sin(a) + off * math.cos(a), TIPZ + s * math.cos(a) - off * math.sin(a))

ROOT = [(4.5, HZ0 - 0.6), (11.0, HZ0 - 0.6), (11.3, HZ0 - 5.6), (5.2, HZ0 - 5.6)]
JCW = JW - 1.2                                    # half width of the finger's jaw core
JN = JW - TW                                      # half width of the blade inside the pad
def jaw_core(g=0.0):                 # thick root, thin blade inside the pad (1.7 mm, so the pad's walls are 2.05), a notch in each edge for the pad's beads
    k = ext([face(8.3, 1.2), face(13.2, 1.2), face(13.2, 4.6), face(8.3, 4.6)], -JCW, JCW).union(ext([face(-0.8 + TW, TW), face(8.6, TW), face(8.6, 5.8 - TW), face(-0.8 + TW, 5.8 - TW)], -JN, JN))
    for sy in (1.0, -1.0):
        k = k.cut(ext([face(4.0, 1.0), face(6.0, 1.0), face(6.0, 5.0), face(4.0, 5.0)], *sorted((sy * (JN - 0.7), sy * (JN + 1)))))
    return k

def finger():                        # front left, shut. On the MG92B's horn only (no far-side pivot): the horn lies in a pocket in the arm plate
    f = jaw_core().union(ext(ROOT, AY0, JCW))
    f = f.union(ext(hull(circ(0, PZ, 6.0), circ(AEND[0], AEND[1], 3.8), ROOT), AY0, AY1))
    f = f.cut(ext(arm_poly(0.3, 0.3), YT - ARM_UP - ARM_T - 0.15, AY1 + 1))                                         # horn pocket, open towards the servo
    return f.cut(yc(0, PZ, HUB_R + 0.3, AY0 - 1, AY1 + 1))                                                          # hub and horn screw

def fpad():                          # TPU sleeve over the jaw
    s = ext([face(-0.8, 0.0), face(8.0, 0.0), face(8.0, 5.8), face(-0.8, 5.8)], -JW, JW)
    return s.cut(jaw_core())

# ---------------------------------------------------------------- tools (shin frame, as held by the front left claw)
def Rd(phi):                         # finger opens outboard and up
    return Tr(0, 0, PZ) @ Ry_up(phi) @ Tr(0, 0, -PZ)

def arc_band(half, y0, y1, z0, z1):  # curved bar round the hip axis (which stands at x = -RA_D in this frame at the dock)
    return zc(-RA_D, 0, RT + half, z0, z1).cut(zc(-RA_D, 0, RT - half, z0 - 1, z1 + 1)).intersect(box(-30, 30, y0, y1, z0, z1))

def handle():
    P = np.array([(*face(s), 0.0) for s in (0.0, 12.5)])
    a, b = [(Rd(PHI_T) @ np.array([p[0], 0, p[1], 1.0]))[[0, 2]] for p in P]
    xf = lambda z: a[0] + (z - a[1]) * (b[0] - a[0]) / (b[1] - a[1]) - 0.05
    h = ext([(0.05, HT0), (xf(HT0), HT0), (xf(HT1), HT1), (0.05, HT1)], -JW - 0.2, JW + 0.2)
    h = h.union(yc(0.3, (HT0 + HT1) / 2, 1.2, -JW - 0.2, JW + 0.2))                 # rib: sits in the thumb's groove, sets height and tilt
    for y0, y1 in ((JW + 0.3, JW + 2.3), (-JW - 2.3, -JW - 0.3)):                   # cheeks either side of the jaws
        h = h.union(box(-1.5, xf(HT1) + 0.5, y0, y1, HT0, HT1))
    h = h.union(box(0.05, xf(HT0), JW, JW + 0.5, HT0, HT1)).union(box(0.05, xf(HT0), -JW - 0.5, -JW, HT0, HT1))
    return h.union(arc_band(TONT / 2, TON0, TON1, HT0 + 0.6, HT1 - 0.6))

# ---- tool set of 2026-12-24: duster (left claw / left holster) and leg mop (right claw / right holster), both on the wedge handle
NK = -JW - 16.0                                   # the low neck runs under the finger's arm plate to here
DU0, DU1 = -JW - 50.0, -JW - 12.5                 # duster paddle, beyond the arm plate; flat and low, so the open claw swings away over it
def neck():
    return box(-1.5, 8.0, NK, -JW - 2.2, HT0, -60.6)

def duster():                        # flat paddle with three slots: a microfibre strip is woven through them (or a chenille sleeve pulled over it)
    bl = rbox(-1.5, 14.0, DU0, DU1, -63.5, -60.7, 3.0)
    for y in (DU0 + 7.0, (DU0 + DU1) / 2, DU1 - 7.0):
        bl = bl.cut(box(1.0, 11.5, y - 1.3, y + 1.3, -70, -50))
    return handle().union(neck()).union(bl)

def cloth():                         # bought soft part, picture only: the strip on the paddle, its tail beyond the tip
    return box(1.5, 11.0, DU0 - 24.0, DU1 - 4.0, -64.4, -59.8).cut(box(-2, 15, DU0 - 0.2, DU1, -63.6, -60.6))

MPY0, MPY1 = -JW - 44.0, -JW - 14.0               # leg mop plate
PAD_T = 3.0                                       # ASSUMED: hook tape plus microfibre pad, pressed
def mop_leg():                       # drawn as a LEFT tool (exported mirrored): pad plate beside the sole, its pad on the floor with the foot
    return handle().union(neck()).union(rbox(-8.0, 14.0, MPY0, MPY1, HT0, HT0 + 2.4, 3.0))

def mlpad():                         # bought, picture and floor check only
    return box(-8.0, 14.0, MPY0, MPY1, HT0 - PAD_T, HT0)

def dock_local():                    # holster block and its slot, shin frame at the docking pose
    y0, y1 = JW + 3.0, 44.0
    blk = rbox(-14.0, TX + 5.0, y0, y1, HT0 - 1.6, HT1 + 1.5, 2.0, "|Y")
    slot = arc_band(TONT / 2 + FIT, y0 - 1, TON1 + 1.0, HT0 + 0.6 - FIT, HT1 - 0.6 + FIT)
    xm = lambda y: -RA_D + math.sqrt(RT ** 2 - y ** 2)
    zm, hz, hx = (HT0 + HT1) / 2, (HT1 - HT0) / 2 - 0.6 + FIT, TONT / 2 + FIT
    lead = (cq.Workplane("XZ").center(xm(y0), zm).rect(2 * (hx + LEAD), 2 * (hz + LEAD)).workplane(offset=-MOUTH).center(xm(y0 + MOUTH) - xm(y0), 0).rect(2 * hx, 2 * hz).loft().translate((0, y0 - 0.01, 0)))
    return blk, slot, lead

# ---------------------------------------------------------------- chassis
def M_thigh(alpha):
    return Tr(XK, 0, KZ) @ Ry_up(alpha)

def M_shin(alpha, psi):
    return M_thigh(alpha) @ Tr(FEM, 0, 0) @ Ry_up(90.0 - psi)

def M_dock():
    return Tr(XH, YH, 0) @ Rz(THD) @ M_shin(AD, 90.0 + AD)

NTP = nt.NT(RL=SD - 0.5, ZL=10.5, H=0.5 - FLOOR, SQ=10.0, NUTX=4.0)      # nose rail: z 0.5 .. SD, lock at z 11, nut 1.4 .. 4.0 behind the face
M_NOSE = Tr(XE, 0, 0.5)
def M_gf(ang):                       # the nose gripper's finger group at an opening angle
    return M_NOSE @ Tr(NTP.PX, nt.PY, 0) @ Rz(ang) @ Tr(-NTP.PX, -nt.PY, 0)

def holster_solids():
    blk, slot, lead = dock_local()
    k = tf(slot, M_dock()).union(tf(lead, M_dock()))
    return tf(blk, M_dock()).intersect(box(-60, 70, YW - 1.0, 110, -60, 40)), k

def tub():
    t = rbox(-XO, XO, -YW, YW, ZF0, SD, 5.0)
    b, k = holster_solids()
    t = t.union(b).union(b.mirror("XZ"))
    for sx in (1.0, -1.0):
        t = t.union(box(sx * (XO - 1), sx * XE, -SPY, SPY, ZF0, SD))                                              # spine between the two hip servos
        t = t.union(box(sx * (XE - 2.5), sx * XE, -(YH - 15.5), YH - 15.5, ZF0, SD))                              # nose wall
        for sy in (1.0, -1.0):
            t = t.union(box(sx * (XO - 1), sx * XE, sy * (SPY - 0.5), sy * SEAT1, ZF0, 0))                        # seat under the servo's tail
        t = t.cut(box(sx * (XO + 2.0), sx * (XE - 2.5), -SPY + 2.2, SPY - 2.2, ZF0 + FLR, SD + 1))                # the spine is a box, not a block
        t = t.union(box(sx * (XH - 4.5), sx * (XE - 1), -4.5, 4.5, ZF0 + 1, SD))                                  # pillar for the lid screw and the rail lock
    t = t.cut(box(-XI, XI, -YB, YB, ZF0 + FLR, SD + 1))
    t = t.cut(k).cut(k.mirror("XZ"))
    for sx in (1.0, -1.0):
        for sy in (1.0, -1.0):
            for dx in (FY, -FY):                                                                                   # seat screws M2 tapping, heads sunk from below
                x, y = sx * (XH + dx), sy * (YH + FXF)
                t = t.cut(zc(x, y, R2, -T - 1, 1)).cut(zc(x, y, 2.2, ZF0 - 1, -T))
            t = t.cut(box(sx * (XI - 1), sx * (XO + 1), sy * (YH - 15.0), sy * (YW + 1), -4.0, 10.5))              # lead window: hip connector into the board bay
        t = t.union(box(-34.5, -25.5, sx * (YW - 0.5), sx * (YW + 7.0), 10.0, SD))                                 # side lugs for the lid (sx used as side here)
    for x, y in POSTS:
        t = t.union(zc(x, y, 3.4, ZF0 + FLR - 0.1, BZ)).cut(zc(x, y, R25, ZF0 - 1, BZ + 1)).cut(zc(x, y, 2.6, ZF0 - 1, ZF0 + 1.5))
    for x, y in TOPS:
        t = t.cut(zc(x, y, R3, 10, SD + 1))
        if y == 0:
            t = t.cut(box(x - 2.9, x + 2.9, -2.9, 5.5, 16.5, 19.1))                                                # nut slot, open into the spine box
        else:
            t = t.cut(box(x - 2.9, x + 2.9, *sorted((y - math.copysign(2.9, y), y + math.copysign(8, y))), 16.5, 19.1))
    for sx in (1.0, -1.0):
        t = t.cut(rbox(sx * 25 - 16, sx * 25 + 16, -20, 20, ZF0 - 1, ZF0 + FLR + 1, 4.0))                          # belly openings: lighter, air
    t = t.union(cc.dovetail_x(XE, 0, 0.5, SD))                                                                    # nose tool rail, standard dovetail
    z = 11.0
    t = t.cut(xc(0, z, R3, XE - 5, XE + 6)).cut(box(XE - 4.0, XE - 1.4, -2.9, 2.9, z - 2.9, SD + 1))               # rail lock M3, nut dropped in from above
    return t.cut(box(XI - 1, XO + 3.0, 1.5, 9.5, 12.0, 19.5))                                                     # nose gripper's lead: window from the spine box into the board bay, under the upper board

def deck():
    d = rbox(-XO, XO, -YW, YW, DZ0, DZ1, 5.0).union(rbox(-XE, XE, -(YH - 19.0), YH - 19.0, DZ0, DZ1, 3.0)).union(rbox(TOPS[2][0] - 4, TOPS[2][0] + 4, -YW - 7, YW + 7, DZ0, DZ1, 2.0))
    d = d.cut(rbox(-WIN[0], WIN[0], -WIN[1], WIN[1], DZ0 - 1, DZ1 + 1, 5.0))
    for sx in (1.0, -1.0):
        for sy in (1.0, -1.0):
            d = d.cut(zc(sx * XH, sy * YH, RDK, DZ0 - 1, DZ1 + 1))
            for dx in (FY, -FY):
                d = d.cut(zc(sx * (XH + dx), sy * (YH + FXF), R2, DZ0 - 1, DZ1 + 1))
    d = d.cut(box(XE - 8.5, XE + 1, 5.0, 11.65, DZ0 - 1, DZ1 + 1))                                                 # nose gripper's lead: notch in the nose edge, down into the spine box
    for x, y in TOPS:
        d = d.cut(zc(x, y, R3, DZ0 - 1, DZ1 + 1)).cut(cq.Workplane("XY").circle(3.2).workplane(offset=-1.6).circle(1.7).loft().translate((x, y, DZ1 + 0.01)))
    return d

def basket():
    x, y = BL / 2 + BT, BWI / 2 + BT
    b = rbox(-x, x, -y, y, DZ1, DZ1 + BT + BD, BR + BT)
    b = b.cut(rbox(-BL / 2, BL / 2, -BWI / 2, BWI / 2, DZ1 + BT, DZ1 + BT + BD + 1, BR))
    for i in range(-2, 3):
        b = b.cut(box(i * 7.6 - 2.2, i * 7.6 + 2.2, -y - 1, y + 1, DZ1 + 5, DZ1 + BT + BD - 6))
    for i in range(-1, 2):
        b = b.cut(box(-x - 1, x + 1, i * 7.6 - 2.2, i * 7.6 + 2.2, DZ1 + 5, DZ1 + BT + BD - 6))
    rim = rbox(-x - 1.2, x + 1.2, -y - 1.2, y + 1.2, DZ1 + BT + BD - 3, DZ1 + BT + BD, BR + BT + 1.2).cut(rbox(-BL / 2, BL / 2, -BWI / 2, BWI / 2, DZ1, DZ1 + BT + BD + 1, BR))
    g = 0.4
    plug = rbox(-WIN[0] + g, WIN[0] - g, -WIN[1] + g, WIN[1] - g, DZ1 - 2.0, DZ1 + 0.1, 4.6).cut(rbox(-WIN[0] + g + 1.6, WIN[0] - g - 1.6, -WIN[1] + g + 1.6, WIN[1] - g - 1.6, DZ1 - 3, DZ1 + 0.1, 3.0))
    return b.union(rim).union(plug)

def board(z):
    b = box(-50, 50, -30, 30, z, z + 1.6)
    for x, y in POSTS:
        b = b.cut(zc(x, y, 1.5, z - 1, z + 3))
    return b

def pillars():
    p = None
    for x, y in POSTS:
        k = hexz(x, y, BZ + 1.6, BZ + 1.6 + PILLAR, 5.0)
        p = k if p is None else p.union(k)
    return p

# ---------------------------------------------------------------- groups, assembly
GR = dict(fixed=("hip", "d_hip", "p_hip", "s_fix"), coxa=("coxa", "knee", "d_knee", "p_knee", "s_coxa"), thigh=("thigh", "ank", "d_ank", "p_ank", "s_thigh"), shin=("shin", "boot", "s_shin"))
GF = dict(GR, shin=("cshin", "shoe", "cservo", "s_cshin"), fing=("finger", "fpad", "chorn", "s_finger"))
BODY = ("tub", "deck", "board", "board2", "pillars", "basket")
SIDES = dict(FL=(1.0, 1.0), FR=(1.0, -1.0), RL=(-1.0, 1.0), RR=(-1.0, -1.0))
NOSE_PRINTED = ("gripper_body", "gripper_finger", "gripper_cap", "scoop", "scoop_finger", "scoop_cap", "mop_chassis")
PRINTED = ("tub", "deck", "basket", "coxa", "thigh", "shin", "boot", "cshin", "shoe", "finger", "fpad", "duster", "mop_leg") + NOSE_PRINTED
DARK, DISC, STEEL = "#24272c", "#3a3d43", "#b9bcc0"
COL = dict(tub="#cfcbc2", deck="#b3aea3", board="#1d4a31", board2="#3f7d58", pillars="#8d9095", hip=DARK, knee=DARK, ank=DARK, cservo="#2f5fc0", chorn="#101012",
           d_hip=DISC, d_knee=DISC, d_ank=DISC, p_hip="#e9e6dc", p_knee="#e9e6dc", p_ank="#e9e6dc", coxa="#e8891f", thigh="#1f9488", shin="#8a63cf", cshin="#8a63cf",
           boot="#141416", shoe="#141416", fpad="#141416", finger="#e9e4d8", basket="#7fb2e5", duster="#d8407f", mop_leg="#d8407f", cloth="#f2d21a", mlpad="#38b6e8",
           gripper_body="#d8407f", gripper_finger="#f08ab0", gripper_cap="#a82c60", gservo="#2f5fc0", ghorn="#101012", gs_fix=STEEL, gs_mov=STEEL, lockscrew=STEEL, scoop="#d8407f", scoop_finger="#f08ab0", scoop_cap="#a82c60", sservo="#2f5fc0", shorn="#101012", ss_fix=STEEL, ss_mov=STEEL, mop_chassis="#d8407f", mop_pad="#38b6e8",
           brick_r="#cc1410", brick_y="#f2b80d", brick_b="#0f40bf", s_fix=STEEL, s_coxa=STEEL, s_thigh=STEEL, s_shin=STEEL, s_cshin=STEEL, s_finger=STEEL)
lc.ROUGH.update({k: 0.15 for k in ("pillars", "s_fix", "s_coxa", "s_thigh", "s_shin", "s_cshin", "s_finger")}, board2=0.3, shoe=0.5, fpad=0.5, cloth=0.8, mlpad=0.8, mop_pad=0.8, brick_r=0.2, brick_y=0.2, brick_b=0.2)

def leg_mats(theta, alpha, psi):
    C = Tr(XH, YH, 0) @ Rz(theta)
    return dict(fixed=Tr(XH, YH, 0) @ Rz(90.0), coxa=C, thigh=C @ M_thigh(alpha), shin=C @ M_shin(alpha, psi))

def leg_items(side, pose, S0=np.eye(4), phi=PHI_REST, held=()):
    sx, sy = SIDES[side]
    S = S0 @ np.diag([sx, sy, 1.0, 1.0])
    m = leg_mats(*pose)
    if side[0] == "R":
        return [(n, S @ m[g]) for g, ns in GR.items() for n in ns]
    it = [(n, S @ m[g]) for g in ("fixed", "coxa", "thigh", "shin") for n in GF[g]]
    return it + [(n, S @ m["shin"] @ Rd(phi)) for n in GF["fing"]] + [(n, S @ m["shin"] @ M) for n, M in held]

def ik(side, foot, sgn=1.0):         # foot (sole middle) in chassis coordinates -> joint angles
    sx, sy = SIDES[side]
    x, y = sx * foot[0] - XH, sy * foot[1] - YH
    s = SX if side[0] == "F" else 0.0
    r, z = math.hypot(x, y) - XK, foot[2] - KZ
    l2, d = math.hypot(s, TIB), math.hypot(r, z)
    a = math.atan2(z, r) + sgn * math.acos((FEM ** 2 + d ** 2 - l2 ** 2) / (2 * FEM * d))
    v = math.atan2(z - FEM * math.sin(a), r - FEM * math.cos(a))
    lean = math.degrees(v - math.atan2(-TIB, s))
    al = math.degrees(a)
    return math.degrees(math.atan2(y, x)), al, al + 90.0 - lean

def sole(side, pose):                # joint angles -> sole middle, chassis coordinates
    sx, sy = SIDES[side]
    p = leg_mats(*pose)["shin"] @ np.array([SX if side[0] == "F" else 0.0, 0, -TIB, 1.0])
    return np.array([sx * p[0], sy * p[1], p[2]])

DRAWN = (SPLAY, A0, PSI0)
def stand(shift=(0.0, 0.0)):
    return {k: ik(k, sole(k, DRAWN) - np.array([shift[0], shift[1], 0.0])) for k in SIDES}

MDK = lambda s: (np.eye(4) if s == "FL" else MIR) @ M_dock()
def tools_docked(skip=()):
    it = [("duster", MDK("FL"))] if "FL" not in skip else []
    return it + ([("mop_leg", MDK("FR"))] if "FR" not in skip else [])

NOSE = dict(gripper=("gripper_body", "gservo", "gs_fix", "lockscrew"), scoop=("scoop", "sservo", "ss_fix", "lockscrew"), mop=("mop_chassis", "lockscrew"))
GFING = ("gripper_finger", "gripper_cap", "ghorn", "gs_mov")
SFING = ("scoop_finger", "scoop_cap", "shorn", "ss_mov")
def M_sf(ang):                       # the scoop's raking finger: 0 = straight ahead (open), -90 = across the mouth (gate)
    px, py = NTP.rk_pivot()
    return M_NOSE @ Tr(px, py, 0) @ Rz(ang) @ Tr(-px, -py, 0)

def nose_items(tool, ang=None, S=np.eye(4)):       # default pose: nose gripper shut on a brick (0), scoop's finger across the mouth (-90)
    if not tool:
        return []
    it = [(n, S @ M_NOSE) for n in NOSE[tool]]
    if tool == "gripper":
        it += [(n, S @ M_gf(ang or 0.0)) for n in GFING]
    if tool == "scoop":
        it += [(n, S @ M_sf(-90.0 if ang is None else ang)) for n in SFING]
    return it

def squat_poses(dz, shift=(0.0, 0.0)):             # body lowered by dz, feet where they stand
    return {k: ik(k, sole(k, DRAWN) + np.array([-shift[0], -shift[1], dz])) for k in SIDES}

def load():                          # a few bricks lying in the basket (picture only)
    return [("brick_r", Tr(-18, 12, DZ1 + BT + 0.1) @ Rz(20)), ("brick_y", Tr(16, -10, DZ1 + BT + 0.1) @ Rz(-35)), ("brick_b", Tr(14, 16, DZ1 + BT + 0.1) @ Rz(80)), ("brick_y", Tr(-14, -14, DZ1 + BT + 0.1) @ Rz(100)),
            ("brick_b", Tr(-2, 0, DZ1 + BT + 11.7) @ Rz(60))]

def robot(shift=(0.0, 0.0), poses=None, phi=None, held=None, docked=True, bricks=False, skip=(), basket_on=True, nose=None, ang=None, squat=0.0):
    S = Tr(shift[0], shift[1], -FLOOR - squat)
    ps = dict(squat_poses(squat, shift) if squat else stand(shift), **(poses or {}))
    it = [(n, S) for n in BODY if basket_on or n != "basket"]
    for k in SIDES:
        it += leg_items(k, ps[k], S, (phi or {}).get(k, PHI_REST), (held or {}).get(k, ()))
    if docked:
        it += [(n, S @ M) for n, M in tools_docked(skip)]
    it += nose_items(nose, ang, S)
    return it + ([(n, S @ M) for n, M in load()] if bricks else [])

def solids():
    sv, dv, pv = xl330(), horns(), plugs()
    s = dict(hip=sv, d_hip=dv, p_hip=pv, s_fix=screws(S_FIX), coxa=coxa(), knee=on_side(sv, XK, KZ), d_knee=on_side(dv, XK, KZ), p_knee=on_side(pv, XK, KZ), s_coxa=screws(S_COXA),
             thigh=thigh(), ank=on_side(sv, FEM, 0), d_ank=on_side(dv, FEM, 0), p_ank=on_side(pv, FEM, 0), s_thigh=screws(S_THIGH), shin=shin(), boot=boot(), s_shin=screws(S_SHIN),
             cshin=cshin(), shoe=shoe(), cservo=mg92b(), s_cshin=screws(S_CSHIN), finger=finger(), fpad=fpad(), chorn=chorn(), s_finger=screws(S_FINGER),
             tub=tub(), deck=deck(), basket=basket(), pillars=pillars(), board=board(BZ), board2=board(B2Z), duster=duster(), mop_leg=mop_leg(), cloth=cloth(), mlpad=mlpad())
    gf, gm = NTP.gripper_screws()
    s.update(gripper_body=NTP.gripper_body(), gripper_finger=NTP.gripper_finger(), gripper_cap=NTP.gripper_cap(), gservo=NTP.servo(), ghorn=NTP.horn(), gs_fix=gf, gs_mov=gm,
             lockscrew=NTP.lock_screw(), scoop=NTP.rk_tray(), mop_chassis=NTP.mop(), mop_pad=NTP.mop_pad())
    sf_, sm_ = NTP.rk_screws()
    s.update(scoop_finger=NTP.rk_finger(), scoop_cap=NTP.rk_cap(), sservo=NTP.rk_servo(), shorn=NTP.rk_horn(), ss_fix=sf_, ss_mov=sm_)
    for n in ("brick_r", "brick_y", "brick_b"):
        s[n] = r4.brick()
    return s

LOOSE_OK = ("pillars", "d_hip", "d_knee", "d_ank", "p_hip", "p_knee", "p_ank", "s_fix", "s_coxa", "s_thigh", "s_shin", "s_cshin", "s_finger", "gs_fix", "gs_mov", "lockscrew", "ghorn", "ss_fix", "ss_mov", "shorn")
def mesh(s, pre="mx"):
    files, info, pts = {}, {}, {}
    for n, sol in s.items():
        vs, ts = sol.val().tessellate(0.04, 0.2)
        V, F = np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts)
        files[n] = os.path.join(TMP, f"{pre}_{n}.ply")
        lc.write_flat(files[n], V, F)
        cen = cq.Shape.centerOfMass(sol.val()) if len(sol.solids().vals()) == 1 else sol.val().Center()
        info[n] = (sum(v.Volume() for v in sol.solids().vals()), V.min(0), V.max(0), np.array([cen.x, cen.y, cen.z]))
        pts[n] = V[ConvexHull(V).vertices]
    return files, info, pts

GRAMS = {}
def grams(info):
    for n, v in info.items():
        GRAMS[n] = v[0] / 1000 * (TPU if n in ("shoe", "fpad", "boot") else NYLON)
    for n in ("hip", "knee", "ank"):
        GRAMS[n] = SERVO_G + IDLER_G
    GRAMS["cservo"] = GRAMS["gservo"] = GRAMS["sservo"] = MICRO_G
    GRAMS.update(cloth=CLOTH_G, mlpad=PADL_G, mop_pad=PADC_G)
    for n in LOOSE_OK + ("chorn",):
        GRAMS[n] = 0.0
    GRAMS.update(board=r4.BOARDS_G / 2, board2=r4.BOARDS_G / 2, brick_r=2.3, brick_y=2.3, brick_b=2.3)

def mass(items, info, extra=()):     # -> grams, centre of mass; fasteners and leads at the chassis middle
    L_ = [(GRAMS[n], mv(M, info[n][3][None])[0]) for n, M in items]
    return r4.com(L_ + [(FAST_G + WIRE_G, (items[0][1] @ np.array([0, 0, 8.0, 1.0]))[:3])] + list(extra))

def placed(s, items, tag=""):
    d = {}
    for i, (n, M) in enumerate(items):
        d[f"{tag}{n}#{i}"] = tf(s[n], M)
    return boxed(d)

def extent(pts, items):
    P = np.vstack([mv(M, pts[n]) for n, M in items])
    return P.min(0), P.max(0)

# ---------------------------------------------------------------- checks
def leg_groups(s, side, pose, phi=PHI_REST, held=(), S0=np.eye(4)):
    """Placed solids of one leg, by rigid group (finger group separate)."""
    sx, sy = SIDES[side]
    S = S0 @ np.diag([sx, sy, 1.0, 1.0])
    m = leg_mats(*pose)
    G = GF if side[0] == "F" else GR
    g = {k: boxed({f"{side}:{n}": tf(s[n], S @ m[k if k != "fing" else "shin"] @ (Rd(phi) if k == "fing" else np.eye(4))) for n in ns}) for k, ns in G.items()}
    if held:
        g["fing"].update(boxed({f"{side}:{n}": tf(s[n], S @ m["shin"] @ M) for n, M in held}))
    return g

def leg_self(g, inside=True):        # clashes inside one leg: every pair of solids in different groups, and (once) inside each group
    out, ks = [], list(g)
    for i, a in enumerate(ks):
        if inside:
            out += [h for h in hits(g[a], g[a]) if h.split("/")[0] < h.split("/")[1]]
        for b in ks[i + 1:]:
            out += hits(g[a], g[b])
    return out

def flat(g, groups=None):
    return {n: v for k, d in g.items() if groups is None or k in groups for n, v in d.items()}

if __name__ == "__main__":
    chk = "check" in sys.argv
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 24
    s = solids()
    files, info, PTS = mesh(s)
    grams(info)
    exec(open(os.path.join(HERE, "mini_xl330_run.py")).read())
