"""Round 2 concept "sprawl_pushrod_flat" (2026-12-22): pushrod ankle, LOW and HELD ON BOTH SIDES. FOR REVIEW ONLY.

Round 1's pushrod leg stood the knee and ankle servos side by side on the hip bracket: 93 mm wide, 110 deg of hip
swing, thigh and crank each hanging on one disc. Here both servos LIE ON THEIR SIDES, ONE ABOVE THE OTHER, shafts
along the body at the outer end, with one 3 mm shelf between them:
  knee servo on top      its two discs carry a forked thigh (one plate per disc, joined by a bridge that passes
                         round the servo's short end)
  ankle servo underneath its two discs carry two crank arms joined by the crank pin; the pushrod runs from the
                         middle of that pin to the shin
Why stacked and not one behind the other: the bracket is one servo wide (32 mm case + two 3 mm cheeks = 38.6 mm)
and the stack is 53 mm high, 4 mm more than the hip bracket's own C (49 mm), so nothing is added in height. One
behind the other would be 25 mm high but would push the knee 45 mm further out and put the rod past the knee servo.
Why the knee servo on top: the knee axis stays near the baseline's height and the rod stays under the thigh.

Hip servos: LYING ACROSS THE BODY IN THE BASELINE TUB (tub, deck, board imported unchanged; the second board is
added on 22 mm pillars). Why: the stack is as tall as the hip servo with its two discs, so hung on the baseline's C
it sits level with the chassis, its underside flush with the C's lower arm. Hips on top of the deck would hang the
stack 35 mm lower relative to the boards or lift the boards by as much.

THE PRICE OF STACKING (say it plainly): the crank no longer turns on the knee axis, it turns 28.3 mm below it. The
linkage is a general four-bar, not round 1's parallelogram: the ankle does not turn 1:1 with its servo, the ratio
changes with the pose, moving the knee alone tilts the shin, and the ankle's range is smaller. Crank length, rod
length and the angle of the shin's lever were picked by a 2D search (rod kept clear of the servo stack and of the
shin) so that the poses the robot needs, crouch to tall stand, stay inside the design limits.

Six printed pieces per leg:
  bracket  hip bracket: the baseline's C on the hip servo's discs, a back wall, a shelf and two cheeks.
  thigh    fork on both knee discs + bridge + a 4.5 mm blade in the leg's middle plane to the ankle pin.
  crank    TWO arms (one per ankle-servo disc), each with a tube that spaces the rod on the crank pin (M3 x 55).
  rod      pushrod, 66 mm between pins: a single bar under the ankle servo, then a fork whose two tines pass either
           side of the shin, so the rod can swing across the shin and the thigh blade without a channel in either.
  shin     a 14 mm square stick from top to bottom: a slot for the thigh blade (ankle pin), a boss on the outer
           face for the rod pin, the tool rail below it, the baseline's rubber tip.
Pins: M3 screws with nuts (hex pocket at the ankle; the nuts of the crank pin and rod pin sit outside and are not
drawn), never threaded into plastic. Countersinks are not drawn.

ASSUMED, as in the baseline: servo case height 32 mm, shaft 11 mm from the end, 20 mm discs, all screw positions.
Axes of one leg: x outward, y along the body, z up; hip axis = z axis; z = 0 = underside of the hip servo.
Angles: th = thigh above level; ph = shin (ankle pin -> foot) from vertical, + = foot outward; ps = crank from
straight down, + = outward. sA, sB = sine of the angle between rod and shin lever / rod and crank (1 = best).
Run: SHELL_TMP=<dir> uv run --with cadquery --with mitsuba --with numpy --with scipy --with pillow python sprawl_pushrod_flat.py [spp] [check] [quick]
  -> sprawl_pushrod_flat.png, step/*.step"""
import sys, os, math, functools
import numpy as np
import cadquery as cq
from scipy.spatial import ConvexHull
from OCP.gp import gp_Trsf
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "chassis_concept"))
sys.path.insert(0, os.path.join(HERE, "..", "..", "gripper_concept"))
import chassis_concept as cc
from chassis_concept import (box, rbox, zc, yc, xc, lc, L, W, HC, OFF, HG, HT, HR, c, T, ARM0, FEM, TIB, COL, ZT0, ZT1, ZB0, ZB1,
                             XW0, XH, YH, SPLAY, SERVO_G, HY, PY0, PY1)
TMP = lc.TMP

# ---- layout (servo sizes, link lengths FEM / TIB, chassis: chassis_concept.py) ----
XW1 = XW0 + T                        # back wall of the bracket: 18 .. 22 from the hip axis (the hip servo sweeps 16.5)
XS0 = XW1 + c                        # inner end of both lying servos
XK = XS0 + (L - OFF)                 # knee axis AND crank axis: shafts at the outer end, 56.5 from the hip axis
XS1 = XK + OFF                       # outer end of both servo cases
SH = 3.0                             # shelf between the two servos
Z0 = ZB0                             # underside of the stack = underside of the hip C's lower arm
CZ = Z0 + W / 2                      # crank axis (ankle servo, underneath)
ZSH0, ZSH1 = Z0 + W + c, Z0 + W + c + SH
KZ = ZSH1 + c + W / 2                # knee axis (knee servo, on top)
Z1 = KZ + W / 2                      # top of the stack
D = KZ - CZ                          # crank axis below the knee axis
YW = HY + c + 3.0                    # half width of the bracket
XCH = 40.0                           # the cheeks end here (the discs start at XK - 10)
XSH = XK                             # the shelf ends under the shafts
TH0, PH0 = 15.0, 0.0                 # drawn pose: thigh 15 above level, shin vertical (the baseline's)
RC = 25.0                            # crank: axis to crank pin
RS = 22.0                            # shin lever: ankle pin to rod pin
DELTA = 20.0                         # the shin lever leans this far outward of the ankle -> foot line
ELL = 66.0                           # rod, pin to pin
TINE = 44.0                          # the rod's last part is a fork that passes either side of the shin
YF0, YF1 = 7.5, 11.0                 # the fork's two tines (the shin is 14 wide)
RB = 2.0                             # half thickness of the rod's single bar, in the leg's middle plane
LIM = 0.5                            # design limit, as round 1: stop where either lever arm has fallen to half
BR0, BR1, BV0, BV1 = 18.0, 24.5, -3.0, 7.0   # thigh bridge: along the thigh from the knee axis, and across it
NECK = 24.0                          # last part of the thigh blade is a straight 11 mm neck
YT0, YT1 = -2.25, 2.25               # thigh blade, in the leg's middle plane
SL = 2.6                             # half width of the slot in the shin's top that the blade works in
PIN = 1.6                            # M3 pins
XA0, ZA0, FL0 = cc.XA, cc.ZA, cc.FLOOR       # the shin is DRAWN at the baseline's ankle so the baseline gripper drops on
XP0, ZP0 = XA0 + RS * math.sin(math.radians(DELTA)), ZA0 - RS * math.cos(math.radians(DELTA))
ZS = ZA0 - 30.0                      # floor of the slot
ZR0, ZR1 = cc.RZ0, ZP0 - 7.0         # shin rail: from where the baseline's starts up to just under the rod pin
FLOOR = KZ + FEM * math.sin(math.radians(TH0)) - TIB     # floor in the drawn pose, leg frame
BZ2 = cc.BZ + 1.6 + 22.0             # underside of the second board
BODY_TOP = BZ2 + 1.6
BELLY = -3.0                         # underside of the tub
CLEAR_BELLY, CLEAR_REST = 5.0, 2.0   # lowest crouch: this much under the tub, and under every other part but the rubber tips
ROBOT_KG, RATED = 1.1, 17.0          # for the torque lines: robot weight, servo rating in kg.cm at 6 V

def ang(a):
    return math.radians(a)

def Tr(x, y, z):
    M = np.eye(4)
    M[:3, 3] = (x, y, z)
    return M

def Ry(deg):                         # right-handed turn about +y; Ry(-a) lifts the +x direction by a
    b = ang(deg)
    return np.array([[math.cos(b), 0, math.sin(b), 0], [0, 1, 0, 0], [-math.sin(b), 0, math.cos(b), 0], [0, 0, 0, 1.0]])

def Rz(deg):
    a = ang(deg)
    return np.array([[math.cos(a), -math.sin(a), 0, 0], [math.sin(a), math.cos(a), 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.0]])

def place(sol, M):                   # a solid moved by a 4x4 matrix (the pictures use the same matrices)
    t = gp_Trsf()
    t.SetValues(*[float(v) for v in np.asarray(M)[:3].ravel()])                # a rigid move; SetValues tidies rounding
    return cq.Workplane("XY").newObject([sol.val().moved(cq.Location(t))])

def mv(M, P):
    return P @ M[:3, :3].T + M[:3, 3]

# ---------------------------------------------------------------- the linkage (planar, x-z)
def pt_a(th):
    return XK + FEM * math.cos(ang(th)), KZ + FEM * math.sin(ang(th))

def solve(th, ph):
    """Crank angle and lever arms for thigh th and shin ph; None if the rod cannot reach."""
    ax, az = pt_a(th)
    p = ang(ph + DELTA)
    px, pz = ax + RS * math.sin(p), az - RS * math.cos(p)
    vx, vz = px - XK, pz - CZ
    d = math.hypot(vx, vz)
    if d >= RC + ELL or d <= ELL - RC:
        return None
    an = math.atan2(vz, vx) - math.acos((RC * RC + d * d - ELL * ELL) / (2 * RC * d))
    bx, bz = XK + RC * math.cos(an), CZ + RC * math.sin(an)
    ux, uz = (px - bx) / ELL, (pz - bz) / ELL
    hA = ux * (az - bz) - uz * (ax - bx)                                   # rod's lever arm about the ankle pin
    hC = ux * (CZ - bz) - uz * (XK - bx)                                   # and about the crank axis
    return dict(ps=(math.degrees(an) + 270.0) % 360.0 - 180.0, hA=hA, hC=hC, sA=hA / RS, sB=hC / RC, A=(ax, az), B=(bx, bz), P=(px, pz),
                rod=math.degrees(math.atan2(pz - bz, px - bx)))

def linkage_ok(k):
    return k is not None and k["sA"] >= LIM and k["sB"] >= LIM

def foot(th, ph):                    # where the rubber tip touches a level floor: (x, z)
    ax, az = pt_a(th)
    return ax + (TIB - 8.5) * math.sin(ang(ph)), az - (TIB - 8.5) * math.cos(ang(ph)) - 8.5

def torques(th, ph, kg=ROBOT_KG / 2):
    """Static servo torques in kg.cm for a vertical load kg on the foot, by virtual work: (knee, ankle servo)."""
    e = 0.05
    k0, k1, k2, k3 = solve(th - e, ph), solve(th + e, ph), solve(th, ph - e), solve(th, ph + e)
    if None in (k0, k1, k2, k3):
        return None
    ps_th, ps_ph = (k1["ps"] - k0["ps"]) / (2 * e), (k3["ps"] - k2["ps"]) / (2 * e)
    z_th, z_ph = FEM * math.cos(ang(th)), (TIB - 8.5) * math.sin(ang(ph))  # mm per radian
    return kg * (z_th - z_ph * ps_th / ps_ph) / 10, kg * z_ph / ps_ph / 10

def mats(th, ph):
    """Leg-frame matrices for the four moving groups at the pose (th, ph)."""
    k = solve(th, ph)
    (ax, az), (bx, bz) = k["A"], k["B"]
    return dict(thigh=Tr(XK, 0, KZ) @ Ry(-th), crank=Tr(XK, 0, CZ) @ Ry(-k["ps"]) @ Tr(-XK, 0, -CZ), rod=Tr(bx, 0, bz) @ Ry(-k["rod"]),
                shin=Tr(ax, 0, az) @ Ry(-ph) @ Tr(-XA0, 0, -ZA0))

GROUP = dict(thigh="thigh", crank="crank", rod="rod", shin="shin", rail="shin", boot="shin", g_base="shin", g_servo="shin", g_finger="shin",
             g_pad="shin", g_palm="shin")

# ---------------------------------------------------------------- servos and discs
def servo_lying(cz):                 # shaft along y at the outer end, long side along the leg, 24.7 mm high
    return box(XS0, XS1, -HY, HY, cz - W / 2, cz + W / 2).union(yc(XK, cz, 6.0, HY, HY + HG)).union(yc(XK, cz, 6.0, -HY - HG, -HY))

def discs(cz):
    return yc(XK, cz, HR, HY + HG, HY + ARM0).union(yc(XK, cz, HR, -HY - ARM0, -HY - HG))

def hip_sweep():                     # everything the hip servo's short end can reach as the leg turns (check only)
    return zc(0, 0, 16.5, 0, HC)

def hexy(x, z, y0, y1, af=5.7):      # hex nut pocket, axis along y
    return cq.Workplane("XZ").polygon(6, af / math.cos(math.pi / 6)).extrude(-(y1 - y0)).translate((x, y0, z))

def prism_y(pts, y0, y1):            # (x, z) outline pulled along y
    return cq.Workplane("XZ").polyline(pts).close().extrude(-(y1 - y0)).translate((0, y0, 0))

def disc_holes(p, x, z, y0, y1):
    p = p.cut(yc(x, z, 4.0, y0 - 1, y1 + 1))
    for j in range(4):
        a = ang(45 + 90 * j)
        p = p.cut(yc(x + 7 * math.cos(a), z + 7 * math.sin(a), 1.15, y0 - 1, y1 + 1))
    return p

# ---------------------------------------------------------------- printed parts
def bracket():
    top = zc(0, 0, 12.0, ZT0, ZT1).union(box(0, XW1, -12, 12, ZT0, ZT1))
    bot = zc(0, 0, 12.0, ZB0, ZB1).union(box(0, XW1, -12, 12, ZB0, ZB1))
    p = top.union(bot).union(box(XW0, XW1, -YW, YW, Z0, Z1)).union(box(XW0, XSH, -HY, HY, ZSH0, ZSH1))
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * (HY + c), sy * YW))
        p = p.union(box(XW1 - 0.5, XCH, y0, y1, Z0, Z1))                                # cheek alongside both servos
    for z0, z1 in ((ZT0 - 1, ZT1 + 1), (ZB0 - 1, ZB1 + 1)):                             # shaft access and four disc screws, top and bottom
        p = p.cut(zc(0, 0, 4.0, z0, z1))
        for k in range(4):
            a = ang(45 + 90 * k)
            p = p.cut(zc(7 * math.cos(a), 7 * math.sin(a), 1.15, z0, z1))
    for cz in (CZ, KZ):
        p = p.cut(box(XW0 - 1, XW1 + 1, -5.5, 5.5, cz - 6.0, cz + 3.0))                 # PLACEHOLDER: lead window behind each servo
        for sy in (1.0, -1.0):
            p = p.cut(xc(sy * 11.0, cz - 7.0, 1.15, XW0 - 1, XW1 + 1))                  # ASSUMED: screws through the wall into the case end
            p = p.cut(xc(sy * 11.0, cz + 7.0, 1.15, XW0 - 1, XW1 + 1))
            for dz in (-6.0, 6.0):                                                     # ASSUMED: screws through the cheeks into the case sides
                y0, y1 = sorted((sy * (HY - 1), sy * (YW + 1)))
                p = p.cut(yc(XW1 + 10.0, cz + dz, 1.15, y0, y1))
    return p

@functools.lru_cache(None)
def thigh0():                        # knee axis at the origin, thigh along +x
    e = FEM - NECK
    t = None
    for y0, y1 in ((PY0, PY1), (-PY1, -PY0)):                                           # one plate on each disc of the knee servo
        pl = yc(0, 0, 11.0, y0, y1).union(prism_y([(0, 11), (BR1, BV1), (BR1, BV0), (0, -11)], y0, y1))
        t = pl if t is None else t.union(pl)
    t = t.union(box(BR0, BR1, -PY1, PY1, BV0, BV1))                                     # bridge, outside the sweep of the servo's short end
    t = t.union(prism_y([(BR0, BV1), (e, 5.5), (FEM, 5.5), (FEM, -5.5), (e, -5.5), (BR0, BV0)], YT0, YT1)).union(yc(FEM, 0, 5.5, YT0, YT1))
    web = cq.Workplane("XY").polyline([(BR1 - 1, -15.0), (BR1 - 1, 15.0), (e + 2, YT1), (e + 2, YT0)]).close().extrude(3.0).translate((0, 0, 2.5))
    t = t.union(web)                                                                    # flat web: bridge -> blade, stiff sideways
    for y0, y1 in ((PY0, PY1), (-PY1, -PY0)):
        t = disc_holes(t, 0, 0, y0, y1)
    return t.cut(yc(FEM, 0, PIN, YT0 - 1, YT1 + 1))

def crank_arm(side):                 # drawn hanging straight down from the crank axis; side +1 / -1
    y0, y1 = (PY0, PY1) if side > 0 else (-PY1, -PY0)
    k = yc(XK, CZ, 11.0, y0, y1).union(box(XK - 4.5, XK + 4.5, y0, y1, CZ - RC, CZ)).union(yc(XK, CZ - RC, 4.5, y0, y1))
    t0, t1 = (RB + 0.2, PY0) if side > 0 else (-PY0, -RB - 0.2)                         # tube that spaces the rod on the crank pin
    k = k.union(yc(XK, CZ - RC, 3.5, t0, t1))
    k = disc_holes(k, XK, CZ, y0, y1).cut(yc(XK, CZ - RC, PIN, -PY1 - 1, PY1 + 1))
    if side < 0:
        k = k.cut(hexy(XK, CZ - RC, -PY1 - 0.1, -PY1 + 2.4))
    return k

@functools.lru_cache(None)
def crank0():
    return crank_arm(1).union(crank_arm(-1))

@functools.lru_cache(None)
def rod0():                          # crank pin at the origin, rod along +x: a single bar, a cross bar, then two tines round the shin
    u = ELL - TINE
    r = box(0, u, -RB, RB, -3.5, 3.5).union(yc(0, 0, 4.0, -RB, RB)).union(box(u - 3.5, u, -YF1, YF1, -3.5, 3.5))
    for y0, y1 in ((YF0, YF1), (-YF1, -YF0)):
        r = r.union(box(u - 3.5, ELL, y0, y1, -3.5, 3.5)).union(yc(ELL, 0, 4.0, y0, y1))
    return r.cut(yc(0, 0, PIN, -RB - 1, RB + 1)).cut(yc(ELL, 0, PIN, -YF1 - 1, YF1 + 1))

@functools.lru_cache(None)
def shin0():                         # upright under the baseline's ankle point (XA0, ZA0); foot end identical to round 1's and the baseline's
    s = zc(XA0, 0, 5.5, FL0 + 6.0, cc.CZ0).union(box(XA0 - COL, XA0 + COL, -COL, COL, cc.CZ0, ZA0)).union(yc(XA0, ZA0, COL, -COL, COL))
    s = s.union(yc(XP0, ZP0, 5.0, -COL, COL)).union(box(XA0, XP0, -COL, COL, ZP0 - 5.0, ZP0 + 5.0))      # boss for the rod pin, on the outer face
    s = s.cut(box(XA0 - COL - 1, XA0 + 4.5, -SL, SL, ZS, ZA0 + COL + 1)).cut(yc(XA0, ZA0, 6.2, -SL, SL))  # slot: the thigh blade works in it
    s = s.cut(yc(XA0, ZA0, PIN, -COL - 1, COL + 1)).cut(hexy(XA0, ZA0, -COL - 1, -COL + 2.4))             # ankle pin: M3, nut in a hex pocket
    s = s.cut(yc(XP0, ZP0, PIN, -COL - 1, COL + 1))                                     # rod pin: M3 x 25 through both tines, nut outside (not drawn)
    zl = (cc.RZ0 + cc.RZ1) / 2                                                          # tool lock at the baseline's height
    return s.cut(xc(0, zl, 1.7, XA0 - 2, XA0 + COL + 1)).cut(box(XA0 + 1.5, XA0 + 4.2, -2.9, COL + 1, zl - 2.9, zl + 2.9))

@functools.lru_cache(None)
def rail0():
    zl = (cc.RZ0 + cc.RZ1) / 2
    return cc.dovetail_x(XA0 + COL, 0, ZR0, ZR1).cut(xc(0, zl, 1.7, XA0 + COL - 1, XA0 + COL + cc.RAIL_D + 1))

@functools.lru_cache(None)
def boot0():
    return cc.boot()

def board2():
    return cc.board().translate((0, 0, BZ2 - cc.BZ))

def pillars():                       # four M3 hex pillars, 22 mm (bought, not printed)
    p = None
    for sx in (1.0, -1.0):
        for sy in (1.0, -1.0):
            k = cq.Workplane("XY").polygon(6, 6.0).extrude(22.0).translate((sx * 46.0, sy * 26.0, cc.BZ + 1.6))
            p = k if p is None else p.union(k)
    return p

BASE = dict(thigh=thigh0, crank=crank0, rod=rod0, shin=shin0, rail=rail0, boot=boot0)

def pose(th, ph):
    M = mats(th, ph)
    return {n: place(f(), M[GROUP[n]]) for n, f in BASE.items()}

# ---------------------------------------------------------------- checks
def vol(a, b):
    ba, bb = a.val().BoundingBox(), b.val().BoundingBox()
    if ba.xmin > bb.xmax or bb.xmin > ba.xmax or ba.ymin > bb.ymax or bb.ymin > ba.ymax or ba.zmin > bb.zmax or bb.zmin > ba.zmax:
        return 0.0
    try:
        return a.intersect(b).val().Volume()
    except Exception:
        return 0.0

STILL = ("bracket", "knee", "ankle")
PAIRS = (("thigh", STILL + ("hip_sweep",)), ("crank", STILL + ("thigh",)), ("rod", STILL + ("thigh", "shin")),
         ("shin", STILL + ("thigh", "crank", "hip_sweep")), ("rail", STILL + ("thigh", "rod")), ("boot", STILL + ("crank",)))
_seen, _seen_th = {}, {}

def thigh_hits(fixed, th):
    if th not in _seen_th:
        t = place(thigh0(), Tr(XK, 0, KZ) @ Ry(-th))
        _seen_th[th] = [f"thigh/{b}" for b in PAIRS[0][1] if vol(t, fixed[b]) > 0.2]
    return _seen_th[th]

def hits(fixed, th, ph):
    """Every pair of parts that overlaps at the pose (th, ph); remembered."""
    key = (round(th, 3), round(ph, 3))
    if key not in _seen:
        out = list(thigh_hits(fixed, th))
        if not out:
            m = pose(th, ph)
            for a, others in PAIRS[1:]:
                out += [f"{a}/{b}" for b in others if vol(m[a], m[b] if b in m else fixed[b]) > 0.2]
        _seen[key] = out
    return _seen[key]

def state(fixed, th, ph):
    """'' if the pose is usable, else why not."""
    k = solve(th, ph)
    if k is None:
        return "rod cannot reach"
    if k["sA"] < LIM:
        return "design limit (rod in line with the shin lever)"
    if k["sB"] < LIM:
        return "design limit (rod in line with the crank)"
    return ", ".join(hits(fixed, th, ph))

def run(values, bad, ref):
    """Widest unbroken run of `values` nearest `ref` for which bad(value) is empty: (lo, hi, why below, why above) or None."""
    good = [v for v in values if not bad(v)]
    if not good:
        return None
    i = values.index(min(good, key=lambda v: abs(v - ref)))
    lo = hi = i
    while lo > 0 and not bad(values[lo - 1]):
        lo -= 1
    while hi < len(values) - 1 and not bad(values[hi + 1]):
        hi += 1
    return values[lo], values[hi], bad(values[lo - 1]) if lo > 0 else "end of the sweep", bad(values[hi + 1]) if hi < len(values) - 1 else "end of the sweep"

def range_check(fixed, step):
    k = solve(TH0, PH0)
    print(f"linkage: four-bar. Crank {RC:.0f} mm on the ankle servo, {D:.1f} mm below the knee axis; rod {ELL:.0f} mm; shin lever {RS:.0f} mm, leaning {DELTA:.0f} deg outward.")
    print(f"  drawn pose: crank {k['ps']:.0f} deg from straight down; rod's lever arm {k['hA']:.1f} mm about the ankle pin (sA {k['sA']:.2f}) and {k['hC']:.1f} mm about the crank axis (sB {k['sB']:.2f});")
    print(f"  ankle torque = servo torque x {k['hA'] / k['hC']:.2f}; the ankle turns {k['hC'] / k['hA']:.2f} deg per servo degree")
    ths = list(range(-60, 76, step))
    phs = list(range(-90, 131, step))
    rows = {}
    print(f"  shin range that is clash-free AND inside the design limits (both lever arms at least {LIM:.1f} of their best), per thigh angle, {step} deg steps:")
    for th in ths:
        if thigh_hits(fixed, th):
            print(f"    thigh {th:4d}: {', '.join(thigh_hits(fixed, th))}")
            continue
        r = run(phs, lambda ph: state(fixed, th, ph), 20)
        if r is None:
            print(f"    thigh {th:4d}: no usable shin angle")
            continue
        rows[th] = r
        ka, kb = solve(th, r[0]), solve(th, r[1])
        print(f"    thigh {th:4d}: shin {r[0]:4d} .. {r[1]:4d} ({r[1] - r[0]:3d} deg)  crank {ka['ps']:4.0f} .. {kb['ps']:4.0f}  stopped inward by {r[2]}; outward by {r[3]}")
    # leverage over every usable pose
    use = [(th, ph) for th, r in rows.items() for ph in range(r[0], r[1] + 1, step)]
    ks = [solve(th, ph) for th, ph in use]
    hA, hC, ratio = [k["hA"] for k in ks], [k["hC"] for k in ks], [k["hA"] / k["hC"] for k in ks]
    stand = rows.get(int(TH0))
    print(f"pushrod leverage over the whole usable map ({len(use)} poses): lever arm about the ankle pin {max(hA):.1f} mm best, {min(hA):.1f} mm worst (round 1: 20 best, 10 worst);")
    print(f"  about the crank axis {max(hC):.1f} best, {min(hC):.1f} worst; ankle torque = servo torque x {max(ratio):.2f} best, x {min(ratio):.2f} worst "
          f"= {RATED * max(ratio):.0f} .. {RATED * min(ratio):.0f} kg.cm at the ankle (round 1 and the baseline: x 1.00 everywhere)")
    print(f"  rod force at servo stall {RATED * 9.81 / 100 / (max(hC) / 1000):.0f} N best, {RATED * 9.81 / 100 / (min(hC) / 1000):.0f} N worst (round 1: 83 .. 167 N)")
    if stand:
        ksr = [solve(TH0, ph) for ph in range(stand[0], stand[1] + 1, step)]
        print(f"  with the thigh as drawn ({TH0:.0f}): lever arm about the ankle pin {max(k['hA'] for k in ksr):.1f} best, {min(k['hA'] for k in ksr):.1f} worst; "
              f"ankle torque x {min(k['hA'] / k['hC'] for k in ksr):.2f} .. x {max(k['hA'] / k['hC'] for k in ksr):.2f} of the servo's")
    kth = [th for th in ths if th in rows]
    knee = run(list(range(-120, 181, step)), lambda th: thigh_hits(fixed, th), TH0)
    print(f"knee range: {min(kth)} .. {max(kth)} deg with a usable shin angle ({max(kth) - min(kth)} deg; round 1: -45 .. 60 tabulated). The thigh alone clears bracket and servos "
          f"from {knee[0]} to {knee[1]} ({knee[1] - knee[0]} deg of the servo's 240; round 1: -85 .. 105); stops: {', '.join(knee[2]) or knee[2]} / {', '.join(knee[3]) or knee[3]}")
    if stand:
        print(f"ankle range: shin {stand[0]} .. {stand[1]} deg from vertical with the thigh as drawn = {stand[1] - stand[0]} deg (round 1: -40 .. 75 = 115); "
              f"widest {max(r[1] - r[0] for r in rows.values())} deg, narrowest {min(r[1] - r[0] for r in rows.values())} deg over the knee range (round 1: 120 .. 60)")
        print(f"  stops with the thigh as drawn: inward {stand[2]}; outward {stand[3]}")
    return rows, (min(ratio), max(ratio))

def cloud(V, th, ph):
    """Hull points of the moving parts at a pose: (everything but the rubber tip, the tip)."""
    M = mats(th, ph)
    rest = np.vstack([mv(M[GROUP[n]], V[n]) for n in ("thigh", "crank", "rod", "shin", "rail")])
    return rest, mv(M["shin"], V["boot"])

def searches(fixed, V):
    """Lowest crouch and tallest stand over a 1 degree grid of knee and ankle angles, each confirmed by the 3D clash check."""
    still_lo = min(V[n][:, 2].min() for n in ("bracket", "knee", "ankle", "disc_knee", "disc_ankle"))
    still_hi = max(V[n][:, 2].max() for n in ("bracket", "knee", "ankle"))
    low, tall = [], []
    for th in range(-60, 76):
        if thigh_hits(fixed, th):
            continue
        for ph in range(-60, 111):
            k = solve(th, ph)
            if not linkage_ok(k):
                continue
            rest, tip = cloud(V, th, ph)
            fl = tip[:, 2].min()
            tq = torques(th, ph)
            if tq is None:
                continue
            if abs(tq[0]) <= RATED / 2:
                tall.append((-(BELLY - fl), th, ph, fl, tq))
            if BELLY - fl < CLEAR_BELLY or min(still_lo, rest[:, 2].min()) - fl < CLEAR_REST:
                continue
            top = max(BODY_TOP, still_hi, rest[:, 2].max(), tip[:, 2].max())
            low.append((round(top - fl, 1), foot(th, ph)[0], th, ph, fl, tq, max(still_hi, rest[:, 2].max()) - fl))
    out = []
    for cands in (sorted(low), sorted(tall)):
        tried = 0
        for cand in cands:
            th, ph = (cand[2], cand[3]) if len(cand) == 7 else (cand[1], cand[2])
            tried += 1
            if not hits(fixed, th, ph):
                out.append(cand)
                break
            if tried > 400:
                out.append(None)
                break
    return out

def swing_check(s, V, m):
    """Front left leg in the drawn pose, turned about its hip in 5 deg steps (angle forward of straight out)."""
    body = ("tub", "deck", "board", "board2", "pillars", "rail_nose")
    leg = ("bracket", "knee", "ankle", "disc_knee", "disc_ankle", "thigh", "crank", "rod", "shin", "rail", "boot")
    sol = {a: (m[a] if a in m else s[a]) for a in leg}
    own = cc.front_left(s["hip"], 0.0)
    def body_hits(sw):
        out = []
        for a in leg:
            q = cc.front_left(sol[a], sw)
            out += [f"{a}/{b}" for b in body if vol(q, s[b]) > 0.5]
            if vol(q, own) > 0.5:
                out.append(f"{a}/own hip servo")
        return out
    sws = list(range(-120, 151, 5))
    r = run(sws, body_hits, SPLAY)
    print(f"hip swing: clear from {r[0]} to {r[1]} deg forward of straight out = {r[1] - SPLAY:.0f} forward and {SPLAY - r[0]:.0f} backward of the drawn pose ({r[1] - r[0]} deg in all; "
          f"round 1: -35 .. 75 = 110; baseline: -60 .. 90 in 15 deg steps)")
    print(f"  stops: rearward {', '.join(r[2]) if isinstance(r[2], list) else r[2]}; forward {', '.join(r[3]) if isinstance(r[3], list) else r[3]}")
    P = np.vstack([mv(m_mat, V[n]) for n, m_mat in leg_points_mats()])
    def mins(sw):
        a = ang(-sw)
        x, y = P[:, 0] * math.cos(a) - P[:, 1] * math.sin(a), P[:, 0] * math.sin(a) + P[:, 1] * math.cos(a)
        return (XH - y).min(), (YH + x).min()
    fwd = max(sw for sw in sws if sw >= SPLAY and all(mins(q)[1] > 1.0 for q in sws if SPLAY <= q <= sw))
    back = min(sw for sw in sws if sw <= SPLAY and all(mins(q)[0] > 1.0 for q in sws if sw <= q <= SPLAY))
    print(f"  neighbours (mirror-image legs turned towards each other by the same angle): the two front legs meet beyond {fwd} deg, front and rear legs of one side beyond {back} deg")
    return r

def leg_points_mats(th=TH0, ph=PH0):
    M = mats(th, ph)
    return [(n, np.eye(4)) for n in ("bracket", "knee", "ankle", "disc_knee", "disc_ankle")] + [(n, M[GROUP[n]]) for n in ("thigh", "crank", "rod", "shin", "rail", "boot")]

def gripper_check(s, m):
    import leg_gripper_concept as lg
    Ms = mats(TH0, PH0)["shin"]
    g0 = dict(g_base=lg.base(), g_servo=lg.servo(), g_palm=lg.palm())
    g = {n: place(sol, Ms) for n, sol in g0.items()}
    mine = dict(shin=m["shin"], rail=m["rail"], thigh=m["thigh"], rod=m["rod"], crank=m["crank"], bracket=s["bracket"], knee=s["knee"], ankle=s["ankle"])
    bad = [(a, b, round(vol(g[a], mine[b]), 1)) for a in g for b in mine if not (a == "g_palm" and b == "shin") and vol(g[a], mine[b]) > 0.3]
    for a in range(0, int(lg.STOW) + 1, 5):
        f = place(lg.finger(a), Ms)
        bad += [(f"finger at {a}", b, round(vol(f, mine[b]), 1)) for b in mine if vol(f, mine[b]) > 0.3]
    top = g0["g_servo"].val().BoundingBox().zmax - FL0
    print(f"gripper: {'yes, unchanged' if not bad else 'NO: ' + str(bad)}. The baseline leg gripper sits on the lowest {cc.RZ1 - cc.RZ0:.0f} mm of the {ZR1 - ZR0:.0f} mm shin rail "
          f"(same rail section, lock height and tip stub as the baseline); checked against shin, rail, rod, thigh, crank, bracket and servos in the drawn pose, finger every 5 deg; "
          f"its servo ends {top:.0f} mm above the floor, {ZR1 - FL0 - top:.0f} mm of rail stay free above it")
    return g0, lg

# ---------------------------------------------------------------- assembly
LEG_FIXED = ("hip", "horn_hip")
LEG_STILL = ("bracket", "knee", "ankle", "disc_knee", "disc_ankle")
LEG_POSED = ("thigh", "crank", "rod", "shin", "rail", "boot")
BODY = ("tub", "rail_nose", "deck", "board", "pillars", "board2")
PRINTED = (("bracket", 1), ("thigh", 1), ("crank", 2), ("rod", 1), ("shin", 1))
RED, STEEL = "#d6453d", "#8d9095"
COLOURS = dict(cc.COLOURS, bracket=cc.COLOURS["coxa"], thigh=cc.COLOURS["link"], crank=RED, rod=RED, shin=cc.COLOURS["shin"], rail=cc.COLOURS["rail_shin"],
               ankle=cc.COLOURS["knee"], disc_knee=cc.COLOURS["horn_knee"], disc_ankle=cc.COLOURS["horn_knee"], board2="#3f7d58", pillars=STEEL,
               g_base="#f2c230", g_servo="#2f5fc0", g_finger="#e9e4d8", g_pad="#141416", g_palm="#141416")
lc.ROUGH.update(disc_knee=0.15, disc_ankle=0.15, g_palm=0.5, g_pad=0.5, board2=0.3, pillars=0.15)

def mesh(files, V, name, sol):
    vs, ts = sol.val().tessellate(0.03, 0.15)
    P = np.array([[v.x, v.y, v.z] for v in vs])
    files[name] = os.path.join(TMP, f"spf_{name}.ply")
    lc.write_flat(files[name], P, np.array(ts))
    V[name] = P[ConvexHull(P).vertices]                                    # enough for any extreme of the part after a rigid move

def build():
    s = dict(hip=cc.servo_hip(), horn_hip=cc.horns()[0], bracket=bracket(), knee=servo_lying(KZ), ankle=servo_lying(CZ), disc_knee=discs(KZ), disc_ankle=discs(CZ),
             tub=cc.tub(), rail_nose=cc.rail_nose(), deck=cc.deck(), board=cc.board(), board2=board2(), pillars=pillars(), hip_sweep=hip_sweep())
    s.update({n: f() for n, f in BASE.items()})                            # moving parts in the frames they are drawn in
    files, V = {}, {}
    for name, sol in s.items():
        mesh(files, V, name, sol)
    return s, files, V

def leg_frames(floor, swing=SPLAY, dx=0.0):
    """(name, leg -> robot matrix for the hip servo, same for the parts that turn with the hip); Z up from the floor."""
    out = []
    for xh, d, fr in ((XH, -1.0, "front"), (-XH, 1.0, "rear")):
        for sd, side in ((1.0, "left"), (-1.0, "right")):
            M = np.array([[0, d, 0, xh + dx], [sd, 0, 0, sd * YH], [0, 0, 1, -floor], [0, 0, 0, 1.0]])
            out.append((f"{fr} {side}", M, M @ Rz(-swing)))
    return out

def robot_items(floor, th=TH0, ph=PH0, dx=0.0, grip=None):
    """[(part, matrix)] for the whole robot standing on a floor that is `floor` in the leg frame."""
    Mp = mats(th, ph)
    items = [(n, Tr(dx, 0, -floor)) for n in BODY]
    for name, M, MR in leg_frames(floor, dx=dx):
        items += [(n, M) for n in LEG_FIXED] + [(n, MR) for n in LEG_STILL]
        g = grip is not None and name == grip
        items += [(n, MR @ Mp[GROUP[n]]) for n in LEG_POSED if not (g and n == "boot")]
        if g:
            items += [(n, MR @ Mp["shin"]) for n in ("g_base", "g_servo", "g_finger", "g_pad", "g_palm")]
    return items

def extent(V, items):
    P = np.vstack([mv(M, V[n]) for n, M in items])
    return P.min(0), P.max(0)

if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 64
    step = 10 if "quick" in sys.argv else 5
    s, files, V = build()
    m = pose(TH0, PH0)
    a = ang(SPLAY)
    fx0, fz0 = foot(TH0, PH0)
    sx, sy = XH + fx0 * math.sin(a), YH + fx0 * math.cos(a)
    print(f"stack: ankle servo z {Z0:.1f} .. {Z0 + W:.1f}, shelf {ZSH0:.1f} .. {ZSH1:.1f}, knee servo {KZ - W / 2:.1f} .. {Z1:.1f} (hip C {ZB0:.1f} .. {ZT1:.1f}); knee axis "
          f"({XK:.1f}, {KZ:.2f}), crank axis {D:.1f} below it; hip axis to knee axis {XK:.1f} mm (baseline and round 1: {cc.COXA:.0f}), knee to ankle {FEM:.0f}, ankle to floor {TIB:.0f}")
    lo, hi = extent(V, robot_items(FLOOR))
    print(f"overall standing: {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2]:.0f} mm, no tools (round 1: 234 x 234 x 97 without the second board, 111 with it; baseline 259 x 259 x 106 / 111)")
    clo, chi = extent(V, [(n, Tr(0, 0, -FLOOR)) for n in BODY] + [(n, M) for _, M, _ in leg_frames(FLOOR) for n in LEG_FIXED])
    print(f"chassis: {chi[0] - clo[0]:.0f} x {chi[1] - clo[1]:.0f} x {chi[2] - clo[2]:.0f} mm = baseline tub with its nose rail, over the hip servos, second board on top (tub alone {2 * cc.XE:.0f} x {2 * cc.YG:.0f})")
    print(f"stance: {2 * sx:.0f} x {2 * sy:.0f} mm, legs turned out {SPLAY:.0f} deg (baseline and round 1: 209 x 209)")
    low_pt = min(mv(Mx, V[n])[:, 2].min() for n, Mx in leg_points_mats() if n not in ("boot", "shin", "rail"))
    print(f"belly: {BELLY - FLOOR:.1f} mm under the tub; lowest part between the feet is the crank pin, {low_pt - FLOOR:.1f} mm above the floor (hip bracket and stack {Z0 - FLOOR:.1f})")
    print(f"body top: {BODY_TOP - FLOOR:.1f} mm (top of the second board, bare; main board {cc.BZ + 1.6 - FLOOR:.1f})")
    P = [(n, mv(Mx, V[n])) for n, Mx in leg_points_mats()]
    ltop = max(P, key=lambda q: q[1][:, 2].max())
    print(f"leg top: {ltop[1][:, 2].max() - FLOOR:.1f} mm (the {ltop[0]}'s head at the ankle pin; top of the servo stack {Z1 - FLOOR:.1f}, top of the thigh fork "
          f"{max(q[:, 2].max() for n, q in P if n == 'thigh') - FLOOR:.1f}); round 1: 97, baseline 106")
    g = lambda sol: sol.val().Volume() / 1000 * 1.01
    mine = dict(bracket=g(s["bracket"]), thigh=g(s["thigh"]), crank=g(s["crank"]), rod=g(s["rod"]), shin=g(s["shin"]) + g(s["rail"]))
    for k, v in mine.items():
        bb = (s[k].union(s["rail"]) if k == "shin" else s[k]).val().BoundingBox()
        print(f"  {k:8s} {v:5.1f} g nylon   {bb.xlen:.0f} x {bb.ylen:.0f} x {bb.zlen:.0f} mm" + ("   (two arms)" if k == "crank" else ""))
    per_leg, n_leg = sum(mine.values()), sum(k for _, k in PRINTED)
    chassis_g = g(s["tub"]) + g(s["rail_nose"]) + g(s["deck"])
    print(f"printed: {4 * per_leg + chassis_g:.0f} g solid nylon in {4 * n_leg + 2} pieces, whole robot (tub with nose rail {g(s['tub']) + g(s['rail_nose']):.0f} g, deck {g(s['deck']):.0f} g); "
          f"{per_leg:.1f} g in {n_leg} pieces per leg (round 1: 317 g in 22, 54.8 g in 5 per leg). 12 servos {12 * SERVO_G:.0f} g")
    below = mine["shin"] + mine["thigh"] / 2 + mine["rod"] / 2
    print(f"weight below the knee (rubber tip left out): {below:.1f} g = shin with rail {mine['shin']:.1f} + half the thigh {mine['thigh'] / 2:.1f} + half the rod {mine['rod'] / 2:.1f} "
          f"(round 1: 20.0 g; baseline 88.8 g with its foot servo)")
    bw = s["bracket"].val().BoundingBox()
    legw = max(q[:, 1].max() for _, q in P) - min(q[:, 1].min() for _, q in P)
    print(f"bracket width: {bw.ylen:.1f} mm (round 1: 93); widest part of the leg is the thigh fork and the crank arms over the discs, {legw:.0f} mm (baseline link 49)")
    print(f"held on both discs: hip (bracket C, as before), knee (thigh fork: NEW), ankle servo (two crank arms tied by the crank pin: NEW). "
          f"Pin joints in double shear: ankle pin, rod pin on the shin, crank pin. Round 1 held only the hip on both discs.")
    stack_h = Z1 - Z0
    P_mov = np.vstack([q for _, q in P])
    print(f"leg height: {P_mov[:, 2].max() - P_mov[:, 2].min():.0f} mm from the rubber tip to the top of the shin head in the drawn pose (shin {TIB:.0f} mm + head); the tallest rigid block is the "
          f"bracket with its two lying servos, {stack_h:.0f} mm (hip C alone {ZT1 - ZB0:.0f}; a servo standing on end needs {L + T + c:.0f} + its bracket)")
    tq = torques(TH0, PH0)
    print(f"knee torque: {abs(tq[0]):.1f} kg.cm standing in a trot (two feet down, {ROBOT_KG} kg), against {RATED:.0f}; ankle servo {abs(tq[1]):.1f} kg.cm. By virtual work through the four-bar "
          f"(the rod is not parallel to the thigh, so the knee also feels the ankle's load when the shin leans)")
    bad = []
    names = ("hip", "horn_hip", "bracket", "knee", "ankle", "disc_knee", "disc_ankle", "thigh", "crank", "rod", "shin", "rail", "boot")
    sol = {n: (m[n] if n in m else s[n]) for n in names}
    for i, p in enumerate(names):
        for q in names[i + 1:]:
            if {p, q} in ({"shin", "rail"}, {"shin", "boot"}):
                continue
            v = vol(sol[p], sol[q])
            if v > 0.2:
                bad.append((p, q, round(v, 1)))
    for p in names[2:]:
        for q in BODY:
            v = vol(cc.front_left(sol[p], SPLAY), s[q])
            if v > 0.2:
                bad.append((p, q, round(v, 1)))
    print("clashes in the drawn pose (leg parts with each other, front left leg with the chassis and both boards):", bad if bad else "none")
    g0, lg = gripper_check(s, m)
    rows, (ratio_lo, ratio_hi) = range_check(s, step)
    swing_check(s, V, m)
    crouch, tall = searches(s, V)
    if crouch:
        h, reach, th_c, ph_c, fl_c, tq_c, legtop_c = crouch
        kc = solve(th_c, ph_c)
        cx, cy = XH + reach * math.sin(a), YH + reach * math.cos(a)
        print(f"lowest crouch: {h:.1f} mm overall, on its four rubber tips, {BELLY - fl_c:.1f} mm under the tub and {Z0 - fl_c:.1f} mm under the hip brackets (limits: {CLEAR_BELLY:.0f} under the tub, "
              f"{CLEAR_REST:.0f} under every other part). Thigh {th_c:+d}, shin {ph_c:+d} deg, crank {kc['ps']:.0f}; legs top out at {legtop_c:.1f}, the second board at {BODY_TOP - fl_c:.1f}; "
              f"feet {2 * cx:.0f} x {2 * cy:.0f} mm apart; knee {abs(tq_c[0]):.1f}, ankle servo {abs(tq_c[1]):.1f} kg.cm in a trot. "
              f"Found by a 1 deg grid over thigh and shin angle inside the linkage's design limits, the winner confirmed clash-free in 3D")
    else:
        print("lowest crouch: NOT FOUND (every candidate clashed)")
    if tall:
        nb, th_t, ph_t, fl_t, tq_t = tall
        print(f"tallest stand: belly {-nb:.1f} mm, thigh {th_t:+d}, shin {ph_t:+d} deg, knee {abs(tq_t[0]):.1f} kg.cm in a trot (limit {RATED / 2:.1f}), ankle servo {abs(tq_t[1]):.1f}; "
              f"body top {BODY_TOP - fl_t:.0f} mm. Same grid; the limit is the joint range, not the torque")
    else:
        print("tallest stand: NOT FOUND")
    if "check" in sys.argv:
        raise SystemExit
    os.makedirs(os.path.join(HERE, "step"), exist_ok=True)
    out = dict(bracket=s["bracket"], thigh=s["thigh"], crank_arm_a=crank_arm(1), crank_arm_b=crank_arm(-1), rod=s["rod"], shin=s["shin"].union(s["rail"]),
               tub=s["tub"].union(s["rail_nose"]), deck=s["deck"])
    for n, sol_ in out.items():
        cq.exporters.export(sol_, os.path.join(HERE, "step", f"spf_{n}.step"))

    for n, sol_ in dict(g0, g_finger=lg.finger(lg.STOW), g_pad=lg.pad(lg.STOW)).items():
        mesh(files, V, n, sol_)

    def at(target, d, dist):
        d = np.asarray(d, float)
        return tuple(np.asarray(target, float) + dist * d / np.linalg.norm(d))
    # --- 1: whole robot, review colours, baseline leg gripper on the front left shin
    t = (10, 0, 40)
    p1 = lc.shot("spf_1.png", files, robot_items(FLOOR, grip="front left"), cam=at(t, (0.74, 0.50, 0.44), 1020), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    # --- 2: from the side, standing and in the lowest crouch
    th_c, ph_c, fl_c = (crouch[2], crouch[3], crouch[4]) if crouch else (TH0, PH0, FLOOR)
    DS, DC = -190.0, 160.0
    t = (0, 0, 20)
    p2 = lc.shot("spf_2.png", files, robot_items(FLOOR, dx=DS) + robot_items(fl_c, th_c, ph_c, dx=DC), cam=at(t, (0.0, -1.0, 0.30), 1900), target=t, fov=24,
                 colours=COLOURS, floor=0.0, spp=spp)
    # --- 3: one leg
    Mp = mats(TH0, PH0)
    LEG = [(n, None) for n in LEG_FIXED + LEG_STILL] + [(n, Mp[GROUP[n]]) for n in LEG_POSED]
    t = (58, 0, 4)
    p3 = lc.shot("spf_3.png", files, LEG, cam=at(t, (0.50, -0.80, 0.34), 640), target=t, fov=24, colours=COLOURS, floor=FLOOR, spp=spp)
    # --- 4: chassis and the front left leg pulled apart
    lift = lambda n, dz: (n, Tr(0, 0, -FLOOR + dz))
    fr = {name: (M, MR) for name, M, MR in leg_frames(FLOOR)}
    hips = [(n, M) for name, (M, MR) in fr.items() for n in LEG_FIXED]
    MR = fr["front left"][1]
    up = dict(bracket=(34, 0, 0), knee=(52, 0, 44), disc_knee=(52, 0, 44), ankle=(52, 0, -6), disc_ankle=(52, 0, -6), thigh=(96, 0, 60), crank=(96, 0, -4),
              rod=(112, 0, 8), shin=(132, 0, 22), rail=(132, 0, 22), boot=(132, 0, 6))
    legx = [(n, MR @ Tr(*up[n]) @ (Mp[GROUP[n]] if n in LEG_POSED else np.eye(4))) for n in LEG_STILL + LEG_POSED]
    t = (80, 95, 52)
    p4 = lc.shot("spf_4.png", files, [lift("tub", 0), lift("rail_nose", 0), lift("deck", 24), lift("board", 40), lift("pillars", 56), lift("board2", 74)] + hips + legx,
                 cam=at(t, (0.80, -0.40, 0.45), 1130), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    stand = rows.get(int(TH0))
    lc.sheet(os.path.join(HERE, "sprawl_pushrod_flat.png"), "Round 2: pushrod ankle, low and held on both sides. Knee and ankle servos lie one above the other",
             [f"Hip bracket {bw.ylen:.0f} mm wide (round 1: 93), stack {stack_h:.0f} mm high. Thigh on both knee discs, crank on both ankle-servo discs. Standing {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2]:.0f} mm, "
              f"feet {2 * sx:.0f} x {2 * sy:.0f} apart, belly {BELLY - FLOOR:.0f} mm; lowest crouch {crouch[0] if crouch else float('nan'):.0f} mm.",
              f"Price: the crank turns {D:.0f} mm below the knee axis, so the linkage is a four-bar, not a parallelogram: ankle range {stand[1] - stand[0] if stand else 0} deg standing (round 1: 115), "
              f"ankle torque x {ratio_lo:.2f} to x {ratio_hi:.2f} of the servo's. Servo holes assumed."],
             [(p1, "Whole robot, review colours\nBaseline tub, deck and both boards. Baseline leg gripper on the front left shin rail, unchanged."),
              (p2, f"From the side: standing (left) and lowest crouch (right)\nBody top {BODY_TOP - FLOOR:.0f} mm standing, {crouch[0] if crouch else float('nan'):.0f} mm crouched with {BELLY - fl_c:.0f} mm under the tub."),
              (p3, "One leg\nHip servo: across the body, shaft vertical. Knee servo: lying on its side, on top. Ankle servo: the same, below."),
              (p4, "Chassis and one leg pulled apart\nSix printed pieces per leg: bracket, forked thigh, two crank arms, rod, shin.")],
             [("hip bracket", COLOURS["bracket"]), ("thigh fork", COLOURS["thigh"]), ("crank arms and pushrod", RED), ("shin", COLOURS["shin"]), ("tool rails", COLOURS["rail"]),
              ("servos", COLOURS["hip"]), ("servo discs", COLOURS["disc_knee"]), ("tub", COLOURS["tub"]), ("deck", COLOURS["deck"]), ("main board", COLOURS["board"]),
              ("second board", COLOURS["board2"])], cols=2)
    print("sheet written")
