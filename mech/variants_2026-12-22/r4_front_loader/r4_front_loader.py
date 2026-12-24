"""Round-4 design "r4_front_loader" (2026-12-23): a scoop on the nose, on ONE micro servo, lifts bricks over the front and tips them
into the basket on top (a rocker-shovel loader). CONCEPT FOR REVIEW ONLY, nothing is fitted or ordered.

The stock stacked-knee robot (../sprawl_stacked_knee) with:
  loader   bracket screwed to the front of the tub in place of the stock nose: micro servo upright, shaft across the robot, two arms,
           a tapered scoop. The scoop's back wall leans FORWARD over its floor by LEAN deg, so the load cannot leave before the scoop
           has turned 90 + LEAN deg plus the friction angle; by then the pouring edge is already over the basket.
  basket   a well between the four hip stacks, flared above them; located by a boss in the lid's window, lifts off by hand.
  tools    blade (left front leg) and brush (right front leg) on a CURVED dovetail on the shin's inner face. The dovetail is an arc round
           the hip axis, so swinging the hip alone slides it home. A dock on each flank holds the tool by a dropped-in tail.

Frames: chassis X forward, Y left, z = 0 the underside of the hip servos, floor at z = FLOOR. Scoop: origin on its pivot, drawn in the
floor pose; phi = turn from the floor pose, lip upward. Leg angles as stock (theta hip, alpha thigh, psi shin). Tools: shin frame.
Run as in ../BRIEF.md: python r4_front_loader.py check | <samples>"""
import sys, os, math, json, hashlib
import numpy as np
import cadquery as cq
from scipy.spatial import ConvexHull
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "sprawl_stacked_knee")); sys.path.insert(0, os.path.join(HERE, ".."))
import sprawl_stacked_knee as sk
import r4_common as r4
import heap_boxes as hb
cc, lc = sk.cc, sk.lc
from sprawl_stacked_knee import (box, rbox, zc, yc, xc, Rz, Tr, Ry_up, mv, tf, boxed, hits, XK, KZ, FEM, TIB, A0, PSI0, XH, YH, XE, YW, ZF0,
                                 DZ0, DZ1, W, OFF, SPLAY, LEGS, FLOOR, RATED, NYLON, STEEL, WINX, WINY)
TMP, SLUG = lc.TMP, "r4_front_loader"
SIDE = {n: (sx, sy) for n, sx, sy in LEGS}
# ---- loader ----
PX, PZ = 93.4, 66.0 + FLOOR          # pivot (servo shaft): 66 above the floor, standing
ZFL = FLOOR - PZ                     # floor in the scoop frame
LEAN = 35.0                          # back wall leans forward over the scoop's floor
XB, SL, SH = 39.0, 46.0, 28.0        # scoop: inner foot of the back wall, floor length, inner height of the back wall
HB, TAPER = 30.0, 0.5                # half width at the back, growth per mm forward
WT, GAP = 1.8, 0.5                   # wall; gap under the scoop in the floor pose
ZS = ZFL + GAP + WT                  # inner floor of the scoop
XL = XB + SL
TX, TZ = XB + SH * math.tan(math.radians(LEAN)), ZS + SH        # pouring edge
AY0, AY1 = 17.3, 20.8                # arms
DUMP, CARRY = 152.0, 25.0
MU = (0.2, 0.3, 0.4, 0.5)            # ASSUMED friction range, ABS brick on printed nylon; 0.4 is the design value
SY = -2.0                            # micro servo shifted along its shaft
mL, mW, mH, mEO, mET, mED, mOFF, mHOLE = 22.5, 12.0, 25.0, 4.25, 2.0, 2.5, 5.0, 28.0
MICRO_KGCM = (1.8, 3.1)              # catalogue stall at 4.8 V, ASSUMED: MG90S, MG92B
# ---- basket (leg frame z) ----
BW, BZ0, BZS, RIM = 1.6, DZ1 + 1.6, 68.6, 90.0      # wall, inner floor, inner height where the flare starts (above the knee servos), rim
WELL = [(31.5, 40.0), (22.0, 50.0)]                  # inner plan, one quarter: the hips and thighs swing past the cut corners
TOP = [(78.0, 43.0), (62.0, 58.0)]
# ---- tools and dock ----
TH_D, AL_D = 100.0, 25.0             # dock pose of the front leg: hip and thigh; shin vertical
R_D = XK + FEM * math.cos(math.radians(AL_D))        # hip axis -> shin axis in the dock pose = radius the curved rail is drawn for
RAILZ, RIN = -50.0, 7.0              # rail centre height, shin's inner face
CLR = 0.25
SHOE_Y = 9.5
TL, BHW = 100.0, 14.0                # tool length below the ankle axis (20 past the foot), blade half width
BOFF = -6.0                          # the blade sits this far towards the robot's centre line
BEND = 13.0                          # the blade's last 13 mm turn 45 deg inwards: upright against a brick when the shin leans out 45 deg
EDGE = np.array([-14.2 - BEND, -TL])      # working edge of a tool, shin frame x, z
LIFT = 14.0

# ---------------------------------------------------------------- loader parts
def prism_y(pts, y0, y1):
    return cq.Workplane("XZ").polyline([tuple(map(float, p)) for p in pts]).close().extrude(-(y1 - y0)).translate((0, y0, 0))

def plan(g, x0, x1):                 # tapered plan outline, grown by g
    h = lambda x: HB + TAPER * (x - XB) + g
    return [(x0, -h(x0)), (x1, -h(x1)), (x1, h(x1)), (x0, h(x0))]

def cavity(z_top=True):              # inside of the scoop, for its volume
    pts = [(XB, ZS), (XL, ZS), (XL, ZS + 3), (TX + 10, TZ), (TX, TZ)]
    return prism_y(pts, -90, 90).intersect(cq.Workplane("XY").polyline(plan(0, XB - 5, XL + 5)).close().extrude(200).translate((0, 0, -100)))

def scoop():
    t = math.tan(math.radians(LEAN)); g = WT / math.cos(math.radians(LEAN))
    zb = ZFL + GAP
    outer = prism_y([(XB - g - WT * t, zb), (XL, zb), (XL, ZS + 3.0), (TX + 10, TZ), (TX - g, TZ)], -90, 90)
    outer = outer.intersect(cq.Workplane("XY").polyline(plan(WT, XB - 12, XL)).close().extrude(200).translate((0, 0, -100)))
    inner = prism_y([(XB, ZS), (XL - 11, ZS), (XL + 1, zb + 0.5), (XL + 1, TZ + 5), (TX + 5 * t, TZ + 5)], -90, 90)
    inner = inner.intersect(cq.Workplane("XY").polyline(plan(0, XB - 12, XL + 5)).close().extrude(200).translate((0, 0, -100)))
    s = outer.cut(inner)
    for y in (-26.0, -13.0, 0.0, 13.0, 26.0):        # slots in the back wall: lighter, and the camera sees through; no test object fits through 8 mm
        s = s.cut(prism_y([(XB - 12 + 9 * t, ZS + 9), (XB + 6 + 9 * t, ZS + 9), (XB + 6 + 23 * t, ZS + 23), (XB - 12 + 23 * t, ZS + 23)], y - 4, y + 4))
    for sy in (1, -1):                               # arms: pivot disc to the foot of the back wall
        y0, y1 = sorted((sy * AY0, sy * AY1))
        P = [(7.0 * math.cos(a), 7.0 * math.sin(a)) for a in np.linspace(0, 2 * math.pi, 40, endpoint=False)] + [(XB - 5.5, zb), (XB + 1.0, zb), (XB + 2.5, ZS + 6.0)]
        P = np.array(P); arm = prism_y(P[ConvexHull(P).vertices], y0, y1)
        s = s.union(arm.cut(inner)).cut(yc(0, 0, 1.6 if sy > 0 else 2.15, y0 - 1, y1 + 1))
    return s.cut(yc(0, 0, 3.2, AY0 - 1, AY0 + 1.2)).union(yc(0, 0, 6.0, 14.9, AY0).cut(yc(0, 0, 2.6, 14, 18)))      # splined-horn boss, PLACEHOLDER

def loader_servo():
    s = box(-mW / 2, mW / 2, SY - mH / 2, SY + mH / 2, mOFF - mL, mOFF)
    s = s.union(box(-mW / 2, mW / 2, SY + mH / 2 - mED - mET, SY + mH / 2 - mED, mOFF - mL - mEO, mOFF + mEO))
    return s.union(yc(0, 0, 5.9, SY + mH / 2, SY + mH / 2 + 4.0)).union(yc(0, 0, 2.4, SY + mH / 2, SY + mH / 2 + 7.0)).translate((PX, 0, PZ))

def bracket():
    ye = SY + mH / 2 - mED - mET - 0.3
    x0, xs, xf = XE - PX, -mW / 2 - 0.3, mW / 2
    b = rbox(x0, xs, -16.8, 16.8, -3.0 - PZ, 35.0 - PZ, 2.0, "|X")                                    # plate on the tub's front wall
    zlo, zhi = mOFF - mL - mEO - 1.0, mOFF + mEO + 0.5
    b = b.union(box(xs - 0.5, xf, 0.0, ye, zlo, mOFF - mL - 0.3)).union(box(xs - 0.5, xf, 0.0, ye, mOFF + 0.3, zhi)).union(box(x0, xs, 0.0, ye, 0, zhi))
    b = b.union(box(xs - 0.5, xf + 2.3, SY - mH / 2 - 2.6, SY - mH / 2 - 0.3, zlo, 8.0))                 # wall on the free side, carries the idler pin
    b = b.union(box(xf + 0.5, xf + 2.3, SY - mH / 2 - 2.6, 13.0, zlo, 8.0))                              # face in front of the servo: camera seat
    b = b.union(box(xs - 0.5, xf + 2.3, SY - mH / 2 - 2.6, ye, zlo, zlo + 1.6))
    b = b.union(yc(0, 0, 2.0, -AY1 - 1.0, SY - mH / 2 - 1.0)).union(yc(0, 0, 3.4, -AY1 - 1.6, -AY1 - 0.3))  # idler pin with a head (really an M4 screw)
    zm = mOFF - mL / 2
    for z in (zm - mHOLE / 2, zm + mHOLE / 2): b = b.cut(yc(0, z, 1.1, -1, ye + 1))
    for y in (-11.5, 11.5):
        for z in (-3.0 - PZ + 5, 35.0 - PZ - 5): b = b.cut(xc(y, z, 1.7, x0 - 1, xs + 1))
    return b.translate((PX, 0, PZ))

def camera():                        # PLACEHOLDER: 25 x 24 mm camera module, level
    x = PX + mW / 2 + 2.3
    return box(x, x + 1.2, -12.5, 12.5, PZ - 16.0, PZ + 8.0).union(box(x + 1.2, x + 5, -4.3, 4.3, PZ - 6.3, PZ + 2.3)).union(xc(0, PZ - 2.0, 3.2, x + 5, x + 7.5))
CAM = (PX + mW / 2 + 9.8, PZ - 2.0)

def tub():
    t = sk.tub().cut(box(XE, XE + 30, -40, 40, -30, 60))                                              # stock nose removed; the bracket screws on there
    for y in (-11.5, 11.5):
        for z in (2.0, 30.0): t = t.cut(xc(y, z, 1.7, XE - 5, XE + 1))
    for sy in (1, -1):
        for x in DOCK_X: t = t.cut(yc(x, -3.0, 1.7, *sorted((sy * 29.0, sy * 34.0))))
    return t

# ---------------------------------------------------------------- basket
def octo(q, g=0.0):
    (a, b), (c_, d) = q
    a, b, c_, d = a + g, b + 0.45 * g, c_ + 0.45 * g, d + g
    return [(a, b), (c_, d), (-c_, d), (-a, b), (-a, -b), (-c_, -d), (c_, -d), (a, -b)]

def loft8(p0, z0, p1, z1):
    return cq.Workplane("XY", origin=(0, 0, z0)).polyline(p0).close().workplane(offset=z1 - z0).polyline(p1).close().loft(ruled=True)

def bask_in():
    return cq.Workplane("XY").polyline(octo(WELL)).close().extrude(BZS - BZ0).translate((0, 0, BZ0)).union(loft8(octo(WELL), BZS, octo(TOP), RIM))

def basket():
    o = cq.Workplane("XY").polyline(octo(WELL, BW)).close().extrude(BZS - 0.8 - DZ1).translate((0, 0, DZ1))
    o = o.union(loft8(octo(WELL, BW), BZS - 0.9, octo(TOP, BW), RIM))
    o = o.union(cq.Workplane("XY").polyline(octo(TOP, BW + 1.2)).close().extrude(2.4).translate((0, 0, RIM - 2.4)))
    o = o.cut(bask_in()).cut(cq.Workplane("XY").polyline(octo(TOP)).close().extrude(3).translate((0, 0, RIM - 0.01))).cut(box(TOP[0][0] + BW, 100, -30, 30, 0, 120))      # no bead in front: the arms pass there
    for x in (-15.0, -5.0, 5.0, 15.0): o = o.cut(rbox(x - 3.5, x + 3.5, -70, 70, BZ0 + 6, BZS - 5, 3.0, "|Y"))
    return o.union(rbox(-WINX + 0.4, WINX - 0.4, -WINY + 0.4, WINY - 0.4, DZ0 + 0.2, DZ1 + 0.5, 4.6).cut(rbox(-WINX + 2.4, WINX - 2.4, -WINY + 2.4, WINY - 2.4, DZ0 - 1, DZ1, 2.6)))

# ---------------------------------------------------------------- curved dovetail, tools, dock (shin frame)
def ring_sec(pts):                   # a section (x = distance from the shin axis, z) turned round the hip axis of the dock pose
    return cq.Workplane("XZ").polyline([(R_D + x, z) for x, z in pts]).close().revolve(360, (0, 0, 0), (0, 1, 0)).translate((-R_D, 0, 0))

def rail_in():
    a, b = cc.RAIL_R / 2, cc.RAIL_F / 2
    r = ring_sec([(-RIN + 1.5, RAILZ - a), (-RIN, RAILZ - a), (-RIN - 4, RAILZ - b), (-RIN - 4, RAILZ + b), (-RIN, RAILZ + a), (-RIN + 1.5, RAILZ + a)])
    return r.intersect(box(-14, -4, -7, 7, -90, -20))

def slot_in(y0, y1, g=CLR):
    a, b = cc.RAIL_R / 2 + g, cc.RAIL_F / 2 + g
    r = ring_sec([(-RIN + 2, RAILZ - a), (-RIN, RAILZ - a), (-RIN - 4 - g, RAILZ - b), (-RIN - 4 - g, RAILZ + b), (-RIN, RAILZ + a), (-RIN + 2, RAILZ + a)])
    return r.intersect(box(-14, 0, y0, y1, -90, -20))

FLARE = [(SHOE_Y - 4.0, 0.6), (SHOE_Y - 2.6, 0.95), (SHOE_Y - 1.3, 1.3)]       # entrance opened in steps (a cone in the real part)
TAIL = [(-16.0, 5.0), (-20.5, 6.5)]                                         # x, half width: a dovetail in plan, narrower below

def tail(g=0.0):
    f = lambda k: [(TAIL[0][0] + 0.5 + g, -k * TAIL[0][1] - g), (TAIL[0][0] + 0.5 + g, k * TAIL[0][1] + g), (-16.0 - k * 4.5 - g, k * TAIL[1][1] + g), (-16.0 - k * 4.5 - g, -k * TAIL[1][1] - g)]
    return cq.Workplane("XY", origin=(0, 0, -61.0 - g)).polyline(f(0.62)).close().workplane(offset=19.0 + g).polyline(f(1.0)).close().loft(ruled=True)

def shoe():                          # rail slides in from +y (towards the back of the robot), stops on the closed -y end
    s = rbox(-16.0, -5.0, -SHOE_Y - 1.5, SHOE_Y, -61.0, -39.0, 1.5, "|X").cut(ring_sec([(-RIN - 0.3, -100), (20, -100), (20, 0), (-RIN - 0.3, 0)]))
    s = s.cut(slot_in(-7.25, SHOE_Y + 1))
    for y, g in FLARE: s = s.cut(slot_in(y, SHOE_Y + 1, g))
    return s.union(tail())

def bent(pts, x1=0.0):               # the blade's section, straight down and then 45 deg inwards
    return prism_y(pts, -60, 60)

def blade():
    zb = BEND - TL
    sec = bent([(-15.5, -57), (-13.0, -57), (-13.0, zb - 0.5), (-13.0 - BEND + 4, 3.5 - TL), (-14.8 - BEND + 4, 5.3 - TL), (-15.5, zb + 0.5)])
    out = cq.Workplane("YZ").polyline([(BOFF - BHW, -TL), (BOFF + BHW, -TL), (BOFF + BHW, 14 - TL), (8.0, -62.0), (8.0, -57.0), (-9.0, -57.0), (-9.0, -62.0), (BOFF - BHW, 14 - TL)]).close().extrude(80).translate((-60, 0, 0))
    return shoe().union(sec.intersect(out))

def blade_edge():                    # rubber strip on the blade's end
    a = np.array([-13.9 - BEND + 4, 4.4 - TL]); d = np.array([-1, -1]) * 0.5 ** 0.5; n = np.array([1, -1]) * 0.5 ** 0.5
    return prism_y([a + 0.8 * n, a - 0.8 * n, a - 0.8 * n + 5.6 * d, a + 0.8 * n + 5.6 * d], BOFF - BHW, BOFF + BHW)

def brush():
    return shoe().union(rbox(-16.0, -9.8, -17.0, 17.0, -76.0, -57.0, 2.0, "|X").cut(zc(0, 0, 9.6, -90, -61)))

def bristles():
    b = None
    for i, x in enumerate((-14.6, -12.9, -11.2)):
        for k in range(12 - i % 2):
            q = zc(x, -15.6 + 2.84 * k + 1.42 * (i % 2), 0.75, -TL, -75.5)
            b = q if b is None else b.add(q)
    return cq.Workplane(obj=cq.Compound.makeCompound(b.vals()))

def M_dock(th=TH_D):
    return sk.leg_mats(th, AL_D, 90.0 + AL_D)["shin"]
DOCK_X = (10.0, 30.0)

def dock():                          # left dock, chassis frame: flange low on the tub's flank, arm above the connector window, pocket at its end
    M = M_dock(); zc0 = M[2, 3]; z0, z1 = zc0 - 64.0, zc0 - 50.0
    block = rbox(-28.0, -16.4, -10.0, 10.0, -64.0, -50.0, 2.0)
    c_ = mv(M, np.array([(-28.0, -10, 0), (-28.0, 10, 0), (-19.0, 10, 0), (-19.0, -10, 0)], float))
    P = np.array([(q[0], q[1]) for q in c_] + [(5.4, YW + 0.2), (35.0, YW + 0.2), (5.4, YW + 3.2), (35.0, YW + 3.2)]); H = P[ConvexHull(P).vertices]
    beam = cq.Workplane("XY").polyline([tuple(map(float, p)) for p in H]).close().extrude(z1 - z0).translate((0, 0, z0))
    hole = [tuple(map(float, P.mean(0) + 0.45 * (p - P.mean(0)) + (-1.0, 0.5))) for p in H]
    beam = beam.cut(cq.Workplane("XY").polyline(hole).close().extrude(40).translate((0, 0, 0))).cut(zc(XH, YH, 26.8, -30, 60))      # the hip bracket's web turns inside this circle
    fl = rbox(5.4, 35.0, YW + 0.2, YW + 3.2, ZF0, z1, 2.0, "|Y").cut(rbox(11.0, 29.5, YW - 1, YW + 5, 3.0, z0, 2.0, "|Y"))
    d = beam.union(fl).union(tf(block, M)).cut(tf(tail(0.3), M)).cut(tf(box(-17.5, -10.0, -6.0, 6.0, -62, -49), M))
    for x in DOCK_X: d = d.cut(yc(x, -3.0, 1.7, YW - 1, YW + 5))
    return d

def shin():
    return sk.shin().union(rail_in())

# ---------------------------------------------------------------- assembly
GROUPS = dict(fixed=("hip", "horn_hip"), coxa=("coxa", "knee", "horn_knee"), thigh=("link", "foot", "horn_foot"), shin=("shin", "rail_shin", "boot"))
TUBS = ("tub", "deck", "board", "board2", "pillars", "bracket", "lservo", "camera", "basket")
BODY = TUBS + ("docks", "blade_p", "blade_edge_p", "brush_p", "bristles_p")       # everything on the body but the scoop, tools parked
TOOL = {"front left": ("blade", "blade_edge"), "front right": ("brush", "bristles")}
PRINTED = (("tub", 1), ("deck", 1), ("bracket", 1), ("scoop", 1), ("basket", 1), ("dock", 2), ("coxa", 4), ("link", 4), ("shin", 4), ("blade", 1), ("brush", 1))
COLOURS = dict(cc.COLOURS, board2="#3f7d58", pillars=STEEL, scoop="#2aa3dc", bracket="#8c98a6", lservo="#2f5fc0", camera="#16181c", basket="#93c572", dock="#d8d05a",
               blade="#f08fb4", brush="#f08fb4", blade_edge="#1a1a1c", bristles="#f3e3b0", brick_r="#cc140f", brick_y="#f2b80d", brick_b="#0f40bf")
lc.ROUGH.update(pillars=0.15, board2=0.3, bristles=0.7, blade_edge=0.5, basket=0.35)
BR = ("brick_r", "brick_y", "brick_b")
MIRY = np.diag([1.0, -1.0, 1.0, 1.0])

def smat(name): return np.diag([*SIDE[name], 1.0, 1.0])
def M_scoop(phi): return Tr(PX, 0, PZ) @ Ry_up(phi)
def ik(r, z, p=(0.0, -TIB)):
    """Thigh and shin angles that put point p of the shin frame at (r, z) of the leg frame; None if out of reach."""
    v = np.array([r - XK, z - KZ]); d = math.hypot(*v); lp = math.hypot(*p)
    q = (FEM ** 2 + d * d - lp * lp) / (2 * FEM * d)
    if abs(q) > 1: return None
    al = math.atan2(v[1], v[0]) + math.acos(q)
    a = v - FEM * np.array([math.cos(al), math.sin(al)])
    be = math.atan2(a[1], a[0]) - math.atan2(p[1], p[0])
    psi = (math.degrees(al) + 90 - math.degrees(be) + 180) % 360 - 180
    return math.degrees(al), psi
def aim(x, y, z, p=(0.0, -TIB)):     # chassis point (left front quarter) -> (theta, alpha, psi)
    s = ik(math.hypot(x - XH, y - YH), z, p)
    return None if s is None else (math.degrees(math.atan2(y - YH, x - XH)), *s)
FX = XH + (XK + FEM * math.cos(math.radians(A0))) * math.cos(math.radians(SPLAY))
FY = YH + (XK + FEM * math.cos(math.radians(A0))) * math.sin(math.radians(SPLAY))
DRAWN = (SPLAY, A0, PSI0)

def stand(shift=(0.0, 0.0)):         # leg angles with the feet where they are drawn and the body moved by `shift`
    out = {}
    for n, (sx, sy) in SIDE.items():
        out[n] = aim(FX - sx * shift[0], FY - sy * shift[1], FLOOR)
    return out

def items(phi=CARRY, legs=None, fitted=("front left",), dx=(0, 0, 0), bricks=(), body=None, scoop=True):
    P = Tr(dx[0], dx[1], dx[2] - FLOOR)
    legs = dict({n: DRAWN for n in SIDE}, **(legs or {}))
    out = [(n, P) for n in (TUBS if body is None else body)] + [("dock", P), ("dock", P @ MIRY)]
    if scoop: out.append(("scoop", P @ M_scoop(phi)))
    for n in SIDE:
        m = sk.leg_mats(*legs[n])
        for g, names in GROUPS.items(): out += [(q, P @ smat(n) @ m[g]) for q in names]
        for q in TOOL.get(n, ()): out.append((q, P @ smat(n) @ (m["shin"] if n in fitted else M_dock())))
    return out + [(n, P @ M) for n, M in bricks]

def build():
    s = dict(hip=cc.servo_hip(), horn_hip=cc.horns()[0], coxa=sk.coxa(), knee=sk.servo_knee(), horn_knee=sk.discs_y(XK, KZ), link=sk.link(), foot=sk.servo_foot(),
             horn_foot=sk.discs_y(FEM, 0), shin=shin(), rail_shin=sk.rail_shin(), boot=sk.from_cc_shin(cc.boot()), tub=tub(), deck=sk.deck(), board=sk.board(sk.BZ),
             board2=sk.board(sk.B2Z), pillars=sk.pillars(), bracket=bracket(), lservo=loader_servo(), camera=camera(), scoop=scoop(), basket=basket(), dock=dock(),
             blade=blade(), blade_edge=blade_edge(), brush=brush(), bristles=bristles())
    for n in BR: s[n] = r4.brick()
    M = M_dock()
    s["docks"] = cq.Workplane(obj=cq.Compound.makeCompound([s["dock"].val(), s["dock"].mirror("XZ").val()]))
    for n in ("blade", "blade_edge"): s[n + "_p"] = tf(s[n], M)
    for n in ("brush", "bristles"): s[n + "_p"] = tf(s[n], M).mirror("XZ")
    s["bristles_h"] = box(-15.4, -10.4, -16.4, 16.4, -TL, -75.5)               # simple block for the clash checks
    s["bristles_hp"] = tf(s["bristles_h"], M).mirror("XZ")
    files, info, pts = {}, {}, {}
    for n, sol in s.items():
        vs, ts = sol.val().tessellate(0.04, 0.2)
        V, F = np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts)
        files[n] = os.path.join(TMP, f"fl_{n}.ply"); lc.write_flat(files[n], V, F)
        info[n] = (sol.val().Volume(), V.min(0), V.max(0)); pts[n] = V[ConvexHull(V).vertices]
    return s, files, info, pts

# ---------------------------------------------------------------- checks
def bodyset(s, names=BODY):
    return boxed({n: s["bristles_hp" if n == "bristles_p" else n] for n in names})
def legset(s, name, pose, tool=False, groups=("fixed", "coxa", "thigh", "shin")):
    sx, sy = SIDE[name]; m = sk.leg_mats(*pose); out = {}
    def put(q, M):
        t = tf(s[q], M)
        if sx < 0: t = t.mirror("YZ")
        return t.mirror("XZ") if sy < 0 else t
    for g in groups:
        for q in GROUPS[g]: out[f"{name}:{q}"] = put(q, m[g])
    if tool:
        for q in TOOL[name]: out[f"{name}:{q}"] = put("bristles_h" if q == "bristles" else q, m["shin"])
    return boxed(out)
def scoopset(s, phi): return boxed({"scoop": tf(s["scoop"], M_scoop(phi))})

def pour(mu, l0, omega=200.0, slow=2.0):
    """A brick (point) l0 mm from the pouring edge on the back wall. The scoop turns at omega deg/s to DUMP. -> (phi when it starts to slide, phi and
    chassis x, height above the floor of the edge as it leaves, x where it meets the basket's front slope, height over the front rim)"""
    dt, phi, u, v, ph0 = 2e-4, 90.0, l0, 0.0, None
    for _ in range(40000):
        w = math.radians(omega) if phi < DUMP else 0.0
        phi = min(DUMP, phi + omega * dt)
        sl = math.radians(phi - 90 - LEAN)
        rr = 0.06
        a = 9810 * (math.sin(sl) - mu * math.cos(sl))
        if ph0 is None and a > 0: ph0 = phi
        if ph0 is not None:
            v = max(0.0, v + a * dt); u -= v * dt
        if u <= 0: break
    else: return None
    e = (M_scoop(phi) @ np.array([TX, 0, TZ, 1.0]))[[0, 2]]
    d = np.array([-math.cos(sl), -math.sin(sl)]) * v
    p, q, over = e.copy(), d.copy(), None
    slope = lambda x: BZ0 if abs(x) < WELL[0][0] else BZS + (abs(x) - WELL[0][0]) / (TOP[0][0] - WELL[0][0]) * (RIM - BZS)
    for _ in range(20000):
        if over is None and p[0] <= TOP[0][0] + BW + 1.2: over = p[1] - RIM
        if p[1] <= slope(p[0]) or p[0] < -TOP[0][0]: break
        q[1] -= 9810 * dt; p = p + q * dt
    return ph0, phi, e[0], e[1] - FLOOR, p[0], over

def masses(info, phi, load_scoop=0.0, load_basket=0.0, legs=None, fitted=()):
    """[(grams, centre)] in chassis coordinates: servos, boards, prints, tools."""
    out = []; legs = legs or {n: DRAWN for n in SIDE}
    g = lambda n: info[n][0] / 1000 * NYLON
    for n in ("tub", "deck", "bracket", "basket"): out.append((g(n), CEN[n]))
    out += [(r4.BOARDS_G / 2, (0, 0, 0)), (r4.BOARDS_G / 2, (0, 0, 23)), (r4.MICRO_G, CEN["lservo"]), (g("scoop"), mv(M_scoop(phi), CEN["scoop"]))]
    for sy in (1, -1): out.append((g("dock"), CEN["dock"] * (1, sy, 1)))
    for n in SIDE:
        S, m = smat(n), sk.leg_mats(*legs[n])
        for gr, q in (("fixed", "hip"), ("coxa", "knee"), ("thigh", "foot")): out.append((r4.SERVO_G, mv(S @ m[gr], CEN[q])))
        for gr, q in (("coxa", "coxa"), ("thigh", "link"), ("shin", "shin")): out.append((g(q), mv(S @ m[gr], CEN[q])))
        for q in TOOL.get(n, ())[:1]: out.append((g(q), mv(S @ (m["shin"] if n in fitted else M_dock()), CEN[q])))
    if load_scoop: out.append((load_scoop, mv(M_scoop(phi), np.array([XB + 16, 0, ZS + 10]))))
    if load_basket: out.append((load_basket, (0, 0, 60)))
    return out

body_nb = lambda b: {k: v for k, v in b.items() if not k.startswith('blade')}
RAKE_TH = -5.0                       # hip angle while raking: the stock hip stops at -6 on the tub
rake_y = lambda x: YH + (x - XH) * math.tan(math.radians(RAKE_TH))
def rake_path():                     # edge of the blade: over the brick, down 20 mm beyond the lip, back, up over the lip, 6 mm inside
    X = PX + XL
    return [("over", X + 21.0, 20.0)] + [("rake", X + d, 1.0) for d in (21.0, 15.0, 9.0, 4.0)] + [("over the lip", X + 1.0, 3.5), ("on the lip", X - 5.0, 4.0), ("up", X - 2.0, 30.0)]

def analysis(s, info, pts):
    src = open(os.path.abspath(__file__)).read()
    key = hashlib.md5(src[:src.rindex("def floor_z")].encode()).hexdigest(); cache = os.path.join(TMP, "fl_analysis.json")
    if os.path.exists(cache):
        R = json.load(open(cache))
        if R.get("key") == key: return R
    R = dict(key=key, over=0); body = bodyset(s); legs0 = {n: legset(s, n, DRAWN) for n in SIDE}
    every = {k: v for d in legs0.values() for k, v in d.items()}
    say = lambda *a: print("   ...", *a, flush=True)
    # 1 drawn pose
    bad = []
    nm = list(body); ok = ({"blade_p", "blade_edge_p"}, {"brush_p", "bristles_p"}, {"lservo", "scoop"}, {"camera", "bracket"})
    for i, a in enumerate(nm):
        bad += hits({a: body[a]}, {b: body[b] for b in nm[i + 1:]}, skip=ok)
    bad += hits(every, body) + hits(scoopset(s, 0), body, skip=ok) + hits(scoopset(s, 0), every)
    fl = list(legs0["front left"]); skip = ({"front left:shin", "front left:rail_shin"}, {"front left:shin", "front left:boot"})
    for i, a in enumerate(fl): bad += hits({a: legs0["front left"][a]}, {b: legs0["front left"][b] for b in fl[i + 1:]}, skip=skip)
    for n in TOOL: bad += hits({k: v for k, v in legset(s, n, DRAWN, True).items() if k.split(":")[1] in TOOL[n]}, {**{k: body[k] for k in TUBS + ("docks",)}, **legs0[n], **scoopset(s, 0)})
    R["drawn"] = bad; say("drawn", bad)
    # 2 the scoop's arc, four feet down, legs drawn, tools fitted
    tools = {k: v for n in TOOL for k, v in legset(s, n, DRAWN, True).items()}
    arc = []
    for phi in [0, 10, 20, 30, 45, 60, 75, 90, 105, 120, 130, 140, 147, DUMP]:
        S = scoopset(s, phi); arc.append((phi, hits(S, body, skip=ok) + hits(S, {**every, **tools})))
    R["arc"] = arc; say("arc", [a for a in arc if a[1]])
    over = 0
    for phi in range(153, 176):
        if hits(scoopset(s, phi), body, skip=ok): break
        over = phi
    say("clear at the end pose", tf(s["scoop"], M_scoop(DUMP)).val().distance(s["basket"].val()), over)
    R["gap"] = tf(s["scoop"], M_scoop(DUMP)).val().distance(s["basket"].val())
    R["over"] = over
    pb = aim(FX, FY, FLOOR, EDGE); R["blade_stand"] = [pb, hits({k: v for k, v in legset(s, "front left", pb, True).items()}, {**body_nb(body), **scoopset(s, 0), **{k: v for n in SIDE if n != "front left" for k, v in legs0[n].items()}})]
    say("stands on the blade", R["blade_stand"])
    # 3 raking: the front left leg with the blade, body shifted, three feet down
    best = None
    lp = stand()
    for sx in range(-24, 1, 2):
        for sy in range(-24, 1, 2):
            st = stand((sx, sy))
            if any(v is None for v in st.values()): continue
            ms = []
            for w, x, z in rake_path():
                a = aim(x, rake_y(x), FLOOR + z, EDGE)
                if a is None: continue
                _, c_ = r4.com(masses(info, 0, legs=dict(st, **{"front left": a}), fitted=("front left",)))
                ms.append(r4.balance_margin(c_, [(SIDE[n][0] * FX - sx, SIDE[n][1] * FY - sy) for n in SIDE if n != "front left"]))
            m = min(ms); cost = math.hypot(sx, sy)
            if m >= 10 and (best is None or cost < best[0]): best = (cost, sx, sy, m)
    R["rake_shift"] = best; say("shift", best)
    st = stand(best[1:3]) if best else stand()
    rest = {k: v for n in SIDE if n != "front left" for k, v in legset(s, n, st[n]).items()}
    bsub = {k: v for k, v in body.items() if not k.startswith("blade")}
    R["stand_rake"] = st; rk = []
    for w, x, z in rake_path():
        a = aim(x, rake_y(x), FLOOR + z, EDGE)
        if a is None: rk.append((w, x, z, None, ["OUT OF REACH"])); continue
        L_ = legset(s, "front left", a, True); g = {k.split(":")[1]: v for k, v in L_.items()}
        h = hits(L_, {**bsub, **rest, **scoopset(s, 0)})
        h += hits({k: g[k] for k in ("shin", "boot", "blade")}, {k: g[k] for k in ("coxa", "knee", "link", "foot", "hip")}, skip=({"shin", "boot"},))
        rk.append((w, x, z, a, h))
    R["rake"] = rk; say("rake", rk)
    # 4 tool swap
    m0 = M_dock(); tl = {q: s[q + "_p"] for q in ("blade", "blade_edge")}
    rbase = -math.degrees(1 / (R_D - RIN - 2)); path, sw = [], []
    for k in range(20, -1, -1):
        th = TH_D - rbase * k; pose = (th, AL_D, 90 + AL_D)
        L_ = legset(s, "front left", pose, groups=("coxa", "thigh", "shin"))
        h = hits(L_, {**body, **legs0["rear left"], **scoopset(s, 0)})
        path.append(sk.leg_mats(*pose)["shin"]); sw.append((k, th, h))
    R["swing"] = sw; say("swing", [q for q in sw if q[2]])
    R["ins"] = r4.insertion([p @ Tr(-RIN, 0, RAILZ) @ np.array([[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0], [0, 0, 0, 1.0]]) for p in path[-16:]], m0 @ Tr(-RIN, 0, RAILZ) @ np.array([[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0], [0, 0, 0, 1.0]]))
    c0 = np.array([-18.0, -55.0]); r0, z0 = R_D + c0[0], KZ + FEM * math.sin(math.radians(AL_D)) + c0[1]
    lift = []
    bnp = {k: v for k, v in body.items() if not k.startswith("blade")}
    for k in range(0, 15):
        a = ik(r0 + max(0, k - 8) * 0.8, z0 + k, c0)
        pose = (TH_D, *a); L_ = legset(s, "front left", pose, True)
        h = hits(L_, {**bnp, **legs0["rear left"], **scoopset(s, 0)})
        lift.append((k, a[0], a[1], a[0] + 90 - a[1], h))
    away, a14 = [], lift[-1][1:3]
    for th in range(95, 44, -10):                                                     # out: hip swings forward with the tool held up
        away.append((f"out {th}", hits(legset(s, "front left", (th, *a14), True), {**bnp, **scoopset(s, 0)})))
    for th in list(range(45, 119, 10)) + [119]:                                       # in: bare shin tilted 35 deg outwards, over the parked tool
        away.append((f"in {th}", hits(legset(s, "front left", (th, AL_D, 55 + AL_D)), {**body, **legs0["rear left"], **scoopset(s, 0)})))
    for ps in (67, 79, 90): away.append((f"in, shin down {ps}", hits(legset(s, "front left", (119, AL_D, ps + AL_D)), {**body, **legs0["rear left"], **scoopset(s, 0)})))
    R["away"] = away; say("way in and out", away)
    R["lift"] = lift; say("lift", lift)
    b2 = None
    for sx in range(-6, 31, 2):
        for sy in range(-24, 1, 2):
            st = stand((sx, sy))
            if any(v is None for v in st.values()): continue
            ms = [r4.balance_margin(r4.com(masses(info, 0, legs=dict(st, **{"front left": p}), fitted=f))[1], [(SIDE[n][0] * FX - sx, SIDE[n][1] * FY - sy) for n in SIDE if n != "front left"])
                  for p, f in (((TH_D + 22, AL_D, 90 + AL_D), ()), ((TH_D, AL_D + 14, 90 + AL_D + 14), ("front left",)), ((60, 20, 90), ("front left",)))]
            if min(ms) >= 10 and (b2 is None or math.hypot(sx, sy) < b2[0]): b2 = (math.hypot(sx, sy), sx, sy, min(ms))
    R["swap_shift"] = b2; say("swap shift", b2)
    # worst corner of joint errors at the rail
    E = []
    for e in (0.25, 0.5, 1.0):
        dv = []
        for i in (-1, 1):
            for j in (-1, 1):
                M = sk.leg_mats(TH_D, AL_D + i * e, 90 + AL_D + j * e)["shin"]; d = np.linalg.inv(m0) @ M @ np.array([-RIN - 2, 0, RAILZ, 1.0])
                dv.append((abs(d[0] + RIN + 2), abs(d[2] - RAILZ)))
        E.append((e, max(q[0] for q in dv), max(q[1] for q in dv)))
    R["err"] = E
    # 5 ranges and stances
    rl = {k: v for n in ("front right", "rear left") for k, v in legs0[n].items()}
    for lab, bd in (("", body), ("_empty", {k: v for k, v in body.items() if k in TUBS + ("docks",)})):
        others = {**rl, **scoopset(s, CARRY)}
        R["hip" + lab] = sk.sweep(lambda t: sk.pose_hits(s, bd, t, A0, PSI0, others), SPLAY)
    others = {**rl, **scoopset(s, 0)}
    R["hip_floor"] = sk.sweep(lambda t: sk.pose_hits(s, body, t, A0, PSI0, others), SPLAY); say("hip", R["hip"], R["hip_empty"], R["hip_floor"])
    R["knee"] = sk.sweep(lambda x: sk.pose_hits(s, body, SPLAY, x, 90.0), A0); say("knee", R["knee"])
    R["ankle"] = sk.sweep(lambda x: sk.pose_hits(s, body, SPLAY, 20.0, x, only=(("thigh", "shin"),)), PSI0, span=235); say("ankle", R["ankle"])
    kr, ar = R["knee"][:2], R["ankle"][:2]
    R["crouch"] = sk.stance_search(s, body, pts, info, kr, ar, "crouch"); say("crouch", R["crouch"])
    R["tall"] = sk.stance_search(s, body, pts, info, kr, ar, "tall"); say("tall", R["tall"])
    try: R["fold"] = sk.fold_search(s, body, pts, kr, ar)[-1]
    except Exception as e: R["fold"] = None
    nb = {k: v for k, v in body.items() if k in TUBS and k != "basket"}
    try: R["fold_nb"] = sk.fold_search(s, nb, pts, (-36.0, 112.0), ar)[-1]
    except Exception as e: R["fold_nb"] = None
    say("fold, no basket or tools", R["fold_nb"])
    say("fold", R["fold"])
    json.dump(R, open(cache, "w"), default=float)
    return R

# the stock search functions read these names in their own module
sk.GROUPS, sk.BODY = GROUPS, BODY
CEN = {}

def setup():
    s, files, info, pts = build()
    for n in s:
        c_ = s[n].val().Center(); CEN[n] = np.array([c_.x, c_.y, c_.z])
    return s, files, info, pts

def floor_z(P):                      # lowest height allowed inside the basket at plan points P
    z = np.full(len(P), 1e3)
    for t in np.linspace(1, 0, 24):
        q = [tuple((1 - t) * np.array(a) + t * np.array(b)) for a, b in zip(octo(WELL), octo(TOP))]
        ok = np.array([hb.inside(p[None, :2], np.array(q)) for p in P]); z[ok] = BZS + t * (RIM - BZS)
        if t == 0: z[ok] = BZ0
    return z

def brick_heap(n, top, seed=3):
    """Bricks for the pictures: boxes dropped one by one on the basket's inside and each other (no physics after contact)."""
    rng, out = np.random.default_rng(seed), []
    for _ in range(n):
        best = None
        for k in range(90):
            c = np.array([rng.uniform(-66, 66), rng.uniform(-50, 50), 0.0]); f = float(k % 3 > 0)
            Rm = hb.rot(rng.uniform(0, 360), f * rng.uniform(-24, 24), f * rng.uniform(-24, 24)); P = (hb.E20 * (hb.HE + 0.2)) @ Rm.T
            fz = floor_z(P + c)
            if fz.max() > 900: continue
            z = zl = float((fz - P[:, 2]).max())
            while z < top and any(hb.sat(np.array([c[0], c[1], z]), Rm, hb.HE, q, Rq, hb.HE) for q, Rq in out): z += 1.0
            if z < top and (best is None or z < best[0][2]): best = (np.array([c[0], c[1], z]), Rm)
        if best is None: break
        out.append(best)
    return [(BR[i % 3], M) for i, M in enumerate(hb.mats(out))]

def in_scoop(phi):                   # bricks lying on the scoop's floor
    x0 = XB + 12 * math.tan(math.radians(LEAN)) + 8.5
    return [(BR[i], M_scoop(phi) @ Tr(x, y, ZS + 0.1) @ Rz(a)) for i, (x, y, a) in enumerate(((x0, 17.0, 90), (x0 + 0.5, -17.0, 88), (x0 + 19.5, -6.0, 74)))]
def on_wall(u, y, col, phi=DUMP, twist=0.0):   # a brick lying on the back wall, its middle u mm from the wall's foot
    c_, s_ = math.cos(math.radians(LEAN)), math.sin(math.radians(LEAN))
    M = np.eye(4); M[:3, 0], M[:3, 1], M[:3, 2] = (s_, 0, c_), (0, -1, 0), (c_, 0, -s_); M[:3, 3] = (XB + u * s_ + 0.1, y, ZS + u * c_)
    return (col, M_scoop(phi) @ M @ Rz(twist))

def fill():
    z = (M_scoop(DUMP) @ np.array([TX, 0, TZ, 1.0]))[2] - 5.0
    v = bask_in().intersect(box(-200, 200, -200, 200, 0, z)).val().Volume() / 1000; q = r4.basket_numbers(0, 0, 0, v)
    return f"Filled LEVEL to 5 mm under the tipped edge the basket holds {q['ml']} ml, {q['bricks']} bricks: that is what the loader itself can fill."

def report(s, info, pts, R):
    P = print; g = lambda n: info[n][0] / 1000 * NYLON
    dead = lambda its: sk.extent(pts, its)
    lo, hi = dead(items(0, fitted=())); lo1, hi1 = dead(items(DUMP, fitted=())); lo2, hi2 = dead(items(CARRY, fitted=()))
    noloader = [i for i in items(0, fitted=(), scoop=False) if i[0] not in ("bracket", "lservo", "camera")]; lo3, hi3 = dead(noloader)
    blo, bhi = dead([(n, Tr(0, 0, -FLOOR)) for n in TUBS] + [("dock", Tr(0, 0, -FLOOR)), ("dock", Tr(0, 0, -FLOOR) @ MIRY)])
    legtop = max(info[n][2][2] for n in GROUPS["coxa"]) - FLOOR
    m0, c0 = r4.com(masses(info, 0)); grams = sum(k * g(n) for n, k in PRINTED); pieces = sum(k for _, k in PRINTED)
    cav = cavity().val().Volume() / 1000; nb = int(cav * 0.45 / 5.73); bk = r4.basket_numbers(156, 116, RIM - BZ0, bask_in().val().Volume() / 1000)
    P("--- scoop")
    P(f"arc: {len(R['arc'])} poses 0 to {DUMP:.0f} deg against body, basket, docks, camera and all four legs in the drawn stance with both tools fitted: {[a for a in R['arc'] if a[1]] or 'no clash'}. At the end pose it clears the basket by {R['gap']:.1f} mm; it would touch above {max(R['over'], DUMP):.0f} deg")
    P(f"drawn pose, parts pair by pair: {R['drawn'] or 'no clash'}")
    e = lambda phi, x=TX, z=TZ: (M_scoop(phi) @ np.array([x, 0, z, 1.0]))[[0, 2]]
    P(f"tipping: the back wall leans {LEAN:.0f} deg, so it is level at {90 + LEAN:.0f} deg and slopes {DUMP - 90 - LEAN:.0f} deg at the end ({DUMP:.0f}). Friction ASSUMED (ABS on printed nylon) 0.4 = slides at {math.degrees(math.atan(.4)):.0f} deg; the end slope works up to {math.tan(math.radians(DUMP - 90 - LEAN)):.2f}")
    P(f"    very slow tipping: friction | slides at | pouring edge x (basket opening ends at {TOP[0][0]:.0f}) | height above the floor (rim {RIM - FLOOR:.0f})")
    for mu in (0.0,) + MU:
        ph = 90 + LEAN + math.degrees(math.atan(mu)); q = e(ph); P(f"      {mu:.1f} | {ph:.0f} | {q[0]:.0f} {'inside' if q[0] < TOP[0][0] else 'OUTSIDE: spills in front'} | {q[1] - FLOOR:.0f}")
    P("    tipping at 200 deg/s (point brick 8 and 35 mm from the edge, no tumbling): friction | leaves at | edge x | lands at x")
    land = []
    for mu in (0.02,) + MU:
        for l0 in (8, 35):
            q = pour(mu, l0)
            if q is None: P(f"      {mu:.2f} | does not leave"); continue
            land.append(q[4]); P(f"      {mu:.2f} | {q[1]:.0f} | {q[2]:.0f} | {q[4]:.0f}")
    q = e(DUMP); sl = math.degrees(math.atan2(RIM - BZS, TOP[0][0] - WELL[0][0]))
    P(f"    end pose: edge at x {q[0]:.0f}, {q[1] - FLOOR:.0f} above the floor, {TOP[0][0] - q[0]:.0f} mm inside the front rim; landing x {min(land):.0f} to {max(land):.0f}: on the front slope ({sl:.0f} deg, more than the 22 it needs), not straight into the well")
    P(f"    clear height under the edge when tipped: {q[1] - (BZS + (q[0] - WELL[0][0]) * math.tan(math.radians(sl))):.0f} mm above the slope, a brick is 11.4 thick: bricks step down this much and slide on; a heap on the front slope stops the pour. {fill()} Edge 2 x {HB + TAPER * (TX - XB):.0f} mm wide, basket opening there 2 x {TOP[0][1] + (TOP[0][0] - q[0]) * (TOP[1][1] - TOP[0][1]) / (TOP[0][0] - TOP[1][0]) if q[0] > TOP[1][0] else TOP[1][1]:.0f}")
    cs = CEN["scoop"]; load = nb * r4.MASS["brick"]; tq = lambda mm: max(abs((g("scoop") * (M_scoop(f) @ np.array([*cs, 1.0]))[0] + mm * (M_scoop(f) @ np.array([XB + 20, 0, ZS + 10, 1.0]))[0]) - (g("scoop") + mm) * PX) for f in range(0, 153, 4)) / 1e4
    P(f"scoop servo: scoop {g('scoop'):.0f} g + {nb} bricks {load:.0f} g needs {tq(load):.2f} kg.cm at worst, with 50 g {tq(50):.2f}; MG90S stall {MICRO_KGCM[0]} (catalogue, ASSUMED). Turn used {DUMP:.0f} of about 180 deg")
    P(f"scoop: floor {SL:.0f} deep, {2 * HB:.0f} wide at the back, {2 * (HB + TAPER * SL):.0f} at the lip, {SH:.0f} high inside, {cav:.0f} ml, about {nb} bricks loose (x 0.45 / 5.73)")
    P(f"lip: 0.5 to 0.7 mm edge on the floor, 1.8 mm over 11 mm behind it. It does not get under a free brick by itself: the leg's blade stops the brick and pulls it over the lip. Not tested; a brick only pushed by the lip slides ahead of it")
    def low(phi): return mv(M_scoop(phi), pts["scoop"])[:, 2].min() - FLOOR
    P(f"ground clearance walking: scoop {low(CARRY):.0f} mm at the {CARRY:.0f} deg carry pose, {low(0):.1f} on the floor; parked over the basket it is out of the way (belly {ZF0 - FLOOR:.0f}, parked tools {info['blade_edge_p'][1][2] - FLOOR:.0f})")
    cam = np.array(CAM)
    for phi in (0, CARRY, DUMP):
        prof = np.array([(XB - 3, ZFL + GAP), (XL, ZFL + GAP), (XL, ZS + 3), (TX + 10, TZ), (TX, TZ)] + [(XB + k * (XL - XB) / 8, ZFL + GAP) for k in range(9)])
        w = np.array([(M_scoop(phi) @ np.array([a, 0, b, 1.0]))[[0, 2]] for a, b in prof]) - cam; an = np.degrees(np.arctan2(w[:, 1], w[:, 0])); vis = an[np.abs(an) < 90]
        if phi == DUMP: P(f"camera: scoop parked over the basket ({phi:.0f} deg): it stands {an.min():.0f} deg or more above level, nothing in front"); continue
        up = vis.max(); P(f"camera (level, {CAM[1] - FLOOR:.0f} mm up, {CAM[0]:.0f} forward): scoop at {phi:.0f} deg covers {vis.min():+.0f} to {up:+.0f} deg from level" + (f"; floor in view from {cam[0] + (CAM[1] - FLOOR) / math.tan(math.radians(-up)):.0f} forward, the lip is at {PX + XL:.0f}" if up < 0 else "; it hides the floor ahead (slots in the back wall let some through)"))
    P("--- labels")
    P(f"overall standing: {hi[0]-lo[0]:.0f} x {hi[1]-lo[1]:.0f} x {hi[2]:.0f} mm, scoop on the floor; scoop parked over the basket {hi1[0]-lo1[0]:.0f} x {hi1[1]-lo1[1]:.0f} x {hi1[2]:.0f}; carrying {hi2[0]-lo2[0]:.0f} x {hi2[1]-lo2[1]:.0f} x {hi2[2]:.0f}; without the loader {hi3[0]-lo3[0]:.0f} long")
    P(f"chassis: {bhi[0]-blo[0]:.0f} x {bhi[1]-blo[1]:.0f} x {bhi[2]-blo[2]:.0f} mm with loader bracket, docks and basket; without the basket {DZ1 - ZF0:.1f} high")
    P(f"stance: {2*FX:.0f} x {2*FY:.0f} mm"); P(f"belly: {ZF0-FLOOR:.1f} mm"); P(f"body top: {RIM-FLOOR:.1f} mm (basket rim); lid {DZ1-FLOOR:.1f}"); P(f"leg top: {legtop:.1f} mm")
    cr, tl = R["crouch"], R["tall"]
    P(f"lowest crouch: {cr['h']:.1f} mm with the basket and the scoop low, about {cr['h'] - (RIM - KZ - W / 2):.0f} with the basket off; thigh {cr['alpha']:+.0f}, shin {cr['psi']:.1f}. Grid search over the clear joint ranges, scoop not included")
    P(f"tallest stand: belly {tl['belly'] + ZF0 - min(ZF0, info['blade_edge_p'][1][2]):.1f} mm under the chassis ({tl['belly']:.1f} under the parked tools), knee torque {tl['tq']:.1f} kg.cm")
    leg = g("coxa") + g("link") + g("shin") + info["rail_shin"][0] / 1000 * NYLON; grams += 4 * info["rail_shin"][0] / 1000 * NYLON
    P(f"printed: {grams:.0f} g in {pieces} pieces: " + ", ".join(f"{n} {g(n):.0f}{' x' + str(k) if k > 1 else ''}" for n, k in PRINTED)); P(f"per leg: {leg:.0f} g, 3 pieces, screws as stock; no extra servo")
    h, he, hf = R["hip"], R["hip_empty"], R["hip_floor"]
    P(f"hip swing: {SPLAY-h[0]:.0f} forward / {h[1]-SPLAY:.0f} backward with the scoop at {CARRY:.0f} deg and the tools parked (stops: {h[2]}, {h[3]}); docks empty {he[1]-SPLAY:.0f} backward ({he[3]}); scoop on the floor {SPLAY-hf[0]:.0f} forward ({hf[2]})")
    P(f"knee range: {R['knee'][0]:+.0f} to {R['knee'][1]:+.0f} deg (up it stops on {R['knee'][3]})"); P(f"ankle range: {R['ankle'][0]:+.0f} to {R['ankle'][1]:+.0f} deg")
    P(f"knee torque: {sk.torque(A0, PSI0):.1f} kg.cm of {RATED:.0f} (1.1 kg, trot); {sk.torque(A0, PSI0) * (m0 + 80) / 1100:.1f} at {m0 + 80:.0f} g with a full basket")
    P(f"leg height: {legtop:.1f} mm")
    for k, w in (("fold", "basket on"), ("fold_nb", "basket, scoop and tools off")):
        f = R[k]; P(f"folded ({w}): " + (f"{f['length']:.0f} x {f['width']:.0f} x {f['h']:.0f} mm (stock search and chassis outline, loader bracket not counted)" if f else "NO clear pose found"))
    P(f"reach: {XK+FEM+TIB:.0f} mm from the hip axis, {XK+FEM+TL:.0f} with a tool; highest touch {KZ+FEM+TIB-FLOOR:.0f} above the floor for the thigh and shin upright (geometry only; the clear knee range stops at {R['knee'][1]:.0f})")
    P(f"payload: {0.5 * RATED / ((FEM + TIB) / 10) * 1000 - 53 * 56 / 136 - g('shin') * 80 / 136:.0f} g at the tip, leg level, knee at half rating (foot servo and shin allowed for)")
    P(f"tool mount: curved dovetail on each front shin's inner face, {14:.0f} mm long, no screws, one tool per leg; stock 22 mm rail kept on the outer face. The stock NOSE rail is gone: the loader stands there")
    P(f"lid space: none left, the basket covers it; rim {RIM - KZ - W / 2:.0f} mm above the leg top")
    P(f"basket: inside 156 x 116 mm at the rim, 63 x 100 in the well, {RIM - BZ0:.0f} deep (corners cut), {bk['ml']} ml, {bk['bricks']} bricks (loose, volume x 0.45 / 5.73 ml), emptied by hand (lifts off, held only by its weight and a 3 mm boss), top {RIM - FLOOR:.0f} mm above the floor")
    rs, rk = R["rake_shift"], R["rake"]
    ms = []
    for f in range(0, 153, 4): ms.append(r4.balance_margin(r4.com(masses(info, f, load, 80))[1], [(sx * FX, sy * FY) for sx, sy in SIDE.values()]))
    P(f"pick to basket: the scoop lifts, four feet down, no body shift, balance margin {min(ms):.0f} mm or more over the arc with {load:.0f} g in the scoop and 80 g in the basket. The front left leg rakes the brick in first: "
      + (f"body {rs[1]:.0f} back/forward, {rs[2]:.0f} sideways, margin {rs[3]:.1f} mm on three feet" if rs else "NO body shift gives 10 mm") + f"; {len(rk)} rake poses from {rk[1][1] - PX - XL:.0f} mm ahead of the lip to {PX + XL - rk[-2][1]:.0f} mm behind it, clashes: {[(r[0], r[4]) for r in rk if r[4]] or 'none'}")
    P(f"    blade tilt while raking {', '.join(str(round(r[3][1] + 90 - r[3][2])) for r in rk[1:-1])} deg; its bent end then leans {', '.join(str(round(r[3][1] + 45 - r[3][2])) for r in rk[1:-1])} deg over the brick, so at the first pose it reaches the far side of a brick lying {rk[1][1] - PX - XL - 11.4 * math.tan(math.radians(max(0, rk[1][3][1] + 45 - rk[1][3][2]))) - 15.8:.0f} mm ahead of the lip crosswise; a brick lying lengthwise (31.8) needs the robot to push on first")
    P(f"    objects by size against the scoop: brick, small brick, cap yes; wrapper 50 x 35 x 20 yes (scoop {SL:.0f} deep, {SH:.0f} high); capsule NOT checked. Raking force, tumbling and jamming NOT checked")
    P(f"stands with the blade fitted on its rubber edge: thigh {R['blade_stand'][0][1]:.0f}, clash {R['blade_stand'][1] or 'none'}; the brush leg has to be carried")
    ss = R["swap_shift"]; sw, lf = R["swing"], R["lift"]
    P(f"tool swap: partly. Each front leg takes its own tool from its own dock and puts it back by itself; swapping brush for blade on the same leg is by hand (one dock per leg, tools are left- and right-handed)")
    P(f"    steps: shift the body ({ss[1]:.0f}, {ss[2]:.0f}), margin {ss[3]:.1f} mm on three feet; leg over the dock at hip {sw[2][1]:.0f}; hip alone turns to {TH_D:.0f}: rail slides into the tool, stops on its closed end; thigh and shin lift the tool 14 mm out. About 5 s (ESTIMATE)" if ss else "    NO body shift gives 10 mm on three feet")
    P(f"    slide-in clashes: {[(k, round(t), h) for k, t, h in sw if h] or 'none'} (21 steps of 1 mm, the last 19 are the engagement and approach); lift-out clashes: {[(l[0], l[4]) for l in lf if l[4]] or 'none'} (0 to 14 mm); way there from the stance (shin tilted out 35 deg over the parked tool) and away with the tool held up: {[a for a in R['away'] if a[1]] or 'no clash'} ({len(R['away'])} poses)")
    P("    against a STRAIGHT coupling this path is off by (mm to go: sideways, turn deg): " + ", ".join(f"{q[0]:.0f}: {q[1]:.1f}, {max(q[2], abs(q[3])):.0f}" for q in R["ins"][::5]))
    P("    against the curved rail the nominal error is 0 at all 15 steps (one joint turning about its own axis). Joint error on thigh and shin, worst corner -> radial / height error at the rail: " + "; ".join(f"{q[0]} deg {q[1]:.2f} / {q[2]:.2f} mm" for q in R["err"]) + f"; lead-in {FLARE[-1][1]:.1f} mm, seated clearance {CLR}")
    P(f"    tilt during the lift {', '.join(f'{l[0]}: {abs(l[3]):.1f}' for l in lf[:15:2])} deg; tail engaged 11 mm. The latch that holds the tool on the rail (a snap bump) is NOT drawn")
    P("tools carried: 2, one dock on each flank: blade (left), brush (right). Dock poses mirrored for the right side, checked on the left only")
    P(f"servos: 13: 12 Hiwonder bus servos + 1 MG90S-size micro servo for the scoop, own 3-wire lead to a PWM output of the board (ASSUMED free); tools have no servo")
    P(f"mass: {m0:.0f} g with empty basket and both tools (12 servos {12*r4.SERVO_G:.0f}, micro 13, boards {r4.BOARDS_G:.0f} ASSUMED, prints {grams:.0f}); screws, leads, camera and battery NOT included; centre of mass x {c0[0]:+.1f}, y {c0[1]:+.1f}")
    P(f"gripper: baseline leg gripper NOT checked on this shin (the outer rail it uses is unchanged)")
    P(f"against stock, better: a basket of {bk['ml']} ml, lifting without a gripper or a raised foot; worse: length {hi[0]-lo[0]:.0f} against 279, height {hi[2]:.0f} against 102 ({hi1[2]:.0f} scoop up), crouch {cr['h']:.0f} against 79, hip back {h[1]-SPLAY:.0f} against 115, knee up {R['knee'][1]:.0f} against 112, printed {grams:.0f} g against 309, no nose rail, no free lid")
    return dict(lo=lo, hi=hi, hi1=hi1, m0=m0, grams=grams, pieces=pieces, bk=bk, nb=nb, tq=tq(load), rs=rs, ss=ss, sl=sl, cr=cr)

def at(t, d, dist):
    d = np.asarray(d, float); return tuple(np.asarray(t, float) + dist * d / np.linalg.norm(d))

def render(s, files, info, pts, R, N, spp):
    from PIL import Image, ImageDraw
    os.makedirs(os.path.join(HERE, "step"), exist_ok=True)
    for n, _ in PRINTED: cq.exporters.export(s[n].union(s["rail_shin"]) if n == "shin" else s[n], os.path.join(HERE, "step", f"{SLUG}_{n}.step"))
    C = dict(COLOURS); ghosts = []
    for k in "ab":
        files["scoop_" + k] = files["scoop"]; C["scoop_" + k] = "#a5d8f0"
    heap = brick_heap(26, RIM - 1); print(f"{len(heap)} bricks drawn in the basket", flush=True)
    low = boxed({"scoop": tf(s["scoop"], M_scoop(DUMP))})
    some = [q for q in heap if not hits(boxed({"b": tf(s[q[0]], q[1])}), low)]; print(f"{len(some)} of them clear of the tipped scoop")
    heap = some; kw = dict(colours=C, floor=0.0, spp=spp); on_floor = Tr(0, 0, FLOOR)
    loose = lambda *q: [(c_, on_floor @ Tr(x, y, 0) @ Rz(a)) for c_, x, y, a in q]
    bl = {"front left": tuple(R["blade_stand"][0])}
    def lab(path, txt):
        im = Image.open(path).convert("RGB"); d = ImageDraw.Draw(im); f = lc.font(21, True); w = d.textlength(txt, font=f)
        d.rounded_rectangle((10, 10, 26 + w, 44), 6, fill="#ffffff"); d.text((18, 14), txt, fill="#161616", font=f); return im
    # 1 hero
    t = (38, 0, 62)
    r1 = lc.shot("fl_1.png", files, items(18, legs=bl, bricks=heap + in_scoop(18) + loose(("brick_y", 235, 60, 30), ("brick_r", 262, -18, 100))), cam=at(t, (0.80, 0.52, 0.58), 1080), target=t, fov=24, **kw)
    # 2 pick
    t = (62, 0, 100); mid = [(f"scoop_{k}", Tr(0, 0, -FLOOR) @ M_scoop(f)) for k, f in (("a", 50), ("b", 100))]
    path = [q for f in (50, 100) for q in in_scoop(f)]; slide = [on_wall(27, 17, "brick_y"), on_wall(30, -17, "brick_r", twist=8)]
    a = lc.shot("fl_2a.png", files, items(0, fitted=(), bricks=in_scoop(0) + path + some + slide) + mid + [("scoop", Tr(0, 0, -FLOOR) @ M_scoop(DUMP))],
                cam=at(t, (0.62, 1.0, 0.17), 1330), target=t, fov=24, size=(1040, 440), **kw)
    st = {k: tuple(v) for k, v in R["stand_rake"].items()}; rk = [r for r in R["rake"] if r[0] == "rake"][0]; st["front left"] = tuple(rk[3]); sx, sy = R["rake_shift"][1:3]
    cx = rk[1] - 9.5 - 11.4 * math.tan(math.radians(max(0, rk[3][1] + 45 - rk[3][2]))); by = rake_y(cx) - 6; t = (135, 14, 42)
    b = lc.shot("fl_2b.png", files, items(0, legs=st, dx=(sx, sy, 0), bricks=some + [("brick_r", on_floor @ Tr(cx, by, 0) @ Rz(90 + RAKE_TH))] + in_scoop(0)[1:2]), cam=at(t, (0.62, -0.72, 0.42), 560), target=t, fov=24, size=(520, 336), **kw)
    t = (46, 0, 122)
    c_ = lc.shot("fl_2c.png", files, items(DUMP, fitted=(), bricks=some + slide), cam=at(t, (-0.60, 0.62, 0.62), 640), target=t, fov=24, size=(520, 336), **kw)
    im = Image.new("RGB", (1040, 780), "#ffffff")
    im.paste(lab(b, "1  a leg rakes the brick in"), (0, 0)); im.paste(lab(c_, "2  the scoop tips it into the basket"), (522, 0)); im.paste(lab(a, "The scoop's path: one servo, 0 to 152 deg, all four feet down"), (0, 340)); r2 = os.path.join(TMP, "fl_2.png"); im.save(r2)
    # 3 swap
    ss = R["swap_shift"]; ls = {k: v for k, v in stand(ss[1:3]).items()}
    q = R["swing"][3]; l1 = dict(ls, **{"front left": (q[1], AL_D, 90 + AL_D)}); lf = R["lift"][14]; l2 = dict(ls, **{"front left": (TH_D, lf[1], lf[2])})
    t = (48, 78, 58); P3 = dict(cam=at(t, (-0.75, 1.0, 0.40), 420), target=t, fov=24, size=(520, 780))
    a = lc.shot("fl_3a.png", files, items(CARRY, legs=l1, fitted=(), dx=(ss[1], ss[2], 0), bricks=some), **P3, **kw)
    b = lc.shot("fl_3b.png", files, items(CARRY, legs=l2, fitted=("front left",), dx=(ss[1], ss[2], 0), bricks=some), **P3, **kw)
    im = Image.new("RGB", (1040, 780), "#ffffff"); im.paste(lab(a, "1  hip swings the rail in"), (0, 0)); im.paste(lab(b, "2  thigh lifts the tool out"), (522, 0)); r3 = os.path.join(TMP, "fl_3.png"); im.save(r3)
    # 4 pulled apart
    P = Tr(0, 0, -FLOOR); m = sk.leg_mats(*DRAWN); D = dict(coxa=np.eye(4), thigh=sk.M_thigh(A0), shin=sk.M_shin(A0, PSI0)); S = P @ MIRY
    out = lambda g_, dx, dz: S @ m["coxa"] @ Tr(dx, 0, dz) @ D[g_]
    ap = [(n, P) for n in ("tub", "board", "board2", "pillars")] + [("deck", P @ Tr(0, 0, 34)), ("basket", P @ Tr(0, 0, 78))] + [(n, P @ smat(k) @ m["fixed"]) for k in SIDE for n in GROUPS["fixed"]]
    ap += [("bracket", P @ Tr(34, 0, 4)), ("lservo", P @ Tr(58, 0, 34)), ("camera", P @ Tr(78, 0, 4)), ("scoop", P @ Tr(80, 0, 0) @ M_scoop(0)), ("dock", P @ Tr(0, 34, 0)), ("dock", P @ Tr(-120, -70, 62) @ MIRY)]
    ap += [(n, P @ Tr(24, 62, 8) @ M_dock()) for n in TOOL["front left"]] + [(n, P @ Tr(-120, -70, 62) @ MIRY @ Tr(0, 52, 8) @ M_dock()) for n in TOOL["front right"]]
    ap += [("coxa", out("coxa", 44, 0)), ("knee", out("coxa", 44, 40)), ("horn_knee", out("coxa", 44, 40)), ("link", out("thigh", 96, 40)), ("foot", out("thigh", 96, 78)), ("horn_foot", out("thigh", 96, 78)),
           ("shin", out("shin", 142, 28)), ("rail_shin", out("shin", 142, 28)), ("boot", out("shin", 142, 6))]
    t = (72, -22, 78)
    r4_ = lc.shot("fl_4.png", files, ap, cam=at(t, (0.72, 0.62, 0.52), 1330), target=t, fov=24, **kw)
    hi, lo = N["hi"], N["lo"]
    lc.sheet(os.path.join(HERE, f"{SLUG}.png"), "Round 4: front loader. A scoop on the nose lifts bricks over the front into the basket on top",
             [f"Scoop on one micro servo, about {N['nb']} bricks a load, four feet on the floor. Basket {N['bk']['ml']} ml, {N['bk']['bricks']} loose 2x4 bricks to the rim (the scoop itself can fill {fill().split(' ml, ')[1].split(' ')[0]}), emptied by hand. Robot about {N['m0']:.0f} g without battery.",
              f"Standing {hi[0]-lo[0]:.0f} x {hi[1]-lo[1]:.0f} x {hi[2]:.0f} mm, {N['hi1'][2]:.0f} high with the scoop up. Each front leg fetches its own tool; changing tool type is by hand. Brick friction assumed 0.4, nothing built or tested."],
             [(r1, "The robot carrying bricks, blade fitted on the front left leg\nHere it stands on the blade's rubber edge. The brush is parked on the right flank."),
              (r2, "Floor to basket\nThe scoop's back wall leans forward, so bricks stay in until its edge is over the basket."),
              (r3, "The front left leg takes the blade from its dock\nThe rail is an arc round the hip axis: turning the hip alone slides it home. Latch not drawn."),
              (r4_, "Pulled apart\nTub, lid, basket; loader bracket, micro servo, camera, scoop; two docks and tools; one leg.")],
             [("tub, lid", C["tub"]), ("hip bracket", C["coxa"]), ("thigh", C["link"]), ("shin", C["shin"]), ("tool rail", C["rail_shin"]), ("scoop", C["scoop"]), ("loader bracket", C["bracket"]), ("basket", C["basket"]),
              ("tool docks", C["dock"]), ("blade, brush", C["blade"]), ("servos", C["hip"]), ("micro servo", C["lservo"]), ("boards", C["board"])], cols=2)
    print("sheet written")

if __name__ == "__main__":
    s, files, info, pts = setup()
    R = analysis(s, info, pts)
    N = report(s, info, pts, R)
    if "check" not in sys.argv:
        render(s, files, info, pts, R, N, int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 48)
