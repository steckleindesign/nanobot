"""Round-3 variant "stack_leg_rod" (2026-12-23): THE LIGHT LEG, all three servos at the body corner. CONCEPT FOR REVIEW ONLY.

The idea: the foot (ankle) servo leaves the thigh and joins the hip stack, COAXIAL with the knee servo, so everything that
moves below the hip stack is printed links: a thigh, a crank, a pushrod and a shin. Crank length = shin lever length and
rod length = thigh length, and the crank turns on the knee axis, so the four bars are a TRUE PARALLELOGRAM: the ankle servo
sets the shin's angle to the ground 1:1 in every pose (moving the knee alone does not tilt the shin), and the ankle torque
does not depend on the pose. Only the force in the rod and its pins does: F = T / (R sin psi).

Chassis and hip servo: the stock's (sprawl_stacked_knee.py), unchanged. The knee servo lies on the hip servo exactly as stock.

Servo orientations (Hiwonder LX-16A / HX-20L, assumptions as chassis_concept.py):
  hip    flat in the tub pocket, shaft vertical (stock).
  knee   on its side on the hip bracket, shaft level and square to the leg, body pointing INWARD over the hip (stock).
  ankle  on its side BESIDE the knee servo, shaft on the knee servo's axis, body pointing OUTWARD (towards the foot), output
         disc facing the knee servo. Both servos face the same way, 20 mm apart.
Every disc is used and every joint is held on two discs:
  thigh  bolted to the knee servo's output disc (outer face) AND to the ankle servo's idler disc (outer face of the pair): a
         101 mm wide fork round both servos. The ankle idler turns freely, so it is a second bearing for the knee.
  crank  in the 20 mm gap between the servos: bolted to the ankle servo's output disc, centred on the knee servo's idler.
Why the ankle servo points OUTWARD and sits on the leg's BACK side (+y, towards the rear for a front leg): worked out in plan
(numbers in the report). A 101 mm wide pair centred on the hip, or put on the front side, hits the other front leg in the drawn
pose; with its body pointing inward it hits the same-side neighbour. Outward on the back side it fits, mirrored left/right.
The price: the leg's plane (shin, rod, crank) is 26 mm off the hip axis, so the hips are drawn at 24 deg to put the feet on
the 45-degree lines.

Printed parts per leg (5 pieces; coxa, thigh and shin come as left and right hand):
  coxa   stock hip bracket and knee cradle, plus a spacer block between the servos at the inner end and a cradle for the
         ankle servo (floor, end stop, two side walls on its outer half). The crank swings down through the gap between them.
  thigh  -y plate on the knee disc, +y plate on the ankle idler, a top bridge over the gap (above the rod), a box arm on the
         +y side beyond the ankle servo's reach (r > 40 mm), two tines either side of the shin at the ankle pin.
  crank  10.7 mm block between the two discs, 18 mm to the pin; the rod works in a slot between its two cheeks.
  rod    4 mm bar, 56 mm between pins (= the thigh), under the thigh line in the leg's plane.
  shin   14 mm square stick: ring at the ankle pin, a slot for the rod's eye 18 mm lower, TWO standard tool rails (outer face
         and front/inner face), the stock push-on rubber tip.
Pins: M3 screws with nuts, never threaded into plastic: ankle pin, crank pin, rod-to-shin pin.

ASSUMED as stock: case height HC, shaft offset OFF, discs, EVERY screw position in a servo case. New: the crank can be centred
on the knee servo's idler disc by a spigot (assembly order: crank onto the ankle disc first); the ankle cradle is one printed
piece with the hip bracket. Leads are NOT drawn. Tools are PLACEHOLDERS except the baseline leg gripper.

Frames as stock. Leg: x outward, y across the leg, z up, hip axis = z, z = 0 = underside of the hip servo. Thigh frame: knee
axis at the origin, u (= x) along the thigh. Shin frame: ankle axis at the origin, stick along -z; y is the LEG's y (the leg
plane is y = YL). Crank frame: knee axis at the origin, turned like the shin frame. Rod frame: crank pin at the origin, turned
like the thigh frame. Angles as stock: theta hip, alpha thigh above level, psi shin from the thigh's line (under side).
Run: SHELL_TMP=<dir> uv run --with cadquery --with mitsuba --with numpy --with scipy --with pillow python stack_leg_rod.py [spp] [check]
  -> stack_leg_rod.png, step/*.step"""
import sys, os, math, json, hashlib
import numpy as np
import cadquery as cq
from scipy.spatial import ConvexHull
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "sprawl_stacked_knee"))
import sprawl_stacked_knee as sk     # the stock design: chassis, hip bracket, frames, clash helpers. Importing builds nothing
import leg_gripper_concept as lg     # the baseline leg gripper (sk put its folder on the path)
cc, lc = sk.cc, sk.lc
from chassis_concept import box, rbox, zc, yc, xc, dovetail_x, slot_x, RAIL_D, RAIL_F, RAIL_R
from sprawl_stacked_knee import (XK, KZ, FEM, TIB, A0, PSI0, FLOOR, XA0, ZA0, XH, YH, XE, XO, NX, YW, ZF0, DZ0, DZ1, HC, W, L, OFF, c, COL, PY0, PY1,
                                 HY, HG, HR, ARM0, ZT0, ZT1, ZW, TAILX, PW, ROBOT_KG, RATED, NYLON, Rz, Tr, M_thigh, M_shin, mv, tf, boxed, hits,
                                 hull_plate, disc_holes_y, sweep, BODY)
TMP = lc.TMP
SLUG = "stack_leg_rod"

# ---- the servo pair (leg frame y) ----
GAP = 20.0                           # between the knee servo's +y face and the ankle servo's -y face
YA0, YA1 = HY + GAP, HY + GAP + HC   # ankle servo case: 36 .. 68
XA_IN, XA_OUT = XK - OFF, XK + L - OFF                # ankle servo body points OUTWARD: 1 .. 46.2
YC0, YC1 = HY + ARM0 + c, YA0 - ARM0                  # crank: from 0.3 off the knee idler disc to the ankle output disc's face
YL = 26.0                            # the leg's plane: crank slot, rod, shin
QY0, QY1 = YA1 + ARM0, YA1 + ARM0 + 4.0               # thigh's +y plate, on the ankle idler disc
SL = 2.3                             # half width of the rod slots (rod 4 mm)
R = 18.0                             # crank = shin lever (ankle pin -> rod pin, along the shin)
RE = 5.0                             # eye radius round the crank pin and rod pins
LIM_DEG = 20.0                       # design limit: psi 20..160, rod force at most 1 / sin 20 = 2.9 x its least value
FAN = (LIM_DEG - 3.0, 180.0 - LIM_DEG + 3.0)          # the slots are cut for a little more than that
TN0, TN1 = 7.3, 11.3                 # thigh tines, from the leg plane
UB0, UB1, VB0, VB1 = 18.0, 48.0, 3.0, 9.0             # thigh bridge over the gap: beyond the knee servo's 16.5 mm sweep, above the rod
UX0 = 40.0                           # +y box arm: beyond the ankle servo's 36.4 mm sweep and its cradle's 38.3 mm corner
# ---- shin and tool rails (shin frame z: 0 at the ankle, floor at -TIB) ----
RZ0 = -TIB + 17.5                    # both rails start where the stock rail starts (the baseline gripper's place)
RO1, RS1 = -12.0, -18.0              # top of the outer rail; of the side rail (below the tines' reach)
LOCK_O, LOCK_S = (-55.0,), (-47.0,)  # M3 lock screw into a captive nut: one per rail, in the solid lower shin (the rod slot is above).
                                     # A tool on a rail's upper place locks with its own pinch screw, like the baseline gripper's base
FANL = 26.0                          # the rod slots reach this far from the pin: the rod leaves the 14 mm stick within 25 mm at psi 17
ZONE = 22.0                          # length of a standard tool carriage (the baseline gripper's base)
# ---- drawn pose ----
SPLAY = round(45.0 - math.degrees(math.atan2(YL, XA0)))   # hip angle that puts the foot on the 45-degree line from the hip
LEGS = (("front left", 1.0, 1.0), ("front right", 1.0, -1.0), ("rear left", -1.0, 1.0), ("rear right", -1.0, -1.0))
STOCK = dict(overall="279 x 229 x 102", stance="229 x 179", belly=28.1, top=71.6, legtop=102.1, crouch=79.1, tall=51.3, folded="185 x 133 mm, 128 high",
             grams=309, pieces=14, leg_g=48, leg_n=3, hip=(51, 115), knee=(-36, 112), ankle=(-119, 119), tq=3.0, rail=22.0)

# ---------------------------------------------------------------- matrices
def M_crank(alpha, psi):             # crank frame -> leg frame: turned with the shin, on the knee axis
    M = M_shin(alpha, psi).copy()
    M[:3, 3] = (XK, 0.0, KZ)
    return M

def M_rod(alpha, psi):               # rod frame -> leg frame: turned with the thigh, from the crank pin
    M = M_thigh(alpha).copy()
    M[:3, 3] = mv(M_crank(alpha, psi), np.array([[0.0, 0.0, -R]]))[0]
    return M

def foot_pt(alpha, psi):             # bottom of the rubber tip, leg frame
    return mv(M_shin(alpha, psi), np.array([[0.0, YL, -TIB]]))[0]

def rod_dirs(sign):                  # rod direction in the shin / crank frame for psi across the fan: +d at the crank, -d at the shin
    return [(sign * math.sin(math.radians(p)), sign * -math.cos(math.radians(p))) for p in np.linspace(FAN[0], FAN[1], 15)]

def fan(px, pz, dirs, y0, y1, half=3.3, length=FANL, eye=RE + 0.5):
    pts = []
    for dx, dz in dirs:
        for s in (half, -half):
            for t in (0.0, length):
                pts.append((px + dx * t - dz * s, pz + dz * t + dx * s))
    return hull_plate(pts, px, pz, eye, y0, y1)

# ---------------------------------------------------------------- servos and discs
def servo_ankle():                   # leg frame: on its side, shaft on the knee axis, body OUTWARD, output disc on the -y face
    return (box(XA_IN, XA_OUT, YA0, YA1, KZ - W / 2, KZ + W / 2)
            .union(yc(XK, KZ, 6.0, YA0 - HG, YA0)).union(yc(XK, KZ, 6.0, YA1, YA1 + HG)))

def discs_ankle():
    return yc(XK, KZ, HR, YA0 - ARM0, YA0 - HG).union(yc(XK, KZ, HR, YA1 + HG, YA1 + ARM0))

# ---------------------------------------------------------------- printed leg parts
def coxa():                          # leg frame: the stock hip bracket + knee cradle, a spacer between the servos, the ankle cradle
    p = sk.coxa()
    p = p.union(box(TAILX, -8.0, PW - 1.0, YA0 + 3.0, ZT0, ZT1))          # floor across the gap at the inner end (the crank stays at x > -11)
    p = p.union(box(TAILX, TAILX + 6.0, PW - 1.0, YA0 - c, ZT1, ZW))       # spacer wall between the two servos at the inner end
    p = p.union(box(TAILX, XA_IN - c, YC1, YA0 - c, ZT1, ZW))              # ... carried on to the ankle servo's end stop
    p = p.union(box(-8.0, XA_OUT + c, YC1, YA1 + c + 3.0, ZT0, ZT1))       # ankle cradle floor (no wall at the outer end: the thigh's arm passes)
    p = p.union(box(XA_IN - c - 3.0, XA_IN - c, YA0 - c, YA1 + c, ZT1, ZW))  # end stop
    p = p.cut(rbox(XA_IN + 6.0, XA_OUT - 6.0, YA0 + 6.0, YA1 - 6.0, ZT0 - 1, ZT1 + 1, 4.0))   # window in the cradle floor
    for y0, y1 in ((YA0 - c - 3.0, YA0 - c), (YA1 + c, YA1 + c + 3.0)):
        p = p.union(box(XK + HR + 0.5, XA_OUT + c, y0, y1, ZT1, ZW))       # side walls on the outer half (the discs turn inside r = 10)
    for x in (XK + 18.0, XK + 30.0):                                       # ASSUMED: screws through the walls into the ankle servo's case
        p = p.cut(yc(x, KZ - 4.0, 1.15, YA0 - c - 4.0, YA1 + c + 4.0))
    p = p.cut(box(TAILX - 1, TAILX + 4, YA0 + 4.0, YA0 + 14.0, KZ - 3.0, ZW + 1))   # PLACEHOLDER: notch for the ankle servo's lead
    return p

def thigh():                         # thigh frame
    t = hull_plate([(44.0, -8.0), (44.0, 10.0)], 0, 0, 11.0, -PY1, -PY0)                 # -y plate on the knee servo's output disc
    t = t.union(hull_plate([(UB1, -9.0), (UB1, 11.0)], 0, 0, 11.0, QY0, QY1))           # +y plate on the ankle servo's idler disc
    t = t.union(box(UB0, UB1, -PY1, YC1 - 0.3, VB0, VB1))                                # bridge over the gap, above the rod (clear of the ankle cradle's wall)
    t = t.union(box(UX0, UB1, YA0 - 1.0, QY1, VB0, VB1))                                 # box arm to the +y plate: top
    t = t.union(box(UX0, UB1, YL + TN0, QY1, -VB1, -VB0))                                # ... and bottom (the shin stays at y < YL + 7)
    for y0, y1 in ((YL - TN1, YL - TN0), (YL + TN0, YL + TN1)):
        t = t.union(hull_plate([(UX0, -7.0), (UX0, 7.0)], FEM, 0, 7.0, y0, y1))          # tines either side of the shin
    for u0, u1, y0, y1 in ((23.0, 37.0, -18.0, -5.0), (23.0, 37.0, 3.0, 17.0), (24.0, 36.0, 21.0, 31.0)):
        t = t.cut(rbox(u0, u1, y0, y1, VB0 - 1, VB1 + 1, 2.5))                           # lightening windows in the bridge
    t = disc_holes_y(t, 0, 0, -PY1 - 1, -PY0 + 1)
    t = disc_holes_y(t, 0, 0, QY0 - 1, QY1 + 1)
    return t.cut(yc(FEM, 0, 1.6, YL - TN1 - 1, YL + TN1 + 1))                            # ankle pin, M3

def crank():                         # crank frame: knee axis at the origin, the pin R below
    k = yc(0, 0, 11.0, YC0, YC1).union(box(-5.5, 5.5, YC0, YC1, -R, 0)).union(yc(0, -R, RE, YC0, YC1))
    k = k.cut(fan(0, -R, rod_dirs(1.0), YL - SL, YL + SL))
    k = k.cut(yc(0, -R, 1.6, YC0 - 1, YC1 + 1)).cut(yc(0, 0, 3.0, YC0 - 1, YC0 + 3.0))   # pin; spigot seat on the knee idler (placeholder)
    for j in range(4):                                                     # four screws into the ankle servo's output disc
        a = math.radians(45 + 90 * j)
        k = k.cut(yc(7 * math.cos(a), 7 * math.sin(a), 1.15, YC0 - 1, YC1 + 1))
    return k

def rod():                           # rod frame: crank pin at the origin, shin pin at (FEM, 0)
    r = box(0, FEM, YL - 2.0, YL + 2.0, -3.0, 3.0).union(yc(0, 0, RE, YL - 2.0, YL + 2.0)).union(yc(FEM, 0, RE, YL - 2.0, YL + 2.0))
    return r.cut(yc(0, 0, 1.6, YL - 3, YL + 3)).cut(yc(FEM, 0, 1.6, YL - 3, YL + 3))

def rail_outer():                    # shin frame: standard dovetail on the outer face
    return dovetail_x(COL, YL, RZ0, RO1)

def rail_side():                     # shin frame: standard dovetail on the -y face (forward and inward on a front leg)
    return dovetail_x(0, 0, RZ0, RS1).rotate((0, 0, 0), (0, 0, 1), -90).translate((0, YL - COL, 0))

def shin():                          # shin frame
    s = box(-COL, COL, YL - COL, YL + COL, -TIB + 16.0, 0).union(yc(0, 0, COL, YL - COL, YL + COL))
    s = s.union(zc(0, YL, 5.5, -TIB + 6.0, -TIB + 16.0))                   # pin for the push-on rubber tip (stock)
    s = s.cut(fan(0, -R, rod_dirs(-1.0), YL - SL, YL + SL))                # slot for the rod's eye
    s = s.cut(yc(0, 0, 1.6, YL - COL - 1, YL + COL + 1)).cut(yc(0, -R, 1.6, YL - COL - 1, YL + COL + 1))
    for z in LOCK_O:                                                       # outer rail locks: M3 along x, nut slides in from the +y face
        s = s.cut(xc(YL, z, 1.7, -2.0, COL + 1)).cut(box(1.5, 4.2, YL - 2.9, YL + COL + 1, z - 2.9, z + 2.9))
    for z in LOCK_S:                                                       # side rail locks: M3 along y, nut slides in from the inner face
        s = s.cut(yc(0, z, 1.7, YL - COL - 1, YL + 2.0)).cut(box(-COL - 1, 2.9, YL - 4.2, YL - 1.5, z - 2.9, z + 2.9))
    return s

def rails():                         # both rails, with their lock holes
    r = rail_outer()
    for z in LOCK_O:
        r = r.cut(xc(YL, z, 1.7, COL - 1, COL + RAIL_D + 1))
    s = rail_side()
    for z in LOCK_S:
        s = s.cut(yc(0, z, 1.7, YL - COL - RAIL_D - 1, YL - COL + 1))
    return r, s

def from_cc(sol):                    # a solid built round the baseline foot -> this shin frame
    return sol.translate((-cc.XA, YL, -TIB - cc.FLOOR))

# ---------------------------------------------------------------- example tools (shin frame)
def hook():                          # EXAMPLE (stock hook), on the outer rail's upper place
    return from_cc(cc.hook()).translate((0, 0, RO1 - (cc.RZ1 - cc.RZ0) - RZ0))

def marker():                        # EXAMPLE, PLACEHOLDER: marker / brush holder on the side rail's upper place
    z0, z1 = RS1 - ZONE + 1.0, RS1                                        # the side rail's upper place: the gripper's base wraps the shin's corner below
    y0 = YL - COL                                                          # side face of the shin
    car = rbox(-10.0, 10.0, y0 - RAIL_D - 4.0, y0 - 0.2, z0, z1, 1.5)
    car = car.cut(slot_x(0, 0, z0 - 1, z1 + 1).rotate((0, 0, 0), (0, 0, 1), -90).translate((0, y0, 0)))
    yp = y0 - RAIL_D - 4.0 - 7.0                                           # pen axis
    clamp = zc(0, yp, 7.5, z0 + 4.0, z1 - 2.0).union(box(-4, 4, yp, y0 - RAIL_D - 3.5, z0 + 4.0, z1 - 2.0)).cut(zc(0, yp, 5.2, z0, z1))
    return car.union(clamp).cut(xc(y0 - RAIL_D - 2.0, (z0 + z1) / 2, 1.7, -11, -6))       # its own pinch screw

def pen():                           # PLACEHOLDER: a 10 mm marker, tip 4 mm off the floor
    yp = YL - COL - RAIL_D - 11.0
    return zc(0, yp, 5.0, -TIB + 9.0, RS1 + 14.0).union(cq.Workplane("XY").circle(2.0).workplane(offset=5.0).circle(5.0).loft().translate((0, yp, -TIB + 4.0)))

# ---------------------------------------------------------------- assembly
GROUPS = dict(fixed=("hip", "horn_hip"), coxa=("coxa", "knee", "horn_knee", "ankle", "horn_ankle"), thigh=("thigh",), crank=("crank",), rod=("rod",),
              shin=("shin", "rail_o", "rail_s", "boot"))
MOVING = ("thigh", "crank", "rod", "shin")
TOOLS_A = ("g_base", "g_servo", "g_palm", "g_finger", "marker", "pen")   # front left: baseline gripper + marker holder
TOOLS_B = ("hook",)                                                    # front right: hook
PRINTED = (("tub", 1), ("deck", 1), ("coxa", 4), ("thigh", 4), ("crank", 4), ("rod", 4), ("shin", 4))
RED, STEEL = "#d6453d", "#8d9095"
COLOURS = dict(cc.COLOURS, board2="#3f7d58", pillars=STEEL, ankle="#24272c", horn_ankle="#c4c7cb", thigh=cc.COLOURS["link"], crank=RED, rod=RED,
               rail_o=cc.COLOURS["rail_shin"], rail_s=cc.COLOURS["rail_shin"], g_base="#7fb2e5", g_servo="#24272c", g_palm="#141416", g_finger="#7fb2e5",
               marker="#7fb2e5", pen="#e9e4d8")
lc.ROUGH.update(pillars=0.15, board2=0.3, horn_ankle=0.15, g_palm=0.5)

def leg_mats(theta, alpha, psi):
    """Front left leg, group -> chassis-coordinate matrix."""
    H = Tr(XH, YH, 0)
    Mc = H @ Rz(theta)
    return dict(fixed=H @ Rz(90.0), coxa=Mc, thigh=Mc @ M_thigh(alpha), crank=Mc @ M_crank(alpha, psi), rod=Mc @ M_rod(alpha, psi), shin=Mc @ M_shin(alpha, psi))

def robot_items(theta=SPLAY, alpha=A0, psi=PSI0, dx=0.0, dz=-FLOOR, tools=False, body=BODY, finger=None):
    P = Tr(dx, 0, dz)
    items = [(n, P) for n in body]
    m = leg_mats(theta, alpha, psi)
    for name, sx, sy in LEGS:
        S = P @ np.diag([sx, sy, 1.0, 1.0])
        for g, names in GROUPS.items():
            if tools and name == "front left" and g == "shin":
                names = tuple(n for n in names if n != "boot") + TOOLS_A
            if tools and name == "front right" and g == "shin":
                names = names + TOOLS_B
            items += [(n, S @ m[g]) for n in names]
    return items

def build():
    ro, rs = rails()
    s = dict(hip=cc.servo_hip(), horn_hip=cc.horns()[0], coxa=coxa(), knee=sk.servo_knee(), horn_knee=sk.discs_y(XK, KZ), ankle=servo_ankle(),
             horn_ankle=discs_ankle(), thigh=thigh(), crank=crank(), rod=rod(), shin=shin(), rail_o=ro, rail_s=rs, boot=from_cc(cc.boot()),
             hook=hook(), marker=marker(), pen=pen(), g_base=from_cc(lg.base()), g_servo=from_cc(lg.servo()), g_palm=from_cc(lg.palm()),
             tub=sk.tub(), rail_nose=sk.rail_nose(), deck=sk.deck(), board=sk.board(sk.BZ), board2=sk.board(sk.B2Z), pillars=sk.pillars())
    a_empty = lg.close_on(lg.palm(), 30, (lg.base(), cc.shin()))           # finger closed on the empty palm (baseline geometry)
    s["g_finger"] = from_cc(lg.finger(a_empty + 25))                       # drawn a little open
    files, info, pts = {}, {}, {}
    for name, sol in s.items():
        vs, ts = sol.val().tessellate(0.03, 0.15)
        V, F = np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts)
        files[name] = os.path.join(TMP, f"slr_{name}.ply")
        lc.write_flat(files[name], V, F)
        cm = sol.val().Center()
        info[name] = (sol.val().Volume(), V.min(0), V.max(0), np.array([cm.x, cm.y, cm.z]))
        pts[name] = V[ConvexHull(V).vertices]
    return s, files, info, pts

def extent(pts, items):
    P = np.vstack([mv(M, pts[n]) for n, M in items])
    return P.min(0), P.max(0)

# ---------------------------------------------------------------- clash checks
PAIRS = tuple((a, b) for i, a in enumerate(("fixed", "coxa", "thigh", "crank", "rod", "shin")) for b in ("fixed", "coxa", "thigh", "crank", "rod", "shin")[i + 1:])

def leg_placed(s, theta, alpha, psi, extra=()):
    m = leg_mats(theta, alpha, psi)
    out = {g: boxed({n: tf(s[n], m[g]) for n in GROUPS[g]}) for g in GROUPS}
    if extra:
        out["shin"].update(boxed({n: tf(s[n], m["shin"]) for n in extra}))
    return out

def pose_hits(s, body, theta, alpha, psi, others=None, only=None, extra=()):
    """What the front left leg touches at this pose: its own other groups, the chassis, and `others` (placed solids)."""
    if not (LIM_DEG - 1e-6 <= psi <= 180.0 - LIM_DEG + 1e-6):
        return ["linkage limit"]
    g = leg_placed(s, theta, alpha, psi, extra)
    out = []
    for a, b in (only or PAIRS):
        out += hits(g[a], g[b])
    if only is None:
        for a in MOVING + ("coxa",):
            out += hits(g[a], body)
            if others:
                out += hits(g[a], others)
    return out

def stance_search(s, body, pts, info, krange, arange, mode):
    """mode 'crouch': smallest overall height standing on the rubber tips with 5 mm under chassis, brackets, thigh and crank
    (1.5 mm under rod and shin), both leg servos at or under their rating. mode 'tall': largest belly height with knee AND ankle
    servo torque at or under half the rating. Grid 1 x 0.5 deg over the clear ranges, best candidates solid-checked."""
    lowfix = min(min(info[n][1][2] for n in BODY), min(info[n][1][2] for n in GROUPS["fixed"] + GROUPS["coxa"]))
    topfix = max(max(info[n][2][2] for n in BODY), max(info[n][2][2] for n in GROUPS["fixed"] + GROUPS["coxa"]))
    Pt, Pc, Pr = pts["thigh"], pts["crank"], pts["rod"]
    Ps = np.vstack([pts[n] for n in ("shin", "rail_o", "rail_s")])
    cands = []
    for al in np.arange(krange[0], krange[1] + 0.01, 1.0):
        zt = mv(M_thigh(al), Pt)[:, 2]
        for ps in np.arange(max(arange[0], LIM_DEG), min(arange[1], 180 - LIM_DEG) + 0.01, 0.5):
            Ms = M_shin(al, ps)
            floor = mv(Ms, pts["boot"])[:, 2].min()
            zc_, zr, zs = mv(M_crank(al, ps), Pc)[:, 2], mv(M_rod(al, ps), Pr)[:, 2], mv(Ms, Ps)[:, 2]
            if min(lowfix, zt.min(), zc_.min()) < floor + 5.0 or min(zs.min(), zr.min()) < floor + 1.5:
                continue
            tk, ta = torques(al, ps)
            fx = foot_pt(al, ps)[0]
            top = max(topfix, zt.max(), zs.max())
            r = dict(alpha=float(al), psi=float(ps), floor=float(floor), h=float(top - floor), belly=float(lowfix - floor), reach=float(fx), tq=float(tk), tqa=float(ta))
            if mode == "crouch" and max(tk, ta) <= RATED and fx > XK:
                cands.append(((round(r["h"] * 2) / 2, round(max(tk, ta), 1)), len(cands), r))
            if mode == "tall" and max(tk, ta) <= RATED / 2 and fx > XK:
                cands.append(((-round(r["belly"] * 2) / 2, round(max(tk, ta), 1)), len(cands), r))
    cands.sort()
    for n, (_, _, r) in enumerate(cands[:40]):
        if not pose_hits(s, body, SPLAY, r["alpha"], r["psi"]):
            r["tried"] = n + 1
            return r
    return None

def torques(alpha, psi, kg=ROBOT_KG / 2):
    """Static servo torques in kg.cm for a vertical load kg on the foot (trot: two feet share the robot): (knee, ankle).
    Parallelogram: the knee servo turns the thigh with the shin's ground angle held, the ankle servo turns the shin's ground angle."""
    a = foot_pt(alpha, psi)
    ank = mv(M_thigh(alpha), np.array([[FEM, 0.0, 0.0]]))[0]
    return kg * abs(ank[0] - XK) / 10.0, kg * abs(a[0] - ank[0]) / 10.0

def fold_search(s, body, pts, krange, arange):
    """Smallest rectangle seen from above, robot resting on its belly, legs posed alike (mirror images), each leg in its own
    quarter of the plan. Grid 5 deg hip x 5 deg knee x 4 deg ankle, then solid check. -> smallest, and lowest within 3 %."""
    Pc = np.vstack([pts[n] for n in GROUPS["coxa"]])
    Ps = np.vstack([pts[n] for n in GROUPS["shin"]])
    th = np.radians(np.arange(-30.0, 181.0, 5.0))
    ct, st = np.cos(th)[:, None], np.sin(th)[:, None]
    cands = []
    als = sorted(set(list(np.arange(math.ceil(krange[0] / 5) * 5, krange[1] + 0.01, 5.0)) + [float(krange[1])]))
    lo, hi = max(arange[0], LIM_DEG), min(arange[1], 180 - LIM_DEG)
    pss = sorted(set(list(np.arange(math.ceil(lo / 4) * 4, hi + 0.01, 4.0)) + [float(lo), float(hi)]))
    for al in als:
        Qt = mv(M_thigh(al), pts["thigh"])
        for ps in pss:
            Q = np.vstack([Pc, Qt, mv(M_crank(al, ps), pts["crank"]), mv(M_rod(al, ps), pts["rod"]), mv(M_shin(al, ps), Ps)])
            if Q[:, 2].min() < ZF0:
                continue
            ztop = max(Q[:, 2].max(), DZ1)
            X = XH + ct * Q[:, 0] - st * Q[:, 1]
            Y = YH + st * Q[:, 0] + ct * Q[:, 1]
            ok = (X.min(1) >= 1.0) & (Y.min(1) >= 1.0)
            for i in np.nonzero(ok)[0]:
                xm, ym = X[i].max(), Y[i].max()
                ln, wd = max(NX + RAIL_D, xm) + max(XE, xm), 2 * max(YH + OFF, ym)
                cands.append((ln * wd, ztop - ZF0, len(cands), dict(theta=float(np.degrees(th[i])), alpha=float(al), psi=float(ps), length=float(ln), width=float(wd), h=float(ztop - ZF0))))
    cands.sort()
    out = []
    for n, (_, _, _, r) in enumerate(cands[:60]):
        if not pose_hits(s, body, r["theta"], r["alpha"], r["psi"]):
            out.append(dict(r, tried=n + 1))
            break
    near = sorted([k for k in cands if k[0] <= 1.03 * out[0]["length"] * out[0]["width"]], key=lambda k: (round(k[1]), k[0]))
    for n, (_, _, _, r) in enumerate(near[:60]):
        if not pose_hits(s, body, r["theta"], r["alpha"], r["psi"]):
            out.append(dict(r, tried=n + 1))
            break
    return out

def reach_search(s, body, krange, arange):
    """Farthest the foot tip gets from the hip axis (plan distance, any clear pose), and the highest point a front foot tip
    reaches with the hip at the drawn angle and the other three feet down (geometry only; grid 2 x 2 deg, solid check)."""
    far, high = [], []
    for al in np.arange(krange[0], krange[1] + 0.01, 2.0):
        for ps in np.arange(max(arange[0], LIM_DEG), min(arange[1], 180 - LIM_DEG) + 0.01, 2.0):
            p = foot_pt(al, ps)
            far.append((-math.hypot(p[0], p[1]), len(far), float(al), float(ps)))
            high.append((-p[2], len(high), float(al), float(ps)))
    out = []
    for lst in (sorted(far), sorted(high)):
        for n, (v, _, al, ps) in enumerate(lst[:80]):
            if not pose_hits(s, body, SPLAY, al, ps):
                out.append(dict(v=-v, alpha=al, psi=ps, tried=n + 1))
                break
        else:
            out.append(None)
    return out

def own_moments(info, alpha, psi, names, mats, rigid=False):
    """kg.cm of the parts' own weight about the knee and the ankle servo, by virtual work (shin ground angle held / thigh held)."""
    def pe(al, ps):
        M = mats(al, ps)
        return sum((cc.SERVO_G / 1000 if n == "foot" else info[n][0] / 1e6 * NYLON) * mv(M[g], info[n][3][None, :])[0, 2] for g, n in names) / 10.0
    e = 0.05
    k = (pe(alpha + e, psi + (0 if rigid else e)) - pe(alpha - e, psi - (0 if rigid else e))) / math.radians(2 * e)   # knee: psi follows (ground angle held); rigid: stock leg
    a = (pe(alpha, psi - e) - pe(alpha, psi + e)) / math.radians(2 * e)            # ankle: shin turns about the ankle
    return abs(k), abs(a)

def lid_space(pts, groups, mats, poses, hip):
    """Largest centred rectangle on the lid (the deck over the board bay, 2 XO x 2 YW) that nothing on a leg passes over: every leg
    part that reaches above the lid (DZ1 + 0.5) is swept through the hip range `hip` in 1 deg steps, at every (alpha, psi) in
    `poses`; all four legs by mirror symmetry. The shin is not counted (it can be pointed anywhere)."""
    Q = []
    for al, ps in poses:
        M = mats(al, ps)
        for g, names in groups.items():
            if g not in M or g == "shin":
                continue
            for n in names:
                P = mv(M[g], pts[n])
                if P[:, 2].max() > DZ1 + 0.5:
                    V = P[ConvexHull(P[:, :2]).vertices, :2]
                    for i in range(len(V)):
                        a, b = V[i], V[(i + 1) % len(V)]
                        Q.append(a + (b - a) * np.linspace(0, 1, max(1, int(np.linalg.norm(b - a))), endpoint=False)[:, None])
    Q = np.vstack(Q)
    th = np.radians(np.arange(hip[0], hip[1] + 0.01, 1.0))
    X = np.abs(XH + np.cos(th)[:, None] * Q[:, 0] - np.sin(th)[:, None] * Q[:, 1]).ravel()
    Y = np.abs(YH + np.sin(th)[:, None] * Q[:, 0] + np.cos(th)[:, None] * Q[:, 1]).ravel()
    best = (0.0, 0.0, 0.0)
    for a in np.arange(5.0, XO + 0.01, 0.5):
        m = X < a
        b = min(YW, float(Y[m].min()) if m.any() else YW)
        if 4 * a * b > best[0]:
            best = (4 * a * b, 2 * a, 2 * b)
    return best[1], best[2]

def gripper_check(s):
    """The baseline leg gripper on the outer rail, the marker holder on the side rail: their parts against this leg, drawn pose,
    finger swept from closed to stowed."""
    m = dict(coxa=np.eye(4), thigh=M_thigh(A0), crank=M_crank(A0, PSI0), rod=M_rod(A0, PSI0), shin=M_shin(A0, PSI0))
    leg = {n: tf(s[n], m[g]) for g in m for n in GROUPS[g] if n != "boot"}
    Ms = m["shin"]
    tools = {n: tf(s[n], Ms) for n in ("g_base", "g_servo", "g_palm", "marker", "pen")}
    D = Tr(cc.XA - XA0, -YL, cc.FLOOR - FLOOR)                             # this leg -> the baseline gripper's own frame
    a_empty = lg.close_on(lg.palm(), 30, (lg.base(), tf(s["shin"], D @ Ms)))
    bad = hits(boxed(tools), boxed(leg), skip=({"g_palm", "shin"},))
    bad += hits(boxed({k: v for k, v in tools.items() if k.startswith("g_")}), boxed({k: v for k, v in tools.items() if not k.startswith("g_")}))
    mine = boxed(dict(leg, marker=tools["marker"], pen=tools["pen"]))
    for ang in range(int(a_empty), int(lg.STOW) + 1, 5):
        bad += [f"{h} at {ang}" for h in hits(boxed({"finger": tf(from_cc(lg.finger(ang)), Ms)}), mine)]
    return a_empty, lg.STOW, bad

# ---------------------------------------------------------------- the report
if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 96
    s, files, info, PTS = build()
    body = boxed({n: s[n] for n in BODY})
    a = math.radians(SPLAY)
    fx, fy = XH + XA0 * math.cos(a) - YL * math.sin(a), YH + XA0 * math.sin(a) + YL * math.cos(a)
    lo, hi = extent(PTS, robot_items())
    blo, bhi = extent(PTS, [(n, Tr(0, 0, -FLOOR)) for n in BODY])
    legtop = max(info[n][2][2] for n in GROUPS["coxa"]) - FLOOR
    Md = dict(fixed=Rz(90.0), coxa=np.eye(4), thigh=M_thigh(A0), crank=M_crank(A0, PSI0), rod=M_rod(A0, PSI0), shin=M_shin(A0, PSI0))
    llo, lhi = extent(PTS, [(n, Md[g]) for g in ("coxa",) + MOVING for n in GROUPS[g]])
    print(f"servo pair: knee and ankle servos coaxial, {GAP:.0f} mm apart; leg plane {YL:.0f} mm off the hip axis; thigh fork {QY1 + PY1:.0f} mm wide; crank = shin lever {R:.0f} mm, rod {FEM:.0f} = thigh")
    print(f"drawn hip angle {SPLAY} deg: puts the foot on the 45-degree line from the hip ({math.degrees(math.atan2(fy - YH, fx - XH)):.1f} deg)")
    print(f"overall standing: {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2]:.0f} mm (length x width x height, no tools; stock {STOCK['overall']})")
    print(f"chassis: {bhi[0] - blo[0]:.0f} x {2 * (YH + OFF):.0f} x {DZ1 - ZF0:.1f} mm (stock, unchanged)")
    print(f"stance: {2 * fx:.0f} x {2 * fy:.0f} mm (feet apart, length x width; stock {STOCK['stance']})")
    print(f"belly: {ZF0 - FLOOR:.1f} mm (stock thigh angle and ankle height kept)")
    print(f"body top: {bhi[2]:.1f} mm (deck)")
    print(f"leg top: {legtop:.1f} mm (tops of the knee and ankle servos, side by side at the stock height)")
    print(f"leg height: {lhi[2] - llo[2]:.1f} mm in the drawn pose, floor to the top of the servo pair")
    # --- weights
    g = lambda n: info[n][0] / 1000 * NYLON
    grams, pieces, per_leg = 0.0, 0, 0.0
    for n, k in PRINTED:
        v = g(n) + (g("rail_nose") if n == "tub" else g("rail_o") + g("rail_s") if n == "shin" else 0.0)
        grams += k * v
        pieces += k
        per_leg += v if k == 4 else 0.0
        _, plo, phi, _ = info[n]
        print(f"    {n:6s} {v:5.1f} g (x{k})   {phi[0] - plo[0]:.0f} x {phi[1] - plo[1]:.0f} x {phi[2] - plo[2]:.0f} mm")
    moving = g("thigh") + g("crank") + g("rod") + g("shin") + g("rail_o") + g("rail_s")
    boot_g = info["boot"][0] / 1000 * 1.1
    print(f"printed: {grams:.0f} g solid nylon in {pieces} pieces, whole robot (stock {STOCK['grams']} g in {STOCK['pieces']}); per leg {per_leg:.0f} g in 5 pieces "
          f"(stock {STOCK['leg_g']} g in 3). 12 servos {12 * cc.SERVO_G:.0f} g")
    # --- drawn-pose clashes
    g0 = leg_placed(s, SPLAY, A0, PSI0)
    flat = {n: v for gg in g0.values() for n, v in gg.items()}
    skip = tuple({n, n} for n in flat) + ({"shin", "rail_o"}, {"shin", "rail_s"}, {"shin", "boot"}, {"rail_o", "rail_s"})
    bad = sorted(set("/".join(sorted(h.split("/"))) for h in hits(flat, flat, skip=skip)))
    bad += hits(flat, body) + hits(body, body, skip=tuple({n, n} for n in body) + ({"tub", "rail_nose"},))[::2]
    ms = leg_mats(SPLAY, A0, PSI0)["shin"]
    hk = boxed({"hook": tf(s["hook"], ms)})
    bad += hits(hk, {n: v for n, v in flat.items() if n != "rail_o"}) + hits(hk, body)
    print("clashes in the drawn pose (one leg pair by pair, leg against chassis and boards, chassis parts, example hook):", bad if bad else "none")
    if "quick" in sys.argv:
        raise SystemExit
    # --- slow part: ranges, stances, fold, reach (cached for renders)
    key = hashlib.md5(open(os.path.abspath(__file__)).read().split("# ---------------------------------------------------------------- the report")[0].encode()).hexdigest()
    cache = os.path.join(TMP, "slr_analysis.json")
    RS = json.load(open(cache)) if os.path.exists(cache) and "check" not in sys.argv else {}
    if RS.get("key") != key:
        fr = {f"front right {n}": v[0].mirror("XZ") for n, v in flat.items()}
        rl = {f"rear left {n}": v[0].mirror("YZ") for n, v in flat.items()}
        others = boxed(dict(fr, **rl))
        RS = dict(key=key)
        RS["hip"] = sweep(lambda t: pose_hits(s, body, t, A0, PSI0, others), SPLAY)
        RS["knee"] = sweep(lambda x: pose_hits(s, body, SPLAY, x, 90.0), A0)
        RS["ankle"] = sweep(lambda x: pose_hits(s, body, SPLAY, 20.0, x, only=(("thigh", "shin"), ("thigh", "rod"), ("thigh", "crank"), ("crank", "rod"),
                                                                                 ("rod", "shin"), ("coxa", "crank"), ("coxa", "rod"), ("coxa", "shin"))), 90.0, span=200)
        RS["ankle_drawn"] = sweep(lambda x: pose_hits(s, body, SPLAY, A0, x), PSI0, span=200)
        kr, ar = RS["knee"][:2], RS["ankle"][:2]
        RS["crouch"] = stance_search(s, body, PTS, info, kr, ar, "crouch")
        RS["tall"] = stance_search(s, body, PTS, info, kr, ar, "tall")
        RS["fold"] = fold_search(s, body, PTS, kr, ar)
        RS["reach"] = reach_search(s, body, kr, ar)
        ga, gs, gbad = gripper_check(s)
        RS["gripper"] = [float(ga), float(gs), gbad]
        json.dump(RS, open(cache, "w"), default=float)
    h0, h1, hs0, hs1 = RS["hip"]
    k0, k1, ks0, ks1 = RS["knee"]
    j0, j1, js0, js1 = RS["ankle"]
    d0, d1, ds0, ds1 = RS["ankle_drawn"]
    cr, tl, (fmin, fo) = RS["crouch"], RS["tall"], RS["fold"]
    rfar, rhigh = RS["reach"]
    print(f"hip swing: {SPLAY - h0:.0f} deg forward and {h1 - SPLAY:.0f} deg backward of the drawn pose for a front leg (theta {h0:+.0f} to {h1:+.0f}; "
          f"stock {STOCK['hip'][0]} / {STOCK['hip'][1]} from 45, i.e. theta -6 to +160)")
    print(f"    stops forward on {', '.join(hs0) or 'nothing'}; backward on {', '.join(hs1) or 'nothing'}")
    print(f"knee range: {k0:+.0f} to {k1:+.0f} deg from level = {k1 - k0:.0f} deg (shin held square to the thigh; stock {STOCK['knee'][0]}..{STOCK['knee'][1]})")
    print(f"    stops below on {', '.join(ks0) or 'nothing'}; above on {', '.join(ks1) or 'nothing'}")
    sj = lambda p: 1 / math.sin(math.radians(p))
    print(f"ankle range: psi {j0:.0f} to {j1:.0f} deg from straight on = {j1 - j0:.0f} deg (stock -119..+119 = 238). Stops: {', '.join(js0) or 'nothing'} / {', '.join(js1) or 'nothing'}. "
          f"With the thigh at the drawn angle: {d0:.0f} to {d1:.0f} ({', '.join(ds0) or 'nothing'} / {', '.join(ds1) or 'nothing'})")
    print(f"    ankle torque: the same in every pose, 1:1 with the ankle servo (true parallelogram): up to {RATED:.0f} kg.cm at the shin anywhere in the range. "
          f"Rod and pin force T / (R sin psi): {RATED * 9.81 / (R / 10):.0f} N at psi 90, x{sj(max(j0, LIM_DEG)):.1f} = {RATED * 9.81 / (R / 10) * sj(max(j0, LIM_DEG)):.0f} N at the range ends")
    tk, ta = torques(A0, PSI0)
    print(f"knee torque: {tk:.1f} kg.cm standing in a trot (two feet down, {ROBOT_KG} kg) against {RATED:.0f}; ankle servo {ta:.1f} (shin vertical). "
          f"The knee servo now carries only the thigh's span; the ankle servo carries the shin's")
    print(f"lowest crouch: {cr['h']:.1f} mm overall on its four rubber tips, 5 mm under belly, brackets, thigh and crank; thigh {cr['alpha']:+.0f} deg, psi {cr['psi']:.1f}, "
          f"feet {cr['reach']:.0f} mm out, knee {cr['tq']:.1f} / ankle {cr['tqa']:.1f} kg.cm in a trot. Grid 1 x 0.5 deg, solid check on the winner (candidate {cr['tried']})")
    print(f"tallest stand: belly {tl['belly']:.1f} mm, {tl['h']:.0f} mm overall; thigh {tl['alpha']:+.0f}, psi {tl['psi']:.1f}, knee {tl['tq']:.1f} / ankle {tl['tqa']:.1f} kg.cm "
          f"(limit {RATED / 2:.1f} on both; candidate {tl['tried']})")
    print(f"folded: {fo['length']:.0f} x {fo['width']:.0f} mm seen from above, {fo['h']:.0f} mm high, resting on the belly; hips {fo['theta']:+.0f}, thighs {fo['alpha']:+.0f}, psi {fo['psi']:+.0f} "
          f"(stock {STOCK['folded']}). Smallest rectangle {fmin['length']:.0f} x {fmin['width']:.0f}, {fmin['h']:.0f} high. Grid 5 x 5 x 4 deg, solid check")
    print(f"reach: foot tip up to {rfar['v']:.0f} mm from the hip axis in plan (thigh {rfar['alpha']:+.0f}, psi {rfar['psi']:.0f}); a front foot tip touches {rhigh['v'] - FLOOR:.0f} mm "
          f"above the floor (thigh {rhigh['alpha']:+.0f}, psi {rhigh['psi']:.0f}, hip at {SPLAY}), geometry only, solid check")
    # --- payload, leg stretched level: thigh level, shin as straight as the linkage allows
    ps_st = max(j0, LIM_DEG)
    tip = foot_pt(0.0, ps_st)
    ank = mv(M_thigh(0.0), np.array([[FEM, 0.0, 0.0]]))[0]
    mats_me = lambda al, ps: dict(thigh=M_thigh(al), crank=M_crank(al, ps), rod=M_rod(al, ps), shin=M_shin(al, ps))
    ok_, oa_ = own_moments(info, 0.0, ps_st, [("thigh", "thigh"), ("crank", "crank"), ("rod", "rod"), ("shin", "shin"), ("shin", "rail_o"), ("shin", "rail_s"), ("shin", "boot")], mats_me)
    pk = (RATED / 2 - ok_) / ((tip[0] - XK) / 10)
    pa = (RATED / 2 - oa_) / ((tip[0] - ank[0]) / 10)
    sinfo = {}
    for n, sol in (("link", sk.link()), ("shin_s", sk.shin()), ("rail_s_s", sk.rail_shin()), ("boot_s", sk.from_cc_shin(cc.boot()))):
        cm = sol.val().Center()
        sinfo[n] = (sol.val().Volume(), None, None, np.array([cm.x, cm.y, cm.z]))
    fc = sk.servo_foot().val().Center()
    sinfo["foot"] = (0, None, None, np.array([fc.x, fc.y, fc.z]))
    st_tip = mv(M_shin(0.0, 0.0), np.array([[0.0, 0.0, -TIB]]))[0]
    sok, _ = own_moments(sinfo, 0.0, 0.0, [("thigh", "link"), ("thigh", "foot"), ("shin", "shin_s"), ("shin", "rail_s_s"), ("shin", "boot_s")],
                         lambda al, ps: dict(thigh=M_thigh(al), shin=M_shin(al, ps)), rigid=True)
    spay = (RATED / 2 - sok) / ((st_tip[0] - XK) / 10)
    print(f"payload: {min(pk, pa):.2f} kg at the foot tip, leg stretched level (thigh level, psi {ps_st:.0f}: the parallelogram cannot straighten), weakest joint "
          f"{'knee' if pk < pa else 'ankle'} at half rating (knee allows {pk:.2f}, ankle {pa:.2f}; own weight {ok_:.2f} / {oa_:.2f} kg.cm). "
          f"Stock, same sum: {spay:.2f} kg (knee, own weight {sok:.2f} kg.cm incl. the foot servo)")
    # --- moving leg below the hip stack
    stock_moving = sum(sinfo[n][0] for n in ("link", "shin_s", "rail_s_s")) / 1000 * NYLON
    print(f"moving leg below the hip stack: {moving:.1f} g printed (thigh {g('thigh'):.1f}, crank {g('crank'):.1f}, rod {g('rod'):.1f}, shin with rails {g('shin') + g('rail_o') + g('rail_s'):.1f}) "
          f"+ rubber tip ~{boot_g:.0f} g + 3 M3 pins. Stock: {stock_moving:.1f} g printed + the {cc.SERVO_G:.0f} g foot servo = {stock_moving + cc.SERVO_G:.0f} g")
    ga, gs, gbad = RS["gripper"]
    print(f"gripper: {'yes, unchanged' if not gbad else 'no: ' + ', '.join(gbad)} (baseline base, micro servo, palm tip and finger {ga:.0f} to {gs:.0f} deg on the outer rail, "
          f"with the marker holder on the side rail at the same time, drawn pose)")
    print(f"tool mount: (1) outer face, standard dovetail {RO1 - RZ0:.0f} mm usable ({RZ0 + TIB:.1f} to {RO1 + TIB:.0f} mm above the floor; stock rail {STOCK['rail']:.0f}); "
          f"(2) forward/inner face (towards the centre line), same dovetail, {RS1 - RZ0:.0f} mm usable. Tools slide on from the foot end (tip off), "
          f"lower place: one M3 lock screw into a captive nut in the shin; upper place: the tool's own pinch screw. A leg carries {int((RO1 - RZ0) // ZONE) + int((RS1 - RZ0) // ZONE)} standard 22 mm tools at once "
          f"(2 per rail), or the baseline gripper (outer rail, its palm is the foot) plus 1-2 on the side rail. Drawn: gripper + marker holder (front left), hook (front right)")
    print(f"per leg: {per_leg:.0f} g printed, 5 pieces (coxa, thigh, crank, rod, shin; coxa, thigh and shin left and right hand), 3 pin joints (M3 + nut: ankle, crank pin, rod pin), "
          f"about 31 screws (8 hip disc, 8 thigh to two discs, 4 crank to the ankle disc, 8 into servo cases, 3 pins), no extra servo, no bought part beyond the stock rubber tip")
    # --- lid space: this leg and stock, same sum
    kr, ar = RS["knee"][:2], RS["ankle"][:2]
    drawn = [(A0, PSI0)]
    anyk = [(al, ps) for al in np.arange(kr[0], kr[1] + 0.1, 10.0) for ps in (max(ar[0], LIM_DEG), 90.0, min(ar[1], 180 - LIM_DEG))]
    walk = [(al, ps) for al in np.arange(max(kr[0], -40.0), 30.1, 10.0) for ps in (60.0, 90.0, 120.0)]
    mats_all = lambda al, ps: dict(coxa=np.eye(4), thigh=M_thigh(al), crank=M_crank(al, ps), rod=M_rod(al, ps), shin=M_shin(al, ps))
    L_d = lid_space(PTS, GROUPS, mats_all, drawn, (h0, h1))
    L_k = lid_space(PTS, GROUPS, mats_all, anyk, (h0, h1))
    L_w = lid_space(PTS, GROUPS, mats_all, walk, (h0, h1))
    sp = {}
    for n, sol in (("coxa", sk.coxa()), ("knee", sk.servo_knee()), ("horn_knee", sk.discs_y(XK, KZ)), ("link", sk.link()), ("foot", sk.servo_foot()), ("horn_foot", sk.discs_y(FEM, 0))):
        V = np.array([[v.x, v.y, v.z] for v in sol.val().tessellate(0.1, 0.3)[0]])
        sp[n] = V[ConvexHull(V).vertices]
    sgroups = dict(coxa=("coxa", "knee", "horn_knee"), thigh=("link", "foot", "horn_foot"))
    smats = lambda al, ps: dict(coxa=np.eye(4), thigh=M_thigh(al))
    shr = (45 - STOCK["hip"][0], 45 + STOCK["hip"][1])
    S_d = lid_space(sp, sgroups, smats, drawn, shr)
    S_k = lid_space(sp, sgroups, smats, [(al, 90.0) for al in np.arange(STOCK["knee"][0], STOCK["knee"][1] + 0.1, 10.0)], shr)
    S_w = lid_space(sp, sgroups, smats, [(al, 90.0) for al in np.arange(-36.0, 30.1, 10.0)], shr)
    room = legtop - (DZ1 - FLOOR)
    print(f"lid space: {L_d[0]:.0f} x {L_d[1]:.0f} mm clear on the lid through the whole hip swing ({h0:+.0f}..{h1:+.0f}), legs in the drawn posture; {L_w[0]:.0f} x {L_w[1]:.0f} with the thighs "
          f"anywhere from {max(kr[0], -40):.0f} to +30 deg; {L_k[0]:.0f} x {L_k[1]:.0f} with the knee anywhere in its range. {room:.1f} mm of height above the lid below the leg top. "
          f"Stock, same sums over its own hip swing: {S_d[0]:.0f} x {S_d[1]:.0f}, {S_w[0]:.0f} x {S_w[1]:.0f}, {S_k[0]:.0f} x {S_k[1]:.0f}; same {room:.1f} mm of height")
    print(f"    the boards: the bay and both boards are untouched; the servo pair stays above the lid (36.5 mm up) like the stock knee servo; the crank swings below lid "
          f"level ({KZ - R - RE:.1f}) only in the gap, outside the chassis in the drawn swing")
    LRS = dict(L_d=L_d, L_w=L_w, L_k=L_k, S_d=S_d, S_w=S_w, S_k=S_k)
    L30 = S30 = None
    for sw in (30, 45, 60):
        Lr = lid_space(PTS, GROUPS, mats_all, walk, (max(h0, SPLAY - sw), SPLAY + sw))
        Sr = lid_space(sp, sgroups, smats, [(al, 90.0) for al in np.arange(-36.0, 30.1, 10.0)], (45 - sw, 45 + sw))
        if sw == 30:
            L30, S30 = Lr, Sr
        print(f"    hips kept within +-{sw} deg of the drawn pose (thighs -40..+30): {Lr[0]:.0f} x {Lr[1]:.0f} mm; stock within +-{sw} of its drawn pose: {Sr[0]:.0f} x {Sr[1]:.0f}")
    for back in (60, 75, 90):
        Lr = lid_space(PTS, GROUPS, mats_all, drawn, (h0, SPLAY + back))
        print(f"    full forward swing, back swing limited to {back} deg, drawn posture: {Lr[0]:.0f} x {Lr[1]:.0f} mm")
    print("against stock:")
    for line in (f"  better: moving leg below the hip stack {moving:.0f} g printed instead of {stock_moving + cc.SERVO_G:.0f} g (no servo on the thigh)",
                 f"  better: shin tool rails {RO1 - RZ0:.0f} + {RS1 - RZ0:.0f} mm on two faces instead of one 22 mm rail",
                 f"  better: ankle torque 1:1 in every pose and the knee servo relieved of the shin's span; both joints held on two discs",
                 f"  better: payload {min(pk, pa):.2f} kg against {spay:.2f}" if min(pk, pa) > spay else f"  worse: payload {min(pk, pa):.2f} kg against {spay:.2f}",
                 f"  worse: ankle range {j1 - j0:.0f} deg instead of 238 (dead points of the parallelogram), rod force up to x{sj(max(j0, LIM_DEG)):.1f}",
                 f"  worse: hip swing {SPLAY - h0:.0f} / {h1 - SPLAY:.0f} instead of 51 / 115",
                 f"  worse: lid space {L_d[0]:.0f} x {L_d[1]:.0f} instead of {S_d[0]:.0f} x {S_d[1]:.0f} (drawn posture, full swing)",
                 f"  worse: overall {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} instead of 279 x 229; folded {fo['length']:.0f} x {fo['width']:.0f} x {fo['h']:.0f} instead of 185 x 133 x 128",
                 f"  worse: 5 printed pieces and 3 pin joints per leg instead of 3 and none; left and right hand coxa, thigh and shin",
                 f"  same: leg top {legtop:.1f}, belly {ZF0 - FLOOR:.1f}, 12 servos"):
        print(line)
    if "check" in sys.argv:
        raise SystemExit
    # ---------------------------------------------------------------- STEP files and the sheet
    os.makedirs(os.path.join(HERE, "step"), exist_ok=True)
    ro, rsd = s["rail_o"], s["rail_s"]
    for n, _ in PRINTED:
        sol = s[n].union(ro).union(rsd) if n == "shin" else s[n].union(s["rail_nose"]) if n == "tub" else s[n]
        cq.exporters.export(sol, os.path.join(HERE, "step", f"{SLUG}_{n}_left.step" if n in ("coxa", "thigh", "shin") else f"{SLUG}_{n}.step"))
    for n, sol in (("hook", s["hook"]), ("marker_holder", s["marker"])):
        cq.exporters.export(sol, os.path.join(HERE, "step", f"{SLUG}_tool_{n}.step"))

    def at(target, d, dist):
        d = np.asarray(d, float)
        return tuple(np.asarray(target, float) + dist * d / np.linalg.norm(d))
    from PIL import Image
    # 1: whole robot, tools on both front legs
    t = (10, 0, 44)
    r1 = lc.shot("slr_r1.png", files, robot_items(tools=True), cam=at(t, (0.74, 0.50, 0.50), 1150), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    # 2: side: standing and lowest crouch; below: tallest stand and folded from above
    DS, DC = -170.0, 160.0
    two = robot_items(dx=DS) + robot_items(alpha=cr["alpha"], psi=cr["psi"], dx=DC, dz=-cr["floor"])
    t = (0, 0, 50)
    pa_ = lc.shot("slr_r2a.png", files, two, cam=at(t, (0.0, -1.0, 0.16), 1720), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp, size=(1040, 390))
    tall = robot_items(alpha=tl["alpha"], psi=tl["psi"], dz=-tl["floor"])
    t = (0, 0, 62)
    pb_ = lc.shot("slr_r2b.png", files, tall, cam=at(t, (0.0, -1.0, 0.18), 930), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp, size=(520, 390))
    fold = robot_items(theta=fo["theta"], alpha=fo["alpha"], psi=fo["psi"], dz=-ZF0)
    t = (0, 0, 40)
    pc_ = lc.shot("slr_r2c.png", files, fold, cam=at(t, (0.0, -0.12, 1.0), 1060), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp, size=(520, 390))
    im = Image.new("RGB", (1040, 780))
    im.paste(Image.open(pa_).convert("RGB").resize((1040, 390)), (0, 0))
    im.paste(Image.open(pb_).convert("RGB").resize((520, 390)), (0, 390))
    im.paste(Image.open(pc_).convert("RGB").resize((520, 390)), (520, 390))
    r2 = os.path.join(TMP, "slr_r2.png")
    im.save(r2)
    # 3: one leg with its tools: gripper on the outer rail, marker holder on the side rail
    leg = [(n, Md[gg]) for gg in GROUPS for n in GROUPS[gg] if n != "boot"] + [(n, Md["shin"]) for n in TOOLS_A]
    t = (30, 20, 10)
    r3 = lc.shot("slr_r3.png", files, leg, cam=at(t, (0.55, -0.80, 0.42), 640), target=t, fov=24, colours=COLOURS, floor=FLOOR, spp=spp)
    # 4: one leg pulled apart (the front right, square to the view)
    m = leg_mats(SPLAY, A0, PSI0)
    P = Tr(0, 0, -FLOOR)
    Sx = np.diag([1.0, -1.0, 1.0, 1.0])
    out = lambda gg, dx, dy, dz: P @ Sx @ m["coxa"] @ Tr(dx, dy, dz) @ Md[gg]
    apart = [("tub", P), ("rail_nose", P), ("deck", P), ("board", P), ("board2", P), ("pillars", P)]
    for name, sx, sy in LEGS:
        apart += [(n, P @ np.diag([sx, sy, 1.0, 1.0]) @ m["fixed"]) for n in GROUPS["fixed"]]
    apart += [("coxa", out("coxa", 40, 0, 0)), ("knee", out("coxa", 40, 0, 44)), ("horn_knee", out("coxa", 40, 0, 44)), ("ankle", out("coxa", 40, 30, 44)),
              ("horn_ankle", out("coxa", 40, 30, 44)), ("crank", out("crank", 40, 15, 80)), ("thigh", out("thigh", 100, 0, 52)), ("rod", out("rod", 100, 0, 14)),
              ("shin", out("shin", 150, 0, 26)), ("rail_o", out("shin", 150, 0, 26)), ("rail_s", out("shin", 150, 0, 26)), ("boot", out("shin", 150, 0, 4))]
    t = (70, -80, 62)
    r4 = lc.shot("slr_r4.png", files, apart, cam=at(t, (0.50, 0.66, 0.50), 1250), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    lc.sheet(os.path.join(HERE, f"{SLUG}.png"), "Round 3: the light leg. Ankle servo beside the knee servo on the hip, printed parallelogram below",
             [f"Moving leg {moving:.0f} g printed (stock {stock_moving + cc.SERVO_G:.0f} g with its foot servo). Ankle torque 1:1 in every pose, ankle range {j1 - j0:.0f} deg. Shin rails {RO1 - RZ0:.0f} + {RS1 - RZ0:.0f} mm on two faces. "
              f"Standing {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2]:.0f} mm. 5 pieces, 3 pins per leg.",
              f"Cost: {QY1 + PY1:.0f} mm wide servo pair per hip. Hip swing {SPLAY - h0:.0f} / {h1 - SPLAY:.0f} deg (stock 51 / 115). Lid {L_d[0]:.0f} x {L_d[1]:.0f} mm over the full swing (stock {S_d[0]:.0f} x {S_d[1]:.0f}), "
              f"{L30[0]:.0f} x {L30[1]:.0f} within 30 deg (stock {S30[0]:.0f} x {S30[1]:.0f}). Folded {fo['length']:.0f} x {fo['width']:.0f} mm."],
             [(r1, f"Whole robot, review colours, hips at {SPLAY} deg (feet on the 45-degree lines)\nFront left: baseline gripper on the outer rail + marker holder (placeholder) on the side rail. Front right: hook."),
              (r2, f"From the side: standing {hi[2]:.0f} mm (left), lowest crouch {cr['h']:.0f} mm (right)\nBelow: tallest stand, belly {tl['belly']:.0f} mm; folded on the belly, {fo['length']:.0f} x {fo['width']:.0f} mm from above."),
              (r3, "One leg, two tools at once (gripper, marker holder)\nHip: flat, shaft vertical. Knee: on its side, body inward. Ankle: on its side, coaxial, body outward."),
              (r4, "One leg pulled apart\nHip bracket + ankle cradle, knee and ankle servos, crank, thigh, rod, shin with two rails, tip.")],
             [("tub", COLOURS["tub"]), ("deck", COLOURS["deck"]), ("hip bracket + ankle cradle", COLOURS["coxa"]), ("thigh", COLOURS["thigh"]), ("crank and rod", RED),
              ("shin", COLOURS["shin"]), ("tool rails", COLOURS["rail_o"]), ("example tools", COLOURS["hook"]), ("servos", COLOURS["hip"]), ("main board", COLOURS["board"]),
              ("second board", COLOURS["board2"])], cols=2)
    print("sheet written")
