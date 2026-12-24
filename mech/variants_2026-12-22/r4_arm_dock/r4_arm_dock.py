"""Round-4 design "r4_arm_dock" (2026-12-23). CONCEPT FOR REVIEW ONLY, nothing is fitted or ordered.

THE IDEA: the robot carries its tools in a caddy hung on its nose. To change a tool it crouches until the caddy stands
on the floor and comes off its cleat, holds one arm leg still with the shin vertical, and lowers its whole BODY. The
rail on the arm's post slides straight down into a tool. The wrist then turns 28 degrees: that locks the tool on the
post and swings it out of the dock. The body rises and the tool comes with it.

WHY A CADDY ON THE FLOOR. A dock fixed to the chassis gets nothing from body motion, whether the arm's foot is lifted or
PLANTED: the pose of the post relative to the chassis is a function of that arm's own joints and nothing else. A foot
planted while the body rides over it follows exactly the same relative path as a lifted foot (the floor only carries
load). Only a dock that does NOT move with the body sees the body's motion. So the dock stands on the floor, the arm's
four joints stay locked, and the other three planted legs move the body straight down.

Chassis, hip brackets, thighs, fixed shins, rear legs: unchanged from stack_leg_arm / sprawl_stacked_knee.
New printed parts:
  post     as stack_leg_arm, but the back rail (B) is a DOCK RAIL: it stands 1.6 mm further out so the rubber tip passes
           the tool, has a 4 mm tapered lead-in, a stop at the top and a notch for the latch. Rail A is stock (gripper).
  tools    rake, brush, hook, magnet: one common block with the slot, a tongue at the back and a rocker latch on an M2 pin.
  caddy    four docks round the nose. A lip holds each tool's tongue down; a cam on the lip holds the latch open while
           the tool is home. It lifts out only after it has been turned 28 deg, clear of the lip (and so latched).
  carrier  slides on the nose rail (one M3), with an upright cleat that carries the caddy.
  basket   on the lid: narrow between the hip stacks, wider above them. Lifts off by hand.
The gripper on the left arm's rail A stays on (its servo lead cannot be docked); docked tools have no motor.

ASSUMED, on top of the assumptions of the scripts imported: latch spring (3 mm, NOT drawn), joint play, rubber pads under
the caddy (NOT drawn), masses of boards and screws. Leads are not drawn.

Frames: as stack_leg_arm. WORLD: X forward, Y left, Z up from the floor, origin under the standing robot.
Tool frame u: u = away from the post towards the dock's wall (= -x of the post), v = across, h = height above the foot tip.
Dock frame: the same u, v at the post axis; z from the caddy's underside. Tools sit SEAT = 2 mm higher there, so the foot
tip stays 2 mm off the floor. Run: SHELL_TMP=<dir> uv run ... python r4_arm_dock.py [spp] [check]"""
import sys, os, math, json, hashlib
import numpy as np
import cadquery as cq
from scipy.spatial import ConvexHull
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(0, os.path.join(HERE, "..", "stack_leg_arm"))
import r4_common as r4
import stack_leg_arm as sa
sk, cc, lc, lg = sa.sk, sa.cc, sa.lc, sa.lg
from stack_leg_arm import (box, rbox, zc, yc, xc, dovetail_x, RAIL_D, XK, KZ, FEM, TIB, TIBA, A0, PSI0, FLOOR, XH, YH, NX, XE, YW, ZF0, DZ1, COL, Rz, Tr,
                           M_thigh, M_shin, mv, tf, boxed, hits, vol, SPLAY, AF, PSIF, FLIP, I4, RZ0A, RZ1A, ROBOT_KG, RATED, NYLON)
TMP = lc.TMP
SLUG = "r4_arm_dock"
# ---- dock rail on the post (u frame) ----
UB = COL + 1.6                       # rail root; the 8.5 mm rubber tip passes the tool's face
UF = UB + RAIL_D                     # rail face
RH0, RH1, STOP = 17.5, 39.5, 2.0     # rail zone above the tip (as stock), stop at its top
LEAD = 4.0                           # length of the tapered lead-in
G = 0.25                             # slot clearance per side (as slot_x)
# ---- tool block ----
TF, TB, TW = UB + 0.2, 17.3, 10.5    # block face, back, half width
TH0, TH1 = RH0, RH1 - STOP - 0.1         # block heights h
TNG, TA, TR = 3.0, 11.0, 25.0        # tongue: thickness, half angle, outer radius
LU0, LU1, LHP = 17.6, 19.8, 29.0     # rocker latch: inner and outer face, pin height h
DEL = 18.0                           # rocker angle when the dock holds it open
# ---- dock ----
SEAT, PLATE_T = 2.0, 2.5
LIPA, CAMR, LIPR = 13.0, 17.9, 20.4 # lip half angle; its inner radius at the cam and at its ends
WR0, WR1 = 26.0, 28.5                # dock wall radii
TURN = 28.0                          # wrist turn that frees the tongue and locks the latch
RD = 63.7                            # hip axis -> post axis of the arm at a dock (shin vertical)
YD = (16.0, 48.0)                    # docks from the centre line, inner and outer
DY = 22.0                            # body shift to the other side during a swap
HANG = 8.0                           # caddy above the floor, robot standing
B0 = ZF0 - FLOOR                     # belly height of the drawn stance
B_LOW = 10.0                         # belly when the caddy is off its cleat
CLEAT = 9.0
STROKE = RH1 - STOP - RH0 + 2.0      # rail clear above the tool -> home
# ---- basket (chassis frame) ----
KX, KY_ = 32.0, 33.0                 # keel half length, half width (outside)
BX0, BX1, BY = -80.0, 32.0, 40.0     # upper part (outside)
BZ1, BZ2 = 68.0, 84.0                # level where it widens; rim
BT = 1.6
CADDY_C, TOOL_C = "#3d5674", {"rake": "#ef7d32", "brush": "#7fb2e5", "hook": "#6cbf6a", "magnet": "#d46a9a"}
hc = lambda h: h + SEAT              # tip height -> dock height when home

def sector(r0, r1, a0, a1, z0, z1, n=24):
    a = np.radians(np.linspace(a0, a1, n))
    p = [(r1 * math.cos(t), r1 * math.sin(t)) for t in a] + [(r0 * math.cos(t), r0 * math.sin(t)) for t in a[::-1]]
    return cq.Workplane("XY").polyline(p).close().extrude(z1 - z0).translate((0, 0, z0))

def trap(g, z0, z1, g1=None):        # dovetail section grown by g (at z0) .. g1 (at z1)
    P = lambda q: [(UB - max(q, 0) - (0.6 if q > 0 else 0.0), -4.5 - q), (UF + q, -7.0 - q), (UF + q, 7.0 + q), (UB - max(q, 0) - (0.6 if q > 0 else 0.0), 4.5 + q)]
    w = cq.Workplane("XY").polyline(P(g)).close()
    if g1 is None:
        return w.extrude(z1 - z0).translate((0, 0, z0))
    return w.workplane(offset=z1 - z0).polyline(P(g1)).close().loft().translate((0, 0, z0))

# ---- all of these in the u frame, heights h above the tip
def dock_rail():
    r = trap(-1.2, RH0, RH0 + LEAD, 0.0).union(trap(0.0, RH0 + LEAD, RH1))
    r = r.union(box(COL - 1, UB + 0.6, -4.2, 4.2, RH0 + LEAD, RH1)).union(box(COL - 1, UB - 0.6, -3.0, 3.0, RH0, RH0 + LEAD))
    r = r.union(rbox(COL - 1, UF + 1.0, -9.5, 9.5, RH1 - STOP, RH1, 1.5))
    return r.cut(box(UF - 1.6, UF + 2, -2.4, 2.4, LHP + 3.6, LHP + 8.4))          # latch notch

def latch(ang=0.0):
    p = box(LU0, LU1, -2.0, 2.0, TH0 + 3.6, LHP + 7.6).union(box(UF - 1.2, LU0 + 0.5, -1.9, 1.9, LHP + 4.2, LHP + 7.2))
    p = p.union(yc((LU0 + LU1) / 2, LHP, 2.0, -2.0, 2.0)).cut(yc((LU0 + LU1) / 2, LHP, 1.05, -3, 3))
    m = (LU0 + LU1) / 2
    return p.rotate((m, 0, LHP), (m, 1, LHP), ang)                                # + = nose out of the notch, tail in

def fan(sol, r=CAMR - 0.35):         # keep only what still clears the lip when the turned tool rises past it
    return sol.intersect(zc(0, 0, r, 0, 60).union(box(8, TR, -4.2, 4.2, 0, 60)))

def head(kind):
    return fan(head_(kind))

def head_(kind):
    n = box(10.5, 17.0, -6, 6, 14.0, TH0 + 0.5)
    if kind == "rake":
        n = n.union(rbox(10.0, 15.0, -10, 10, 11.0, 15.0, 1.5).union(box(12, 22, -3.5, 3.5, 11.0, 15.0)))
        for v in (-8.0, -4.0, 0.0, 4.0, 8.0):
            n = n.union(cq.Workplane("XZ").polyline([(11.0, 12.0), (14.8, 12.0), (15.6, 0.5), (12.5, 0.5)]).close().extrude(2.4).translate((0, v + 1.2, 0)))
        return n
    if kind == "brush":
        n = n.union(rbox(10.0, 24.0, -11, 11, 8.5, 14.5, 1.5))
        return n.union(box(11, 13.6, 9.4, 11, 0.5, 9)).union(box(11, 13.6, -11, -9.4, 0.5, 9)).union(box(22.0, 23.6, -4.2, 4.2, 0.5, 9))
    if kind == "hook":
        n = n.union(box(10.5, 15.0, -4, 4, 0.5, 15)).union(rbox(10.5, 23.5, -5, 5, 0.5, 5.0, 1.5))
        return n.union(rbox(20.0, 23.5, -5, 5, 0.6, 12.0, 1.2))
    return n.union(rbox(10.0, 22.0, -10, 10, 3.0, 15.0, 2.0))                      # magnet holder

def extra(kind):                     # the part of a tool that is not nylon
    if kind == "brush":
        b = None
        for i in range(5):
            for j in range(7):
                if math.hypot(11.5 + 2.2 * i, -7.8 + 2.6 * j) > 16.4 and abs(j - 3) > 1:
                    continue
                q = zc(11.5 + 2.2 * i, -7.8 + 2.6 * j, 0.95, 1.0, 9.0)
                b = q if b is None else b.union(q)
        return b
    if kind == "magnet":
        return fan(box(11.0, 21.0, -9, 9, 0.5, 3.0), 17.0)

def tool(kind):
    t = rbox(TF, TB, -TW, TW, TH0, TH1, 1.2)
    t = t.intersect(zc(0, 0, CAMR - 0.3, TH0, TH1))                                 # back corners rounded off: they pass the lip as the tool turns
    t = t.cut(trap(G, TH0 - 1, TH1 - LEAD + 0.01)).cut(trap(G, TH1 - LEAD, TH1 + 0.01, G + 1.5))
    t = t.cut(box(UF, TB + 1, -2.3, 2.3, LHP + 3.6, LHP + 8.6)).cut(box(TB - 2.4, TB + 1, -2.5, 2.5, TH0 + 3.2, LHP + 2.6))   # window for the nose, room for the tail
    for s in (1, -1):                                                              # cheeks for the M2 pin
        v0, v1 = sorted((s * 2.3, s * 4.8))
        t = t.union(box(TB - 1, 20.6, v0, v1, LHP - 2.6, LHP + 2.6).cut(yc((LU0 + LU1) / 2, LHP, 1.1, -9, 9)))
    t = t.union(sector(14.5, TR, -TA, TA, TH0, TH0 + TNG))                          # tongue
    return t.union(head(kind).cut(trap(G, TH0 - 0.2, TH0 + 1)))

def pin():
    return yc((LU0 + LU1) / 2, LHP, 1.0, -5.6, 5.6)

def dock():                          # dock frame. Tools leave towards -v
    lz0 = hc(TH0 + TNG) + 0.3
    d = sector(9.5, WR1, -58, 34, 0, PLATE_T)                                       # plate the tools stand on
    d = d.union(sector(WR0, WR1, -34, 34, 0, lz0 + 2.8))                            # wall
    pts = [(WR0 + 1, -LIPA), (WR0 + 1, LIPA), (LIPR, LIPA), (CAMR, 6.5), (CAMR, 0), (CAMR, -6.5), (LIPR, -LIPA)]
    lip = cq.Workplane("XY").polyline([(r * math.cos(math.radians(a)), r * math.sin(math.radians(a))) for r, a in pts]).close().extrude(2.8).translate((0, 0, lz0))
    return d.union(lip).union(sector(WR0 - 0.7, WR0 + 1, 12.5, 17, hc(TH0) + 0.2, lz0))

XD = tuple(XH + math.sqrt(RD * RD - (y + DY - YH) ** 2) for y in YD)                # post axes in the hanging caddy = chassis X
def dock_M(i, side):                 # dock frame -> caddy frame. side +1 left. u axis points back to the robot
    return np.diag([1.0, side, 1.0, 1.0]) @ Tr(XD[i], YD[i], 0) @ FLIP

LUG0, LUG1 = 33.0, 45.0
def caddy():                         # caddy frame: chassis X, Y; z from its underside
    left = None
    for i in (0, 1):
        q = tf(dock(), Tr(XD[i], YD[i], 0) @ FLIP)
        left = q if left is None else left.union(q)
    left = left.union(rbox(XD[1] - 23.5, XD[1] - 17.0, 28.5, 34.5, 0, 25.6, 1.0))                                 # web between the docks
    c = left.union(left.mirror("XZ"))
    c = c.union(rbox(102.2, 107.0, -9, 9, 0, LUG1, 1.5)).union(box(102.2, 116, -9, 9, 0, PLATE_T))
    lug = rbox(96.4, 103.0, -9, 9, LUG0, LUG1, 1.0)
    c = c.union(lug).cut(box(97.6, 100.8, -6.3, 6.3, LUG0 - 1, LUG0 + CLEAT + 0.4))
    return c.cut(rbox(100, 110, -5, 5, 8, 27, 3.0, "|X"))

def carrier():                       # chassis frame
    z = LUG0 + FLOOR + HANG          # height of the lug's underside on the standing robot
    p = rbox(NX + 0.3, 96.1, -11, 11, max(z - 4.0, 0.8), 20.0, 1.0).cut(cc.slot_x(NX, 0, -2, 40)).union(rbox(95.5, 100.5, -8, 8, max(z - 4.0, 0.8), z, 0.8))
    p = p.union(box(97.9, 100.5, -6.0, 6.0, z - 0.5, z + CLEAT).edges(">Z").chamfer(0.8))
    return p.cut(yc(94.6, 16.0, 1.6, -12, -4)).cut(box(92.8, 96.4, -9.2, -6.7, 13.1, 21))   # side lock as the baseline gripper: M3 + captive nut

def basket():                        # chassis frame
    def shell(o):                    # o = inset
        k = rbox(-KX + o, KX - o, -KY_ + o, KY_ - o, DZ1 + o, BZ1 + 6, 6.0)
        # the floor of the wide part slopes, so bricks slide to the middle and the underside clears the rear knees
        w = (cq.Workplane("XY").workplane(offset=BZ1 - 1.0 + o).center((-KX + KX) / 2, 0).rect(2 * KX - 2 * o, 2 * KY_ - 2 * o)
             .workplane(offset=5.0).center((BX0 + BX1) / 2, 0).rect(BX1 - BX0 - 2 * o, 2 * BY - 2 * o).loft())
        top = rbox(BX0 + o, BX1 - o, -BY + o, BY - o, BZ1 + 4.0 + o, BZ2 + (1 if o else 0), 9.0 - o)
        return k.union(w).union(top)
    b = shell(0.0).cut(shell(BT))
    rim = rbox(BX0 - 1.4, BX1 + 1.0, -BY - 1.4, BY + 1.4, BZ2 - 2.5, BZ2, 10.0).cut(rbox(BX0 + BT, BX1 - BT, -BY + BT, BY - BT, BZ2 - 4, BZ2 + 1, 7.4))
    b = b.union(rim).union(rbox(-36.0 + 5, 36.0 - 5, -21.6, 21.6, DZ1 - 2.4, DZ1 + 0.8, 4.0))                      # boss that drops into the lid's window
    for x in (-18.0, -6.0, 6.0, 18.0):                                                                             # slots: see what is inside
        b = b.cut(rbox(x - 2.6, x + 2.6, -60, 60, DZ1 + 7, BZ1 - 7, 2.4, "|Y"))
    return b

def basket_inside():                 # the volume bricks can use, for the ml number
    solid = basket().union(box(-0.1, 0.1, -0.1, 0.1, DZ1, DZ1 + 1))
    k = box(BX0 + BT, BX1 - BT, -BY + BT, BY - BT, DZ1 + BT, BZ2)
    k = k.cut(solid)
    out = max(k.solids().vals(), key=lambda q: q.Volume())
    return out.Volume() / 1000.0

# ---------------------------------------------------------------- assembly
sa.COLOURS.update(caddy=CADDY_C, carrier="#e8902f", basket="#f1eee6", pin="#8d9095", rail_b="#f2c230", x_brush="#3b3f46", x_magnet="#9aa0a8")
COLOURS = sa.COLOURS
KINDS = ("rake", "brush", "hook", "magnet")
for _k in KINDS:
    COLOURS[f"t_{_k}"] = TOOL_C[_k]
COLOURS.update(latch_on="#b3261e", latch_off="#b3261e", brick_r="#d2140f", brick_y="#f2b80d", brick_b="#0f40c0")
HOME = {("rake", 0): (-1, 0), ("brush", 0): (-1, 1), ("hook", 0): (1, 0), ("magnet", 0): (1, 1)}   # side, dock
TOOL_HOME = {k[0]: v for k, v in HOME.items()}
Zt = Tr(0, 0, -TIBA)                 # h frame -> post frame
def tool_parts(kind, on):            # names of a tool's parts; on = latched
    return [f"t_{kind}", "latch_on" if on else "latch_off", "pin"] + ([f"x_{kind}"] if kind in ("brush", "magnet") else [])
def on_post(kind, on=True):          # tool on rail B, for sa.arm_items' tool list (post frame)
    return tuple((n, FLIP @ Zt) for n in tool_parts(kind, on))
def in_dock(kind, C, turn=0.0, on=False):   # tool home in the caddy placed by C
    s, i = TOOL_HOME[kind]
    return [(n, C @ dock_M(i, s) @ Rz(-turn) @ Tr(0, 0, SEAT)) for n in tool_parts(kind, on)]

def new_parts():
    s = {"rail_b": tf(dock_rail(), FLIP @ np.eye(4)).translate((0, 0, -TIBA)), "caddy": caddy(), "carrier": carrier(), "basket": basket(), "pin": pin(),
         "latch_on": latch(0.0), "latch_off": latch(DEL)}
    for k in KINDS:
        s[f"t_{k}"] = tool(k)
        if extra(k) is not None:
            s[f"x_{k}"] = extra(k)
    for n in ("brick_r", "brick_y", "brick_b"):
        s[n] = r4.brick()
    return s

def build():
    s, files, info, pts, ang = sa.build()
    mine = new_parts()
    for name, sol in mine.items():
        vs, ts = sol.val().tessellate(0.03, 0.15)
        V, F = np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts)
        files[name] = os.path.join(TMP, f"rad_{name}.ply")
        lc.write_flat(files[name], V, F)
        info[name] = (sol.val().Volume(), V.min(0), V.max(0))
        pts[name] = V[ConvexHull(V).vertices]
    s.update(mine)
    return s, files, info, pts, ang

LEG = {"FL": (1.0, 1.0), "FR": (1.0, -1.0), "RL": (-1.0, 1.0), "RR": (-1.0, -1.0)}
STAND = {"FL": (SPLAY, AF, PSIF, 0.0), "FR": (SPLAY, AF, PSIF, 0.0), "RL": (SPLAY, A0, PSI0), "RR": (SPLAY, A0, PSI0)}
def B(dx=0.0, dy=0.0, belly=B0):     # body pose: chassis frame -> world
    return Tr(dx, dy, belly - ZF0)
def side_S(leg):
    return np.diag([LEG[leg][0], LEG[leg][1], 1.0, 1.0])
def leg_items(P, leg, q, tools=()):
    return sa.arm_items(P, LEG[leg][1], q, tools) if leg[0] == "F" else sk_rear(P, leg, q)
def sk_rear(P, leg, q):
    m = sk.leg_mats(*q)
    return [(n, P @ side_S(leg) @ m[g]) for g, names in sk.GROUPS.items() for n in names]
BODY = tuple(sa.BODY) + ("carrier", "basket")
def hung(P=None):                    # caddy hanging on a robot at body pose P -> its matrix
    return (P if P is not None else B()) @ Tr(0, 0, FLOOR + HANG)
SET = Tr(0, 0, 0)                    # caddy standing on the floor where the robot put it down
def robot(P, q, tools=None):         # {leg: items}, 'body': items
    out = {"body": [(n, P) for n in BODY]}
    for l in LEG:
        out[l] = leg_items(P, l, q[l], (tools or {}).get(l, ()))
    return out
flat = lambda d: [i for v in d.values() for i in v]

# ---------------------------------------------------------------- kinematics
def ball_body(leg, q):               # centre of the rubber tip's ball, chassis frame
    m = (sa.arm_mats(*q) if leg[0] == "F" else sk.leg_mats(*q))["shin"]
    t = TIBA if leg[0] == "F" else TIB
    return (side_S(leg) @ m @ np.array([0, 0, -t + 8.5, 1.0]))[:3]
def shin_axis(leg, q):               # unit vector up the shin, chassis frame
    m = (sa.arm_mats(*q) if leg[0] == "F" else sk.leg_mats(*q))["shin"]
    return (side_S(leg) @ m)[:3, 2]
FEET = {l: (B() @ np.append(ball_body(l, STAND[l]), 1.0))[:3] for l in LEG}         # planted balls, world

def ik(leg, p):                      # ball centre in the chassis frame -> joints (thigh above the straight line)
    sx, sy = LEG[leg]
    x, y, z = p[0] * sx - XH, p[1] * sy - YH, p[2] - KZ
    r, l2 = math.hypot(x, y), (TIBA if leg[0] == "F" else TIB) - 8.5
    D = math.hypot(r - XK, z)
    if D > FEM + l2 or D < l2 - FEM:
        raise ValueError(f"{leg} out of reach: {D:.1f} of {FEM + l2:.1f}")
    al = math.degrees(math.atan2(z, r - XK) + math.acos((FEM ** 2 + D * D - l2 ** 2) / (2 * FEM * D)))
    ps = 180.0 - math.degrees(math.acos((FEM ** 2 + l2 ** 2 - D * D) / (2 * FEM * l2)))
    q = (math.degrees(math.atan2(y, x)), al, ps)
    return q + (0.0,) if leg[0] == "F" else q

def rolled(leg, up):                 # planted ball rolls on the floor as the shin leans: centre in the world
    u0 = (B()[:3, :3] @ shin_axis(leg, STAND[leg]))
    return FEET[leg] + 8.5 * np.array([up[0] - u0[0], up[1] - u0[1], 0.0])          # small-angle rolling, no slip

def stand_at(P, legs, rho=None):     # joints of planted legs for body pose P, rolling of the round tips included
    q = {}
    for l in legs:
        c = FEET[l]
        for _ in range(12):
            q[l] = ik(l, (np.linalg.inv(P) @ np.append(c, 1.0))[:3])
            c = rolled(l, P[:3, :3] @ shin_axis(l, q[l]))
        if rho and l in rho:
            q[l] = q[l][:3] + (rho[l],)
    return q

def dock_pose(i):                    # arm joints (rho for turn 0) that put a vertical post over dock i, body shifted DY
    th = math.degrees(math.asin((YD[i] + DY - YH) / RD))
    al = math.degrees(math.acos((RD - XK) / FEM))
    return th, al, 90.0 + al, -th
B_END = SEAT + TIBA - FEM * math.sin(math.radians(dock_pose(0)[1])) - KZ + ZF0      # belly with the tool home

# ---------------------------------------------------------------- solids for clash checks, any leg, mirrored or not
_mir = {}
def solid(s, n, M):
    if np.linalg.det(M[:3, :3]) < 0:
        if n not in _mir:
            _mir[n] = s[n].mirror("XZ")
        return tf(_mir[n], M @ np.diag([1.0, -1.0, 1.0, 1.0]))
    return tf(s[n], M)
def placed(s, items):
    out, k = {}, {}
    for n, M in items:
        k[n] = k.get(n, 0) + 1
        out[f"{n}#{k[n]}" if k[n] > 1 else n] = solid(s, n, M)
    return boxed(out)
def self_hits(s, leg, q, tools=()):  # one leg against itself, group by group
    if leg[0] == "F":
        g = sa.arm_placed(s, q, tools)
        return [h for a, b in sa.PAIRS_A for h in hits(g[a], g[b])]
    g = sk.leg_placed(s, *q)
    return [h for i, a in enumerate(sk.GROUPS) for b in list(sk.GROUPS)[i + 1:] for h in hits(g[a], g[b])]
FLOORBOX = lambda: {"floor": (box(-600, 600, -600, 600, -30, -0.4), np.array([-600, -600, -30.0]), np.array([600, 600, -0.4]))}

def moving(items):                   # leave out the hip servo, which sits in the chassis
    return [(n, M) for n, M in items if n not in ("hip", "horn_hip")]
def scene_hits(s, P, q, tools=None, things=(), focus=("FL",), floor=True):
    """Clashes of the focus legs with everything else, and with themselves."""
    R = robot(P, q, tools)
    rest = placed(s, [i for k, v in R.items() if k not in focus for i in v] + list(things))
    out = []
    for l in focus:
        A = placed(s, moving(R[l]))
        out += [f"{l} {h}" for h in hits(A, rest)] + [f"{l} self {h}" for h in self_hits(s, l, q[l], (tools or {}).get(l, ()))]
        if floor:
            out += [f"{l} {h}" for h in hits(A, FLOORBOX())]
    if len(focus) == 2:
        out += [f"between legs {h}" for h in hits(placed(s, moving(R[focus[0]])), placed(s, moving(R[focus[1]])))]
    return out

# ---------------------------------------------------------------- masses
def mass_of(info):
    g = {}
    for n in ("tub", "deck", "coxa", "link", "shin", "rail_shin", "shin_a", "post", "rail_a", "rail_b", "rail_nose", "g_base", "caddy", "carrier", "basket", "latch_on", "latch_off") + tuple(f"t_{k}" for k in KINDS):
        g[n] = info[n][0] / 1000 * NYLON
    for k in ("stow", "open", "hold"):
        g[f"g_finger_{k}"] = info["g_finger_stow"][0] / 1000 * NYLON
    g.update(hip=r4.SERVO_G, knee=r4.SERVO_G, foot=r4.SERVO_G, wservo=sa.W_G, g_servo=r4.MICRO_G, board=r4.BOARDS_G / 2, board2=r4.BOARDS_G / 2,
             pillars=6.0, boot=2.0, boot_a=2.0, g_palm=3.0, whorn=0.8, keepers=2.0, x_brush=1.5, x_magnet=3.4, brick_r=2.3, brick_y=2.3, brick_b=2.3)
    g["horn_hip"] = g["horn_knee"] = g["horn_foot"] = 1.2        # stands for the screws at each joint, ASSUMED
    return g
def com_of(s, G, items):
    c = {}
    out = []
    for n, M in items:
        if n in G:
            if n not in c:
                c[n] = sa.centroid(s[n])
            out.append((G[n], mv(M, c[n])))
    return r4.com(out)

# ---------------------------------------------------------------- the swap
def arm_at(i, turn=0.0, dpsi=0.0, dal=0.0):
    th, al, ps, rho = dock_pose(i)
    return th, al + dal, ps + dpsi, rho - turn
def tools_in(C, kinds, **k):
    return [t for n in kinds for t in in_dock(n, C, **k)]
OTHER3 = ("FL", "RL", "RR")
B_UP = B_END + STROKE
B_LIFT = 26.0                        # belly when the arm's foot leaves the floor and comes back: at B_UP it cannot reach the floor
def swap_steps():
    """(label, body dy, belly, FR arm joints or None = planted, tool on the arm, tools home in the caddy)"""
    a = lambda *k, **m: arm_at(*k, **m)
    st = [("standing, rake on, caddy hanging", 0, B0, None, "rake"), ("caddy touches the floor", 0, B0 - HANG, None, "rake"), ("caddy off the cleat", 0, B_LOW, None, "rake"),
          ("body aside", DY / 2, B_LOW, None, "rake"), ("body aside", DY, B_LOW, None, "rake"), ("body up a little", DY, B_LIFT, None, "rake")]
    st += [("arm lifted", DY, B_LIFT, (45.0, 25.0, 60.0, -180.0), "rake"), ("body up", DY, B_UP, (45.0, 25.0, 60.0, -180.0), "rake"),
           ("arm in", DY, B_UP, (30.0, 25.0, 85.0, -150.0), "rake"), ("arm in", DY, B_UP, (12.0, 30.0, 92.0, -90.0), "rake"), ("over the rake's dock", DY, B_UP, a(0, TURN, dpsi=-14.0), "rake")]
    for k in range(0, 23, 2):
        st.append((f"rake down, {22 - k} to go", DY, B_UP - k, a(0, TURN), "rake"))
    for t in (21.0, 14.0, 7.0, 0.0):
        st.append((f"wrist back to {t:.0f}", DY, B_END, a(0, t), "rake"))
    for k in range(0, 23, 4):
        st.append((f"up without the rake, {k}", DY, B_END + min(k, 22), a(0, 0.0), None))
    st += [("up", DY, B_UP, a(0, 0.0), None), ("to the brush", DY, B_UP, a(0, 0.0, dpsi=-14.0), None), ("to the brush", DY, B_UP, a(1, 0.0, dpsi=-14.0), None)]
    for k in range(0, 23, 2):
        st.append((f"into the brush, {22 - k} to go", DY, B_UP - k, a(1, 0.0), None))
    for t in (7.0, 14.0, 21.0, 28.0):
        st.append((f"wrist to {t:.0f}, brush locked", DY, B_END, a(1, t), "brush"))
    for k in range(0, 23, 4):
        st.append((f"up with the brush, {k}", DY, B_END + min(k, 22), a(1, TURN), "brush"))
    st += [("up", DY, B_UP, a(1, TURN), "brush"), ("away", DY, B_UP, (45.0, 25.0, 85.0, -110.0), "brush"), ("away", DY, B_UP, (45.0, 25.0, 85.0, -180.0), "brush")]
    st += [("body down, arm out", DY, B_LIFT, (45.0, 25.0, 60.0, -180.0), "brush"), ("foot down", DY, B_LIFT, None, "brush"), ("body down", DY, B_LOW, None, "brush"), ("under the cleat", 0, B_LOW, None, "brush"), ("caddy picked up", 0, B0, None, "brush")]
    return st

WALK_R = -180.0                      # wrist of the right arm walking with a docked tool: tool on the upper side
def swap_scene(step, grip_="stow"):
    lab, dy, b, arm, on = step
    P = B(0, dy, b)
    q = stand_at(P, OTHER3 + (("FR",) if arm is None else ()), rho={"FR": WALK_R})
    if arm is not None:
        q["FR"] = arm
    hang = dy == 0 and b >= B0 - HANG
    C = hung(P) if hang else SET
    home = [k for k in KINDS if k != on] if lab != "" else []
    turn = (-(q["FR"][0] + q["FR"][3])) if arm is not None else 0.0
    closed = arm is None or b > B_END + 0.01 or turn > 18.0
    tools = {"FL": sa.grip(grip_), "FR": on_post(on, closed) if on else ()}
    return P, q, tools, C, home

def check_swap(s):
    bad, rows = [], []
    for st in swap_steps():
        P, q, tools, C, home = swap_scene(st)
        arm = st[3] is not None
        foc = ("FR",) if arm else ("FL", "FR")
        things = [("caddy", C)] + tools_in(C, home)
        h = scene_hits(s, P, q, tools, things, focus=foc)
        body_ = placed(s, [(n, P) for n in BODY])
        h += [f"body {x}" for x in hits(body_, placed(s, things))]
        rows.append((st[0], h))
        bad += [f"{st[0]}: {x}" for x in h]
    return bad, len(rows)

# ---- how straight is the stroke
def fit(A, W_):                      # rigid motion taking points A (chassis frame) to W_ (world), least squares
    ca, cw = A.mean(0), W_.mean(0)
    U, _, Vt = np.linalg.svd((A - ca).T @ (W_ - cw))
    D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))])
    M = np.eye(4)
    M[:3, :3] = Vt.T @ D @ U.T
    M[:3, 3] = cw - M[:3, :3] @ ca
    return M
def body_from(q, legs, W_):
    return fit(np.array([ball_body(l, q[l]) for l in legs]), np.array([W_[l] for l in legs]))
QS = 0.24                            # LX-16A command step, degrees (1000 steps over 240)
PLAY = 0.25                          # ASSUMED +- play and holding error per joint, degrees
def quant(q): return tuple(QS * round(v / QS) for v in q)
def noise(q, rng): return tuple(v + rng.uniform(-PLAY, PLAY) for v in q)
RIGHT = np.diag([1.0, -1.0, 1.0, 1.0])
def post_world(P, arm):              # right arm's post, as a proper frame with z up the shin
    return P @ side_S("FR") @ sa.arm_mats(*arm)["post"] @ RIGHT

def stroke_paths(i, turn=0.0, ks=range(15, -1, -1)):
    """Sampled last 15 mm for dock i: ideal, servo steps, rolling of the tips ignored, and random play (95 % worst)."""
    arm = arm_at(i, turn)
    tgt = post_world(B(0, DY, B_END), arm)
    out = {}
    cmd = {k: stand_at(B(0, DY, B_END + k), OTHER3) for k in ks}
    W_ = {k: {l: rolled(l, shin_axis(l, cmd[k][l])) for l in OTHER3} for k in ks}
    out["ideal"] = r4.insertion([post_world(body_from(cmd[k], OTHER3, W_[k]), arm) for k in ks], tgt)
    out["steps"] = r4.insertion([post_world(body_from({l: quant(cmd[k][l]) for l in OTHER3}, OTHER3, W_[k]), quant(arm)) for k in ks], tgt)
    nr = {}
    for k in ks:                     # firmware that thinks the tips are points: joints for fixed balls, real balls roll
        q = {l: ik(l, (np.linalg.inv(B(0, DY, B_END + k)) @ np.append(FEET[l], 1))[:3]) for l in OTHER3}
        nr[k] = post_world(body_from(q, OTHER3, {l: rolled(l, shin_axis(l, q[l])) for l in OTHER3}), arm)
    out["no roll model"] = r4.insertion([nr[k] for k in ks], tgt)
    rng = np.random.default_rng(4)
    al4 = tuple(LEG)
    qs = stand_at(B(0, 0, B0 - HANG), al4)
    Ws = {l: rolled(l, shin_axis(l, qs[l])) for l in al4}
    tr = []
    for _ in range(300):             # play in every joint, once when the caddy was set down and once per sample
        Pc = body_from({l: noise(quant(qs[l]), rng) for l in al4}, al4, Ws) @ np.linalg.inv(B(0, 0, B0 - HANG))
        Pc = Tr(Pc[0, 3], Pc[1, 3], 0) @ Rz(math.degrees(math.atan2(Pc[1, 0], Pc[0, 0])))      # the caddy stands flat on the floor
        tr.append(r4.insertion([np.linalg.inv(Pc) @ post_world(body_from({l: noise(quant(cmd[k][l]), rng) for l in OTHER3}, OTHER3, W_[k]), noise(quant(arm), rng)) for k in ks], tgt))
    tr = np.abs(np.array(tr))
    out["play"] = [(out["ideal"][j][0],) + tuple(np.percentile(tr[:, j, c], 95) for c in (1, 2, 3)) for j in range(len(ks))]
    return out

def chassis_dock():
    """The same 15 mm made by the arm's own joints against a dock on the chassis (foot planted or not: same sum), shin kept vertical."""
    f = lambda a: FEM * math.sin(math.radians(a))
    g = lambda a: FEM * math.cos(math.radians(a))
    def drift(a_end):
        zs = [math.degrees(math.asin(math.sin(math.radians(a_end)) + k / FEM)) for k in range(16)]
        r = [g(a) for a in zs]
        return max(r) - min(r)
    a_mid = math.degrees(math.asin(-7.5 / FEM))
    return drift(dock_pose(0)[1]), drift(a_mid)

def capture(s, i=0):
    """Largest sideways offset (0.25 mm steps, eight directions) at which the post can come down to where the taper starts to guide
    without touching the tool: first 5 mm of engagement, solids."""
    t = placed(s, [("t_rake", I4), ("latch_off", I4)])
    ok = {}
    for d in range(0, 360, 45):
        best = 0.0
        for e in np.arange(0.25, 3.01, 0.25):
            hit = False
            for z in (20.0, 18.0, 16.5):                                          # rail foot at the slot's mouth, 1.8 mm and 3.5 mm in
                M = Tr(e * math.cos(math.radians(d)), e * math.sin(math.radians(d)), z) @ np.linalg.inv(FLIP @ Zt)
                p = placed(s, [("post", M), ("rail_b", M), ("boot_a", M)])
                hit |= bool(hits(p, t))
            if hit:
                break
            best = float(e)
        ok[d] = best
    return ok

# ---------------------------------------------------------------- the pick
PICK_DX, PICK_DY = -8.0, -22.0
B_PICK = 30.0
GRIPP = lambda k, held: sa.grip(k) + ((("brick_r", BRICK_HELD),) if held else ())
BRICK_HELD = Tr(lg.PALM_X + 0.2 + 7.9 - cc.XA, 0, -TIBA) @ Rz(90.0)
def pick_floor(th=52.0):
    al = math.degrees(math.asin((TIBA - (KZ - ZF0 + B_PICK)) / FEM))
    return th, al, 90.0 + al, 0.0
def find_drop(s, pts, stand):
    """Grid search for a pose that holds the brick over the basket, and a joint path to it from the floor."""
    P = B(PICK_DX, PICK_DY, B_PICK)
    names = {"thigh": sa.GROUPS_A["thigh"], "shin": ("shin_a", "wservo"), "post": ("post", "rail_a", "rail_b", "g_palm", "g_base", "g_servo", "g_finger_hold", "brick_r")}
    H = {}
    for g, ns in names.items():
        H[g] = np.vstack([mv(BRICK_HELD, pts[n]) if n == "brick_r" else pts[n] for n in ns])
    def pre(q, m=2.0):               # quick test: hull points against the basket's and chassis' outline
        M = sa.arm_mats(*q)
        for g in H:
            V = mv(M[g], H[g])
            V = np.vstack([V, 0.5 * (V + V[::-1]), 0.5 * (V + np.roll(V, 7, 0))])
            if ((V[:, 0] > BX0 - 1.4 - m) & (V[:, 0] < BX1 + 1 + m) & (np.abs(V[:, 1]) < BY + 1.4 + m) & (V[:, 2] < BZ2 + m)).any():
                return False
            if ((V[:, 0] < XE) & (np.abs(V[:, 1]) < YW) & (V[:, 2] < DZ1 + 1)).any() or V[:, 2].min() < ZF0 - B_PICK - 0.5:
                return False
        return True
    q0 = pick_floor()
    full = lambda q: scene_hits(s, P, dict(stand, FL=q), {"FL": GRIPP("hold", True), "FR": on_post("rake")}, [("caddy", hung(P))] + tools_in(hung(P), KINDS[1:]))
    c = []
    bc = (BRICK_HELD @ np.array([0, 0, 5.7, 1.0]))
    for th in np.arange(60, 166, 4.0):
        for al in np.arange(20, 111, 5.0):
            for ps in np.arange(-115, 116, 5.0):
                for rho in (0.0, 90.0, -90.0, -180.0):
                    M = sa.arm_mats(th, al, ps, rho)["post"]
                    p = M @ bc
                    if not (BX0 + 18 < p[0] < BX1 - 14 and abs(p[1]) < BY - 21 and BZ2 + 8 < p[2] < BZ2 + 60):
                        continue
                    down = -M[2, 0]                                                # jaw's open side points down
                    out = -M[2, 2] * -1
                    c.append((round(-1.6 * max(down, 0.6 * M[2, 2]) + abs(ps - q0[2]) / 90 + abs(th - q0[0]) / 120 + (p[2] - BZ2) / 60 + abs(rho) / 300, 3), (float(th), float(al), float(ps), rho), float(down), [float(v) for v in p[:3]]))
    c.sort()
    lerp = lambda a, b, t: tuple(x + (y - x) * t for x, y in zip(a, b))
    tried = 0
    for sc, q, down, p in c:
        if not pre(q):
            continue
        for av in (85.0, 70.0, 100.0, 55.0):
            for pv in (q0[2], q[2], 60.0, 20.0):
                v1, v2 = (q0[0], av, pv, q0[3]), (q[0], max(av, q[1]), q[2], q[3])
                way = [lerp(q0, v1, t) for t in np.linspace(0, 1, 5)] + [lerp(v1, v2, t) for t in np.linspace(0, 1, 7)[1:]] + [lerp(v2, q, t) for t in np.linspace(0, 1, 4)[1:]]
                if not all(pre(w) for w in way[1:]):
                    continue
                tried += 1
                if tried > 60:
                    return None
                order = [way[-1], way[len(way) // 2]] + way
                bad = next((h for h in map(full, order) if h), None)
                if bad:
                    continue
                return dict(q=q, down=down, at=p, way=way, n=len(c), tried=tried)
    return None
def fill(s):
    """Bricks let fall one by one straight down into the basket (first contact, no physics): positions for the pictures and the loaded balance."""
    b = boxed({"basket": s["basket"]})
    rng = np.random.default_rng(11)
    out, names = [], ("brick_r", "brick_y", "brick_b")
    spots = []
    for k in range(3):                                                             # three loose layers in the narrow part
        m = 1 if k % 2 else -1
        spots += [(x, 14.5 * m, 90 + rng.uniform(-3, 3)) for x in (-18.5, 0.0, 18.5)] + [(rng.uniform(-9, 9), -16.0 * m, rng.uniform(-14, 14))]
    spots += [(-56, 17, 74), (-55, -17, 100), (13, 15, 8), (-17, 4, 98), (-16, -22, 176), (17, -15, 70)]
    for i, (x, y, a) in enumerate(spots):
        nm = names[(i * 2 + i // 5) % 3]
        M = lambda z: Tr(x, y, z) @ Rz(a)
        z, step = BZ2 + 14.0, 4.0
        while step > 0.2:
            if z - step < DZ1 or hits(placed(s, [(nm, M(z - step))]), b):
                step /= 2
            else:
                z -= step
        b.update({f"k{i}": list(placed(s, [(nm, M(z))]).values())[0]})
        out.append((nm, M(z)))
    return out

# ---------------------------------------------------------------- check and sheet
def balance(s, G, P, q, tools, things, feet, held=(), load=()):
    items = flat(robot(P, q, tools)) + list(things) + [(n, P @ M) for n, M in load]
    if held is not None:
        items = [(n, M) for n, M in items]
    m, c = com_of(s, G, items)
    return m, c, r4.balance_margin(c, [FEET[l][:2] for l in feet])

def analyse(s, pts, info, G):
    R = {}
    t = lambda x: print("   ...", x, flush=True)
    R["swap"] = check_swap(s); t("swap sequence")
    R["stroke"] = {str(i): {k: [list(map(float, r)) for r in v] for k, v in stroke_paths(i, turn).items()} for i, turn in ((0, 0.0), (1, 0.0))}
    global PLAY
    p0 = PLAY
    PLAY = 0.5
    R["stroke_half"] = max(r[1] for r in stroke_paths(0)["play"])
    PLAY = p0
    R["capture"] = capture(s); t("insertion")
    # --- pick
    P = B(PICK_DX, PICK_DY, B_PICK)
    st = stand_at(P, ("FR", "RL", "RR"), rho={"FR": WALK_R})
    C = hung(P)
    th = [("caddy", C)] + tools_in(C, KINDS[1:])
    R["floor"] = [f"{k}: {h}" for k in ("open", "hold") for h in scene_hits(s, P, dict(st, FL=pick_floor()), {"FL": GRIPP(k, k == "hold"), "FR": on_post("rake")}, th)]
    R["drop"] = find_drop(s, pts, st)
    if R["drop"]:
        way = []
        for w in R["drop"]["way"]:
            if not way or max(abs(a - b) for a, b in zip(w, way[-1])) > 0.5:
                way.append(tuple(float(v) for v in w))
        R["drop"]["way"] = way
        R["drop"]["hits"] = [h for w in way for h in scene_hits(s, P, dict(st, FL=w), {"FL": GRIPP("hold", True), "FR": on_post("rake")}, th)]
        R["drop"]["open"] = [a for a in range(int(lg.close_on(s["_brick_cc"], 60)), 96, 10) if _finger_hits(s, P, st, R["drop"]["q"], a, th)]
    t("pick")
    R["fill"] = [(n, M.tolist()) for n, M in fill(s)]; t("bricks in the basket")
    # --- ranges, everything carried counted as chassis
    hc_ = hung(I4)
    carried = [(n, I4) for n in BODY] + [("caddy", hc_)] + tools_in(hc_, KINDS)
    body = placed(s, carried)
    bodyr = boxed({n: v[0].mirror("YZ") for n, v in body.items()})
    oth = sa.stance_others(s)
    R["hip"] = sk.sweep(lambda x: sa.arm_hits(s, body, (x, AF, PSIF, 0.0), oth), SPLAY)
    R["hip_g"] = sk.sweep(lambda x: sa.arm_hits(s, body, (x, AF, PSIF, 0.0), oth, sa.grip("stow")), SPLAY)
    R["knee"] = sk.sweep(lambda x: sa.arm_hits(s, body, (SPLAY, x, 90.0, 0.0)), AF)
    R["ankle"] = sk.sweep(lambda x: sa.arm_hits(s, body, (SPLAY, 20.0, x, 0.0), only=(("thigh", "shin"), ("thigh", "post"))), 80.0, span=235)
    R["hip_r"] = sk.sweep(lambda x: sk.pose_hits(s, bodyr, x, A0, PSI0), SPLAY)
    R["knee_r"] = sk.sweep(lambda x: sk.pose_hits(s, bodyr, SPLAY, x, 90.0), A0)
    R["ankle_r"] = sk.sweep(lambda x: sk.pose_hits(s, bodyr, SPLAY, 20.0, x, only=(("thigh", "shin"),)), PSI0, span=235); t("ranges")
    # --- lowest and tallest, feet where they stand in the drawn stance
    def level(b, caddy_on):
        P = B(0, 0, b)
        try:
            q = stand_at(P, LEG, rho={"FR": WALK_R})
        except ValueError:
            return None
        if any(not (R["knee"][0] <= q[l][1] <= R["knee"][1]) for l in ("FL", "FR")) or any(not (R["knee_r"][0] <= q[l][1] <= R["knee_r"][1]) for l in ("RL", "RR")):
            return None
        C = hung(P) if b >= B0 - HANG else SET
        things = [("caddy", C)] + tools_in(C, KINDS[1:]) if caddy_on else []
        h = scene_hits(s, P, q, {"FL": sa.grip("stow"), "FR": on_post("rake")}, things, focus=("FL", "FR", "RL", "RR"))
        tq = max(ROBOT_KG / 2 * (math.hypot(*(ball_body(l, q[l])[:2] - np.array([LEG[l][0] * XH, LEG[l][1] * YH]))) - XK) / 10 for l in LEG)
        return None if h or tq > RATED / 2 else (b, float(tq), {l: [float(v) for v in q[l]] for l in LEG})
    R["low"] = next((r for b in np.arange(5.0, 28.0, 1.0) if (r := level(float(b), False))), None)
    R["low_c"] = next((r for b in np.arange(B0 - HANG - CLEAT + 2.0, 28.0, 1.0) if (r := level(float(b), True))), None)
    R["tall"] = next((r for b in np.arange(56.0, 28.0, -1.0) if (r := level(float(b), True))), None); t("lowest and tallest")
    # --- highest touch and farthest reach of the bare foot
    rows = []
    for al in np.arange(R["knee"][0], R["knee"][1] + .1, 6.0):
        for ps in np.arange(R["ankle"][0], R["ankle"][1] + .1, 6.0):
            z = (M_shin(al, ps) @ np.array([0, 0, -TIBA, 1.0]))[2] - FLOOR
            rows.append((float(z), float(al), float(ps)))
    rows.sort(reverse=True)
    R["touch"] = next((r for r in rows[:60] if not sa.arm_hits(s, body, (SPLAY, r[1], r[2], 0.0), oth)), None); t("reach")
    return R

def _finger_hits(s, P, st, q, a, th):
    s["g_finger_x"], s["g_pad_x"] = sa.to_post(lg.finger(a)), sa.to_post(lg.pad(a))
    _mir.pop("g_finger_x", None); _mir.pop("g_pad_x", None)
    return scene_hits(s, P, dict(st, FL=q), {"FL": sa.grip("x"), "FR": on_post("rake")}, th)

def left_arm(s):
    """The left arm (gripper and palm tip on) at its own two docks: down on the hook / magnet, turn, up. Body aside the other way."""
    bad = []
    for i, kd in enumerate(("hook", "magnet")):
        others3 = ("FR", "RL", "RR")
        for b, turn, on in [(B_UP, 0.0, False), (B_END + 16, 0.0, False), (B_END + 10, 0.0, False), (B_END + 5, 0.0, False), (B_END, 0.0, False), (B_END, 14.0, True), (B_END, TURN, True), (B_END + 8, TURN, True), (B_END + 16, TURN, True), (B_UP, TURN, True)]:
            P = B(0, -DY, b)
            q = stand_at(P, others3, rho={"FR": WALK_R})
            q["FL"] = arm_at(i, turn)
            home = [k for k in ("brush", "hook", "magnet") if not (on and k == kd)]
            shut = b > B_END + 0.01 or turn > 18
            h = scene_hits(s, P, q, {"FL": sa.grip("stow") + (on_post(kd, shut) if on else ()), "FR": on_post("rake")}, [("caddy", SET)] + tools_in(SET, home))
            bad += [f"{kd}, belly {b:.0f}, turn {turn:.0f}: {x}" for x in h]
    return bad

def other_objects(s, way):
    """Small brick, cap and wrapper in the same gripper: does the finger close on them from 88 deg, and is the same path clear with them held."""
    out = {}
    P = B(PICK_DX, PICK_DY, B_PICK)
    st = stand_at(P, ("FR", "RL", "RR"), rho={"FR": WALK_R})
    th = [("caddy", hung(P))] + tools_in(hung(P), KINDS[1:])
    for nm, sol, half in (("small brick", r4.small_brick(), 7.9), ("cap", r4.cap(), 15.0), ("wrapper", r4.wrapper().rotate((0, 0, 0), (0, 0, 1), 90), 17.5)):
        o = sol.translate((lg.PALM_X + 0.2 + half, 0, cc.FLOOR))
        if vol(lg.finger(88), o) > 0.05:
            out[nm] = ["finger cannot get over it from 88 deg"]
            continue
        a = float(lg.close_on(o, 88))
        s["obj_x"], s["g_finger_x"], s["g_pad_x"] = sa.to_post(o), sa.to_post(lg.finger(a)), sa.to_post(lg.pad(a))
        h = [x for w in (way[0], way[3], way[5], way[7], way[-1]) for x in scene_hits(s, P, dict(st, FL=w), {"FL": sa.grip("x") + (("obj_x", I4),), "FR": on_post("rake")}, th)]
        out[nm] = [a, h]
    return out

if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 64
    s, files, info, PTS, ANG = build()
    G = mass_of(info)
    s["_brick_cc"] = lg.brick(lg.PALM_X + 0.2)
    key = hashlib.md5(open(os.path.abspath(__file__)).read().split("# ---------------------------------------------------------------- check and sheet")[0].encode() + open(sa.__file__).read().encode()).hexdigest()
    cache = os.path.join(TMP, "rad_analysis.json")
    R = json.load(open(cache)) if os.path.exists(cache) and "fresh" not in sys.argv else {}
    if R.get("key") != key:
        R = analyse(s, PTS, info, G)
        R["key"] = key
        json.dump(R, open(cache, "w"), default=float)
    if "left" not in R:
        R["left"], R["objects"] = left_arm(s), other_objects(s, R["drop"]["way"]) if R["drop"] else {}
        json.dump(R, open(cache, "w"), default=float)
    G_SL = 0.25                      # slot clearance a side (the constant G is shadowed by the mass table here)
    LOAD = [(n, np.array(M)) for n, M in R["fill"]]
    drop, sb = R["drop"], R["swap"]
    Pk = B(PICK_DX, PICK_DY, B_PICK)
    stp = stand_at(Pk, ("FR", "RL", "RR"), rho={"FR": WALK_R})
    top_b = max(mv(M, PTS[n])[:, 2].max() for n, M in LOAD) - BZ2
    if "load" not in R:
        R["load"] = [h for w in (drop["way"][-3:] if drop else []) for h in hits(placed(s, [(n, Pk @ M) for n, M in LOAD]), placed(s, moving(leg_items(Pk, "FL", w, GRIPP("hold", True)))))]
        json.dump(R, open(cache, "w"), default=float)
    # ---- masses and balance
    qS = dict(STAND, FR=(SPLAY, AF, PSIF, WALK_R))
    Cs = hung()
    alltools = {"FL": sa.grip("stow"), "FR": on_post("rake")}
    stand_things = [("caddy", Cs)] + tools_in(Cs, KINDS[1:])
    m0, c0 = com_of(s, G, flat(robot(B(), qS, alltools)) + stand_things)
    ck = hung(Pk)
    kt = [("caddy", ck)] + tools_in(ck, KINDS[1:])
    ways = drop["way"] if drop else [pick_floor()]
    bal_p = [balance(s, G, Pk, dict(stp, FL=w), {"FL": GRIPP("hold", True), "FR": on_post("rake")}, kt, ("FR", "RL", "RR"))[2] for w in ways]
    bal_pf = [balance(s, G, Pk, dict(stp, FL=w), {"FL": GRIPP("hold", True), "FR": on_post("rake")}, kt, ("FR", "RL", "RR"), load=LOAD)[2] for w in ways]
    P00 = B(0, 0, B_PICK)
    bal_0 = balance(s, G, P00, dict(stand_at(P00, ("FR", "RL", "RR"), rho={"FR": WALK_R}), FL=ways[len(ways) // 2]), {"FL": GRIPP("hold", True), "FR": on_post("rake")}, [("caddy", hung(P00))] + tools_in(hung(P00), KINDS[1:]), ("FR", "RL", "RR"))[2]
    bal_s = []
    for st in swap_steps():
        if st[3] is not None:
            P, q, tools, C, home = swap_scene(st)
            bal_s.append((min(balance(s, G, P, q, tools, [], OTHER3)[2], balance(s, G, P, q, tools, [], OTHER3, load=LOAD)[2]), st[0]))
    # ---- sizes
    ext = lambda items: sk.extent(PTS, items)
    lo, hi = ext(flat(robot(B(), STAND)))
    lt, ht = ext(flat(robot(B(), qS, alltools)) + stand_things)
    blo, bhi = ext([(n, B()) for n in sa.BODY])
    rim = BZ2 - FLOOR
    legtop = max(ext(leg_items(B(), l, STAND[l]))[1][2] for l in LEG)
    ml = basket_inside()
    bn = r4.basket_numbers(0, 0, 0, volume_ml=ml)
    idl = R["stroke"]
    worst = lambda k, c: max(max(r[c] for r in idl[i][k]) for i in idl)
    cap = min(R["capture"].values())
    # the swap's time: largest joint move per step at 60 deg/s plus 0.15 s per step, ASSUMED
    tt, prev = 0.0, None
    for st in swap_steps():
        q = swap_scene(st)[1]
        if prev:
            tt += max(abs(a - b) for l in LEG for a, b in zip(q[l], prev[l])) / 60.0 + 0.15
        prev = q
    print("ARM DOCK: a dock fixed to the chassis gets NOTHING from body motion, foot planted or lifted. So the tools ride in a caddy on the nose that the robot sets down on the floor; the arm's joints stay locked and the BODY makes the stroke")
    print(f"overall standing: {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2]:.0f} mm without caddy and tools, basket on; with caddy, gripper and a tool {ht[0] - lt[0]:.0f} x {ht[1] - lt[1]:.0f} x {ht[2]:.0f}")
    print(f"chassis: {bhi[0] - blo[0]:.0f} x {2 * (YH + cc.OFF):.0f} x {DZ1 - ZF0:.1f} mm, unchanged; the caddy adds {info['caddy'][2][0] - NX - RAIL_D:.0f} mm in front of the nose rail and is {info['caddy'][2][1] - info['caddy'][1][1]:.0f} mm wide")
    print(f"stance: {FEET['FL'][0] - FEET['RL'][0]:.0f} long x {2 * FEET['FL'][1]:.0f} wide at the front feet, {2 * FEET['RL'][1]:.0f} wide at the rear")
    print(f"belly: {B0:.1f} mm; the hanging caddy's underside is {HANG:.1f} mm above the floor")
    print(f"body top: {bhi[2]:.1f} mm (lid), basket rim {rim:.1f}")
    print(f"leg top: {legtop:.1f} mm")
    print(f"leg height: {ext(leg_items(B(), 'FL', STAND['FL']))[1][2]:.1f} mm, front leg in the drawn pose")
    lw, lwc, tl = R["low"], R["low_c"], R["tall"]
    print(f"lowest crouch: {lw[0] + BZ2 - ZF0:.0f} mm overall with the basket on, {lw[0] + max(info['knee'][2][2], DZ1) - ZF0:.0f} with it lifted off; belly {lw[0]:.0f}, caddy left behind. With the caddy on: belly {lwc[0]:.0f}, {lwc[0] + BZ2 - ZF0:.0f} mm overall. Feet kept where they stand, 1 mm steps, all four legs clash-checked")
    print(f"tallest stand: belly {tl[0]:.0f} mm, feet kept where they stand, knee torque {tl[1]:.1f} kg.cm (limit {RATED / 2:.1f})")
    grams, pieces = 0.0, 0
    plist = [("tub", 1), ("deck", 1), ("coxa", 4), ("link", 4), ("shin", 2), ("shin_a", 2), ("post", 2), ("carrier", 1), ("caddy", 1), ("basket", 1)] + [(f"t_{k}", 1) for k in KINDS] + [("latch_on", 4)]
    for n, k in plist:
        g = G[n] + (G["rail_nose"] if n == "tub" else G["rail_shin"] if n == "shin" else G["rail_a"] + G["rail_b"] if n == "post" else 0.0)
        grams += k * g; pieces += k
        print(f"    {n:9s} {g:5.1f} g x{k}")
    g_arm = G["coxa"] + G["link"] + G["shin_a"] + G["post"] + G["rail_a"] + G["rail_b"]
    g_rear = G["coxa"] + G["link"] + G["shin"] + G["rail_shin"]
    print(f"printed: {grams:.0f} g solid nylon in {pieces} pieces, everything (robot with basket {grams - G['caddy'] - sum(G[f't_{k}'] for k in KINDS) - 4 * G['latch_on']:.0f} g; caddy {G['caddy']:.0f}; four tools with latches {sum(G[f't_{k}'] for k in KINDS) + 4 * G['latch_on']:.0f}). Gripper finger and base not counted")
    h, hg, hr = R["hip"], R["hip_g"], R["hip_r"]
    print(f"hip swing: front {SPLAY - h[0]:.0f} forward / {h[1] - SPLAY:.0f} backward with a bare foot (stops on {', '.join(h[2]) or 'nothing'} / {', '.join(h[3]) or 'nothing'}); with the gripper stowed {SPLAY - hg[0]:.0f} / {hg[1] - SPLAY:.0f} ({', '.join(hg[2])} / {', '.join(hg[3])}). "
          f"Rear {SPLAY - hr[0]:.0f} outward-back / {hr[1] - SPLAY:.0f} toward the front ({', '.join(hr[2])} / {', '.join(hr[3])}). Stock 51 / 115")
    k, kr, a, ar = R["knee"], R["knee_r"], R["ankle"], R["ankle_r"]
    print(f"knee range: front {k[0]:+.0f} to {k[1]:+.0f} deg, rear {kr[0]:+.0f} to {kr[1]:+.0f} (rear stops above on {', '.join(kr[3]) or 'nothing'})")
    print(f"ankle range: front {a[0]:+.0f} to {a[1]:+.0f} deg, rear {ar[0]:+.0f} to {ar[1]:+.0f}, each against its own thigh; wrist {sa.W_TRAVEL:.0f} deg of servo travel (ASSUMED)")
    rf = sa.ball(AF, PSIF)[0]
    tqf, tqr = [w / 2 * (rf - XK) / 10 for w in (ROBOT_KG, m0 / 1000)], [w / 2 * (sk.XA0 - XK) / 10 for w in (ROBOT_KG, m0 / 1000)]
    print(f"knee torque: front {tqf[0]:.1f}, rear {tqr[0]:.1f} kg.cm in a trot at the brief's {ROBOT_KG} kg; front {tqf[1]:.1f}, rear {tqr[1]:.1f} at the estimated {m0 / 1000:.2f} kg; rating {RATED:.0f}")
    print("folded: 187 x 133 x 185 mm as stack_leg_arm, QUOTED from its sheet, only with caddy and basket lifted off; not searched again here")
    print(f"reach: foot tip {XK + FEM + TIBA:.0f} mm from the hip axis with the leg straight; highest touch {R['touch'][0]:.0f} mm above the floor (thigh {R['touch'][1]:+.0f}, shin {R['touch'][2]:+.0f}, geometry only, 6 deg grid)")
    cen = {n: sa.centroid(s[n]) for n in ("link", "foot", "shin_a", "wservo", "post")}
    own = (G["link"] * cen["link"][0] + 53 * cen["foot"][0] + G["shin_a"] * (FEM - cen["shin_a"][2]) + sa.W_G * (FEM - cen["wservo"][2]) + (G["post"] + G["rail_a"] + G["rail_b"]) * (FEM - cen["post"][2]) + 5 * (FEM + TIBA - 20)) / 1e4
    print(f"payload: {(RATED / 2 - own) / ((FEM + TIBA) / 10) * 1000:.0f} g at the foot tip, front leg stretched level, knee at half its rating")
    print("tool mount: nose rail (taken by the carrier); each arm: rail A stock 22 mm, one M3; rail B the dock rail, 19.9 mm engaged, tapered foot, stop and sprung rocker latch, no screw. Rear shins stock. Two tools per arm")
    print(f"per leg: arm leg {g_arm:.0f} g in 4 pieces, wrist servo extra, no pin joints; rear leg {g_rear:.0f} g in 3. Each docked tool has one M2 pin joint and a 3 mm spring (spring ASSUMED, not drawn)")
    print(f"lid space: used by the basket ({2 * KX:.0f} x {2 * KY_:.0f} mm on the lid, {BX1 - BX0:.0f} x {2 * BY:.0f} above {BZ1 - DZ1:.0f} mm). It stands {rim - legtop:.0f} mm above the leg top: worse than stock")
    print(f"basket: inside {BX1 - BX0 - 2 * BT:.0f} x {2 * (BY - BT):.0f} mm at the top, {2 * (KX - BT):.0f} x {2 * (KY_ - BT):.0f} at the bottom, {BZ2 - DZ1 - BT:.0f} deep; {bn['ml']} ml level full (measured from the solid); {bn['bricks']} loose bricks (volume x 0.45 / 5.73 ml); emptied by hand, it lifts off; rim {rim:.0f} mm above the floor")
    if drop:
        q = drop["q"]
        over = drop["at"][2] - 5.7 - BZ2
        print(f"pick to basket: left arm with its gripper. Floor pose clashes: {R['floor'] or 'none'}. Path of {len(ways)} poses, clashes: {drop['hits'] or 'none'}. Drop pose hip {q[0]:.0f}, thigh {q[1]:.0f}, shin {q[2]:.0f}, wrist {q[3]:.0f}: brick at X {drop['at'][0]:+.0f}, Y {drop['at'][1]:+.0f}, about {over:.0f} mm over the rim; "
              f"finger opening there clashes at: {drop['open'] or 'no angle'}. Jaw is {'sideways' if abs(drop['down']) < 0.3 else 'tilted'} there, the brick falls when the finger opens (fall not simulated). Body shift {-PICK_DX:.0f} mm back and {-PICK_DY:.0f} mm to the right; margin {min(bal_p):.1f} mm worst with an empty basket, {min(bal_pf):.1f} with {len(LOAD)} bricks ({bal_0:.1f} without the shift). The heap drawn stands {top_b:+.0f} mm from the rim and the held brick clears it: {R['load'] or 'yes'}. Same path at 5 poses with other objects (finger angle, clashes): {R['objects']}")
    else:
        print("pick to basket: FAILED, no clear drop pose or path found; floor pose:", R["floor"] or "clear")
    print(f"tool swap: by itself {'yes' if not sb[0] else 'NO, see clashes'} on paper: {sb[1]} poses checked with solids (rake back, brush out), clashes: {sb[0] or 'none'}. About {tt:.0f} s (60 deg/s and 0.15 s a pose, ASSUMED). Balance on three feet {min(bal_s)[0]:.1f} mm at worst ({min(bal_s)[1]}), body {DY:.0f} mm aside")
    print(f"    left arm at its own docks, gripper on, 10 poses each: {R['left'] or 'clear'}")
    print(f"    stroke: body down {STROKE:.0f} mm (belly {B_UP:.1f} to {B_END:.1f}), arm locked. Last 15 mm at 1 mm steps, mm to go / sideways mm / tilt deg / twist deg, worst of both docks:")
    for j in range(16):
        f = lambda kk: tuple(max(idl[i][kk][j][c] if c == 0 else abs(idl[i][kk][j][c]) for i in idl) for c in range(1, 4))
        print(f"      {15 - j:2d}: ideal {f('ideal')[0]:.2f} / {f('ideal')[1]:.2f} / {f('ideal')[2]:.2f};  servo steps {f('steps')[0]:.2f} / {f('steps')[1]:.2f} / {f('steps')[2]:.2f};  with play (95 %) {f('play')[0]:.2f} / {f('play')[1]:.2f} / {f('play')[2]:.2f}")
    print(f"    lead-in: the post may be {cap:.2f} mm off in the worst direction ({R['capture']}, solids, 0.25 mm steps), running clearance {G_SL} mm a side. Servo steps of {QS} deg: {worst('steps', 1):.2f} mm. Steps plus +-{PLAY} deg of play in every joint (ASSUMED), caddy placement included: {worst('play', 1):.2f} mm (95 %), {worst('play', 2):.2f} deg tilt. "
          f"With +-0.5 deg: {R['stroke_half']:.2f} mm, {'still inside' if R['stroke_half'] < cap else 'OUTSIDE the lead-in'}. If the firmware ignores that the round tips roll: {worst('no roll model', 1):.2f} mm, {'inside' if worst('no roll model', 1) < cap else 'OUTSIDE'}")
    d1, d2 = chassis_dock()
    print(f"    the same 15 mm against a dock on the chassis, made by the arm's own knee and ankle: {d1:.1f} mm of drift at this height, but only {d2:.2f} mm if the thigh passes level in mid-stroke")
    print(f"tools carried: 5: gripper fixed on the left arm (servo lead), and rake, brush, hook, magnet; four docks in the nose caddy, two for each arm (rake and brush right, hook and magnet left). An arm cannot reach the other arm's docks")
    print(f"servos: 15: 12 LX-16A size leg servos; 2 wrist servos SC09 size (NOT Hiwonder bus: own half-duplex port or an SC09-side bus needed, unchecked); 1 MG90S size gripper servo on a PWM pin. The dock uses none")
    print(f"mass: {m0:.0f} g with caddy, tools, gripper and an empty basket ({m0 - G['caddy'] - sum(G[f't_{k}'] + G['latch_on'] for k in KINDS) :.0f} g without caddy and tools). Boards {r4.BOARDS_G:.0f} g and screws ASSUMED; no battery, no leads. Centre of mass X {c0[0]:+.0f}, Y {c0[1]:+.0f}, {c0[2]:.0f} above the floor")
    bodyh = placed(s, [(n, B()) for n in BODY])
    F = [x for x in hits(bodyh, bodyh) if len(set(x.split("/"))) > 1 and set(x.split("/")) != {"tub", "rail_nose"}]
    F += [x for x in hits(placed(s, stand_things), bodyh)] + scene_hits(s, B(), qS, alltools, stand_things, focus=("FL", "FR", "RL", "RR"))
    print("clashes in the drawn pose (every leg, chassis, basket, caddy, tools, floor):", F or "none")
    print("against stock (stack_leg_arm where it differs):")
    for w in (f"better: docking path error {worst('steps', 1):.2f} mm (servo steps) against 9 mm for the leg-made path", f"better: basket {bn['ml']} ml; five tools carried, {4} swapped without a motor",
              f"worse: basket rim {rim:.0f} mm against leg top {legtop:.0f}", f"worse: {HANG:.0f} mm under the caddy, {ht[0] - lt[0]:.0f} mm long", f"worse: mass {m0:.0f} g",
              f"worse: front hip backward {h[1] - SPLAY:.0f} deg (stock 115)" if h[1] - SPLAY < 115 else "same: hip swing", f"worse: rear thigh up to {kr[1]:+.0f} (stock +112)", "worse: the caddy fills the view just ahead of a nose camera; the camera is NOT drawn"):
        print("   ", w)
    if "check" in sys.argv:
        raise SystemExit
    os.makedirs(os.path.join(HERE, "step"), exist_ok=True)
    for n, _ in plist:
        sol = s[n].union(s["rail_nose"]) if n == "tub" else s[n].union(s["rail_shin"]) if n == "shin" else s[n].union(s["rail_a"]).union(s["rail_b"]) if n == "post" else s[n]
        cq.exporters.export(sol, os.path.join(HERE, "step", f"{SLUG}_{n.replace('t_', 'tool_').replace('latch_on', 'latch')}.step"))

    from PIL import Image, ImageDraw
    def at(t, d, k):
        d = np.asarray(d, float)
        return tuple(np.asarray(t, float) + k * d / np.linalg.norm(d))
    mark = box(-210, 250, -1.2, 1.2, 0.05, 0.6)          # where the robot's centre line was before the shift
    vs, ts = mark.val().tessellate(0.1, 0.3)
    files["mark"] = os.path.join(TMP, "rad_mark.ply")
    lc.write_flat(files["mark"], np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts))
    COLOURS["mark"] = "#c2321f"
    def paste(name, parts, size=(1040, 780)):
        im = Image.new("RGB", size, "#f6f4f0")
        for path, (x, y, w, h), lab in parts:
            im.paste(Image.open(path).convert("RGB").resize((w, h), Image.LANCZOS), (x, y))
            dr = ImageDraw.Draw(im)
            if lab:
                f = lc.font(21, True)
                dr.rectangle((x + 8, y + 8, x + 24 + dr.textlength(lab, font=f), y + 40), fill="#1c1c1e")
                dr.text((x + 16, y + 11), lab, fill="white", font=f)
        out = os.path.join(TMP, name)
        im.save(out)
        return out
    loose = [("brick_r", Tr(205, 20, 0) @ Rz(30)), ("brick_y", Tr(178, -45, 0) @ Rz(110)), ("brick_b", Tr(60, 178, 0) @ Rz(75))]
    inb = lambda P: [(n, P @ M) for n, M in LOAD]
    # 1 hero
    t = (32, 5, 45)
    r1 = lc.shot("rad_1.png", files, flat(robot(B(), qS, alltools)) + stand_things + inb(B()) + loose, cam=at(t, (0.80, 0.40, 0.60), 1080), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    # 2 pick
    mk = [("mark", I4)]
    def pick_view(name, w, t, d, k, size):
        return lc.shot(name, files, flat(robot(Pk, dict(stp, FL=w), {"FL": GRIPP("hold", True), "FR": on_post("rake")})) + kt + inb(Pk) + loose[:2] + mk, cam=at(t, d, k), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp, size=size)
    hand = lambda w: [float(v) for v in (Pk @ sa.arm_mats(*w)["post"] @ BRICK_HELD @ np.array([0, 0, 8.0, 1.0]))[:3]]
    big, small, vd = (516, 470), (516, 304), (0.80, -0.52, 0.50)
    pa = pick_view("rad_2a.png", ways[0], (30, 22, 62), vd, 860, big)
    pb = pick_view("rad_2b.png", ways[-1], (30, 22, 78), vd, 860, big)
    pc = pick_view("rad_2c.png", ways[0], hand(ways[0]), (0.92, -0.30, 0.32), 330, small)
    pd = pick_view("rad_2d.png", ways[-1], hand(ways[-1]), (0.72, -0.62, 0.42), 380, small)
    r2 = paste("rad_2.png", [(pa, (0, 0, 516, 470), "1  grip on the floor"), (pb, (524, 0, 516, 470), "2  over the basket"), (pc, (0, 476, 516, 304), "close-up"), (pd, (524, 476, 516, 304), "close-up")])
    # 3 swap, four frames, same camera
    def frame(name, dy, b, arm, on, home):
        P = B(0, dy, b)
        q = stand_at(P, OTHER3 + (("FR",) if arm is None else ()), rho={"FR": WALK_R})
        if arm:
            q["FR"] = arm
        tools = {"FL": sa.grip("stow"), "FR": on_post(on) if on else ()}
        t = (98, -28, 60)
        return lc.shot(name, files, flat(robot(P, q, tools)) + [("caddy", SET)] + tools_in(SET, home) + inb(P), cam=at(t, (0.74, -0.72, 0.36), 690), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp, size=(520, 390))
    three = ["rake", "hook", "magnet"]
    f1 = frame("rad_3a.png", 0, B_LOW, None, None, list(KINDS))
    f2 = frame("rad_3b.png", DY, B_UP, arm_at(1, 0.0), None, list(KINDS))
    f3 = frame("rad_3c.png", DY, B_END, arm_at(1, TURN), "brush", three)
    f4 = frame("rad_3d.png", DY, B_UP, arm_at(1, TURN), "brush", three)
    r3 = paste("rad_3.png", [(f1, (0, 0, 516, 387), "1  crouch: caddy on the floor"), (f2, (524, 0, 516, 387), "2  body up, arm over the brush"),
                             (f3, (0, 393, 516, 387), "3  body down, wrist turns: locked"), (f4, (524, 393, 516, 387), "4  body up: brush fitted")])
    # 4 pulled apart
    P = Tr(-40, 0, -FLOOR)
    ap = [(n, P) for n in ("tub", "rail_nose", "board", "pillars", "board2")] + [("deck", P @ Tr(0, 0, 34)), ("basket", P @ Tr(0, 0, 72))] + [(n, P @ Tr(0, 0, 72 + 0) @ M) for n, M in LOAD]
    for l in LEG:
        ap += [(n, P @ side_S(l) @ Tr(XH, YH, 0) @ Rz(90)) for n in ("hip", "horn_hip")]
    ap += [("carrier", P @ Tr(24, 0, 0))]
    Cx = Tr(20, 0, 0)
    ap += [("caddy", Cx)]
    for n, kd in enumerate(("brush", "rake", "hook", "magnet")):
        sd, i = TOOL_HOME[kd]
        ap += [(m, Cx @ Tr(46, 0, 0) @ dock_M(i, sd) @ Tr(0, 0, SEAT)) for m in tool_parts(kd, True)]
    Q = Tr(-10, 128, KZ - FLOOR + 14) @ Rz(40)
    Kf = Tr(-XK, 0, -KZ)
    mt, ms = Kf @ M_thigh(0), Kf @ M_shin(0, 90)
    ap += [("coxa", Q @ Kf)] + [(n, Q @ Tr(0, 0, 34) @ Kf) for n in ("knee", "horn_knee")] + [("link", Q @ Tr(44, 0, 0) @ mt)] + [(n, Q @ Tr(44, 0, 38) @ mt) for n in ("foot", "horn_foot")]
    ap += [("shin_a", Q @ Tr(88, 0, 10) @ ms), ("wservo", Q @ Tr(88, 0, 52) @ ms)] + [(n, Q @ Tr(88, 0, -8) @ ms) for n in ("post", "rail_a", "rail_b", "boot_a")]
    t = (45, 45, 90)
    r4_ = lc.shot("rad_4.png", files, ap, cam=at(t, (0.82, 0.42, 0.52), 1200), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    lc.sheet(os.path.join(HERE, f"{SLUG}.png"), "Arm dock: it sets its tool caddy on the floor, then lowers its body into a tool",
             [f"Standing {ht[0] - lt[0]:.0f} x {ht[1] - lt[1]:.0f} x {ht[2]:.0f} mm with caddy. About {m0 / 1000:.2f} kg. Basket {bn['ml']} ml, about {bn['bricks']} loose 2x4 bricks. Five tools carried, four swap without a motor. 15 servos.",
              f"Docking stroke: arm locked, body down {STROKE:.0f} mm. Off line {worst('steps', 1):.2f} mm with servo steps, {worst('play', 1):.2f} mm with +-{PLAY} deg assumed play; the lead-in takes {cap:.2f} mm. Pick margin {min(min(bal_p), min(bal_pf)):.0f} mm, swap margin {min(bal_s)[0]:.0f} mm."],
             [(r1, "Decluttering: basket on top, rake on the right arm, gripper on the left\nThe other three tools ride in the caddy on the nose; the rake's dock is empty."),
              (r2, f"Pick: a brick goes from the floor into the basket\nBody shifted {-PICK_DX:.0f} mm back, {-PICK_DY:.0f} mm to its right. Red line on the floor: its centre line before the shift."),
              (r3, f"Swap: by itself, checked on paper only\nThe caddy stands still, so the body's own motion is the straight stroke. A {TURN:.0f} deg wrist turn locks the tool."),
              (r4_, "Pulled apart\nChassis, lid, basket, nose carrier, caddy with four docks, four tools, one arm leg.")],
             [("tub, lid", COLOURS["tub"]), ("basket", COLOURS["basket"]), ("caddy", CADDY_C), ("hip bracket, carrier", COLOURS["coxa"]), ("thigh", COLOURS["link"]), ("shin", COLOURS["shin"]), ("turning post", COLOURS["post"]), ("tool rails, gripper base", COLOURS["rail_a"]),
              ("rake", TOOL_C["rake"]), ("brush", TOOL_C["brush"]), ("hook", TOOL_C["hook"]), ("magnet", TOOL_C["magnet"]), ("latch", COLOURS["latch_on"]), ("leg servos", COLOURS["hip"]), ("small servos", COLOURS["wservo"])], cols=2)
    print("sheet written")
