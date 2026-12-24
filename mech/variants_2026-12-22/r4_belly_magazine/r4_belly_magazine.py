"""Round-4 variant "r4_belly_magazine" (2026-12-23): THE BELLY MAGAZINE. CONCEPT FOR REVIEW ONLY, nothing is fitted or ordered.

The idea: every leg ends in the quick-change socket of ../stack_leg_toolfoot. Spare tools hang upright in four slots at belly
level, two on each side of the board bay. The FLOOR is the robot's third hand:
  set out   squat until the tools' soles touch the floor and rise 2 mm (out of the slot's lip), slide the body diagonally with
            the feet planted: the tool stays standing. The four slots open in four different diagonals, so one slide frees one
            tool; the other three are pushed along by their slot walls.
  pick up   socket over the standing tool, shin plumb and the leg frozen, the other THREE legs lower the body: the socket comes
            straight down. That is what a 3-joint leg reaching for a lid rack cannot do (9 mm drift or 8 deg turn there).
  let go    the same pose backwards. The latch is opened by the ankle: folded past 108 deg (a pose walking never uses) the foot
            servo's case presses a push rod down the shin, and its wedge pulls the latch tongue open. Docking happens in that
            same tucked pose, so the latch is open going on too and the push needs no force. Standing up closes it.
  put away  squat beside the standing tool, slide the slot over its collar, stand up: it drops behind the lip.

Why the slots are BESIDE the board bay and not under the belly pan: a tool is 51 mm tall with its plug; under the pan it would
hang 51 mm below it, more than the whole belly clearance. In the empty coves beside the bay (between the hips, |x| < 48) the
plugs stand next to the tub wall and only 11 mm of tool shows below the belly. `check` prints both.

Changes to the stock chassis: none in tub or deck but eight drilled M3 holes. Changes to the tool-foot shin: push rod, its
guide, a crossbar on the latch pad, a 2 mm funnel at the socket's mouth, O-ring dropped, lead ends at the fork. All tools are
33 mm long under the collar (tool foot: 17), so the leg is ankle-to-floor 99.5 mm (stock 80): that length pays for the magazine.

ASSUMED: everything the stock design and the tool foot assume (servo case height, shaft offset, screw places); boards 60 g;
joint error +-0.5 deg per joint (servo step 0.24 deg plus play, not measured). PLACEHOLDERS: brush, hook, pogo connector, leads.

Frames as stock. Leg: x outward, z up, hip axis = z axis. Shin (= tool) frame: ankle axis at the origin, shin along -z.
Chassis: X forward, Y left, z = 0 underside of the hip servos. World: floor at z = 0, chassis lifted by H.
Run: SHELL_TMP=<dir> uv run --with cadquery --with mitsuba --with numpy --with scipy --with pillow python r4_belly_magazine.py [spp] [check]"""
import sys, os, math, json, hashlib
import numpy as np
import cadquery as cq
from scipy.spatial import ConvexHull
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(0, os.path.join(HERE, "..", "stack_leg_toolfoot"))
import stack_leg_toolfoot as q       # the quick-change tool foot; importing builds nothing
import r4_common as r4
sk, cc, lc = q.sk, q.cc, q.lc
from stack_leg_toolfoot import (box, rbox, zc, yc, xc, Rz, Tr, mv, tf, vol, boxed, hits, sweep, wedge_y, prism_z, plug_outline, plug, XK, KZ, FEM, YW, YG, XE,
                                ZF0, DZ1, XH, YH, NX, OFF, W, L, LEGS, NYLON, STEEL, MZ, PTOP, SQ, PLUG, CL, LE, SPLAY, RATED, RAIL_D, HY)
TMP, SLUG = lc.TMP, "r4_belly_magazine"

# ---- leg ----
WORK, COLLAR = 33.0, 3.0             # every tool: length under the collar; collar thickness
TIB = -MZ + COLLAR + WORK            # ankle axis -> floor
ZCB = MZ - COLLAR                    # underside of the collar (shin frame)
ZT = -TIB                            # sole
A0, PSI0 = 0.0, 90.0                 # drawn stance: thigh level, shin plumb
FLOOR = KZ - TIB
H0 = -FLOOR                          # chassis height in the drawn stance
R0 = XK + FEM                        # foot radius round the hip in the drawn stance
FUN = 2.0                            # funnel at the socket mouth
# ---- latch push rod (shin frame) ----
XHN, RHN, ZHN = -20.0, 2.0, -21.6    # nose of the rod under the foot servo's case: x, radius, rest height
ROD0, ROD1, ROD_Y = -12.3, -9.3, 5.4
TIPZ, TIPT, SLOPE = -58.0, 1.2, 0.6  # rod tip at rest, tip thickness, wedge slope
BARX = -10.8                         # inner face of the crossbar on the latch pad
NEED = 1.2                           # latch travel to clear the notch (as the tool foot's check)
AD, PD = 25.5, 115.5                 # docking pose: thigh up 25.5, shin folded 115.5 = plumb, latch held open
# ---- magazine ----
MX, MY = 22.0, 54.0                  # slot centres
ZL = 13.5                            # ledge (under the collar)
LEDGE, LIP, LIFT, SLIDE = 2.5, 1.5, 2.0, 30.0
SOLE = ZL - WORK                     # soles of the parked tools
HSQ = -(SOLE + LIFT)                 # chassis height in the set-out squat
# ---- basket ----
BX, BY, BZ1, BWALL, BFLR = 34.0, 64.0, 72.0, 2.0, 2.0     # outer half length, half width, rim
BIN = (2 * (BX - BWALL), 2 * (BY - BWALL), BZ1 - DZ1 - BFLR)
# ---- gripper tool (shin frame) ----
PVX, PVZ, HGX = 11.8, -79.0, -4.0    # finger pivot = micro servo shaft; thumb face
SY = 12.5                            # half height of the micro servo's case along y
OPEN = 60.0                          # drawn open angle for letting go
q.TIB, q.FLOOR = TIB, FLOOR

# ---------------------------------------------------------------- shin with latch rod
def frustum(h0, z0, h1, z1):
    return cq.Workplane("XY").workplane(offset=z0).rect(2 * h0, 2 * h0).workplane(offset=z1 - z0).rect(2 * h1, 2 * h1).loft()

def shin():
    s = q.shin().cut(frustum(PLUG / 2 + CL + FUN + 0.01, MZ - 0.01, PLUG / 2 + CL, MZ + FUN))        # funnel
    s = s.union(box(BARX - 0.1, -SQ - q.PROUD + 0.1, -2.4, 2.4, MZ + 1.0, MZ + 5.0))                   # stem on the latch pad ...
    s = s.union(box(BARX - 2.0, BARX, -6.4, 6.4, MZ + 1.0, MZ + 5.0))                                  # ... and the crossbar the wedge pulls
    g = rbox(-14.6, -SQ + 1.5, -8.0, 8.0, -50.0, -42.5, 1.5).cut(box(ROD0 - 0.25, ROD1 + 0.25, -ROD_Y - 0.25, ROD_Y + 0.25, -51, -41))
    return s.union(g.cut(box(-SQ, 0, -9, 9, -52, -41)))

def rod():                           # at rest
    r = box(ROD0, ROD1, -ROD_Y, ROD_Y, TIPZ + 3.0, -26.0)
    r = r.union(wedge_y([(ROD1, TIPZ), (ROD1 - TIPT, TIPZ), (ROD0, TIPZ + 3.0), (ROD1, TIPZ + 3.0)], -ROD_Y, ROD_Y))
    r = r.cut(box(-20, 0, -2.8, 2.8, TIPZ - 1, -51.0))                                                 # fork round the pad's stem
    return r.union(wedge_y([(ROD1, -26.0), (ROD0, -30.0), (XHN - 1.2, ZHN - 1.6), (XHN, ZHN + 0.6), (ROD0, -23.5), (ROD1, -23.5)], -ROD_Y, ROD_Y)).union(yc(XHN, ZHN, RHN, -ROD_Y, ROD_Y))

def rod_travel(psi):
    """How far the foot servo's lower face pushes the rod's nose down (0 above the threshold)."""
    b = math.radians(180.0 - psi)
    if psi < 95:
        return 0.0
    return max(0.0, ZHN + (W / 2 + RHN - XHN * math.cos(b)) / math.sin(b))

def latch_open(psi):                 # how far the wedge pulls the tongue out
    d = rod_travel(psi)
    return max(0.0, SLOPE * (d - (TIPZ - (MZ + 5.0))) - (-BARX - (-ROD1 + TIPT)))

def lead():                          # PLACEHOLDER: tool lead in the shin's groove
    gx = q.GROOVE[0]
    return box(gx - 1.6, gx - 0.1, -0.9, 0.9, q.POGO0 + 2.5, -30.0)

# ---------------------------------------------------------------- tools
def tplug(powered=False):
    """The tool foot's keyed plug with a taper: snug at the collar, 0.3 smaller at the top, last 3.5 mm a blunt point."""
    P = [(plug_outline(0.0), MZ - 0.5), (plug_outline(0.0), MZ + 5.5), (plug_outline(-0.3), PTOP - 3.5), (plug_outline(-1.8), PTOP)]
    p = prism_z(P[0][0], P[0][1], P[1][1])
    for (a, z0), (b, z1) in zip(P[1:], P[2:]):
        p = p.union(cq.Workplane("XY").workplane(offset=z0).polyline(a).close().workplane(offset=z1 - z0).polyline(b).close().loft(ruled=True))
    x0, x1, hw, z0, z1 = q.NOTCH
    p = p.cut(box(x0, x1, -hw, hw, z0, z1))
    return p.cut(box(-0.9, 0.9, -2.2, 2.2, ZCB - 1, PTOP)) if powered else p

def head(powered=False):             # what every tool shares: plug, collar, 12 mm neck for the slot
    c = rbox(q.CX0, q.CX1, -q.CY, q.CY, ZCB, MZ, 2.0)
    return tplug(powered).union(c).union(zc(0, 0, 6.0, ZCB - 5.0, ZCB + 0.1))

def t_walk():
    return head().union(zc(0, 0, 6.0, ZT + 8.0, ZCB))

def boot():                          # rubber cup with a flat sole: it has to stand by itself
    b = cq.Workplane("XY").circle(9.0).extrude(18.0).edges("<Z").fillet(2.5).edges(">Z").fillet(1.0).translate((0, 0, ZT))
    return b.cut(zc(0, 0, 6.0, ZT + 8.0, ZT + 19.0))

def t_brush():                       # PLACEHOLDER
    return head().union(rbox(-10, 10, -12, 12, ZT + 13.0, ZT + 22.0, 3.0)).union(zc(0, 0, 6.0, ZT + 20.0, ZCB))

def bristles():                      # PLACEHOLDER
    b = None
    for x in (-7, 0, 7):
        for y in (-9, -3, 3, 9):
            k = zc(x, y, 2.4, ZT, ZT + 13.0)
            b = k if b is None else b.union(k)
    return b

def t_hook():                        # PLACEHOLDER: a hook on a flat foot
    h = head().union(rbox(-4, 4, -4, 4, ZT + 2.0, ZCB, 1.5)).union(rbox(-9, 16, -8, 8, ZT, ZT + 3.0, 3.0))
    return h.union(rbox(12.5, 16, -5, 5, ZT + 1.0, ZT + 14.0, 1.2))

def t_grip():                        # gripper body: head, micro servo housing, thumb
    zt = ZCB - 5.0
    g = head(True).union(rbox(-10.3, 18.5, -SY - 2.0, SY, zt - 1.5, zt, 2.5))
    g = g.union(box(-10.3, 18.5, -SY - 2.0, -SY - 0.1, zt - 13.5, zt - 0.5)).union(box(17.0, 18.5, -SY - 2.0, 7.7, zt - 13.5, zt - 0.5))
    g = g.union(box(17.0, 21.3, 5.4, 7.7, zt - 13.5, zt - 1.0)).union(box(-10.3, -5.9, -SY - 2.0, 7.7, zt - 13.5, zt - 0.5))
    g = g.union(rbox(-10.3, -5.5, -9.0, 9.0, ZT + 1.5, zt - 13.4, 1.5))
    return g.cut(yc(PVX, PVZ, 2.7, -SY - 3, -SY))

def g_shoe():                        # TPU: thumb pad and sole
    return box(-5.5, HGX, -9, 9, ZT, ZT + 13.0).union(box(-10.3, -5.5, -9, 9, ZT, ZT + 1.5))

def g_servo():
    x1 = PVX + 5.0
    s = box(x1 - 22.5, x1, -SY, SY, PVZ - 6, PVZ + 6).union(box(x1 - 22.5 - 4.25, x1 + 4.25, SY - 4.5, SY - 2.5, PVZ - 6, PVZ + 6))
    return s.union(yc(PVX, PVZ, 2.9, SY, SY + 3.6))

def g_finger():                      # finger plumb = 15.8 mm from the thumb = one brick wide, tip on the floor
    f = box(PVX + 1.5, PVX + 5.2, -9.0, 9.0, ZT + 0.2, PVZ - 12.0).union(box(PVX + 1.5, PVX + 5.2, -17.2, 17.0, PVZ - 16.0, PVZ - 12.0))
    for y0, y1 in ((13.2, 17.0), (-17.2, -14.8)):
        f = f.union(yc(PVX, PVZ, 5.5, y0, y1)).union(box(PVX + 0.3, PVX + 5.2, y0, y1, PVZ - 16.0, PVZ))
    return f.union(yc(PVX, PVZ, 2.4, -15.0, -12.8)).cut(yc(PVX, PVZ, 3.0, 13.0, 16.2))

def g_fpad():
    return box(PVX, PVX + 1.5, -9.0, 9.0, ZT + 0.2, PVZ - 12.0)

def M_fing(phi):                     # finger angle: 0 plumb, + open
    a = math.radians(phi)
    R = np.array([[math.cos(a), 0, -math.sin(a), 0], [0, 1, 0, 0], [math.sin(a), 0, math.cos(a), 0], [0, 0, 0, 1.0]])
    return Tr(PVX, 0, PVZ) @ R @ Tr(-PVX, 0, -PVZ)

def phi_for(width):                  # finger angle whose tip stands `width` from the thumb face
    return math.degrees(math.asin((width + HGX - PVX) / (PVZ - ZT)))

TOOLS = dict(walk=("t_walk", "boot"), brush=("t_brush", "bristles"), hook=("t_hook",), grip=("t_grip", "g_shoe", "g_servo", "g_finger", "g_fpad"))
MOVES = ("g_finger", "g_fpad")

# ---------------------------------------------------------------- magazine (chassis frame, left side; the right one is its mirror)
def slot_ledge():                    # slot frame: u outward along the diagonal, z chassis
    p = rbox(-11.5, 12.0, -12.6, 12.6, ZL - LEDGE, ZL, 2.0)
    p = p.union(box(10.35, 12.0, -12.6, 12.6, ZL - 0.1, ZL + LIP))                                    # the lip the collar drops behind
    for s in (1, -1):
        y0, y1 = sorted((s * 10.4, s * 12.6))
        p = p.union(box(-11.0, 10.4, y0, y1, ZL - 0.1, ZL + 4.0))                                     # side guides hold the tool's yaw
    p = p.union(box(-11.0, -8.9, -12.6, 12.6, ZL - 0.1, ZL + 4.0))
    cut = zc(0, 0, 6.7, 0, 40).union(box(0, 20, -6.7, 6.7, 0, 40))
    return p.cut(cut).cut(prism_z([(9.0, -6.7), (12.5, -9.6), (12.5, 9.6), (9.0, 6.7)], 0, 40))        # flared mouth

def slot_clear():
    return box(-8.9, 40, -10.4, 10.4, ZL + LIP, 40).union(zc(0, 0, 6.7, 0, 40)).union(box(0, 40, -6.7, 6.7, 0, 40)).union(box(-8.9, 10.35, -10.4, 10.4, ZL, 40))

def mag():
    base = rbox(-46.0, 46.0, YW + 0.1, 49.0, ZL - LEDGE, ZL, 3.0).union(box(-46.0, 46.0, YW + 0.1, YW + 3.0, ZL - LEDGE, ZL + 6.0))
    base = base.cut(box(-5.2, 5.2, YW + 3.0, 41.0, ZL - 0.5, 40)).cut(box(-5.2, 5.2, YW, 41.0, 11.9, 40))   # under the deck screw boss
    base = base.union(box(-6.0, 6.0, YW + 0.1, YW + 3.0, -8.0, 11.5))
    base = base.union(cq.Workplane("YZ").polyline([(YW + 2, 11.5), (YW + 13, 11.5), (YW + 2, 1.0)]).close().extrude(2.4).translate((-1.2, 0, 0)))
    for sx in (1, -1):
        M = Tr(sx * MX, MY, 0) @ Rz(45 if sx > 0 else 135)
        base = base.cut(tf(slot_clear(), M)).union(tf(slot_ledge(), M))
    for sx in (1, -1):
        base = base.cut(yc(sx * 40.5, ZL + 3.2, 1.7, YW - 1, YW + 5))
    for z in (-4.5, 6.0):
        base = base.cut(yc(0, z, 1.7, YW - 1, YW + 5))
    return base

def M_slot(sx, sy):                  # tool frame -> chassis, parked; a proper turn, no mirroring
    return Tr(sx * MX, sy * MY, ZL - ZCB) @ Rz(math.degrees(math.atan2(sy, sx)))

# ---------------------------------------------------------------- basket
def basket():
    b = rbox(-BX, BX, -BY, BY, DZ1, BZ1, 14.0).edges("<Z").chamfer(2.0)
    b = b.cut(rbox(-BX + BWALL, BX - BWALL, -BY + BWALL, BY - BWALL, DZ1 + BFLR, BZ1 + 1, 12.0))
    lip = rbox(-BX, BX, -BY, BY, BZ1 - 3.0, BZ1, 14.0)
    lip = lip.cut(rbox(-BX + BWALL + 1, BX - BWALL - 1, -BY + BWALL + 1, BY - BWALL - 1, BZ1 - 4, BZ1 + 1, 11.0))
    b = b.union(lip)                                                                                   # thicker rim, inward
    for x in (-13.0, 0.0, 13.0):                                                                       # windows narrower than a small brick
        b = b.cut(rbox(x - 4.5, x + 4.5, -BY - 1, BY + 1, DZ1 + 9.0, BZ1 - 8.0, 4.0, "|Y"))
    for y in (-39.0, -26.0, -13.0, 0.0, 13.0, 26.0, 39.0):
        b = b.cut(rbox(-BX - 1, BX + 1, y - 4.5, y + 4.5, DZ1 + 9.0, BZ1 - 8.0, 4.0, "|X"))
    return b.union(rbox(-sk.WINX + 0.4, sk.WINX - 0.4, -sk.WINY + 0.4, sk.WINY - 0.4, DZ1 - 2.5, DZ1 + 0.1, 4.6).intersect(box(-BX, BX, -60, 60, 0, 50))
                   .cut(rbox(-BX + 3, BX - 3, -sk.WINY + 3, sk.WINY - 3, DZ1 - 3, DZ1, 3.0)))        # spigot in the lid's window

def bricks_in(layers=(9, 7, 3), seed=5):
    """A loose heap for the pictures: flat layers of 2x4 bricks at random places and angles, no two overlapping, inside the walls."""
    rnd, out, k = np.random.RandomState(seed), [], 0
    cols = ("brick_r", "brick_y", "brick_b")
    def rect(x, y, a, g=0.3):
        c, s_ = math.cos(math.radians(a)), math.sin(math.radians(a))
        return np.array([(x + c * u - s_ * v, y + s_ * u + c * v) for u, v in ((15.9 + g, 7.9 + g), (-15.9 - g, 7.9 + g), (-15.9 - g, -7.9 - g), (15.9 + g, -7.9 - g))])
    def apart(P, Q):
        for A in (P, Q):
            for i in range(2):
                e = A[i + 1] - A[i]
                n = np.array([-e[1], e[0]])
                p, q_ = P @ n, Q @ n
                if p.max() <= q_.min() or q_.max() <= p.min():
                    return True
        return False
    def inside(P):
        ix, iy, r = BX - BWALL - 1.2, BY - BWALL - 1.2, 11.0
        for x, y in np.abs(P):
            if x > ix or y > iy or (x > ix - r and y > iy - r and math.hypot(x - ix + r, y - iy + r) > r):
                return False
        return True
    for l, n in enumerate(layers):
        z = DZ1 + BFLR + 0.1 + 11.6 * l
        while True:
            L_ = []
            for _ in range(4000):
                if len(L_) == n:
                    break
                a = 90 + rnd.uniform(-9, 9) if l == 0 else rnd.uniform(0, 180)
                x, y = rnd.uniform(-24, 24), rnd.uniform(-54, 54)
                P = rect(x, y, a)
                if inside(P) and all(apart(P, Q) for Q, *_ in L_):
                    L_.append((P, x, y, a))
            if len(L_) == n:
                break
        for _, x, y, a in L_:
            out.append((cols[k % 3], Tr(x, y, z) @ Rz(a)))
            k += 1
    return out

# ---------------------------------------------------------------- robot in the world
GROUPS = dict(fixed=("hip", "horn_hip"), coxa=("coxa", "knee", "horn_knee"), thigh=("link", "foot", "horn_foot"), shin=("shin", "rail_shin", "pogo", "lead", "rod"))
CHASSIS = ("tub", "rail_nose", "deck", "board", "board2", "pillars")
NAMES = [n for n, _, _ in LEGS]
SGN = {n: (sx, sy) for n, sx, sy in LEGS}
FIXY = np.diag([1.0, -1.0, 1.0, 1.0])
MAGLOAD = {"front left": "walk", "front right": "brush", "rear left": "hook"}         # what the slots hold with the gripper on the front left leg
q.GROUPS = dict(GROUPS, shin=GROUPS["shin"] + ("t_walk", "boot"))
q.BODY = CHASSIS + ("mags", "parked", "basket")

def foot_at(name, r=R0, t=SPLAY, shift=(0.0, 0.0)):   # chassis plan position of a foot, plus an offset
    sx, sy = SGN[name]
    a = math.radians(t)
    return np.array([sx * (XH + r * math.cos(a)) + shift[0], sy * (YH + r * math.sin(a)) + shift[1]])

def ik(name, foot, bxy, H, zf=0.0):
    """Joint angles that put the middle of the sole on the floor point `foot` (zf above it) with the chassis at bxy, H.
    A leaning flat sole really stands on its edge: not corrected for."""
    sx, sy = SGN[name]
    x, y = sx * (foot[0] - bxy[0]) - XH, sy * (foot[1] - bxy[1]) - YH
    r, dz = math.hypot(x, y) - XK, zf - H - KZ
    c = (r * r + dz * dz - FEM ** 2 - TIB ** 2) / (2 * FEM * TIB)
    if abs(c) > 1:
        raise ValueError(f"{name} out of reach")
    p = math.acos(c)
    a = math.atan2(dz, r) + math.atan2(TIB * math.sin(p), FEM + TIB * math.cos(p))
    return math.degrees(math.atan2(y, x)), math.degrees(a), math.degrees(p)

def tool_mats(M, tool, phi=0.0):
    if np.linalg.det(M[:3, :3]) < 0:
        M = M @ FIXY                                                        # tools are never mirrored
    return [(n, M @ M_fing(phi) if n in MOVES else M) for n in TOOLS[tool]]

def leg_groups(name, ang, tool, phi=0.0):
    """[(group, part, chassis matrix)] of one leg."""
    sx, sy = SGN[name]
    S, m = np.diag([sx, sy, 1.0, 1.0]), sk.leg_mats(*ang)
    out = [(g, n, S @ m[g]) for g, ns in GROUPS.items() for n in ns if n != "rod"]
    out.append(("shin", "rod", S @ m["shin"] @ Tr(0, 0, -rod_travel(ang[2]))))
    return out + ([("shin", n, M) for n, M in tool_mats(S @ m["shin"], tool, phi)] if tool else [])

HEAP = bricks_in()
def body_mats(load=MAGLOAD, basket=True, heap=True, lift=0.0):
    out = [(n, np.eye(4)) for n in CHASSIS] + [("mag_l", np.eye(4)), ("mag_r", np.eye(4))] + ([("basket", np.eye(4))] if basket else [])
    for nm, t in load.items():
        out += tool_mats(Tr(0, 0, lift) @ M_slot(*SGN[nm]), t)
    return out + (HEAP if heap else [])

def robot(angs, tools, bxy=(0, 0), H=H0, load=MAGLOAD, phi=0.0, basket=True, heap=True):
    B = Tr(bxy[0], bxy[1], H)
    it = [(n, B @ M) for n, M in body_mats(load, basket, heap)]
    for nm in NAMES:
        it += [(n, B @ M) for _, n, M in leg_groups(nm, angs[nm], tools.get(nm), phi if nm == "front left" else 0.0)]
    return it

WALK4 = {n: "walk" for n in NAMES}
GRIP1 = dict(WALK4, **{"front left": "grip"})

def build():
    m = mag()
    s = dict(hip=cc.servo_hip(), horn_hip=cc.horns()[0], coxa=sk.coxa(), knee=sk.servo_knee(), horn_knee=sk.discs_y(XK, KZ), link=sk.link(), foot=sk.servo_foot(),
             horn_foot=sk.discs_y(FEM, 0), shin=shin(), rail_shin=q.rail_shin(), pogo=q.pogo(), lead=lead(), rod=rod(), t_walk=t_walk(), boot=boot(), t_brush=t_brush(),
             bristles=bristles(), t_hook=t_hook(), t_grip=t_grip(), g_shoe=g_shoe(), g_servo=g_servo(), g_finger=g_finger(), g_fpad=g_fpad(), tub=sk.tub(), rail_nose=sk.rail_nose(),
             deck=sk.deck(), board=sk.board(sk.BZ), board2=sk.board(sk.B2Z), pillars=sk.pillars(), mag_l=m, mag_r=m.mirror("XZ"), basket=basket(),
             brick_r=r4.brick(), brick_y=r4.brick(), brick_b=r4.brick(), cap=r4.cap(), wrapper=r4.wrapper(), small=r4.small_brick())
    for sx in (1, -1):                                                      # the only change to the tub: eight M3 holes
        for x, z in ((40.5, ZL + 3.2), (-40.5, ZL + 3.2), (0, -4.5), (0, 6.0)):
            s["tub"] = s["tub"].cut(yc(x, z, 1.7, *sorted((sx * (YW - 4), sx * (YW + 1)))))
    files, info, pts = {}, {}, {}
    for n, sol in s.items():
        mesh(n, sol, files, info, pts)
    return s, files, info, pts

def mesh(name, sol, files, info, pts):
    vs, ts = sol.val().tessellate(0.03, 0.15)
    V, F = np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts)
    files[name] = os.path.join(TMP, f"rbm_{name}.ply")
    lc.write_flat(files[name], V, F)
    info[name] = (sol.val().Volume(), V.min(0), V.max(0))
    pts[name] = V[ConvexHull(V).vertices]

# ---------------------------------------------------------------- weights, balance
SERVOS = ("hip", "knee", "foot")
def grams(n, info):
    if n in SERVOS: return r4.SERVO_G
    if n == "g_servo": return r4.MICRO_G
    if n in ("board", "board2"): return r4.BOARDS_G / 2
    if n.startswith("brick"): return r4.MASS["brick"]
    if n.startswith("horn") or n in ("pogo", "lead"): return 0.0            # discs are in the servo's weight
    if n == "pillars": return 6.0                                           # ASSUMED: eight-odd hollow spacers with screws
    return info[n][0] / 1000 * {"boot": 1.15, "g_shoe": 1.21, "g_fpad": 1.21}.get(n, NYLON)

def balance(items, s, info, cen={}):
    L_ = []
    for n, M in items:
        if n not in cen:
            c = s[n].val().Center()
            cen[n] = np.array([c.x, c.y, c.z, 1.0])
        L_.append((grams(n, info), (M @ cen[n])[:3]))
    return r4.com(L_)

# ---------------------------------------------------------------- clash check of a whole posture
OKPAIR = [{"shin", "rail_shin"}, {"shin", "pogo"}, {"shin", "lead"}, {"shin", "rod"}, {"t_walk", "boot"}, {"t_grip", "g_shoe"}, {"t_brush", "bristles"}, {"t_grip", "g_servo"}, {"g_finger", "g_servo"},
          {"g_finger", "g_fpad"}, {"t_grip", "pogo"}, {"pogo", "lead"}, {"g_finger", "t_grip"}, {"g_servo", "g_shoe"}, {"t_walk", "pogo"}]
def put(sol, M):                     # tf() is for rigid moves only: a mirrored matrix needs the solid mirrored first
    return tf(sol, M) if np.linalg.det(M[:3, :3]) > 0 else tf(sol.mirror("XZ"), M @ FIXY)

def place(s, items):
    out = {}
    for i, (n, M) in enumerate(items):
        m = put(s[n], M)
        out[f"{n}#{i}"] = (m,) + sk.bb(m)
    return out

def clean(h):
    return sorted(set("/".join(sorted(p.split("#")[0] for p in x.split("/"))) for x in h))

def leg_vs(s, name, ang, tool, world, phi=0.0, extra=()):
    """One moving leg (its hip bracket and outward, tool, held things) against a placed set, and against itself."""
    parts = [(g, n, M) for g, n, M in leg_groups(name, ang, tool, phi) if g != "fixed"]
    P = {g: place(s, [(n, M) for g_, n, M in parts if g_ == g] + (list(extra) if g == "shin" else [])) for g in ("coxa", "thigh", "shin")}
    out = []
    for g in P:
        out += hits(P[g], world)
    for a, b in (("coxa", "thigh"), ("coxa", "shin"), ("thigh", "shin")):
        out += hits(P[a], P[b])
    return clean(out)

def posture_hits(s, angs, tools, load=MAGLOAD, phi=0.0, extra_fl=(), basket=True, heap=False, floor_things=(), H=None, lift=0.0):
    """Every leg against the chassis, magazine, parked tools, basket and against its two neighbours, chassis frame."""
    out = []
    bodyset = place(s, body_mats(load, basket, heap, lift) + list(floor_things))
    legs_ = {}
    for nm in NAMES:
        ex = extra_fl if nm == "front left" else ()
        out += leg_vs(s, nm, angs[nm], tools.get(nm), bodyset, phi if nm == "front left" else 0, ex)
        legs_[nm] = place(s, [(n, M) for _, n, M in leg_groups(nm, angs[nm], tools.get(nm), phi if nm == "front left" else 0)] + list(ex))
    for a, b in (("front left", "front right"), ("front left", "rear left"), ("rear right", "front right"), ("rear right", "rear left"), ("front left", "rear right"), ("front right", "rear left")):
        out += hits(legs_[a], legs_[b])
    if H is not None:
        for nm in NAMES:
            for k, v in legs_[nm].items():
                if v[1][2] < -H - 1.5 and k.split("#")[0] not in ("boot", "bristles"):
                    out.append(f"{k}/floor")
    return clean(out)

# ---------------------------------------------------------------- poses
SH = 26.0                            # body shift (each step along the diagonal, away from the working leg)
SHV = -SH * np.array([0.604, 0.797])                                       # square to the line front right - rear left
def pick_robot(fl, H=H0, shift=SHV):
    feet = {n: foot_at(n) for n in NAMES}
    return {n: (fl if n == "front left" else ik(n, feet[n], shift, H)) for n in NAMES}
PATH = [("on the floor", (45, 0, 90)), ("lifted 25 mm", (45, 27, 101)), ("swung out", (45, 40, 70)), ("rising", (45, 60, 25)), ("overhead", (45, 78, -15)), ("folding in", (45, 90, -55)),
        ("coming over", (45, 95, -75)), ("over the basket", (45, 96, -88))]
RDOCK = 95.0                         # feet of the three standing legs set out this far from their hips for the low poses
SHD = -16.0 * np.array([0.604, 0.797])

def dock_robot(up, shift=SHD):
    """Front left leg frozen in the docking pose, the other three (feet planted) hold the body `up` mm above seated."""
    H = -(KZ + FEM * math.sin(math.radians(AD)) - TIB) + up
    return H, {n: ((45.0, AD, PD) if n == "front left" else ik(n, foot_at(n, RDOCK), shift, H)) for n in NAMES}

GRIPUP = 7.0                         # leaning, the gripper's wide sole stands on its edge: its middle rides this much higher
def squat_robot(t, H=HSQ, grip=False):           # set-out: t = 0 tool home, 1 = body slid SLIDE mm to the rear right
    u = np.array([1, 1]) / math.sqrt(2)
    b = u * SLIDE * (0.5 - t)
    return b, {n: ik(n, foot_at(n, 100.0), b, H, GRIPUP if grip and n == "front left" else 0.0) for n in NAMES}

# ---------------------------------------------------------------- insertion error
def allowed(h):
    """Sideways play in one axis with the plug h mm inside the mouth: socket funnel and bore against the plug's blunt point and taper."""
    ph = lambda t: 3.2 + 1.5 * t / 3.5 if t <= 3.5 else min(5.0, 4.7 + 0.3 * (t - 3.5) / 5.7)
    so = lambda u: PLUG / 2 + CL + max(0.0, FUN - u)
    return min(so(h - t) - ph(t) for t in np.linspace(0, h, 60)) if h > 0 else PLUG / 2 + CL + FUN - 3.2

def foot_fk(name, ang):
    sx, sy = SGN[name]
    return (np.diag([sx, sy, 1.0, 1.0]) @ sk.leg_mats(*ang)["shin"] @ np.array([0, 0, ZT, 1.0]))[:3]

def body_pose(angs, feet, H, bxy):
    """Rigid chassis pose (4x4) that best keeps three given joint-angle sets' feet on their floor points."""
    A = np.array([foot_fk(n, angs[n]) for n in feet])
    B = np.array([[*feet[n], 0.0] for n in feet])
    ca, cb = A.mean(0), B.mean(0)
    U, _, Vt = np.linalg.svd((A - ca).T @ (B - cb))
    D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))])
    M = np.eye(4)
    M[:3, :3] = Vt.T @ D @ U.T
    M[:3, 3] = cb - M[:3, :3] @ ca
    return M

def insertion_table(n_mc=400, play=0.5):
    """Last 15 mm in 1 mm steps: the socket's pose against the seated one, joint commands rounded to the servo's 0.24 deg step, and
    the 95 % value with a random +-play deg on every joint of all four legs (drawn once per run: play does not change from step to step)."""
    feet = {n: foot_at(n, RDOCK) for n in NAMES if n != "front left"}
    H, a0 = dock_robot(0)
    seat = Tr(SHD[0], SHD[1], H) @ sk.leg_mats(*a0["front left"])["shin"]
    st = 0.24
    rng = np.random.RandomState(1)
    J = rng.uniform(-play, play, (n_mc, 4, 3))
    def run(e):
        path = []
        for up in range(15, -1, -1):
            H, an = dock_robot(up)
            an = {n: tuple(np.round(np.array(an[n]) / st) * st + e[i]) for i, n in enumerate(NAMES)}
            path.append(body_pose(an, feet, H, SHD) @ sk.leg_mats(*an["front left"])["shin"])
        return path
    ref = r4.insertion(run(np.zeros((4, 3))), seat)
    al = [r4.insertion(run(e), seat) for e in J]
    side = np.array([[r[1] for r in rows] for rows in al])
    tilt = np.array([[r[2] for r in rows] for rows in al])
    tw = np.array([[abs(r[3]) for r in rows] for rows in al])
    rel = np.abs(side - side[:, :1])
    return [dict(up=15 - i, nom=ref[i][1], nomt=ref[i][2], p95=float(np.percentile(side[:, i], 95)), t95=float(np.percentile(tilt[:, i], 95)), w95=float(np.percentile(tw[:, i], 95)),
                 rel95=float(np.percentile(rel[:, i], 95)), allow=float(allowed(i))) for i in range(16)]

COLOURS = dict(cc.COLOURS, board2="#3f7d58", pillars=STEEL, t_walk="#7fb2e5", t_hook="#7fb2e5", t_brush="#7fb2e5", t_grip="#7fb2e5", bristles="#e4c79a", pogo="#c9a227", lead="#c8372d", rod="#e0457b",
               g_servo="#2f5fc0", g_finger="#e9e4d8", g_fpad="#141416", g_shoe="#141416", mag_l="#8fbf73", mag_r="#8fbf73", basket="#f3efe6", brick_r="#cc140f", brick_y="#f2b80d", brick_b="#0f40bf", cap="#cc140f",
               wrapper="#f2b80d", small="#0f40bf")
lc.ROUGH.update(pillars=0.15, board2=0.3, bristles=0.7, g_fpad=0.5, g_shoe=0.5, lead=0.4, pogo=0.15, rod=0.3)

# ---------------------------------------------------------------- things in the gripper, things on the floor
def held(width, length_across=True):  # an object standing on the sole level between the jaws, shin frame
    return Tr(HGX + width / 2, 0, ZT + 0.05) @ Rz(90 if length_across else 0)

def released(d, tool, slot="front left", up=0.0):
    """Chassis matrices of a tool standing on the floor after the body slid d mm away from it and rose `up`."""
    a = math.atan2(SGN[slot][1], SGN[slot][0])
    return tool_mats(Tr(d * math.cos(a), d * math.sin(a), LIFT - up) @ M_slot(*SGN[slot]), tool)

def slide_check(s, tool):
    """Tool against magazine, tub, lid, basket and the legs: the slide in 2 mm steps, then the body rising to 45 mm in 5 mm steps."""
    bad, load = [], {k: v for k, v in MAGLOAD.items() if k != "front left"}
    for d in np.arange(0, SLIDE + 0.1, 2.0):
        b, an = squat_robot(d / SLIDE)
        w = place(s, body_mats(load, lift=LIFT, heap=False) + [(n, M) for nm in ("front left", "rear left", "front right") for _, n, M in leg_groups(nm, an[nm], "walk")])
        bad += [f"slide {d:.0f}: {h}" for h in clean(hits(place(s, released(d, tool)), w))]
    for up in np.arange(5.0, 45.1, 5.0):
        b, an = squat_robot(1.0, HSQ + up)
        w = place(s, body_mats(load, heap=False) + [(n, M) for nm in ("front left", "rear left", "front right") for _, n, M in leg_groups(nm, an[nm], "walk")])
        bad += [f"rise {up:.0f}: {h}" for h in clean(hits(place(s, released(SLIDE, tool, up=up)), w))]
    return bad

def dock_check(s, tool):
    """The bare front left socket coming down on a standing tool, body 20 mm above seated down to seated, 1 mm steps over the last 15."""
    bad = []
    Ms = sk.leg_mats(45.0, AD, PD)["shin"]
    for up in [20.0] + list(np.arange(15.0, -0.1, -1.0)):
        H, an = dock_robot(up)
        T = place(s, tool_mats(Tr(0, 0, -up) @ Ms, tool))
        w = place(s, [(n, M) for _, n, M in leg_groups("front left", an["front left"], None) if n not in ("pogo", "shin")] + body_mats({k: v for k, v in MAGLOAD.items() if k != "front left"}, heap=False)
                  + [(n, M) for nm in NAMES[1:] for _, n, M in leg_groups(nm, an[nm], "walk")])
        bad += [f"up {up:.0f}: {h}" for h in clean(hits(T, w))]
        sh = put(s["shin"], Ms)                                               # plug against the socket: the tongue (inner wall) is held open, so it is left out
        k = [n for n, _ in tool_mats(Ms, tool)][0]
        core = s[k].cut(box(-20, -3.8, -2.6, 2.6, ZCB, 0))
        v = vol(tf(core, Tr(0, 0, -up) @ Ms), sh)
        if v > 0.5:
            bad.append(f"up {up:.0f}: plug/socket {v:.1f} mm3")
    return bad

def own_grid(s, info, pts, world, mode):
    """Grid 1 x 0.5 deg over knee and ankle (ankle kept under 107: beyond it the latch rod is pressed), all legs alike at 45 deg;
    best candidates checked with solids. crouch: lowest overall height, 5 mm under everything; tall: highest belly at half torque."""
    low = min(info["tub"][1][2], info["coxa"][1][2], SOLE if mode == "crouch" else 99)
    Pt = np.vstack([pts[n] for n in GROUPS["thigh"]])
    Ps = np.vstack([pts[n] for n in ("shin", "rail_shin", "t_walk", "rod")])
    out = []
    for al in np.arange(-36, 60.1, 1.0):
        zt = mv(sk.M_thigh(al), Pt)[:, 2]
        for ps in np.arange(20, 107, 0.5):
            Ms = sk.M_shin(al, ps)
            fl = mv(Ms, pts["boot"])[:, 2].min()
            zs = mv(Ms, Ps)[:, 2]
            if min(low, zt.min()) < fl + 5 or zs.min() < fl + 1.5 or al + 90 - ps > 40:
                continue
            fx = (Ms @ np.array([0, 0, ZT, 1.0]))[0]
            tq = r4_kg / 2 * abs(fx - XK) / 10
            legz = max(info["knee"][2][2], zt.max(), zs.max())
            r = dict(alpha=float(al), psi=float(ps), floor=float(fl), h=float(max(BZ1, legz) - fl), hleg=float(legz - fl), belly=float(info["tub"][1][2] - fl), tq=float(tq), fx=float(fx))
            if mode == "crouch" and tq < RATED:
                out.append((round(r["h"], 1), tq, len(out), r))
            if mode == "tall" and tq <= RATED / 2 and fx > XK:
                out.append((-round(r["belly"], 1), tq, len(out), r))
    out.sort()
    for n, (*_, r) in enumerate(out[:60]):
        if not leg_vs(s, "front left", (45.0, r["alpha"], r["psi"]), "walk", world):
            return dict(r, tried=n + 1)
    return None

def fold(s, info, pts, world):
    """Smallest plan rectangle, legs alike and each in its own quarter, resting on the parked tools' soles. Grid 5 x 5 x 5 deg, solid check."""
    G = {g: np.vstack([pts[n] for n in ns if n != "rod"] + ([pts["t_walk"], pts["boot"]] if g == "shin" else [])) for g, ns in GROUPS.items() if g != "fixed"}
    th = np.radians(np.arange(-20.0, 181.0, 5.0))
    ct, st = np.cos(th)[:, None], np.sin(th)[:, None]
    magy = max(info["mag_l"][2][1], 0)
    c = []
    for al in np.arange(-35, 111, 5.0):
        for ps in np.arange(-115, 107, 5.0):
            Q = np.vstack([G["coxa"], mv(sk.M_thigh(al), G["thigh"]), mv(sk.M_shin(al, ps), G["shin"])])
            if Q[:, 2].min() < SOLE:
                continue
            X, Y = XH + ct * Q[:, 0] - st * Q[:, 1], YH + st * Q[:, 0] + ct * Q[:, 1]
            for i in np.nonzero((X.min(1) >= 1) & (Y.min(1) >= 1))[0]:
                ln, wd = max(NX + RAIL_D, X[i].max()) + max(XE, X[i].max()), 2 * max(magy, Y[i].max())
                c.append((ln * wd, len(c), dict(theta=float(np.degrees(th[i])), alpha=float(al), psi=float(ps), length=float(ln), width=float(wd), h=float(max(BZ1, Q[:, 2].max()) - SOLE))))
    c.sort(key=lambda k: k[:2])
    for n, (*_, r) in enumerate(c[:80]):
        if not leg_vs(s, "front left", (r["theta"], r["alpha"], r["psi"]), "walk", world):
            return dict(r, tried=n + 1)
    return None

r4_kg = 1.1                          # the brief's robot mass for the torque numbers

# ---------------------------------------------------------------- main
if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 64
    s, files, info, PTS = build()
    g_of = lambda n: info[n][0] / 1000 * NYLON
    stand = {n: (45.0, A0, PSI0) for n in NAMES}
    def ext(items):
        P = np.vstack([mv(M, PTS[n]) for n, M in items])
        return P.min(0), P.max(0)
    LOAD4 = {n: "walk" for n in NAMES}
    # ------------------------------------------------ slow part, cached
    key = hashlib.md5((open(os.path.abspath(__file__)).read().split("# ---------------------------------------------------------------- pictures")[0]).encode()).hexdigest()
    cache = os.path.join(TMP, "rbm_analysis.json")
    R = json.load(open(cache)) if os.path.exists(cache) else {}
    if R.get("key") != key:
        R = dict(key=key)
        R["stand"] = posture_hits(s, stand, WALK4, load=dict(MAGLOAD, **{"front left": "grip"}), heap=True, H=H0)
        R["stand_grip"] = posture_hits(s, stand, GRIP1, heap=True, H=H0)
        R["mag"] = clean([h for h in (lambda b: hits(b, b))(place(s, body_mats({n: "grip" for n in NAMES}))) if h.split("/")[0] != h.split("/")[1] and "g_servo" not in h])
        nb = place(s, body_mats(MAGLOAD, heap=False) + [(n, M) for nm in ("front right", "rear left") for _, n, M in leg_groups(nm, stand[nm], "walk")])
        only = place(s, body_mats(MAGLOAD, heap=False))
        R["hip"] = sweep(lambda t: leg_vs(s, "front left", (t, A0, PSI0), "walk", nb), 45.0)
        R["hipg"] = sweep(lambda t: leg_vs(s, "front left", (t, A0, PSI0), "grip", nb), 45.0)
        R["knee"] = sweep(lambda x: leg_vs(s, "front left", (45.0, x, 90.0), "walk", only), 0.0)
        R["ankle"] = sweep(lambda x: leg_vs(s, "front left", (45.0, 20.0, x), "walk", {}), 90.0, span=235)
        R["ankleg"] = sweep(lambda x: leg_vs(s, "front left", (45.0, 20.0, x), "grip", {}), 90.0, span=235)
        R["crouch"], R["tall"] = own_grid(s, info, PTS, only, "crouch"), own_grid(s, info, PTS, only, "tall")
        R["fold"] = fold(s, info, PTS, only)
        R["path"] = []
        for obj, w in (("brick_r", 15.8), ("cap", 30.0)):
            for nm, a in PATH:
                an = pick_robot(a)
                Mo = sk.leg_mats(*a)["shin"] @ held(w)
                ph = phi_for(w)
                h = posture_hits(s, an, GRIP1, phi=ph, heap=True, extra_fl=[(obj, Mo)])
                g, c = balance(robot(an, GRIP1, SHV, phi=ph) + [("brick_r", Tr(*SHV, H0) @ Mo)], s, info)
                R["path"].append(dict(obj=obj, pose=nm, hits=h, kg=g, com=list(c), margin=r4.balance_margin(c, [foot_at(n) for n in NAMES[1:]]), at=list((Mo @ np.array([0, 0, 5.7, 1.0]))[:3])))
        a = PATH[-1][1]
        R["drop"] = posture_hits(s, pick_robot(a), GRIP1, phi=OPEN, heap=True)
        R["slide"] = {t: slide_check(s, t) for t in TOOLS}
        R["dock"] = {t: dock_check(s, t) for t in TOOLS}
        R["dockpost"] = []
        for up in (0.0, 15.0, 45.0):
            H, an = dock_robot(up)
            g, c = balance(robot(an, dict(WALK4, **{"front left": None}), SHD, H, load={k: v for k, v in MAGLOAD.items() if k != "front left"}), s, info)
            R["dockpost"].append(dict(up=up, hits=posture_hits(s, an, dict(WALK4, **{"front left": None}), H=H), margin=r4.balance_margin(c, [foot_at(n, RDOCK) for n in NAMES[1:]]), com=list(c), kg=g))
        R["squat"] = []
        for t in (0.0, 0.5, 1.0):
            b, an = squat_robot(t)
            g, c = balance(robot(an, WALK4, b, HSQ, load=dict(MAGLOAD, **{"front left": "grip"})), s, info)
            R["squat"].append(dict(t=t, hits=posture_hits(s, an, WALK4, H=HSQ, lift=LIFT, load={k: v for k, v in MAGLOAD.items() if k != "front left"}), margin=r4.balance_margin(c, [foot_at(n, 100.0) for n in NAMES]),
                                   psi=max(v[2] for v in an.values()),
                                   grip=posture_hits(s, squat_robot(t, grip=True)[1], GRIP1, H=HSQ, lift=LIFT, load={k: v for k, v in MAGLOAD.items() if k != "front left"})))
        R["ins"] = insertion_table()
        json.dump(R, open(cache, "w"), default=float)
    # ------------------------------------------------ numbers
    empty = robot(stand, WALK4, load=MAGLOAD, heap=False)
    lo, hi = ext([k for k in empty if k[0] != "basket"])
    _, hib = ext(empty)
    clo, chi = ext([(n, Tr(0, 0, H0) @ np.eye(4)) for n in CHASSIS + ("mag_l", "mag_r")])
    legtop = KZ + W / 2 + H0
    fx, fy = foot_at("front left")
    leg_n = {"coxa": 1, "link": 1, "shin": 1, "rail_shin": 0, "rod": 1, "t_walk": 1}
    leg_g = sum(g_of(n) for n in leg_n)
    ch_g = g_of("tub") + g_of("rail_nose") + g_of("deck")
    spare = {"gripper": g_of("t_grip") + g_of("g_finger"), "brush": g_of("t_brush"), "hook": g_of("t_hook")}
    tot, com0 = balance(robot(stand, WALK4, load=dict(MAGLOAD, **{"front left": "grip"}), heap=False), s, info)
    pr = ch_g + 4 * leg_g + 2 * g_of("mag_l") + g_of("basket") + sum(spare.values())
    bn = r4.basket_numbers(*BIN)
    cr, tl, fo = R["crouch"], R["tall"], R["fold"]
    print(f"R4 BELLY MAGAZINE. ankle to floor {TIB:.1f} mm, every tool {WORK:.0f} mm long under its collar, {PTOP - ZT:.0f} mm with its plug")
    print(f"overall standing: {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2]:.0f} mm to the hip stacks, {hib[2]:.0f} mm to the basket rim (stock 279 x 229 x 102); thighs level, shins plumb")
    print(f"chassis: {chi[0] - clo[0]:.0f} x {chi[1] - clo[1]:.0f} x {DZ1 - ZF0:.1f} mm with the magazine (stock 179 x 106 x 43.5)")
    print(f"stance: {2 * fx:.0f} x {2 * fy:.0f} mm")
    print(f"belly: {ZF0 + H0:.1f} mm under the tub, {SOLE + H0:.1f} mm under the parked tools (they cost {ZF0 - SOLE:.0f} mm). The same tools upright under the belly pan would need {PTOP - ZT + 1:.0f} mm of the {ZF0 + H0:.0f}: they do not fit")
    print(f"body top: {DZ1 + 3 - 3 + H0:.1f} mm lid, {BZ1 + H0:.1f} mm basket rim")
    print(f"leg top: {legtop:.1f} mm")
    print(f"leg height: {legtop:.1f} mm, floor to the top of the knee servo")
    print(f"lowest crouch: {cr['h']:.1f} mm to the basket rim, {cr['hleg']:.1f} mm to the leg top with the basket off, 5 mm under the parked tools; thigh {cr['alpha']:+.0f}, shin {cr['psi']:.1f} deg, torque {cr['tq']:.1f} (grid search, candidate {cr['tried']})")
    print(f"tallest stand: belly {tl['belly']:.1f} mm; thigh {tl['alpha']:+.0f}, shin {tl['psi']:.1f} deg, torque {tl['tq']:.1f}")
    print(f"printed: {pr:.0f} g nylon/PLA: chassis {ch_g:.0f} in 2, legs 4 x {leg_g:.0f} in {4 * sum(leg_n.values())}, magazine 2 x {g_of('mag_l'):.0f}, basket {g_of('basket'):.0f}, spare tools {sum(spare.values()):.0f} in 4")
    h0, h1, a_, b_ = R["hip"]
    print(f"hip swing: {45 - h0:.0f} forward, {h1 - 45:.0f} backward of the drawn pose (stops: {a_} / {b_}); with the gripper {45 - R['hipg'][0]:.0f} / {R['hipg'][1] - 45:.0f} ({R['hipg'][2]} / {R['hipg'][3]})")
    print(f"knee range: {R['knee'][0]:+.0f} to {R['knee'][1]:+.0f} (stops: {R['knee'][2]} / {R['knee'][3]})")
    print(f"ankle range: {R['ankle'][0]:+.0f} to {R['ankle'][1]:+.0f} (stops: {R['ankle'][2]} / {R['ankle'][3]}); with the gripper {R['ankleg'][0]:+.0f} to {R['ankleg'][1]:+.0f}. Above 108 the latch rod is pressed, so walking must stay below")
    print(f"knee torque: {r4_kg / 2 * FEM / 10:.1f} kg.cm in a trot at 1.1 kg, {tot / 1000 / 2 * FEM / 10:.1f} at the estimated mass, of {RATED:.0f}")
    print(f"folded: {fo['length']:.0f} x {fo['width']:.0f} mm, {fo['h']:.0f} high, basket on, resting on the parked tools; hip {fo['theta']:.0f}, thigh {fo['alpha']:.0f}, shin {fo['psi']:.0f} (candidate {fo['tried']})")
    zmax = max((sk.M_shin(al, ps) @ np.array([0, 0, ZT, 1.0]))[2] for al in np.arange(R["knee"][0], R["knee"][1] + .1, 2) for ps in np.arange(R["ankle"][0], R["ankle"][1] + .1, 2))
    print(f"reach: {XK + FEM + TIB:.0f} mm from the hip axis, straight; highest touch {zmax + H0:.0f} mm above the floor (geometry only)")
    pay = (RATED / 2 * 10000 - q.own_moment(s, info, 0.0, 0.0, GROUPS["shin"] + TOOLS["walk"])) / (FEM + TIB)
    payg = (RATED / 2 * 10000 - q.own_moment(s, info, 0.0, 0.0, GROUPS["shin"] + TOOLS["grip"])) / (FEM + TIB)
    print(f"payload: {pay:.0f} g at the walking tip, leg level, knee at half rating; {payg:.0f} g with the gripper")
    print(f"tool mount: socket at every shin end (one tool), standard 22 mm rail on every shin, {TIB + q.RZ0:.0f} to {TIB + q.RZ1:.0f} mm above the floor, and the nose rail")
    print(f"per leg: {leg_g:.0f} g in {sum(leg_n.values())} pieces (bracket, thigh, shin, latch rod, walking tip), no pin joint, 33 screws, 1 small return spring for the rod (NOT drawn), 1 pogo pair")
    print(f"lid space: basket covers {2 * BX:.0f} x {2 * BY:.0f} mm over the lid (72 x 66 clear of the hip stacks on stock); the lid itself carries nothing else; basket rim {BZ1 - (KZ + W / 2):.1f} mm above the knee servos")
    print(f"basket: {BIN[0]:.0f} x {BIN[1]:.0f} x {BIN[2]:.0f} mm inside (corners rounded), {bn['ml']} ml as a box, {bn['bricks']} bricks loose (volume x 0.45 / 5.73); lifts off by hand; rim {BZ1 + H0:.0f} mm above the floor; {len(HEAP)} drawn")
    for obj in ("brick_r", "cap"):
        rows = [r for r in R["path"] if r["obj"] == obj]
        print(f"pick to basket ({obj}): front left leg, {len(rows)} poses, body shift {SH:.0f} mm, least margin {min(r['margin'] for r in rows):.1f} mm, mass {rows[0]['kg']:.0f} g with {len(HEAP)} bricks; clashes: {[(r['pose'], r['hits']) for r in rows if r['hits']] or 'none'}")
    for r in R["path"][:len(PATH)]:
        print(f"    {r['pose']:16s} margin {r['margin']:.1f}  brick at {np.round(r['at'], 0)} (chassis)")
    print(f"    finger open {OPEN:.0f} over the basket: {R['drop'] or 'no clash'}. Jaws: brick at {phi_for(15.8):+.0f} deg, cap at {phi_for(30):+.0f}, shut {phi_for(0.5):+.0f}")
    print(f"    throat {(ZCB - 18.5) - ZT:.1f} mm: brick, small brick, cap (11.4 to 12 high) yes; wrapper 20 high and capsule 24 high NO, unless the wrapper squashes flat. Finger tip force at stall 2.0 kg.cm / {PVZ - ZT:.1f} mm = {2.0 * 98.1 / (PVZ - ZT):.1f} N")
    print("tool swap, set-out slide (2 mm steps) and rise:", {k: v or "clear" for k, v in R["slide"].items()})
    print("tool swap, socket coming down (20 mm, 1 mm steps over the last 15):", {k: v or "clear" for k, v in R["dock"].items()})
    print(f"tool swap, squat with feet {100:.0f} mm from the hips, chassis {HSQ:.1f} up (belly {HSQ + ZF0:.1f}):", [(r["t"], r["hits"] or "clear", f"margin {r['margin']:.0f}", f"max ankle {r['psi']:.0f}", "gripper on its sole's edge: " + (str(r["grip"]) if r["grip"] else "clear")) for r in R["squat"]])
    print(f"tool swap, docking on three feet {RDOCK:.0f} mm from the hips, body shift {np.hypot(*SHD):.0f} mm:", [(r["up"], r["hits"] or "clear", f"margin {r['margin']:.1f}") for r in R["dockpost"]])
    fl = np.array([*(np.array(foot_at("front left", XK + FEM * math.cos(math.radians(AD)))) + SHD)])
    a, b = foot_at("front right", RDOCK), foot_at("rear left", RDOCK)
    e = (b - a) / np.linalg.norm(b - a)
    cr2 = lambda p, q_: float(p[0] * q_[1] - p[1] * q_[0])
    dist = abs(cr2(e, fl - a))
    c0 = np.array(R["dockpost"][0]["com"][:2])
    push = {}
    for sh in (0.0, 25.0):
        c = c0 + np.array([0.604, 0.797]) * sh
        push[sh] = R["dockpost"][0]["kg"] / 1000 * 9.81 * cr2(e, c - a) * np.sign(cr2(e, fl - a)) / dist
    print(f"tool swap, push available on the tool: {max(push[0.0], 0):.1f} N with the body balanced on three feet, {push[25.0]:.1f} N after leaning it 25 mm towards the tool. The snap latch alone would need about 6 N (tongue 3.9 N on a 41 deg ramp, mu 0.3): "
          f"NOT enough weight on three feet, which is why the latch is held open while docking and only friction is left (NOT computed)")
    print(f"latch rod: starts to press at 108 deg, tongue needs {NEED} mm; pulled {latch_open(114):.1f} at 114, {latch_open(PD):.1f} at {PD} (docking pose), {latch_open(119):.1f} at 119; belly {-(KZ + FEM * math.sin(math.radians(AD)) - TIB) + ZF0:.1f} mm and parked tools {SOLE - (KZ + FEM * math.sin(math.radians(AD)) - TIB):.1f} mm above the floor there")
    print("tool swap, insertion error, last 15 mm in 1 mm steps (mm to go | servo-step rounding: side mm, tilt deg | with +-0.5 deg play on every joint, 95 %: side, tilt, twist | change since entry, 95 % | room in the socket):")
    for r in R["ins"]:
        print(f"    {r['up']:3d} | {r['nom']:.2f} {r['nomt']:.2f} | {r['p95']:.2f} {r['t95']:.2f} {r['w95']:.2f} | {r['rel95']:.2f} | {r['allow']:.2f}")
    ins = R["ins"]
    print(f"    at entry {ins[0]['p95']:.1f} of {ins[0]['allow']:.1f} mm used: {ins[0]['allow'] - ins[0]['p95']:.1f} mm left for aiming over the tool. A tool that could not move would jam from {next(r['up'] for r in ins if r['p95'] > r['allow'])} mm to go; "
          f"it stands loose and has to lean {math.degrees(math.atan(ins[0]['p95'] / (PTOP - ZT))):.1f} deg or slide {ins[0]['p95']:.1f} mm (NOT tested)")
    print(f"tools carried: 7 = one on each of 4 feet + 3 in the 4 belly slots (gripper or the spare walking tip front left, brush front right, hook rear left; rear right free for a fourth)")
    print("servos: 12 Hiwonder bus servos + 1 micro servo in the gripper tool (own 3-wire lead through the pogo pins to the board, not on the bus)")
    print(f"mass: {tot:.0f} g with servos {12 * r4.SERVO_G:.0f}, boards 60 (assumed), all tools, empty basket; NO battery, screws or cables in it")
    print("clashes: standing", R["stand"] or "none", "| gripper on", R["stand_grip"] or "none", "| four grippers in the magazine", R["mag"] or "none")
    for t in ("better: whole lid free for the basket (64 x 124 against a 72 x 66 mm lid space); swap comes straight down; belly 38 against 28 under the tub",
              f"worse: {legtop - 102.1:.0f} mm taller at the hips, {hib[2] - 102.1:.0f} at the basket rim; magazine {chi[1] - clo[1]:.0f} mm wide against 106; +{leg_g - 48:.0f} g and 2 pieces per leg; hip swing back {h1 - 45:.0f} against 115"):
        print("against stock:", t)
    if "check" in sys.argv:
        raise SystemExit
    # ---------------------------------------------------------------- pictures
    from PIL import Image, ImageDraw
    os.makedirs(os.path.join(HERE, "step"), exist_ok=True)
    for n in ("tub", "deck", "coxa", "link", "shin", "rod", "t_walk", "t_brush", "t_hook", "t_grip", "g_finger", "mag_l", "mag_r", "basket"):
        sol = s[n].union(s["rail_shin"]) if n == "shin" else s[n].union(s["rail_nose"]) if n == "tub" else s[n]
        cq.exporters.export(sol, os.path.join(HERE, "step", f"{SLUG}_{n}.step"))
    fr = rbox(-XE, NX, -YH - OFF, YH + OFF, 0.0, 0.5, 6.0).cut(rbox(-XE + 3, NX - 3, -YH - OFF + 3, YH + OFF - 3, -1, 1, 5.0))
    mesh("mark", fr, files, info, PTS)
    COLOURS["mark"] = "#e8891f"

    def at(target, d, dist):
        d = np.asarray(d, float)
        return tuple(np.asarray(target, float) + dist * d / np.linalg.norm(d))
    def frame(tag, items, t, d, dist, size, text=None, arrows=()):
        """One render, with a label and arrows drawn between two world points."""
        cam = at(t, d, dist)
        p = lc.shot(f"rbm_{tag}.png", files, items, cam=cam, target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp, size=size)
        im = Image.open(p).convert("RGB")
        dr = ImageDraw.Draw(im)
        f = np.array(t, float) - cam; f /= np.linalg.norm(f)
        r = np.cross(f, [0, 0, 1]); r /= np.linalg.norm(r)
        u = np.cross(r, f)
        k = size[0] / 2 / math.tan(math.radians(12))
        def pr(P):
            v = np.array(P, float) - cam
            return np.array([size[0] / 2 + k * v @ r / (v @ f), size[1] / 2 - k * v @ u / (v @ f)])
        for a, b in arrows:
            a, b = pr(a), pr(b)
            e = (b - a) / np.linalg.norm(b - a)
            n = np.array([-e[1], e[0]])
            for col, w in (("white", 13), ("#d4145a", 7)):
                g = 4 if col == "white" else 0
                dr.line([tuple(a), tuple(b - 10 * e)], fill=col, width=w)
                dr.polygon([tuple(b + g * e), tuple(b - (20 + g) * e + (13 + g) * n), tuple(b - (20 + g) * e - (13 + g) * n)], fill=col)
        if text:
            fo_ = lc.font(19, True)
            dr.rectangle((0, 0, 16 + int(dr.textlength(text, font=fo_)), 30), fill="#f6f4f0")
            dr.text((8, 3), text, fill="#161616", font=fo_)
        return im
    def paste(tag, size, tiles):
        im = Image.new("RGB", size, "#f6f4f0")
        for i, x, y in tiles:
            im.paste(i, (x, y))
        p = os.path.join(TMP, f"rbm_{tag}.png")
        im.save(p)
        return p
    W0 = lambda x, y, a=0: Tr(x, y, 0.1) @ Rz(a)
    phb = phi_for(15.8)
    # 1 hero: gripper on the front left foot, bricks in the basket
    litter = [("brick_y", W0(196, 22, 25)), ("brick_b", W0(165, -20, 100)), ("brick_r", W0(60, 176, 60)), ("cap", W0(196, -62))]
    r1 = paste("hero", (1040, 780), [(frame("h", robot(stand, GRIP1, phi=phb) + litter + [("brick_y", Tr(0, 0, H0) @ sk.leg_mats(*stand["front left"])["shin"] @ held(15.8))], (24, 6, 44), (0.80, 0.36, 0.60), 1010, (1040, 780)), 0, 0)])
    # 2 pick
    def pick_items(i, obj="brick_r"):
        a = PATH[i][1]
        return robot(pick_robot(a), GRIP1, SHV, phi=phb) + [(obj, Tr(*SHV, H0) @ sk.leg_mats(*a)["shin"] @ held(15.8)), ("mark", np.eye(4)), ("brick_y", W0(196, 30, 25)), ("brick_b", W0(170, -40, 100))]
    v = (0.93, -0.02, 0.36)
    big = [(frame("p0", pick_items(0), (24, 20, 74), v, 830, (518, 480), "1  grip on the floor"), 0, 0), (frame("p7", pick_items(7), (24, 20, 74), v, 830, (518, 480), "5  over the basket, let go"), 522, 0)]
    big += [(frame(f"p{i}", pick_items(i), (20, 30, 110), v, 1080, (344, 296), tx), x, 484) for i, x, tx in ((2, 0, "2  lift"), (4, 348, "3  overhead"), (6, 696, "4  fold in"))]
    r2 = paste("pick", (1040, 780), big)
    # 3 swap
    noFL = {k: x for k, x in MAGLOAD.items() if k != "front left"}
    b1, a1 = squat_robot(1.0)
    B1 = Tr(b1[0], b1[1], HSQ)
    g1 = [(n, B1 @ M) for n, M in released(SLIDE, "grip")]
    pg = (B1 @ released(SLIDE, "grip")[0][1] @ np.array([0, 0, ZT, 1]))[:3]
    f1 = frame("s1", robot(a1, WALK4, b1, HSQ, load=noFL) + g1, (36, 50, 44), (0.22, 0.90, 0.40), 660, (518, 388), "1  squat, slide back: the gripper stays",
               [((pg[0] - 20, pg[1] + 2, 6), (pg[0] - 78, pg[1] - 30, 6))])
    Hs, _ = dock_robot(0)
    Ms = Tr(SHD[0], SHD[1], Hs) @ sk.leg_mats(45.0, AD, PD)["shin"]
    Hu, a2 = dock_robot(26)
    tip = [(n, Tr(48, -52, 0) @ M) for n, M in tool_mats(Ms, "walk")]
    bare = dict(WALK4, **{"front left": None})
    pt = (Ms @ np.array([0, 0, ZT, 1]))[:3]
    f2 = frame("s2", robot(a2, bare, SHD, Hu, load=noFL) + tool_mats(Ms, "grip") + tip, (74, 56, 58), (0.62, 0.72, 0.36), 600, (518, 388), "2  three legs lower the bare socket onto it",
               [((pt[0] + 26, pt[1] - 22, 112), (pt[0] + 26, pt[1] - 22, 70))])
    f3 = frame("s3", robot({n: ik(n, foot_at(n), (0, 0), H0) for n in NAMES}, GRIP1, load=noFL) + [(n, Tr(XH * 0 + 62, -8, 0) @ M) for n, M in tool_mats(Ms, "walk")], (66, 50, 56), (0.62, 0.72, 0.36), 700, (518, 388), "3  stand up: the latch shuts")
    b4, a4 = squat_robot(0.62, grip=True)
    B4 = Tr(b4[0], b4[1], HSQ)
    m4 = [(n, B4 @ M) for n, M in released(SLIDE * 0.62, "walk")]
    p4 = (m4[0][1] @ np.array([0, 0, ZT, 1]))[:3]
    f4 = frame("s4", robot(a4, GRIP1, b4, HSQ, load=noFL, phi=0) + m4, (52, 46, 40), (0.30, 0.90, 0.36), 640, (518, 388), "4  slide the empty slot onto the old foot",
               [((p4[0] - 78, p4[1] - 24, 6), (p4[0] - 20, p4[1] + 8, 6))])
    r3 = paste("swap", (1040, 780), [(f1, 0, 0), (f2, 522, 0), (f3, 0, 392), (f4, 522, 392)])
    # 4 pulled apart
    P = Tr(0, 0, 100)
    ap = [(n, P) for n in CHASSIS] + [("basket", P @ Tr(0, 0, 62))] + [(n, P @ Tr(0, 0, 62) @ M) for n, M in HEAP]
    ap += [("mag_l", P @ Tr(0, 34, -8)), ("mag_r", P @ Tr(0, -34, -8))]
    for nm in NAMES:
        sx, sy = SGN[nm]
        ap += [(n, P @ np.diag([sx, sy, 1.0, 1.0]) @ sk.leg_mats(*stand[nm])["fixed"]) for n in GROUPS["fixed"]]
    for nm, tl_ in (("front left", "grip"), ("rear left", "hook"), ("rear right", "walk"), ("front right", "brush")):
        sy = SGN[nm][1]
        ap += tool_mats(P @ Tr(0, 34 * sy, -56) @ M_slot(*SGN[nm]), tl_)
    lg_ = sk.leg_mats(SPLAY, A0, PSI0)
    C = P @ Tr(0, -20, -18) @ FIXY @ Tr(0, 0, 0)
    out = lambda g, d_, dz: P @ FIXY @ lg_["coxa"] @ Tr(d_, 0, dz) @ np.linalg.inv(lg_["coxa"]) @ lg_[g]
    ap += [("coxa", out("coxa", 62, -10)), ("knee", out("coxa", 62, 28)), ("horn_knee", out("coxa", 62, 28)), ("link", out("thigh", 112, 20)), ("foot", out("thigh", 112, 58)), ("horn_foot", out("thigh", 112, 58)),
           ("shin", out("shin", 158, 34)), ("rail_shin", out("shin", 158, 34)), ("pogo", out("shin", 158, 34)), ("lead", out("shin", 158, 34)), ("rod", out("shin", 134, 34)), ("t_walk", out("shin", 158, 8)), ("boot", out("shin", 158, -8))]
    r4_ = paste("apart", (1040, 780), [(frame("a", ap, (40, -84, 92), (0.86, 0.30, 0.46), 1190, (1040, 780)), 0, 0)])
    mm = min(r["margin"] for r in R["path"])
    lc.sheet(os.path.join(HERE, f"{SLUG}.png"), "Round 4: belly magazine. The robot stands its tools on the floor and lowers a leg onto them",
             [f"Four belly slots beside the board bay, tools changed with the floor as the third hand. {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} mm, {hi[2]:.0f} high at the hips, {hib[2]:.0f} at the basket rim. Belly {ZF0 + H0:.0f} mm, parked tools {SOLE + H0:.0f} mm off the floor.",
              f"Basket {BIN[0]:.0f} x {BIN[1]:.0f} x {BIN[2]:.0f} mm, {bn['ml']} ml, about {bn['bricks']} loose 2x4 bricks. {tot / 1000:.2f} kg without battery and screws, 12 bus servos + 1 micro servo.",
              f"Swap checked for clashes on paper only; landing on the tool needs {ins[0]['allow'] - ins[0]['p95']:.1f} mm aim after a step (not tested). Brush, hook and pogo pins are placeholders; servo holes assumed."],
             [(r1, f"Carrying: gripper on the front left foot, {len(HEAP)} bricks in the basket\nSpare tools hang in the green slots under the basket's overhang."),
              (r2, f"Pick: from the floor, over the leg's own hip, into the basket\nOrange frame: where the body stood before shifting {SH:.0f} mm back. Balance margin {mm:.0f} mm or more."),
              (r3, "Swap by itself: set out, step on, stand up, put the old foot away\nLatch opens only with the ankle tucked past 108 deg. Steps between the pictures not checked."),
              (r4_, "Pulled apart: basket, chassis, two magazine halves with their tools, one leg\nPink: the push rod that opens the latch when the foot servo's case leans on it.")],
             [("tub", COLOURS["tub"]), ("deck", COLOURS["deck"]), ("magazine", COLOURS["mag_l"]), ("basket", COLOURS["basket"]), ("hip bracket", COLOURS["coxa"]), ("thigh", COLOURS["link"]), ("shin + socket", COLOURS["shin"]),
              ("latch rod", COLOURS["rod"]), ("tool rails", COLOURS["rail_nose"]), ("tools", COLOURS["t_walk"]), ("finger", COLOURS["g_finger"]), ("rubber", COLOURS["boot"]), ("servos", COLOURS["hip"]), ("micro servo", COLOURS["g_servo"]),
              ("boards", COLOURS["board"])], cols=2)
    print("sheet written")
