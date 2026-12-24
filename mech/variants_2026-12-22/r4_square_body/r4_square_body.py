"""Round-4 design "r4_square_body" (2026-12-23): A SQUARE ROBOT WITH NO FRONT. CONCEPT FOR REVIEW ONLY, nothing is fitted or ordered.

The idea: hips on the corners of a square, four identical legs, a square basket in the middle, one tool dock in the middle of
each side. Turn the robot by 90 deg and it is the same robot.

Boards. Ways to pack two 100 x 60 boards between four hip servos (`check` prints the spacings):
  square to the body, servos along the long sides: smallest (hips 92 mm apart), but each hip then swings from straight ahead to a
    bit past square, not to both neighbouring sides, so the docks could not be shared;
  square to the body, servos on the diagonals: hips 127 mm apart. CROSSING the boards gains nothing: a servo's inner corners meet
    the edge of one board or the other at the same place (a first drawing with 112 mm had the servos inside the boards);
  the normal stack TURNED 45 deg, servos on the diagonals: two servos face the boards' short ends squarely, hips 120 mm apart.
    DRAWN. Boards keep their M3 holes, posts and pillars; the space beside the long edges stays free for leads.

Shared docks. A tool parked in one pose can be reached from two hips only if its axis lies in both legs' planes: it must hang
plumb, half way between them. The push-on arc has no turn and no jam where the shin is square to the thigh, so the thigh is level
there. If the two leg planes also cross at 90 deg, a plain SQUARE plug fits both legs. That fixes the thigh: hip spacing / sqrt 2 =
12 + thigh, thigh 73 mm (stock 56). The plug is relieved on its two outward faces on the thigh's radius (one per leg) and has a
latch notch on each of its two inward faces. The dock is a plate with a 90 deg notch that goes into the tool's groove, one latch cam
beside each edge. In from the side, up = leave the tool; down, out to the side = take it.
Because the tools hang plumb from a level thigh, the robot must stand with its thighs drooped (15 deg) to keep parked tools
off the floor.

Leg, shin socket, latch, gripper: ../r4_side_holsters and ../stack_leg_toolfoot, with a longer thigh and a square plug.
Every leg has the socket. Two opposite legs carry a gripper, the other two a walking tip. Docks: +X and -X empty (a gripper's
parking place), +Y brush, -Y hook: every leg has one empty dock and one tool beside it.

ASSUMED: all of the stock design's and round 3's assumptions (servo dimensions and holes), board mass ../r4_common.py, printed
PA12; magnets, pogo contacts, brush and hook ends are PLACEHOLDERS; leads not drawn. No nose rail: there is no nose.
Frames: chassis X, Y, Z (z = 0 underside of the hip servos); leg 0 is at (+,+), leg k is leg 0 turned by 90 k deg.
Run: SHELL_TMP=<dir> uv run --with cadquery --with mitsuba --with numpy --with scipy --with pillow python r4_square_body.py [spp] [check]"""
import sys, os, math, json, hashlib
import numpy as np
import cadquery as cq
HERE = os.path.dirname(os.path.abspath(__file__))
for p_ in ("..", "../sprawl_stacked_knee", "../stack_leg_toolfoot", "../r4_side_holsters"):
    sys.path.insert(0, os.path.join(HERE, p_))
import sprawl_stacked_knee as sk
A = 60.2                                             # hip axes at (+-A, +-A)
R2 = math.sqrt(2)
FEM = A * R2 - sk.XK                                 # thigh length that makes the two leg planes cross at 90 deg over the dock
sk.XH = sk.YH = A                                    # patched BEFORE the leg modules copy them
sk.FEM, sk.UE = FEM, FEM - 12.0
sk.U0 = FEM - (sk.L - sk.OFF) - sk.c - 3.2
import stack_leg_toolfoot as tf3
import r4_side_holsters as rsh
import r4_common as r4
from sprawl_stacked_knee import (box, rbox, zc, yc, xc, Rz, Tr, M_thigh, M_shin, mv, tf, vol, boxed, hits, sweep, extent,
                                 XK, KZ, L, W, OFF, HC, c, ZB0, ZB1, ZT0, XW0, XW1, DZ0, DZ1, NYLON, ROBOT_KG, RATED, PILLAR)
cc, lc, lg, TMP = sk.cc, sk.lc, tf3.lg, sk.lc.TMP
SLUG = "r4_square_body"
MZ, LE, SQ, PTOP, NK, G0, G1, STACK, TIB, CAMX, GAP, CL = (rsh.MZ, rsh.LE, rsh.SQ, rsh.PTOP, rsh.NK, rsh.G0, rsh.G1, rsh.STACK, rsh.TIB, rsh.CAMX, rsh.GAP, rsh.CL)
A0, PSI0, SPLAY = -15.0, 75.0, 45.0                  # drawn stance: thigh 15 deg down, shin plumb
FLOOR = KZ + FEM * math.sin(math.radians(A0)) - TIB
XA0 = XK + FEM * math.cos(math.radians(A0))
sk.TIB, sk.SPLAY, sk.A0, sk.PSI0 = TIB, SPLAY, A0, PSI0
# chassis
SD, WT = 59.6, 2.5                                   # half width over the side walls, wall
DH = A * R2                                          # centre -> hip axis along the diagonal
DCUT = DH - 13.0                                     # corner cut: the bracket's 12 mm discs turn outside
ZF0 = ZB0
BZ, B2Z = -1.0, -1.0 + 1.6 + PILLAR                  # undersides of the two boards, both turned 45 deg
BOSS = 7.0
# dock
XD = A + (XK + FEM) / R2                             # tool axis from the centre
TH_R, TH_L = -45.0, 135.0                            # hip angle at the dock on a leg's right / left
PL0, PL1 = KZ + G0 + GAP, KZ + G1 - GAP
SLIDE = 14.0                                         # deg of hip swing in and out of the notch
# basket
BH = DH - 33.2                                       # half width of the square basket, square to the diagonals (cradles sweep 32)
BTIP, BZ0, BZR, WALL = 63.0, DZ1 + 0.1, 74.0, 1.6    # its four points cut off here; floor's underside; rim

# ---------------------------------------------------------------- square plug, usable in two positions
def square(g=0.0):
    h = tf3.PLUG / 2 + g
    return [(-h, -h), (h, -h), (h, h), (-h, h)]
tf3.plug_outline = square                            # rsh.curved() and both shin functions build on this outline

def plug(powered=False):
    one = rsh.curved(0.0, PTOP)
    p = one.intersect(one.rotate((0, 0, 0), (0, 0, 1), 90))
    xt = 5 - rsh.relief(LE)
    cut = tf3.wedge_y([(-5.1, PTOP - 3), (-3.8, PTOP + 0.01), (-5.1, PTOP + 0.01)], -6, 6).union(
        tf3.wedge_y([(xt + 0.6, PTOP - 3), (xt - 0.6, PTOP + 0.01), (xt + 0.6, PTOP + 0.01)], -6, 6))
    x0, x1, hw, z0, z1 = tf3.NOTCH
    cut = cut.union(box(x0, x1, -hw, hw, z0, z1))
    p = p.cut(cut).cut(cut.rotate((0, 0, 0), (0, 0, 1), 90).translate((0, 0, 0)))
    if powered:
        p = p.cut(contacts(0.1)).cut(box(-0.9, 0.9, -0.9, 0.9, MZ - STACK - 1, PTOP))
    return p

def contacts(g=0.0):                                 # PLACEHOLDER: centre dot and two quarter rings, so the three pins meet them in both positions
    q = lambda r0, r1: zc(0, 0, r1 + g, PTOP - 0.8, PTOP).cut(zc(0, 0, max(r0 - g, 0.01), PTOP - 2, PTOP + 1)).intersect(box(-6, 0.8, -6, 0.8, PTOP - 2, PTOP + 1))
    return zc(0, 0, 0.8 + g, PTOP - 0.8, PTOP).union(q(1.4, 2.2)).union(q(2.9, 3.6))

rsh.plug = tf3.plug = plug

def shin():
    s = rsh.shin()
    # the pogo pocket turned: pins in line with the leg, on the hip side of the centre
    s = s.union(box(-1.96, 1.96, 1.9, 4.75, tf3.POGO0 + 0.01, tf3.POGO1)).union(box(-1.96, 1.96, -4.75, -1.9, tf3.POGO0 + 0.01, tf3.POGO1))
    return s.cut(box(-4.7, 1.9, -1.9, 1.9, tf3.POGO0 - 0.1, tf3.POGO1))

def pogo():                                          # PLACEHOLDER
    p = box(-4.5, 1.5, -1.7, 1.7, tf3.POGO0 + 0.2, tf3.POGO1 - 0.2)
    for x in (0.0, -1.8, -3.25):
        p = p.union(zc(x, 0, 0.35, PTOP + 0.05, tf3.POGO0 + 0.3))
    return p

# ---------------------------------------------------------------- chassis
def turned(sol, k):
    return sol.rotate((0, 0, 0), (0, 0, 1), 90.0 * k)
def corner(sol, k=0):                                # drawn with x along the diagonal
    return sol.rotate((0, 0, 0), (0, 0, 1), 45.0 + 90.0 * k)

def octo(s, d, z0, z1, r=0.0):                       # square of half width s, corners cut at distance d from the centre
    q = d * R2 - s
    p = tf3.prism_z([(s, -q), (s, q), (q, s), (-q, s), (-s, q), (-s, -q), (-q, -s), (q, -s)], z0, z1)
    return p.edges("|Z").fillet(r) if r else p

def bracket_sweep():                                 # room for the hip bracket's bottom arm and web, corner frame
    s = zc(DH, 0, 12.7, ZB0 - 1, ZB1 + 1.3)
    for a in list(range(-100, -39, 6)) + list(range(40, 101, 6)) + [0]:
        s = s.union(box(0, XW1 + 0.8, -12.7, 12.7, ZB0 - 1, ZB1 + 1.3).union(box(XW0 - 0.8, XW1 + 0.8, -12.7, 12.7, ZB0 - 1, ZT0 + 0.2)).rotate((0, 0, 0), (0, 0, 1), a).translate((DH, 0, 0)))
    return s

def tub(sw):
    e0 = DH - (L - OFF) - c                          # inner end of a servo pocket
    t = octo(SD, DCUT, ZF0, HC, 4.0).cut(octo(SD - WT, DCUT - WT, ZF0 + 2.0, HC + 1))
    for k in range(4):
        t = t.union(corner(box(e0 + 0.4, DCUT, -W / 2 - c - 2.4, W / 2 + c + 2.4, ZF0 + 1.9, HC), k))
    t = t.intersect(octo(SD, DCUT, ZF0, HC, 4.0))
    for k in range(4):
        t = t.cut(corner(box(e0 - 1, DCUT + 9, -W / 2 - c, W / 2 + c, 0, HC + 1), k)).cut(corner(sw, k))
    for x, y in sk.POSTS:                                                                 # board posts as stock: screw from above, nut pocket under the belly
        t = t.union(corner(zc(x, y, 3.5, ZF0 + 1.9, BZ))).cut(corner(zc(x, y, 1.7, ZF0 - 1, BZ + 1)))
        t = t.cut(corner(cq.Workplane("XY").polygon(6, 6.6).extrude(2.0).translate((x, y, ZF0 - 0.01))))
    for k in range(4):
        b = rbox(SD - 0.5, SD + BOSS, -4.5, 4.5, 13.0, HC, 1.5)                            # lid screw boss, nut slot open to the outside
        t = t.union(turned(b, k)).cut(turned(zc(SD + 3.3, 0, 1.7, 12, HC + 1).union(box(SD + 0.4, SD + 9, -2.9, 2.9, 23.0, 25.7)), k))
        for y in (-12.5, 12.5):                                                          # PLACEHOLDER: connector windows
            t = t.cut(turned(rbox(SD - 5.5, SD + 1, y - 6.0, y + 6.0, 4.0, 18.0, 2.5, "|X"), k))
        for y in (-23.7, 23.7):
            t = t.cut(turned(xc(y, 28.0, 1.7, SD - 4, SD + 1), k))                         # dock screws
    return t

def deck(sw):
    d = octo(SD, DCUT, DZ0, DZ1, 4.0)
    for k in range(4):
        d = d.union(turned(rbox(SD - 6, SD + BOSS, -4.5, 4.5, DZ0, DZ1, 1.5), k))
    for k in range(4):
        d = d.cut(turned(zc(SD + 3.3, 0, 1.7, DZ0 - 1, DZ1 + 1), k)).cut(corner(sw, k))
    return d.cut(corner(rbox(-22, 22, -22, 22, DZ0 - 1, DZ1 + 1, 5.0)))

def board(z):
    b = cc.board().translate((0, 0, z - cc.BZ))
    return corner(b)

# ---------------------------------------------------------------- dock, on the +X side
def seat_M():                                        # tool frame of a parked tool -> chassis; the tool's x points away from leg 0's hip
    return Tr(A, A, 0) @ Rz(TH_R) @ M_shin(0.0, 90.0)
def T2(x, y):                                        # tool frame plan point -> chassis plan point
    p = seat_M() @ np.array([x, y, 0, 1.0])
    return float(p[0]), float(p[1])

def dock():
    M = seat_M()
    pl = [(SD + 0.15, 27.0), T2(-14, 9), T2(-5.0, 9), T2(-5.0, -5.0), T2(9, -5.0), T2(9, -14), (SD + 0.15, -27.0)]
    s = tf3.prism_z(pl, PL0, PL1)
    s = s.cut(tf3.prism_z([(SD + 9, 18.0), (XD - 20, 9.0), (XD - 20, -9.0), (SD + 9, -18.0)], PL0 - 1, PL1 + 1).edges("|Z").fillet(3.0))
    half = tf(box(-14.0, -10.8, -4.0, 9.0, G0 + GAP, MZ + 4.6), M)                       # wall that carries the latch cam for leg 0
    cam = tf3.wedge_y([(-11.3, MZ + 0.3), (CAMX, MZ + 0.3), (CAMX - 0.05, MZ + 2.8), (-10.4, MZ + 4.6), (-11.3, MZ + 4.6)], -3.0, 7.5)
    cam = cam.cut(cq.Workplane("XY").polyline([(CAMX + 0.01, 2.4), (-10.4, 7.6), (CAMX + 3, 7.6), (CAMX + 3, 2.4)]).close().extrude(20).translate((0, 0, MZ - 5)))
    half = half.union(tf(cam, M))
    y0, y1 = 21.0, 24.0
    rib = tf3.hull_solid([(SD + 1, y0, PL0 + 0.1), (SD + 1, y1, PL0 + 0.1), (SD + 1, y0, 14), (SD + 1, y1, 14), (XD - 13, 11.5, PL0 + 0.1), (XD - 13, 14.5, PL0 + 0.1), (XD - 13, 11.5, PL1 + 0.8), (XD - 13, 14.5, PL1 + 0.8)])
    half = half.union(rib).union(box(SD + 0.15, SD + 3.4, 20.0, 27.0, PL0, 31.0))
    s = s.union(half).union(half.mirror("XZ")).union(box(SD + 0.15, SD + 3.4, -27, 27, PL0, 1.5))
    # the tool's way in from both sides, as swept solids
    way = None
    for a in np.arange(0.0, 26.1, 2.0):
        g = box(-NK - GAP, NK + GAP, -NK - GAP, NK + GAP, G0 - 1, G1 + 1).union(box(-SQ - 0.3, 10.3, -SQ - 0.3, SQ + 0.3, G1, MZ + 0.05))
        g = g.union(box(-SQ - 0.3, SQ + 0.3, -SQ - 0.3, SQ + 0.3, MZ - STACK - 0.3, G0)).union(box(-SQ - 0.1, SQ + 0.3, -SQ - 0.1, SQ + 0.3, MZ, MZ + 9))
        g = tf(g, Tr(A, A, 0) @ Rz(TH_R + a) @ M_shin(0.0, 90.0))
        way = g if way is None else way.union(g)
    s = s.cut(way).cut(way.mirror("XZ"))
    for y in (-23.7, 23.7):                                                              # M3 from inside the tub, nut pocket outside
        s = s.cut(xc(y, 28.0, 1.7, SD - 1, SD + 6)).cut(cq.Workplane("YZ").polygon(6, 6.6).extrude(2.0).translate((SD + 1.8, y, 28.0)))
    return s.cut(magnets(0.05))

def magnets(g=0.0):                                  # PLACEHOLDER: two 3 x 3 mm magnets, one in each edge of the notch
    m = tf(xc(0, (G0 + G1) / 2, 1.5 + g, -9.0 - g, -NK - GAP - 0.05 + 2 * g), seat_M())
    return m.union(m.mirror("XZ"))

# ---------------------------------------------------------------- basket
def bplan(g, z0, z1, r=4.0):
    s = corner(rbox(-BH + g, BH - g, -BH + g, BH - g, z0, z1, r))
    return s.intersect(box(-BTIP + g, BTIP - g, -BTIP + g, BTIP - g, z0 - 1, z1 + 1))

def basket():
    b = bplan(0, BZ0, BZR).cut(bplan(WALL, BZ0 + 1.6, BZR + 1, 2.6))
    b = b.union(bplan(-1.4, BZR - 3.0, BZR, 5.0).cut(bplan(WALL, BZR - 4, BZR + 1, 2.6)))
    slots = None
    for u in np.arange(-27.0, 27.1, 9.0):
        q = rbox(u - 2, u + 2, -80, 80, BZ0 + 8, BZR - 8, 1.9, "|Y")
        slots = q if slots is None else slots.union(q)
    b = b.cut(corner(slots)).cut(corner(slots, 1))
    return b.union(corner(rbox(-21.6, 21.6, -21.6, 21.6, DZ0 + 0.6, BZ0 + 0.1, 4.6).cut(rbox(-19.6, 19.6, -19.6, 19.6, DZ0, BZ0 + 0.05, 3.0))))

def basket_ml():
    return bplan(WALL, BZ0 + 1.6, BZR, 2.6).val().Volume() / 1000.0

# ---------------------------------------------------------------- assembly
CHASSIS = ("tub", "deck", "board", "board2", "pillars") + tuple(f"dock{k}" for k in range(4)) + tuple(f"mag{k}" for k in range(4)) + ("basket",)
BARE = ("shin", "rail_shin", "pogo", "lead")
TOOLSET = {k: tuple(x for x in v if x != "pads") + (("pads",) if k.startswith("grip") else ()) for k, v in rsh.TOOLSET.items()}
LEGG = rsh.LEGG
TOOLNAMES = tuple(sorted({n for v in TOOLSET.values() for n in v}))
ROT = {k: Rz(90.0 * k) for k in range(4)}            # leg k = leg 0 turned; leg 2 is opposite leg 0
PARK = {1: ("pad", 0), 3: ("hook", 0)}               # dock -> (tool, how it hangs: always as its right-hand leg would hold it)
FIT = {0: ("grip", 0), 1: ("walk", 0), 2: ("grip", 0), 3: ("walk", 0)}    # leg -> (tool, quarter turns in the socket)
ROBOT = "#cfcbc2"
COLOURS = dict(rsh.COLOURS, tub=ROBOT, deck="#b3aea3", board2="#3f7d58", basket="#f3efe4", pads="#c9a227", tri="#9cc7ee",
               **{f"dock{k}": "#74b356" for k in range(4)}, **{f"mag{k}": "#c4c7cb" for k in range(4)})

def leg_M(theta, alpha, psi):
    H = Tr(A, A, 0)
    Mc = H @ Rz(theta)
    return dict(fixed=H @ Rz(SPLAY), coxa=Mc, thigh=Mc @ M_thigh(alpha), shin=Mc @ M_shin(alpha, psi))
sk.leg_mats = leg_M
sk.GROUPS = dict(LEGG, shin=BARE[:2] + ("boot", "t_walk", "pogo", "lead", "ring"))
sk.BODY = CHASSIS

def leg_parts(pose, tool, extra=()):
    t, q = tool
    m = leg_M(*pose)
    out = [(n, m[g]) for g, ns in LEGG.items() for n in ns] + [(n, m["shin"]) for n in BARE]
    return out + [(n, m["shin"] @ Rz(-90.0 * q)) for n in TOOLSET[t] + tuple(extra)]

def parked(park):
    return [(n, ROT[d] @ seat_M()) for d, (t, _) in park.items() for n in TOOLSET[t]]

def scene(poses, tools, park=PARK, extra=(), body=CHASSIS):
    it = [(n, np.eye(4)) for n in body]
    for k in range(4):
        it += [(p, ROT[k] @ M) for p, M in leg_parts(poses[k], tools[k], extra if k == 0 else ())]
    return it + parked(park)

STAND = {k: (SPLAY, A0, PSI0) for k in range(4)}
FEET = {k: (ROT[k] @ leg_M(SPLAY, A0, PSI0)["shin"] @ np.array([0, 0, -TIB, 1.0]))[:3] for k in range(4)}
SHIFT = (-24.0, -24.0)                               # body shift, straight away from the working leg
def shifted(sx, sy):
    out = {}
    for k in range(4):
        p = np.linalg.inv(ROT[k]) @ np.append(FEET[k] - np.array([sx, sy, 0]), 1.0)
        out[k] = rsh.ik(p[:3])
    return out

def grams(n, info):
    if n.startswith("dock"):
        return info[n][0] / 1000 * NYLON
    if n in ("small brick", "cap", "wrapper"):
        return r4.MASS[n]
    return rsh.grams(n, info)
def mass_com(items, info):
    return r4.com([(grams(n, info), (M @ info[n][3])[:3]) for n, M in items])

def solids(items, s):
    d = {}
    for i, (n, M) in enumerate(items):
        d[n if n not in d else f"{n}#{i}"] = tf(s[n], M)
    return boxed(d)

def moving_hits(s, pose, tool, others, extra=()):
    it = leg_parts(pose, tool, extra)
    g = {k: solids([x for x in it if x[0] in v], s) for k, v in LEGG.items()}
    g["shin"] = solids([("shin_rigid" if x[0] == "shin" else x[0], x[1]) for x in it if x[0] not in sum(LEGG.values(), ())], s)
    out = []
    for a, b in (("fixed", "coxa"), ("fixed", "thigh"), ("fixed", "shin"), ("coxa", "thigh"), ("coxa", "shin"), ("thigh", "shin")):
        out += hits(g[a], g[b])
    for k in ("coxa", "thigh", "shin"):
        out += hits(g[k], others)
    return out

HELD = {"brick_held": (r4.brick, 8.1), "small brick": (r4.small_brick, 7.9), "cap": (r4.cap, 15.0), "wrapper": (r4.wrapper, 17.5)}
def held(name):
    sol, dx = HELD[name]
    return sol().rotate((0, 0, 0), (0, 0, 1), 90).translate((lg.PALM_X - cc.XA + dx + (0.2 if name != "brick_held" else 0.0), 0, -TIB))

def build():
    sw = bracket_sweep()
    dk, mg, tb = dock(), magnets(), tub(sw)
    s = dict(hip=cc.servo_hip(), horn_hip=cc.horns()[0], coxa=sk.coxa(), knee=sk.servo_knee(), horn_knee=sk.discs_y(XK, KZ), link=sk.link(), foot=sk.servo_foot(),
             horn_foot=sk.discs_y(FEM, 0), shin=shin(), rail_shin=tf3.rail_shin(), pogo=pogo(), lead=tf3.lead(), t_walk=tf3.t_walk(), boot=tf3.boot(), ring=tf3.ring(),
             t_hook=tf3.t_hook(), t_pad=tf3.t_pad(), pad=tf3.pad(), t_grip=rsh.t_grip(), pads=contacts(), g_servo=tf3.g_servo(), g_finger=tf3.g_finger(lg.STOW), g_fpad=tf3.g_fpad(lg.STOW),
             g_palm=tf3.g_palm(), tub=tb, deck=deck(sw), board=board(BZ), board2=board(B2Z), pillars=corner(sk.pillars()), basket=basket(),
             brick_r=r4.brick(), brick_y=r4.brick(), brick_b=r4.brick())
    for n in HELD:
        s[n] = held(n)
    angle = {n: rsh.finger_on(s[n], 110 if n != "brick_held" else 75) for n in HELD}
    h = angle["brick_held"]
    s.update(f_hold=tf3.g_finger(h), p_hold=tf3.g_fpad(h), f_open=tf3.g_finger(h + 35), p_open=tf3.g_fpad(h + 35))
    s["shin_rigid"] = s["shin"].cut(rsh.tongue_zone())
    for k in range(4):
        s[f"dock{k}"], s[f"mag{k}"] = turned(dk, k), turned(mg, k)
    files, info, pts = {}, {}, {}
    for n, sol in s.items():
        rsh.mesh(n, sol, files, info, pts)
    return s, files, info, pts, angle

# ---------------------------------------------------------------- the two moves of leg 0
DROP = (45.0, 104.0, -76.0)
def pick_path():
    f, up, high = (45.0, A0, PSI0), (45.0, 40.0, 90.0), (45.0, 104.0, 0.0)
    b = rsh.between
    return [("on the floor", f)] + [("lifting", p) for p in b(f, up, 2)] + [("lifted", up)] + [("out and up", p) for p in b(up, high, 2)] + \
           [("shin straight up", high)] + [("over the top", p) for p in b(high, DROP, 2)] + [("over the basket", DROP)]

arc = lambda th, d: (th,) + rsh.dock_pose(0.0, d)
def swap_path():
    """[(label, pose, (tool, turn), parked)]: hang the gripper in the dock on the right, fetch the brush from the dock on the left."""
    P0, P1, P2 = {1: ("pad", 0), 3: ("hook", 0)}, {0: ("grip", 0), 1: ("pad", 0), 3: ("hook", 0)}, {0: ("grip", 0), 3: ("hook", 0)}
    g, bare, pad = ("grip", 0), ("bare", 0), ("pad", 1)
    w = [("lift the foot", arc(45.0, 8), g, P0)] + [("swing right", arc(t, 8), g, P0) for t in (20.0, -5.0, TH_R + SLIDE + 6)]
    w += [("slide in", (t, 0.0, 90.0), g, P0) for t in np.arange(TH_R + SLIDE, TH_R - 0.1, -2.0)]
    w += [("lift off", arc(TH_R, d), bare, P1) for d in range(0, 16)] + [("clear", arc(TH_R, 22), bare, P1)]
    w += [("swing left", arc(t, 22), bare, P1) for t in (-10.0, 25.0, 60.0, 100.0, TH_L)]
    w += [("push on", arc(TH_L, d), bare, P1) for d in range(15, -1, -1)]
    w += [("slide out", (t, 0.0, 90.0), pad, P2) for t in np.arange(TH_L, TH_L - SLIDE - 0.1, -2.0)]
    return w + [("swing back", arc(t, 8), pad, P2) for t in (115.0, 80.0, 45.0)]

# ---------------------------------------------------------------- analysis
def others_for(poses, park, s, tools=FIT):
    it = [(n, np.eye(4)) for n in CHASSIS]
    for k in (1, 2, 3):
        it += [(p, ROT[k] @ M) for p, M in leg_parts(poses[k], tools[k])]
    return solids(it + parked(park), s)

def fold(s, body, pts, info, kr, ar):
    P = {g: np.vstack([pts[n] for n in sk.GROUPS[g]]) for g in ("coxa", "thigh", "shin")}
    th = np.radians(np.arange(-45.0, 136.0, 5.0))
    ct, st = np.cos(th)[:, None], np.sin(th)[:, None]
    h0 = max(info[n][2][0] for n in CHASSIS)
    zlow = min(info[n][1][2] for n in CHASSIS)
    cands = []
    for al in np.arange(kr[0], kr[1] + 0.1, 6.0):
        for ps in np.arange(ar[0], ar[1] + 0.1, 6.0):
            Q = np.vstack([P["coxa"], mv(M_thigh(al), P["thigh"]), mv(M_shin(al, ps), P["shin"])])
            if Q[:, 2].min() < zlow:
                continue
            X, Y = A + ct * Q[:, 0] - st * Q[:, 1], A + st * Q[:, 0] + ct * Q[:, 1]
            for i in np.nonzero((X.min(1) >= 1) & (Y.min(1) >= 1))[0]:
                h = 2 * max(h0, X[i].max(), Y[i].max())
                cands.append((round(h), float(max(Q[:, 2].max(), BZR) - zlow), len(cands), float(np.degrees(th[i])), float(al), float(ps), float(h)))
    cands.sort()
    for n, q in enumerate(cands[:400]):
        if not sk.pose_hits(s, body, q[3], q[4], q[5]):
            return dict(side=q[6], h=q[1], theta=q[3], alpha=q[4], psi=q[5], tried=n + 1)
    return None

STOCKF = (229.0, 179.0)
def analyse(s, info, pts):
    R = {}
    # drawn stance, everything against everything once
    full = scene(STAND, FIT)
    leg0 = moving_hits(s, STAND[0], ("walk", 0), others_for(STAND, {**PARK, 0: ("grip", 0), 2: ("grip", 0)}, s))
    ch = boxed({n: s[n] for n in CHASSIS})
    names = list(ch)
    inner = [f"{a}/{b} {vol(s[a], s[b]):.1f}" for i, a in enumerate(names) for b in names[i + 1:] if vol(s[a], s[b]) > 0.5]
    hips = solids([(p, ROT[k] @ leg_M(*STAND[0])["fixed"]) for k in range(4) for p in ("hip", "horn_hip")], s)
    R["drawn"] = leg0 + inner + hits(hips, ch)
    # both plug positions in the socket
    s2 = dict(s, t_walk=s["t_walk"].rotate((0, 0, 0), (0, 0, 1), -90))
    R["fit"], R["fit2"] = rsh.fit_table(s, alpha=0.0), rsh.fit_table(s2, alpha=0.0)
    sh = shifted(*SHIFT)
    R["sh"] = {str(k): [float(v) for v in sh[k]] for k in sh}
    feet = [FEET[k][:2] - np.array(SHIFT) for k in (1, 2, 3)]
    def com_of(pose, tool, park, extra=(), poses=sh):
        return mass_com(scene({**poses, 0: pose}, {**FIT, 0: tool}, park, extra), info)[1]
    allpark = {**PARK, 0: ("grip", 0)}
    bad = []
    for k in (1, 2, 3):
        bad += [f"leg {k}: {h}" for h in hits(solids([(p, ROT[k] @ M) for p, M in leg_parts(sh[k], FIT[k]) if p not in ("hip", "horn_hip")], s),
                                             solids([(n, np.eye(4)) for n in CHASSIS] + parked(allpark), s))]
    R["shift_bad"] = bad
    O = others_for(sh, PARK, s)
    R["pick"], R["objects"] = [], {}
    for lab, p in pick_path():
        R["pick"].append([lab, list(map(float, p)), moving_hits(s, p, ("grip_hold", 0), O, ("brick_held",)), r4.balance_margin(com_of(p, ("grip_hold", 0), PARK, ("brick_held",)), feet)])
    R["open_bad"] = moving_hits(s, DROP, ("grip_open", 0), O)
    M = leg_M(*DROP)["shin"]
    ins = bplan(WALL, 0, 1, 2.6).val()
    for n in HELD:                                    # does every object, at every pose, stay off the robot, and is it over the opening?
        b = s[n].val().BoundingBox()
        q = mv(M, np.array([(x, y, z) for x in (b.xmin, b.xmax) for y in (b.ymin, b.ymax) for z in (b.zmin, b.zmax)]))
        clash = []
        for lab, p in pick_path()[1:]:
            me = solids([(x, m) for x, m in leg_parts(p, ("bare", 0)) if x not in ("lead", "pogo")] , s)
            clash += [f"{lab}: {h}" for h in hits(boxed({n: tf(s[n], leg_M(*p)["shin"])}), {**O, **me})]
        R["objects"][n] = [bool(all(ins.isInside(cq.Vector(float(a), float(b_), 0.5), 0.01) for a, b_, _ in q)), float(q[:, 2].min() - BZR), clash]
    R["swap"], last = [], None
    for lab, p, t, pk in swap_path():
        if pk is not last:
            O, last = others_for(sh, pk, s), pk
        R["swap"].append([lab, [float(v) for v in p], t[0], moving_hits(s, p, t, O), r4.balance_margin(com_of(p, t, pk), feet)])
    # any tool, taken by the dock's other leg (leg 0 at the dock on its left): last 15 mm and the slide
    R["share"] = {}
    for t in ("walk", "pad", "hook", "grip"):
        b = []
        O = others_for(sh, {1: (t, 0), 3: ("hook", 0)}, s)
        for d in (15, 10, 5, 2, 0):
            b += moving_hits(s, arc(TH_L, d), ("bare", 0), O)
        O = others_for(sh, {3: ("hook", 0)}, s)
        for a in (0, 2, 4, 8, SLIDE):
            b += moving_hits(s, (TH_L - a, 0.0, 90.0), (t, 1), O)
        R["share"][t] = sorted(set(b))
    # balance: the same robot on this footprint and on the stock one, leg 0 lifted and stretched out
    out_pose = arc(45.0, 8)
    c0 = com_of(out_pose, ("walk", 0), PARK, poses=STAND)
    f = float(FEET[0][0])
    R["bal"] = {}
    for lab, fx, fy in (("square", f, f), ("stock", STOCKF[0] / 2, STOCKF[1] / 2)):
        F = [(-fx, fy), (-fx, -fy), (fx, -fy)]
        n_ = np.array([-fy, -fx]) / math.hypot(fx, fy)                                   # square to the diagonal the lifted leg leaves
        best = fx + fy - math.hypot(fx, fy)                                              # radius of the largest circle in the three-foot triangle
        R["bal"][lab] = [r4.balance_margin(c0, F), r4.balance_margin(c0[:2] + n_ * math.hypot(*SHIFT), F), best, r4.balance_margin(np.zeros(2), F + [(fx, fy)])]
    # ranges and stances
    empty = boxed({n: s[n] for n in CHASSIS})
    it = [(p, ROT[k] @ M_) for k in (1, 3) for p, M_ in leg_parts(STAND[k], ("walk", 0))]
    near = solids(it, s)
    park_all = solids([(n, np.eye(4)) for n in CHASSIS] + parked({**PARK, 0: ("grip", 0)}), s)
    R["hip"] = sweep(lambda t: sk.pose_hits(s, park_all, t, A0, PSI0, near), SPLAY)
    R["hip_up"] = sweep(lambda t: moving_hits(s, arc(t, 22), ("bare", 0), {**empty, **near}), SPLAY, span=110)
    R["knee"] = sweep(lambda x: sk.pose_hits(s, empty, SPLAY, x, 90.0), 0.0)
    R["ankle"] = sweep(lambda x: sk.pose_hits(s, empty, SPLAY, 20.0, x, only=(("thigh", "shin"),)), 90.0, span=235)
    R["crouch"] = sk.stance_search(s, empty, pts, info, R["knee"][:2], R["ankle"][:2], "crouch")
    R["tall"] = sk.stance_search(s, empty, pts, info, R["knee"][:2], R["ankle"][:2], "tall")
    R["fold"] = fold(s, empty, pts, info, R["knee"][:2], R["ankle"][:2])
    return R

# ---------------------------------------------------------------- main
if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 64
    s, files, info, PTS, ANG = build()
    g_of = lambda *n: sum(info[k][0] / 1000 * NYLON for k in n)
    key = hashlib.md5(open(os.path.abspath(__file__)).read().split("# ---------------------------------------------------------------- main")[0].encode()).hexdigest()
    cache = os.path.join(TMP, "rsq_analysis.json")
    R = json.load(open(cache)) if os.path.exists(cache) else {}
    if R.get("key") != key and "draft" not in sys.argv:
        R = json.loads(json.dumps(dict(analyse(s, info, PTS), key=key), default=float))
        json.dump(R, open(cache, "w"))
    U = Tr(0, 0, -FLOOR)
    bk = r4.basket_numbers(0, 0, 0, basket_ml())
    m_full = mass_com(scene(STAND, FIT), info)[0]
    m_empty = mass_com(scene(STAND, dict.fromkeys(range(4), ("walk", 0)), {}), info)[0]
    lo, hi = extent(PTS, [(n, U @ M) for n, M in scene(STAND, dict.fromkeys(range(4), ("walk", 0)), {})])
    leg_g = g_of("coxa", "link", "shin", "rail_shin", "t_walk")
    tot = g_of("tub", "deck", "basket") + 4 * g_of("dock0") + 4 * leg_g
    fxy = 2 * FEET[0][0]
    if "draft" not in sys.argv:
        st = tf3.STOCK
        blo, bhi = extent(PTS, [(n, U) for n in CHASSIS])
        legtop = max(info[n][2][2] for n in LEGG["coxa"]) - FLOOR
        Q = lambda n: info[n][2] - info[n][1]
        dg = lambda e: R2 * (e + 0.6 + c + L - OFF)
        print(f"boards: hips apart (geometry): boards square to the body, servos along the sides 92 mm; same or crossed, servos on the diagonals {dg(30 * R2 + W / 2):.0f}; stack turned 45 deg {dg(50.0):.0f} (drawn {2 * A:.1f}); servo to board end {DH - (L - OFF) - 50:.1f} mm")
        print(f"clashes in the drawn stance: {R['drawn'] or 'none'}")
        print(f"overall standing: {hi[0]-lo[0]:.0f} x {hi[1]-lo[1]:.0f} x {hi[2]:.0f} mm, walking tips, empty docks, basket on")
        print(f"chassis: {bhi[0]-blo[0]:.0f} x {bhi[1]-blo[1]:.0f} x {bhi[2]-blo[2]:.0f} mm with docks and basket; tub and lid {2*(SD+BOSS):.0f} x {2*(SD+BOSS):.0f} x {DZ1-ZF0:.1f} over the screw bosses, body walls {2*SD:.0f} square")
        print(f"stance: {fxy:.0f} x {fxy:.0f} mm")
        print(f"belly: {ZF0-FLOOR:.1f} mm; empty docks hang lower, {info['dock0'][1][2]-FLOOR:.1f}; parked gripper or walking tip {-FEM*math.sin(math.radians(A0)):.1f} mm above the floor")
        print(f"body top: {BZR-FLOOR:.1f} mm (basket rim); lid {DZ1-FLOOR:.1f}")
        print(f"leg top: {legtop:.1f} mm")
        print(f"leg height: {legtop:.1f} mm")
        cr, tl, fo = R["crouch"], R["tall"], R["fold"]
        print(f"lowest crouch: {cr['h']:.1f} mm with the basket, docks EMPTY, 5 mm under the docks (thigh {cr['alpha']:+.0f}, shin {cr['psi']:.1f}); {cr['h']-(BZR-KZ-W/2):.1f} with the basket off" if cr else "lowest crouch: none found")
        print(f"tallest stand: {tl['belly'] + ZF0 - info['dock0'][1][2]:.1f} mm under the belly, {tl['belly']:.1f} under the docks, knee torque {tl['tq']:.1f}" if tl else "tallest stand: none found")
        print(f"printed: {tot:.0f} g in {7 + 16} pieces, {3 + 4 + 1} different (tub {g_of('tub'):.0f}, lid {g_of('deck'):.0f}, basket {g_of('basket'):.0f}, 4 docks {g_of('dock0'):.0f} each, legs {4*leg_g:.0f}); tools extra: gripper {g_of('t_grip','g_finger'):.0f} each, brush holder {g_of('t_pad'):.0f}, hook {g_of('t_hook'):.0f}")
        print(f"per leg: {leg_g:.0f} g in 4 pieces, no left or right hand; 0 pin joints")
        h0, h1, a_, b_ = R["hip"]
        print(f"hip swing: {SPLAY-h0:.0f} deg one way, {h1-SPLAY:.0f} the other at walking height, tools parked in both neighbouring docks (stops: {', '.join(a_)}; {', '.join(b_)}); lifted, without a tool {SPLAY-R['hip_up'][0]:.0f} / {R['hip_up'][1]-SPLAY:.0f}, docks need 90 / 90")
        print(f"knee range: {R['knee'][0]:+.0f} to {R['knee'][1]:+.0f} deg (stops: {', '.join(R['knee'][2])}; {', '.join(R['knee'][3])})")
        print(f"ankle range: {R['ankle'][0]:+.0f} to {R['ankle'][1]:+.0f} deg")
        print(f"knee torque: {sk.torque(A0, PSI0):.1f} kg.cm of {RATED:.0f} (1.1 kg, trot); {sk.torque(A0, PSI0)*m_full/1000/ROBOT_KG:.1f} at the estimated {m_full:.0f} g")
        print(f"folded: {fo['side']:.0f} x {fo['side']:.0f} x {fo['h']:.0f} mm resting on the docks, basket on (hips {fo['theta']:+.0f}, thighs {fo['alpha']:+.0f}, shins {fo['psi']:+.0f})" if fo else "folded: no clear pose in the first 400 candidates")
        stz = max(sk.foot_xz(al, ps)[1] for al in np.arange(*R["knee"][:2], 2.0) for ps in np.arange(*R["ankle"][:2], 2.0)) - FLOOR
        print(f"reach: {XK+FEM+TIB:.0f} mm from the hip axis; highest touch {stz:.0f} mm (geometry)")
        def pay(tool):
            mom = sum(grams(n, info) * ((M_ if n in LEGG['thigh'] else M_) @ info[n][3])[0] for n, M_ in
                      [(n, Tr(-XK, 0, 0) @ M_thigh(0.0)) for n in LEGG["thigh"]] + [(n, Tr(-XK, 0, 0) @ M_shin(0.0, 0.0)) for n in BARE + TOOLSET[tool]])
            return (RATED / 2 * 10000 - mom) / (FEM + TIB)
        print(f"payload: {pay('walk'):.0f} g at the tip, leg level, knee at half rating; {pay('grip'):.0f} g with the gripper")
        print("tool mount: square socket at the end of every shin, 15 mm engagement, spring latch, no screws, one tool per leg; 22 mm dovetail rail on every shin; no nose rail")
        print(f"lid space: the lid's free square is {2*BH:.0f} x {2*BH:.0f} mm set at 45 deg, all of it under the basket; rim {BZR-KZ-W/2:+.1f} mm against the leg top")
        print(f"basket: inside {2*(BH-WALL):.0f} x {2*(BH-WALL):.0f} x {BZR-BZ0-1.6:.0f} mm (its four points cut), {bk['ml']} ml, {bk['bricks']} bricks loose (volume x 0.45 / 5.73 ml), emptied by hand (lifts out of the lid window), rim {BZR-FLOOR:.0f} mm above the floor")
        ph = [r for r in R["pick"] if r[2]]
        print(f"pick to basket: any leg with the gripper, checked for leg 0; {len(R['pick'])} poses, clashes: {ph or 'none'}, finger open over the basket: {R['open_bad'] or 'none'}; body shift {math.hypot(*SHIFT):.0f} mm along the diagonal, margin {min(r[3] for r in R['pick']):.1f} to {max(r[3] for r in R['pick']):.1f} mm; standing legs after the shift clash: {R['shift_bad'] or 'none'}")
        for n, v in R["objects"].items():
            print(f"    {n}: finger closes at {ANG[n]:.0f} deg; wholly over the opening {v[0]}, lowest corner {v[1]:.0f} mm above the rim; clashes on the way: {v[2] or 'none'}")
        sb = [r for r in R["swap"] if r[3]]
        P_ = [np.array(r[1]) for r in R["swap"]]
        travel = sum(float(np.abs(q - p).max()) for p, q in zip(P_, P_[1:]))
        print(f"tool swap: by itself; {len(R['swap'])} poses (gripper into the right dock, brush out of the left), clashes: {sb or 'none'}; margin {min(r[4] for r in R['swap']):.1f} to {max(r[4] for r in R['swap']):.1f} mm, same body shift; "
              f"about {travel/100+4*0.3+2*0.8:.0f} s (ESTIMATE: {travel:.0f} deg at 100 deg/s, 4 pauses of 0.3 s, 2 shifts of 0.8 s)")
        print("    insertion, seated pose first: mm to go | sideways | tilt | twist | overlap mm3 | free play outward, toward the hip, across   || overlap and play with the tool a quarter turn round")
        for a, b in zip(R["fit"], R["fit2"]):
            print("    " + " | ".join(f"{v:5.2f}" for v in a) + "  || " + " | ".join(f"{v:5.2f}" for v in b[4:]))
        print(f"    shared dock, tool taken by the leg on its other side (docking and slide): " + "; ".join(f"{k} {v or 'clear'}" for k, v in R["share"].items()))
        for k, v in R["bal"].items():
            print(f"balance, {k} stance: leg lifted, no shift {v[0]:.1f}; same {math.hypot(*SHIFT):.0f} mm shift {v[1]:.1f}; largest circle in the triangle {v[2]:.1f} radius; on four feet, nearest edge {v[3]:.1f} mm")
        print("tools carried: 6 (two grippers and two walking tips fitted, brush and hook docked; two docks empty)")
        print("servos: 12 Hiwonder bus servos + 2 MG90S-size micro servos, one per gripper, PWM through the socket's contacts")
        print(f"mass: {m_empty:.0f} g with four walking tips and an empty basket; {m_full:.0f} g with two grippers, brush and hook; no screws, leads or battery")
        print(f"against stock: height {hi[2]:.0f} / {st['standing'][2]}, belly {ZF0-FLOOR:.1f} / {st['belly']}, printed {tot:.0f} / {st['grams']}, leg {leg_g:.0f} / {st['leg_g']}, torque {sk.torque(A0, PSI0):.1f} / {st['torque']}")
    if "check" in sys.argv:
        raise SystemExit
    # ---------------------------------------------------------------- export and pictures
    os.makedirs(os.path.join(HERE, "step"), exist_ok=True)
    for n in ("tub", "deck", "coxa", "link", "shin", "t_walk", "t_grip", "g_finger", "t_pad", "t_hook", "dock0", "basket"):
        cq.exporters.export(s[n].union(s["rail_shin"]) if n == "shin" else s[n], os.path.join(HERE, "step", f"{SLUG}_{n.rstrip('0')}.step"))
    from PIL import Image, ImageDraw
    COLS = ("brick_r", "brick_y", "brick_b")
    def pile(n, seed=5):                             # layers, no two bricks through each other
        rng, inner, got = np.random.default_rng(seed), bplan(WALL + 0.8, 0, 1, 2.0).val(), []
        def corners(x, y, a):
            c_, s_ = math.cos(a), math.sin(a)
            return np.array([(x + c_ * u - s_ * v, y + s_ * u + c_ * v) for u, v in ((-16.3, -8.3), (16.3, -8.3), (16.3, 8.3), (-16.3, 8.3))])
        def apart(P, Q):
            for A_ in (P, Q):
                for i in range(2):
                    e = A_[i + 1] - A_[i]
                    p, q = P @ e, Q @ e
                    if p.max() < q.min() or q.max() < p.min():
                        return True
            return False
        for layer in range(3):
            here = []
            for _ in range(2500):
                x, y, a = rng.uniform(-50, 50), rng.uniform(-50, 50), rng.uniform(0, math.pi)
                P = corners(x, y, a)
                if all(inner.isInside(cq.Vector(float(u), float(v), 0.5), 0.01) for u, v in P) and all(apart(P, Q) for Q in here):
                    here.append(P)
                    got.append((COLS[len(got) % 3], U @ Tr(x, y, BZ0 + 1.8 + 11.7 * layer) @ Rz(math.degrees(a))))
                    if len(got) == n:
                        return got
        return got
    on_floor = lambda P: [(COLS[i % 3], Tr(x, y, 0.0) @ Rz(a)) for i, (x, y, a) in enumerate(P)]
    def at(t, d, dist):
        d = np.asarray(d, float)
        return tuple(np.asarray(t, float) + dist * d / np.linalg.norm(d))
    def shot(name, items, t, d, dist, size):
        return lc.shot(f"rsq_{name}.png", files, items, cam=at(t, d, dist), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp, size=size)
    def tag(im, text, xy=(14, 12)):
        d, f = ImageDraw.Draw(im), lc.font(21, True)
        w = d.textlength(text, font=f)
        d.rounded_rectangle((xy[0], xy[1], xy[0] + w + 18, xy[1] + 34), 6, fill="#ffffff", outline="#333")
        d.text((xy[0] + 9, xy[1] + 5), text, fill="#161616", font=f)
        return im
    op = lambda p: Image.open(p).convert("RGB")
    D = Tr(*SHIFT, 0)
    put = lambda poses, tools=FIT, park=PARK, extra=(), M0=np.eye(4): [(n, M0 @ U @ M) for n, M in scene(poses, tools, park, extra)]
    load, few = pile(bk["bricks"]), pile(9)
    fl = on_floor([(205, 20, 30), (170, 160, 100), (215, 75, 75), (60, 190, 15), (225, 135, 140)])
    # 1 hero, with the plan view as an inset
    im = op(shot("r1", put(STAND) + load + fl, (68, -18, 20), (0.86, 0.50, 0.66), 1160, (1040, 780)))
    top = op(shot("r1t", put(STAND) + load, (0, 0, 40), (-0.004, 0, 1), 940, (296, 296)))
    d_ = ImageDraw.Draw(im)
    d_.rectangle((0, 444, 303, 779), fill="#333")
    d_.text((10, 448), "from straight above", fill="#ffffff", font=lc.font(21, True))
    im.paste(top, (4, 479))
    p1 = os.path.join(TMP, "rsq_p1.png"); im.save(p1)
    # 2 pick
    rsh.mesh("tri", tf3.prism_z([FEET[k][:2] for k in (1, 2, 3)], 0.05, 0.6), files, info, PTS)
    sh = {k: tuple(v) for k, v in shifted(*SHIFT).items()}
    tri, near = [("tri", np.eye(4))], on_floor([(190, 60, 100), (150, 190, 20)])
    fs_ = [(n, D @ M) for n, M in few]
    a = put({**sh, 0: pick_path()[0][1]}, {**FIT, 0: ("grip_hold", 0)}, extra=("brick_held",), M0=D) + fs_ + tri + near
    b = put({**sh, 0: DROP}, {**FIT, 0: ("grip_open", 0)}, M0=D) + fs_ + tri + near + [("brick_held", D @ U @ Tr(0, 0, -20) @ leg_M(*DROP)["shin"])]
    view = (-0.55, 1.0, 0.62)
    mid = put({**sh, 0: pick_path()[4][1]}, {**FIT, 0: ("grip_hold", 0)}, extra=("brick_held",), M0=D) + fs_ + tri + near
    im = Image.new("RGB", (1040, 780), "#ffffff")
    im.paste(tag(op(shot("r2a", a, (112, 112, 34), (-0.75, 1.0, 0.40), 450, (346, 389))), "1  close on it"), (0, 0))
    im.paste(tag(op(shot("r2m", mid, (70, 78, 92), (-0.75, 1.0, 0.40), 760, (346, 389))), "2  lift"), (0, 391))
    im.paste(tag(op(shot("r2b", b, (4, 0, 72), view, 960, (692, 780))), "3  let go over the basket"), (348, 0))
    p2 = os.path.join(TMP, "rsq_p2.png"); im.save(p2)
    # 3 swap
    P1 = {0: ("grip", 0), 1: ("pad", 0), 3: ("hook", 0)}; P2 = {0: ("grip", 0), 3: ("hook", 0)}
    K = ((arc(TH_R + 24, 0), ("grip", 0), PARK, "1  gripper into the right dock"), (arc(TH_R, 22), ("bare", 0), P1, "2  lift off, it stays"),
         (arc(TH_L, 18), ("bare", 0), P1, "3  swing left, push onto the brush"), (arc(TH_L - 30, 4), ("pad", 1), P2, "4  slide out with the brush"))
    im = Image.new("RGB", (1040, 780), "#ffffff")
    for i, (p, t, pk, lab) in enumerate(K):
        q = shot(f"r3{i}", put({**sh, 0: p}, {**FIT, 0: t}, pk) + few, (46, 46, 46), (1, 1, 0.62), 840, (519, 389))
        im.paste(tag(op(q), lab), (521 * (i % 2), 391 * (i // 2)))
    p3 = os.path.join(TMP, "rsq_p3.png"); im.save(p3)
    # 4 pulled apart
    m = leg_M(*STAND[0])
    e = lambda g, d, z: U @ Tr(d / R2, d / R2, z) @ m[g]
    ap = [("tub", U), ("board", U @ Tr(0, 0, 52)), ("pillars", U @ Tr(0, 0, 52)), ("board2", U @ Tr(0, 0, 52)), ("deck", U @ Tr(0, 0, 108)), ("basket", U @ Tr(0, 0, 140))] + [(n, Tr(0, 0, 140) @ M) for n, M in load]
    ap += [(p, U @ ROT[k] @ m["fixed"]) for k in range(4) for p in ("hip", "horn_hip")]
    for k in range(4):
        o = 34.0 if k < 2 else 0.0
        ap += [(n, U @ Tr(*(ROT[k] @ np.array([o, 0, 0, 1.0]))[:3])) for n in (f"dock{k}", f"mag{k}")]
    ap += [(n, U @ Tr(0, 34, -12) @ ROT[1] @ seat_M()) for n in TOOLSET["pad"]] + [(n, U @ Tr(66, -6, -8) @ seat_M()) for n in TOOLSET["grip"]]
    ap += [("coxa", e("coxa", 42, 0)), ("knee", e("coxa", 42, 36)), ("horn_knee", e("coxa", 42, 36)), ("link", e("thigh", 84, 30)), ("foot", e("thigh", 84, 66)), ("horn_foot", e("thigh", 84, 66)),
           ("shin", e("shin", 124, 46)), ("rail_shin", e("shin", 124, 46)), ("t_walk", e("shin", 124, 20)), ("ring", e("shin", 124, 26)), ("boot", e("shin", 124, 8))]
    p4 = shot("r4", ap, (44, 34, 96), (1.0, 0.28, 0.50), 1330, (1040, 780))
    mg = min(r[3] for r in R["pick"]) if "pick" in R else 0
    lc.sheet(os.path.join(HERE, f"{SLUG}.png"), "Square body, no front: four identical legs share four tool docks, one on each side",
             [f"Standing {hi[0]-lo[0]:.0f} x {hi[1]-lo[1]:.0f} x {hi[2]:.0f} mm, belly {ZF0-FLOOR:.0f}, about {m_full:.0f} g with tools (no battery). Basket {bk['ml']} ml = {bk['bricks']} loose 2x4 bricks. 12 bus servos + 2 micro servos. 6 tools carried.",
              f"Each dock serves the legs on both sides of it. Body shifts {math.hypot(*SHIFT):.0f} mm to free a leg, {mg:.0f} mm balance margin on three feet. Boards turned 45 deg in the body. Nothing printed yet."],
             [(p1, "Two grippers on opposite legs, brush docked, basket full\nTurn it a quarter turn and it is the same robot (inset). The hook hangs in the far dock."),
              (p2, "Pick to basket\nThe body leans back over the other three feet (blue triangle); the shin folds straight back over the basket."),
              (p3, "Tool swap, no hand needed\nOld tool into the dock on the leg's right, new tool from the one on its left. A cam opens the latch."),
              (p4, "Pulled apart: basket, lid, boards, tub, docks with gripper and brush, one leg\nHip servo flat on the diagonal, knee servo on its side on it, foot servo in the thigh. Tool ends: placeholders.")],
             [("tub", COLOURS["tub"]), ("lid", COLOURS["deck"]), ("basket", COLOURS["basket"]), ("docks", COLOURS["dock0"]), ("hip bracket", COLOURS["coxa"]), ("thigh", COLOURS["link"]), ("shin + socket", COLOURS["shin"]),
              ("tools", COLOURS["t_walk"]), ("shin rail", COLOURS["rail_shin"]), ("rubber", COLOURS["boot"]), ("bus servos", COLOURS["hip"]), ("micro servo", COLOURS["g_servo"]), ("boards", COLOURS["board"])], cols=2)
    print("sheet written")
