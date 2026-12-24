"""Round-4 design "r4_carousel" (2026-12-23): A TURNTABLE OF TOOLS ROUND THE BASKET, one dock. CONCEPT FOR REVIEW ONLY,
nothing is fitted or ordered.

The idea: a ring with four tool stations turns round a fixed round basket on the lid. One bus servo turns it, so every tool
comes to the same spot beside the front left leg, and the leg only ever learns ONE docking path.

How it fits. The leg docks with its hip at 173 deg (straight back along the body): there its plane is a TANGENT of the ring.
Tools lie along the ring like shingles, so the ring is only a tool wide and the basket fills the middle. The arc and the
curved plug are those of ../r4_side_holsters (imported): shin direction held, socket on a circle of thigh radius, shin square
to the thigh when seated. In from outside (hip), off along the arc (thigh and shin); the ring turns while the leg waits.
The ring sweeps between the four hip stacks, so the hips move 30 mm further out, front and rear. The rear gap holds the
carousel servo, the front one is free (battery bay). By symmetry the rear right leg could dock at the opposite side.

Drive and lock. 36-tooth pinion on an LX-16A/HX-20L in POSITION mode, 54-tooth ring: 240 deg / 1.5 = 160 deg of travel, 150
used, 4 stations 50 deg apart. Lock: go to the station, servo torque off, a leaf-spring pawl pulls the ring into a V-notch
(that sets the position), torque on again (that takes the push of docking).

ASSUMED: everything ../sprawl_stacked_knee, ../stack_leg_toolfoot and ../r4_side_holsters assume; parts on the second board
no taller than 5 mm under the basket; servo play, pawl seat and bearing play in BUDGET; pawl force. PLACEHOLDERS: brush pad,
hook end, pogo parts, leads, magnets, gear tooth form (straight flanks). Frames and angles as stock.
Run: SHELL_TMP=<dir> uv run --with cadquery --with mitsuba --with numpy --with scipy --with pillow python r4_carousel.py [spp] [check]
  -> r4_carousel.png, step/*.step"""
import sys, os, math, json, hashlib
import numpy as np
import cadquery as cq
HERE = os.path.dirname(os.path.abspath(__file__))
sys.dont_write_bytecode = True
for d_ in ("r4_side_holsters", "stack_leg_toolfoot", "sprawl_stacked_knee", ""):
    sys.path.insert(0, os.path.join(HERE, "..", d_))
import sprawl_stacked_knee as sk
CS = 67.5                                            # carousel servo shaft, behind the ring's centre = gear centre distance
XP = CS + sk.W / 2 + sk.c                            # hip pocket's inner wall starts here, 4 mm thick
sk.XH = XP + 4.0 + sk.c + sk.W / 2                   # hips further out than stock (67.1); set BEFORE the other scripts read it
sk.XE = sk.XH + sk.W / 2 + sk.c + 4.0
sk.NX = sk.XE + 7.0
import r4_common as r4
import r4_side_holsters as rs                        # plug, socket, shin, tools, holster loop, kinematics
tf3, cc, lc, lg = rs.tf3, rs.cc, rs.lc, rs.lg
from r4_side_holsters import (box, rbox, zc, yc, xc, Rz, Tr, mv, tf, vol, bb, boxed, hits, sweep, extent, solids, between, leg_M, leg_parts, moving_hits,
                              ik, dock_pose, seat, SGN, STAND, FEET, shifted, TIB, FLOOR, MZ, FEM, XK, KZ, NYLON, SPLAY, A0, PSI0, LEGS)
XH, YH, XE, NX, XO, XI, YW, YB, YG, YIN, W, L, OFF, HC, c = sk.XH, sk.YH, sk.XE, sk.NX, sk.XO, sk.XI, sk.YW, sk.YB, sk.YG, sk.YIN, sk.W, sk.L, sk.OFF, sk.HC, sk.c
ZF0, FLR, BZ, B2Z, DZ0, DZ1, HY, ARM0, POSTS = sk.ZF0, sk.FLR, sk.BZ, sk.B2Z, sk.DZ0, sk.DZ1, sk.HY, sk.ARM0, sk.POSTS
TMP, SLUG = lc.TMP, "r4_carousel"
rs.PRE = "rcr"
TH_D, AL = 173.0, 53.0                               # the one dock: hip and thigh angle, shin square to the thigh
rs.TH_D = TH_D
OUT = TH_D - 14.0                                    # hip angle at which a tool is out of the rails

# ---------------------------------------------------------------- carousel
PITCH, NST = 50.0, 4
MOD, NR, NP = 1.5, 54, 36
RR, RP = MOD * NR / 2, MOD * NP / 2
GZ0, GZ1 = 32.4, 35.3                                # gear layer, sunk in the lid's thickness
FZ0, FZ1 = 35.5, 38.5                                # carrier flange, over the gear and the lid
RJ, RB, RF = 37.6, 37.9, 51.0                        # journal, bore, flange radius
RW = 33.6                                            # window in the journal: the basket's bottom drops through
ZS = GZ0 - 0.3 - ARM0 - HC                           # carousel servo's underside
D_LAT = XH * math.sin(math.radians(180 - TH_D)) + YH * math.cos(math.radians(180 - TH_D))      # leg's plane to the ring's centre
H_D = Tr(XH, YH, 0) @ Rz(TH_D)
def ring_M(phi):                                     # phi = 0, 50, 100, 150 puts station 0, 1, 2, 3 at the dock
    return Rz(-phi)
def pinion_M(phi):
    return Tr(-CS, 0, 0) @ Rz(NP and phi * NR / NP + 180.0 / NP)
def park_M(k, phi):                                  # a tool (shin frame) parked in station k
    return ring_M(phi) @ Rz(PITCH * k) @ leg_M(TH_D, AL, 90.0)["shin"]

def gear(n, r, z0, z1):
    pts, p = [], 2 * math.pi / n
    for i in range(n):
        for f, q in ((-0.36, r - 1.25 * MOD), (-0.13, r + MOD * 0.95), (0.13, r + MOD * 0.95), (0.36, r - 1.25 * MOD)):
            pts.append((q * math.cos((i + f) * p), q * math.sin((i + f) * p)))
    return cq.Workplane("XY").workplane(offset=z0).polyline(pts).close().extrude(z1 - z0)

def feet_xy():                                       # two screws per station, dock frame
    return [(80.0, 6.8), (100.0, 6.8)]

def ring():
    r = gear(NR, RR, GZ0, GZ1 + 0.3).union(zc(0, 0, RF, FZ0, FZ1)).cut(zc(0, 0, RB, GZ0 - 1, FZ1 + 1))
    for k in range(NST):
        a = math.radians(PITCH * k)
        v = cq.Workplane("XY").polyline([(RF - 2.6, 0), (RF + 1, -3.6), (RF + 1, 3.6)]).close().extrude(60)
        r = r.cut(v.rotate((0, 0, 0), (0, 0, 1), PITCH * k))
        for x, y in feet_xy():
            q = (Rz(PITCH * k) @ H_D @ np.array([x, y, 0, 1.0]))[:2]
            r = r.cut(zc(q[0], q[1], 1.7, FZ0 - 1, FZ1 + 1)).cut(cq.Workplane("XY").polygon(6, 6.6).extrude(1.4).translate((q[0], q[1], FZ0 - 0.01)))
    return r

def station():
    """One tool station in the dock pose, chassis frame: rails, back stop and latch cam of the side holster on an upright plate."""
    from scipy.spatial import ConvexHull
    Q = np.array(rs.in_plane(AL, [(rs.XI0, rs.G0 - 3.0), (rs.XI0, MZ + 5.0), (rs.XO1, rs.G1 - 0.3), (rs.XO1, rs.G0 - 3.0)]) + [(74.0, FZ1), (106.0, FZ1)])
    plate = tf3.wedge_y([tuple(map(float, Q[i])) for i in ConvexHull(Q).vertices], rs.BP0, rs.BP1)
    foot = rbox(75.0, 105.0, 3.2, rs.BP1, FZ1, FZ1 + 2.4, 2.0)
    for x, y in feet_xy():
        foot = foot.cut(zc(x, y, 1.7, FZ1 - 1, FZ1 + 4))
    return tf(rs.loop(AL).union(plate).union(foot), H_D)

def pinion():                                        # on the servo's disc, own axis at the origin
    p = gear(NP, RP, GZ0, GZ1)
    for k in range(4):
        a = math.radians(45 + 90 * k)
        p = p.cut(zc(7 * math.cos(a), 7 * math.sin(a), 1.15, GZ0 - 1, GZ1 + 1))
        p = p.cut(zc(17.5 * math.cos(a + 0.785), 17.5 * math.sin(a + 0.785), 4.6, GZ0 - 1, GZ1 + 1))
    return p.cut(zc(0, 0, 4.0, GZ0 - 1, GZ1 + 1)).union(zc(0, 0, sk.HR, GZ0 - 0.3, GZ0).cut(zc(0, 0, 4.0, 0, 60)))

def cservo():                                        # standing like the hip servos, shaft up, tail to the left
    return box(-CS - W / 2, -CS + W / 2, -OFF, L - OFF, ZS, ZS + HC).union(zc(-CS, 0, 6.0, ZS + HC, ZS + HC + 1.5))
def cdisc():
    return zc(-CS, 0, sk.HR, ZS + HC + 1.5, ZS + HC + ARM0)

PX = 57.0
def pawl():                                          # leaf spring with a nose in the ring's V-notch; two M3 through its foot
    p = rbox(PX, PX + 9, -22, -13, DZ1, FZ1 + 0.6, 1.5).union(box(PX, PX + 1.6, -14, 5, FZ0 - 0.2, FZ1 + 0.6))
    n = cq.Workplane("XY").polyline([(RF - 1.9, 0), (RF - 1.2, -0.9), (PX + 0.2, -6.2), (PX + 0.2, 4.8), (RF - 1.2, 0.9)]).close().extrude(FZ1 - FZ0).translate((0, 0, FZ0))
    n = n.intersect(cq.Workplane("XY").polyline([(RF - 2.4, 0), (PX + 3, -5.4 - 3), (PX + 3, 5.4 + 3)]).close().extrude(100)).intersect(box(0, PX + 0.2, -4.4, 4.4, 0, 60))
    return p.union(n).cut(zc(PX + 5.2, -17.5, 1.7, 30, 50))

def retainer():                                      # holds the carrier down; four M2.5 into nuts under the journal
    r = zc(0, 0, 40.2, FZ1 + 0.2, FZ1 + 2.0).cut(zc(0, 0, RW, 0, 60))
    for k in range(4):
        a = math.radians(45 + 90 * k)
        r = r.cut(zc(35.6 * math.cos(a), 35.6 * math.sin(a), 1.35, 30, 60))
    return r

# ---------------------------------------------------------------- chassis
def tub():
    t = rbox(-XO, XO, -YW, YW, ZF0, HC, 5.0).cut(box(-XI, XI, -YB, YB, ZF0 + FLR, HC + 1))      # board bay as stock
    for sx in (1.0, -1.0):
        S = lambda a, b: sorted((sx * a, sx * b))
        t = t.union(rbox(*S(XP, XE), -YG, YG, -3.0, 0.0, 4.0))                                  # hip pocket floor
        t = t.union(box(*S(XE - 4.0, XE), -YG, YG, 0, HC)).union(box(*S(XP, XP + 4.0), -YG, YG, ZF0, HC))
        for sy in (1.0, -1.0):
            t = t.union(box(*S(XP + 4.0, XE - 4.0), *sorted((sy * (YIN - c - 3.0), sy * (YIN - c))), 0, HC))
        t = t.union(box(*S(XE - 11.0, XE - 4.0), -4.5, 4.5, 0, HC))
        # gap between bay and hip pocket: rear = carousel servo, front = free bay
        y1 = L - OFF + c + 2.0 if sx < 0 else YG
        t = t.union(box(*S(XO - 1, XP + 1), -YG, y1, ZF0, ZS - 0.1)).union(box(*S(XO - 1, XP + 1), -YG, -YG + 2.5, ZF0, HC)).union(box(*S(XO - 1, XP + 1), y1 - 2.5 + 0.5 * (sx < 0), y1, ZF0, HC))
        t = t.cut(box(*S(XI - 1, XP + 5), -(YIN - c - 3.0), YIN - c - 3.0, 6.0, 22.0)) if sx > 0 else t.cut(box(*S(XI - 1, XO + 1), -25, -13, 4.0, 22.0)).cut(box(*S(XP - 1, XP + 5), -4.5, 4.5, 4.0, 22.0))
        for sy in (1.0, -1.0):                                                                  # ASSUMED: two screws per wall into the hip servo
            for z in (8.0, 24.0):
                for a, b in ((XP, XP + 4.0), (XE - 4.0, XE)):
                    t = t.cut(xc(sy * (YIN + 12.0), z, 1.15, *S(a - 1, b + 1)))
        x = sx * (XE - 7.5)
        t = t.cut(zc(x, 0, 1.7, 14.0, HC + 1)).cut(box(*sorted((x + sx * 2.9, x - sx * 5.0)), -2.9, 2.9, 23.0, 25.7))
    for sy in (1.0, -1.0):
        t = t.union(box(-4.5, 4.5, *sorted((sy * (YW - 0.5), sy * (YSC + 3.5))), 14.0, HC))     # boss for a lid screw, outside the pan
        y = sy * YSC
        t = t.cut(zc(0, y, 1.7, 11.0, HC + 1)).cut(box(-2.9, 2.9, *sorted((y - sy * 2.9, y + sy * 6.0)), 18.0, 20.7))
        for x in (-26.0, 26.0):
            t = t.cut(rbox(x - 18.0, x + 18.0, *sorted((sy * (YB - 1), sy * (YW + 1))), 3.0, 21.0, 3.0, "|Y"))
    t = t.union(rbox(XE - 1, NX, -15, 15, -3.0, HC + 3.0, 2.0)).union(box(NX, NX + sk.RAIL_D, -sk.RAIL_F / 2, sk.RAIL_F / 2, -3.0, 0.5))
    for x, y in POSTS:
        t = t.union(zc(x, y, 3.5, ZF0 + FLR - 0.1, BZ))
        t = t.cut(zc(x, y, 1.7, ZF0 - 1, BZ + 1)).cut(cq.Workplane("XY").polygon(6, 6.6).extrude(2.0).translate((x, y, ZF0 - 0.01)))
    zl = HC / 2 + 1
    t = t.cut(xc(0, zl, 1.7, XE + 1, NX + 1)).cut(box(NX - 4.7, NX - 2.0, -2.9, 2.9, zl - 2.9, HC + 4))
    return t.cut(zc(0, 0, RPAN + 0.3, PZ0 - 0.1, HC + 1))                                       # room for the pan under the gear

YSC = 50.0                                           # side lid screws, outside the gear and the pan, under the ring
PZ0, PZ1, RPAN = 29.6, GZ0 - 0.2, 46.0
def deck():
    d = rbox(-XO, XO, -YW, YW, DZ0, DZ1, 5.0).union(rbox(-XE, XE - 1, -YG, YG, DZ0, DZ1, 4.0)).union(zc(0, 0, 56.0, DZ0, DZ1))
    d = d.cut(zc(0, 0, RR + MOD + 0.8, DZ0 - 1, DZ1 + 1)).union(zc(0, 0, RPAN, PZ0, PZ1)).union(zc(0, 0, RPAN, PZ0, DZ1).cut(zc(0, 0, RR + MOD + 0.8, 0, 60)))
    d = d.union(zc(0, 0, RJ, PZ0, FZ1 + 0.2)).cut(zc(0, 0, RW, 0, 60))
    d = d.cut(zc(-CS, 0, RP + MOD + 0.8, PZ0 - 1, DZ1 + 1))
    for x, y in ((XE - 7.5, 0.0), (-(XE - 7.5), 0.0), (0.0, YSC), (0.0, -YSC)):
        d = d.cut(zc(x, y, 1.7, DZ0 - 1, DZ1 + 1)).cut(cq.Workplane("XY").circle(3.2).workplane(offset=-1.6).circle(1.7).loft().translate((x, y, DZ1 + 0.01)))
    d = d.cut(zc(PX + 5.2, -17.5, 1.7, 30, 50))
    for k in range(4):
        a = math.radians(45 + 90 * k)
        d = d.cut(zc(35.6 * math.cos(a), 35.6 * math.sin(a), 1.35, 0, 60))
    return d

# ---------------------------------------------------------------- basket: round, fixed, stepped bottom through the journal
BRO, WALL, BZ0, BZS, BZR = 39.4, 1.6, 30.6, FZ1 + 2.2, 82.0
def basket():
    b = zc(0, 0, BRO, BZS, BZR).union(zc(0, 0, RW - 0.4, BZ0, BZS + 0.1)).union(zc(0, 0, BRO + 1.8, BZR - 3, BZR))
    b = b.cut(zc(0, 0, BRO - WALL, BZS + WALL, BZR + 1)).cut(zc(0, 0, RW - 0.4 - WALL, BZ0 + WALL, BZR))
    for k in range(24):
        s_ = rbox(BRO - 4, BRO + 1, -2, 2, BZS + 6, BZR - 7, 1.9, "|X")
        b = b.cut(s_.rotate((0, 0, 0), (0, 0, 1), 15.0 * k + 7.5))
    return b
def basket_ml():
    return math.pi * ((BRO - WALL) ** 2 * (BZR - BZS - WALL) + (RW - 0.4 - WALL) ** 2 * (BZS - BZ0)) / 1000.0

# ---------------------------------------------------------------- tools: gripper mirrored so its servo hangs outside the basket
W4, BARE = rs.W4, rs.BARE
TS = rs.TOOLSET
STN = ("walk", "pad", "hook", "grip")                # station 0..3; the gripper sits last because it is the bulky one
HOME = 0.0                                           # ring angle for walking and picking: the front of the lid stays empty
CH0 = ("tub", "rail_nose", "deck", "board", "board2", "pillars", "cservo", "cdisc", "pawl", "retainer", "basket")
CHASSIS = CH0 + ("carrier", "pinion", "stations", "magnets")
rs.CHASSIS, rs.BZR = CHASSIS, BZR
RUB = rs.RUBBER
COLOURS = dict(rs.COLOURS, carrier="#74b356", stations="#74b356", pinion="#e0559b", pawl="#e0559b", retainer="#cfcbc2", cservo=rs.COLOURS["hip"], cdisc=rs.COLOURS["horn_hip"], magnets="#c4c7cb")
lc.ROUGH.update(magnets=0.15)
_g = rs.grams
rs.grams = lambda n, info: r4.SERVO_G if n == "cservo" else 0.4 if n in ("cdisc", "magnets") else _g(n, info)

def body_items(phi, names=CHASSIS):
    M = dict(carrier=ring_M(phi), stations=ring_M(phi), magnets=ring_M(phi), pinion=pinion_M(phi))
    return [(n, M.get(n, np.eye(4))) for n in names]
def scene(poses, tools, parked=("walk", "pad", "hook", None), phi=HOME, extra=()):
    it = body_items(phi)
    for n in SGN:
        it += [(p, SGN[n] @ M) for p, M in leg_parts(poses[n], tools[n], extra if n == "front left" else ())]
    return it + parked_items(parked, phi)
def parked_items(parked, phi):
    return [(p, park_M(k, phi)) for k, t in enumerate(parked) if t for p in TS[t]]

def build():
    m = lambda w: w.mirror("XZ")
    held = rs.held_brick()
    fing, fpad = tf3.g_finger, tf3.g_fpad
    hold = rs.finger_on(held)
    st = station()
    sts, mag, mg = None, None, tf(rs.magnet(AL), H_D)
    for k in range(NST):
        a, b = tf(st, Rz(PITCH * k)), tf(mg, Rz(PITCH * k))
        sts, mag = (a, b) if sts is None else (sts.union(a), mag.union(b))
    s = dict(hip=cc.servo_hip(), horn_hip=cc.horns()[0], coxa=sk.coxa(), knee=sk.servo_knee(), horn_knee=sk.discs_y(XK, KZ), link=sk.link(), foot=sk.servo_foot(),
             horn_foot=sk.discs_y(FEM, 0), shin=rs.shin(), rail_shin=tf3.rail_shin(), pogo=tf3.pogo(), lead=tf3.lead(), t_walk=tf3.t_walk(), boot=tf3.boot(), ring=tf3.ring(),
             t_hook=tf3.t_hook(), t_pad=tf3.t_pad(), pad=tf3.pad(), t_grip=m(rs.t_grip()), pads=m(rs.pads()), g_servo=m(tf3.g_servo()), g_finger=m(fing(lg.STOW)), g_fpad=m(fpad(lg.STOW)),
             f_hold=m(fing(hold)), p_hold=m(fpad(hold)), f_open=m(fing(hold + rs.OPENF)), p_open=m(fpad(hold + rs.OPENF)), g_palm=m(tf3.g_palm()), brick_held=held,
             tub=tub(), rail_nose=sk.rail_nose(), deck=deck(), board=sk.board(BZ), board2=sk.board(B2Z), pillars=sk.pillars(), basket=basket(), cservo=cservo(), cdisc=cdisc(),
             pawl=pawl(), retainer=retainer(), carrier=ring(), stations=sts, pinion=pinion(), magnets=mag, station1=st,
             shin_rigid=rs.shin().cut(rs.tongue_zone()), brick_r=r4.brick(), brick_y=r4.brick(), brick_b=r4.brick())
    files, info, pts = {}, {}, {}
    for n, sol in s.items():
        rs.mesh(n, sol, files, info, pts)
    return s, files, info, pts, hold
# ---------------------------------------------------------------- the two moves
SHIFT = (-22.0, -22.0)
TH_P = 24.0                                          # hip angle for the pick: the leg's plane goes through the basket's middle
DROP = (TH_P, 110.0, -56.0)
def pick_path():
    f, u, v = (TH_P, 0.0, 90.0), (TH_P, 45.0, 90.0), (TH_P, 104.0, 0.0)
    way = [("on the floor", f)] + [("lifting", p) for p in between(f, u, 1)] + [("lifted", u)] + [("swinging out and up", p) for p in between(u, v, 2)]
    return way + [("shin straight up", v)] + [("over the top", p) for p in between(v, DROP, 2)] + [("over the basket", DROP)]

CLEAR, WAITH = 17.0, TH_D - 32.0                   # the bare socket rises 17 mm up the arc, then the hip swings it 32 deg out of the ring's way
P_BEFORE, P_BOTH, P_AFTER = ("walk", "pad", "hook", None), ("walk", "pad", "hook", "grip"), ("walk", None, "hook", "grip")
def swap_path():
    """[(label, pose, tool on the leg, parked tools, ring angle)]: put the gripper in station 3, fetch the brush from station 1."""
    st = shifted(*SHIFT)["front left"]
    a, b = 3 * PITCH, 1 * PITCH
    w = [("ring brings the empty station", (st[0], 30.0, 90.0), "grip", P_BEFORE, float(f)) for f in np.arange(HOME, a + 0.1, 10.0)]
    w += [("swing back", p, "grip", P_BEFORE, a) for p in between((st[0], 30.0, 90.0), (OUT, AL, 90.0), 5)]
    w += [("slide in", (t, AL, 90.0), "grip", P_BEFORE, a) for t in np.arange(OUT, TH_D + 0.1, 2.0)]
    up = lambda th: (th,) + dock_pose(AL, CLEAR)
    w += [("lift off", (TH_D,) + dock_pose(AL, d), "bare", P_BOTH, a) for d in list(range(0, 16)) + [CLEAR]]
    w += [("move aside", up(t), "bare", P_BOTH, a) for t in np.arange(TH_D - 4, WAITH - 0.1, -4.0)]
    w += [("ring turns, leg waits", up(WAITH), "bare", P_BOTH, float(f)) for f in np.arange(a - 5, b - 0.1, -5.0)]
    w += [("back over the dock", up(t), "bare", P_BOTH, b) for t in np.arange(WAITH + 4, TH_D + 0.1, 4.0)]
    w += [("push on", (TH_D,) + dock_pose(AL, d), "bare", P_BOTH, b) for d in range(15, -1, -1)]
    w += [("slide out", (t, AL, 90.0), "pad", P_AFTER, b) for t in np.arange(TH_D, OUT - 0.1, -2.0)]
    w += [("swing forward", p, "pad", P_AFTER, b) for p in between((OUT, AL, 90.0), (st[0], 25.0, 90.0), 4)] + [("ready", (st[0], 25.0, 90.0), "pad", P_AFTER, b)]
    return w

# ---------------------------------------------------------------- lock error, mm at the socket mouth (r = R_M from the ring's centre)
R_M = float(np.hypot(*(leg_M(TH_D, AL, 90.0)["shin"] @ np.array([0, 0, MZ, 1.0]))[:2]))
Z_M = float((leg_M(TH_D, AL, 90.0)["shin"] @ np.array([0, 0, MZ, 1.0]))[2])
BUDGET_ASSUMED = dict(servo_play=1.0, gear_play=0.20, notch=0.10, bearing_left=0.05)      # deg at the servo, mm at the pitch line, mm at the rim, mm
def lock_error():
    A = BUDGET_ASSUMED
    free = math.radians(A["servo_play"] / 2 * NP / NR) * R_M + A["gear_play"] / 2 * R_M / RR
    along = A["notch"] * R_M / RF
    side = A["bearing_left"]
    tilt = (FZ1 + 0.2 - FZ1) / (2 * RB) * (Z_M - FZ1)
    return dict(no_pawl=free, along=along, side=side, tilt=tilt, total=math.hypot(along, 0) + side + tilt)

# ---------------------------------------------------------------- analysis
def ot_solids(s, poses, parked, phi, skip="front left"):
    it = body_items(phi) + parked_items(parked, phi)
    for n in SGN:
        if n != skip:
            it += [(p, SGN[n] @ M) for p, M in leg_parts(poses[n], "walk")]
    return solids(it, s)

def analyse(s, info, pts, quick=False):
    R = {}
    sh = shifted(*SHIFT)
    feet = [FEET[n][:2] - np.array(SHIFT) for n in SGN if n != "front left"]
    def margin(pose, tool, parked, phi, extra=()):
        t = dict.fromkeys(SGN, "walk"); t["front left"] = tool
        c_ = rs.mass_com(scene(dict(sh, **{"front left": pose}), t, parked, phi, extra), info)[1]
        return float(r4.balance_margin(c_, feet))
    # the ring on its own: every 5 deg with all four stations full, against the chassis and the three (four) legs standing, body shifted and not
    fixed = solids([(n, np.eye(4)) for n in CH0], s)
    parts = solids([(n, M) for n, M in body_items(0.0) if n not in CH0], s)
    R["static"] = hits(boxed({n: v[0] for n, v in fixed.items()}), parts, skip=()) if True else []
    names = list(fixed)
    R["static"] += [h for i, a in enumerate(names) for h in hits({a: fixed[a]}, {b: fixed[b] for b in names[i + 1:]})]
    R["turn"] = []
    for f in np.arange(0.0, 150.1, 5.0):
        it = [x for x in body_items(f) if x[0] not in CH0] + parked_items(P_BOTH, f)
        A = solids(it, s)
        B = dict(fixed)
        if f % PITCH > 0.1:
            B.pop("pawl")                                                 # between stations the leaf is bent out of the way
        for tag_, ps in (("standing", STAND), ("shifted", sh)):
            B.update({f"{tag_} {k}": v for k, v in solids([(p, SGN[n] @ M) for n in SGN for p, M in leg_parts(ps[n], "walk")], s).items()})
        h = hits(A, B)
        h += hits({k: v for k, v in A.items() if k == "pinion"}, {k: v for k, v in A.items() if k in ("carrier", "stations")})
        if h:
            R["turn"].append([float(f), h])
    R["swap"], last, O = [], None, None
    for lab, p, t, pk, f in swap_path():
        if (pk, f) != last:
            O, last = ot_solids(s, sh, pk, f), (pk, f)
            if f % PITCH > 0.1:
                O.pop("pawl")
        R["swap"].append([lab, [float(v) for v in p], t, moving_hits(s, p, t, O), margin(p, t, pk, f), float(f)])
    O = ot_solids(s, sh, P_BEFORE, HOME)
    R["pick"] = [[lab, list(map(float, p)), moving_hits(s, p, "grip_hold", O, ("brick_held",)), margin(p, "grip_hold", P_BEFORE, HOME, ("brick_held",))] for lab, p in pick_path()]
    R["open_bad"] = moving_hits(s, DROP, "grip_open", O)
    M = leg_M(*DROP)["shin"]
    cs = mv(M, np.array([(x, y, z) for x in (10.2, 26.0) for y in (-15.9, 15.9) for z in (-TIB, -TIB + 11.4)]))
    R["over"] = [float(BRO - WALL - np.hypot(cs[:, 0], cs[:, 1]).max()), float(cs[:, 2].min() - BZR), float((M[:3, :3] @ np.array([1.0, 0, 0]))[2])]
    if quick:
        return R
    # each tool in and out of its own station: seat and the first 15 mm, neighbours full
    R["each"] = {}
    for k, t in enumerate(STN):
        O = ot_solids(s, sh, tuple(x if i != k else None for i, x in enumerate(STN)), k * PITCH)
        bad = [[th, h] for th in (OUT, OUT + 4, OUT + 8, OUT + 11, TH_D) if (h := moving_hits(s, (th, AL, 90.0), t, O))]
        O = ot_solids(s, sh, STN, k * PITCH)
        bad += [[d, h] for d in (0, 5, 10, 15, CLEAR) if (h := moving_hits(s, (TH_D,) + dock_pose(AL, d), "bare", O))]
        R["each"][t] = bad
    R["shift_bad"] = [h for n in ("front right", "rear left", "rear right") for h in hits(solids([(p, SGN[n] @ M_) for p, M_ in leg_parts(sh[n], "walk") if p not in ("hip", "horn_hip")], s),
                      solids(body_items(HOME) + parked_items(P_BEFORE, HOME), s))]
    full0 = [FEET[n][:2] for n in SGN if n != "front left"]
    R["m0"] = float(r4.balance_margin(rs.mass_com(scene(dict(STAND, **{"front left": (TH_P, 0.0, 90.0)}), dict(dict.fromkeys(SGN, "walk"), **{"front left": "grip_hold"}), P_BEFORE, HOME, ("brick_held",)), info)[1], full0))
    R["fit"] = fit(s)
    tf3.BODY = CHASSIS
    base = solids(body_items(HOME) + parked_items(P_BEFORE, HOME), s)
    empty = solids(body_items(HOME), s)
    g0 = {n: v for g in tf3.leg_placed(s, SPLAY, A0, PSI0).values() for n, v in g.items()}
    ot = boxed(dict({f"front right {n}": v[0].mirror("XZ") for n, v in g0.items()}, **{f"rear left {n}": v[0].mirror("YZ") for n, v in g0.items()}))
    R["hip"] = sweep(lambda t: tf3.pose_hits(s, base, t, A0, PSI0, ot), SPLAY)
    for name, sx, sy in LEGS[2:]:
        S = np.diag([sx, sy, 1.0, 1.0])
        R["hip " + name] = sweep(lambda t: hits(solids([(n, S @ leg_M(t, A0, PSI0)[g]) for g in ("coxa", "thigh", "shin") for n in tf3.GROUPS[g]], s), base), SPLAY)
    R["knee"] = sweep(lambda x: tf3.pose_hits(s, empty, SPLAY, x, 90.0), A0)
    R["ankle"] = sweep(lambda x: tf3.pose_hits(s, empty, SPLAY, 20.0, x, only=(("thigh", "shin"),)), PSI0, span=235)
    kr, ar = R["knee"][:2], R["ankle"][:2]
    R["crouch"] = tf3.stance_search(s, empty, pts, info, kr, ar, "crouch")
    R["tall"] = tf3.stance_search(s, empty, pts, info, kr, ar, "tall")
    R["fold"] = rs.fold(s, empty, pts, info, kr, ar)
    R["lid"] = tf3.lid_space(s, R["hip"][:2])
    R["obj"] = {}
    for n, sol, dx in (("small brick", r4.small_brick(), 7.9), ("cap", r4.cap(), 15.0), ("wrapper", r4.wrapper().rotate((0, 0, 0), (0, 0, 1), 90), 17.5)):
        a = rs.finger_on(sol.translate((lg.PALM_X - cc.XA + dx + 0.2, 0, -TIB)), 110)
        R["obj"][n] = [float(a), float(tf3.g_fpad(a).val().BoundingBox().zmin + TIB)]
    return R

def fit(s):                                          # fit_table of the side holsters, at this dock
    rs_rows = rs.fit_table(s, "t_walk", AL)
    return rs_rows

# ---------------------------------------------------------------- main
if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 64
    s, files, info, PTS, HOLD = build()
    g_of = lambda *n: sum(info[k][0] / 1000 * NYLON for k in n)
    key = hashlib.md5(open(os.path.abspath(__file__)).read().split("# ---------------------------------------------------------------- main")[0].encode()).hexdigest()
    cache = os.path.join(TMP, "rcr_analysis.json")
    R = json.load(open(cache)) if os.path.exists(cache) else {}
    if R.get("key") != key:
        R = json.loads(json.dumps(dict(analyse(s, info, PTS), key=key), default=float))
        json.dump(R, open(cache, "w"))
    U = Tr(0, 0, -FLOOR)
    walk = dict.fromkeys(SGN, "walk")
    stand = scene(STAND, walk, parked=())
    lo, hi = extent(PTS, [(n, U @ M) for n, M in stand])
    blo, bhi = extent(PTS, [(n, U @ M) for n, M in body_items(HOME)])
    zpark = extent(PTS, [(n, U @ M) for n, M in parked_items(P_BEFORE, HOME)])[1][2]
    zgrip = extent(PTS, [(n, U @ M) for n, M in parked_items((None, None, None, "grip"), HOME)])[1][2]
    legtop = max(info[n][2][2] for n in tf3.GROUPS["coxa"]) - FLOOR
    st = tf3.STOCK
    leg_g = g_of("coxa", "link", "shin", "rail_shin", "t_walk")
    bk = r4.basket_numbers(0, 0, 0, basket_ml())
    m_empty = rs.mass_com(stand, info)[0]
    m_full = rs.mass_com(scene(STAND, dict(walk, **{"front left": "grip"})), info)[0]
    tubx, tuby = 2 * XE, 2 * (YH + OFF)
    a45 = math.radians(SPLAY)
    fx, fy = XH + (XK + FEM) * math.cos(a45), YH + (XK + FEM) * math.sin(a45)
    stage = {}
    for r in R["swap"]:
        stage[r[0]] = stage.get(r[0], 0) + 1
    print(f"overall standing: {hi[0]-lo[0]:.0f} x {hi[1]-lo[1]:.0f} x {hi[2]:.1f} mm, walking tips, empty stations, basket on; {zpark:.0f} high with tip, brush and hook parked, {zgrip:.0f} with the gripper parked")
    print(f"chassis: {bhi[0]-blo[0]:.0f} x {bhi[1]-blo[1]:.0f} x {bhi[2]-blo[2]:.1f} mm with ring and basket; tub and lid {info['tub'][2][0]-info['tub'][1][0]:.0f} long, lid {DZ1-ZF0:.1f} high, hips {2*XH:.0f} apart (stock 134)")
    print(f"stance: {2*fx:.0f} x {2*fy:.0f} mm")
    print(f"belly: {ZF0-FLOOR:.1f} mm")
    print(f"body top: {bhi[2]:.1f} mm (basket rim); lid {DZ1-FLOOR:.1f}")
    print(f"leg top: {legtop:.1f} mm")
    print(f"leg height: {legtop:.1f} mm")
    cr, tl, fo = R["crouch"], R["tall"], R["fold"]
    print(f"lowest crouch: {cr['h']:.1f} mm with the basket; thigh {cr['alpha']:+.0f}, shin {cr['psi']:.1f}")
    print(f"tallest stand: belly {tl['belly']:.1f} mm, knee torque {tl['tq']:.1f}")
    car = ("carrier", "stations", "pinion", "pawl", "retainer")
    tot_p = g_of("tub", "rail_nose", "deck", "basket", *car) + 4 * leg_g
    print(f"printed: {tot_p:.0f} g in {3 + 4 + NST + 16} pieces (tub {g_of('tub'):.0f}, lid {g_of('deck'):.0f}, basket {g_of('basket'):.0f}; carousel {g_of(*car):.0f}: ring {g_of('carrier'):.0f}, 4 stations {g_of('stations'):.0f}, pinion {g_of('pinion'):.0f}, pawl, retainer; 4 per leg); spare tools: gripper body {g_of('t_grip'):.1f} + finger {g_of('g_finger'):.1f}, brush holder {g_of('t_pad'):.1f}, hook {g_of('t_hook'):.1f}")
    print(f"per leg: {leg_g:.0f} g printed in 4 pieces, 33 screws, 0 pin joints; bought: O-ring per tool, pogo pair and lead for a powered tool")
    rg = lambda r: f"{SPLAY-r[0]:.0f} forward / {r[1]-SPLAY:.0f} backward (stops: {', '.join(r[2][:3]) or 'none'}; {', '.join(r[3][:3]) or 'none'})"
    print(f"hip swing: front left {rg(R['hip'])} at walking height with three tools parked; lifted it reaches {TH_D:.0f} deg = {TH_D-SPLAY:.0f} backward. Rear left away from / towards the ring {rg(R['hip rear left'])}; rear right {rg(R['hip rear right'])}")
    print(f"knee range: {R['knee'][0]:+.0f} to {R['knee'][1]:+.0f} deg")
    print(f"ankle range: {R['ankle'][0]:+.0f} to {R['ankle'][1]:+.0f} deg")
    print(f"knee torque: {tf3.torque(A0, PSI0):.1f} kg.cm of {sk.RATED:.0f} (1.1 kg, trot); {tf3.torque(A0, PSI0)*m_full/1000/sk.ROBOT_KG:.1f} at the estimated {m_full:.0f} g")
    print(f"folded: {fo['length']:.0f} x {fo['width']:.0f} x {fo['h']:.0f} mm, stations empty, basket on" if fo else "folded: NO clear pose found in the first 500 candidates")
    stz = max(tf3.foot_xz(al, ps)[1] for al in np.arange(R["knee"][0], R["knee"][1], 2.0) for ps in np.arange(R["ankle"][0], R["ankle"][1], 2.0)) - FLOOR
    print(f"reach: {XK+FEM+TIB:.0f} mm from the hip axis; highest touch {stz:.0f} mm above the floor (geometry)")
    pay = lambda parts: (sk.RATED / 2 * 10000 - tf3.own_moment(s, info, 0.0, 0.0, BARE + parts)) / (FEM + TIB)
    print(f"payload: {pay(W4):.0f} g at the tip, leg level, knee at half rating; {pay(('t_grip', 'g_servo', 'g_finger', 'g_palm')):.0f} g with the gripper")
    print("tool mount: socket at the shin's end, 15 mm keyed plug curved on the thigh's radius, spring latch, no screws, one tool per leg; plus the 22 mm rail on each shin and the nose rail")
    x0, x1, b_ = R["lid"]
    print(f"lid space: {x1-x0:.0f} x {2*b_:.0f} mm clear of hip stacks and level legs, all of its middle taken by ring and basket ({2*RF:.0f} mm flange); basket rim {BZR-KZ-W/2:+.1f} mm against the leg top")
    print(f"basket: inside {2*(BRO-WALL):.0f} dia ({2*(RW-0.4-WALL):.0f} dia in the bottom {BZS-BZ0:.0f} mm) x {BZR-BZ0-WALL:.0f} mm deep, {bk['ml']} ml, {bk['bricks']} bricks loose (volume x 0.45 / 5.73 ml), emptied by hand: lifts straight out; rim {BZR-FLOOR:.0f} mm above the floor")
    ph = [r for r in R["pick"] if r[2]]
    print(f"pick to basket: front left leg with the gripper; {len(R['pick'])} poses floor to basket + finger open over it, clashes: {ph or R['open_bad'] or 'none'}; brick {R['over'][0]:.0f} mm inside the basket wall in plan, its lowest corner {R['over'][1]:.0f} mm above the rim; palm normal z {R['over'][2]:.2f}; "
          f"body shift {-SHIFT[0]:.0f} mm back and {-SHIFT[1]:.0f} right, margin {min(r[3] for r in R['pick']):.1f} to {max(r[3] for r in R['pick']):.1f} mm (without the shift {R['m0']:.1f}); standing legs clash after the shift: {R['shift_bad'] or 'none'}")
    print(f"    finger closes on: brick at {HOLD:.0f} deg; " + "; ".join(f"{k} at {v[0]:.0f} deg, pad's lower edge {v[1]:.0f} mm above the floor" for k, v in R["obj"].items()) + " (contact only, grip force NOT checked)")
    sb = [[r[0], r[1], r[5], r[3]] for r in R["swap"] if r[3]]
    print(f"tool swap: by itself; {len(R['swap'])} poses (gripper into station 3, brush out of station 1), clashes: {sb or 'none'}; balance margin {min(r[4] for r in R['swap']):.1f} to {max(r[4] for r in R['swap']):.1f} mm on three feet, same body shift")
    print("    poses per step: " + ", ".join(f"{k} {v}" for k, v in stage.items()))
    leg_t = sum(max(abs(x - y) for x, y in zip(p[1], q[1])) for p, q in zip(R["swap"], R["swap"][1:]))
    rng_t = sum(abs(p[5] - q[5]) for p, q in zip(R["swap"], R["swap"][1:])) * NR / NP
    print(f"    time about {(leg_t + rng_t)/100 + 5*0.3 + 2*0.5 + 2*0.8:.0f} s (ESTIMATE: {leg_t:.0f} deg of leg and {rng_t:.0f} deg of carousel servo travel at 100 deg/s, 5 pauses of 0.3 s, 2 locks of 0.5 s, 2 body shifts of 0.8 s)")
    print(f"    each tool in its own station, neighbours full, in from the side and off up the arc: " + "; ".join(f"{k}: {v or 'clear'}" for k, v in R["each"].items()))
    print(f"    ring turned 0 to 150 deg in 5 deg steps, all four stations full, legs standing and body-shifted: clashes {R['turn'] or 'none'}; chassis parts against each other: {R['static'] or 'none'}")
    print("    insertion, seated pose first: mm to go | sideways mm | tilt | twist | overlap mm3 | free play outwards, towards the hip, along the slide (mm)")
    for r in R["fit"]:
        print("    " + " | ".join(f"{v:5.2f}" for v in r))
    e, A, F = lock_error(), BUDGET_ASSUMED, R["fit"][14]
    print(f"    lock: spring pawl in a V-notch at {RF:.0f} mm radius, then servo torque on. Position error at the dock ({R_M:.1f} mm radius): notch {e['along']:.2f} + bearing play not taken up {e['side']:.2f} + tilt {e['tilt']:.2f} = {e['total']:.2f} mm; without the pawl {e['no_pawl']:.2f} mm (ASSUMED: {A})")
    leg_e = math.radians(0.24) * 96.4, math.radians(0.5) * 96.4
    print(f"    budget 14 mm out: lead-in {min(F[5:]):.2f} mm in the worst direction (outwards {F[5]:.2f}+, hip side {F[6]:.2f}, along the slide {F[7]:.2f}); carousel takes {e['total']:.2f}, leaving {min(F[5:])-e['total']:.2f} mm for the leg = {math.degrees((min(F[5:])-e['total'])/96.4):.2f} deg at the hip (one servo step of 0.24 deg is {leg_e[0]:.2f} mm; hip play NOT measured)")
    mid = [x for x in R["fit"] if 1.0 <= x[0] <= 11.0]
    print(f"    after the lead-in, 11 to 1 mm to go, the plug has only {min(min(x[5:]) for x in mid):.2f} mm of play in its tightest direction, less than the ring's {e['total']:.2f} mm: from there the plug steers ring and leg, which must give by the difference (not checked: forces)")
    push = 10.0 * math.sin(math.radians(AL)) * R_M / 1000 * NP / NR * 10.197
    print(f"    a 10 N docking push (ASSUMED) turns the ring with {10*math.sin(math.radians(AL))*R_M/1000:.2f} N.m = {push:.1f} kg.cm at the carousel servo of {sk.RATED:.0f}")
    print(f"tools carried: 4 for the front left leg (gripper fitted; walking tip, brush and hook in the ring, 4th station empty for the tool coming off) + 3 walking tips on the other legs")
    print(f"servos: 13 Hiwonder bus servos (12 legs + 1 carousel, position mode) + 1 MG90S-size micro servo in the gripper on its own 3-wire lead to a PWM output through the pogo pins")
    print(f"mass: {m_empty:.0f} g with empty basket and stations, {m_full:.0f} g with gripper, tip, brush and hook; servos {13*r4.SERVO_G:.0f}, boards {r4.BOARDS_G:.0f} (ASSUMED); screws, leads and battery NOT included")
    print("gripper: yes, as a socket tool, mirrored so that its servo hangs outside the basket when parked")
    print(f"against stock: worse: length {hi[0]-lo[0]:.0f} against {st['standing'][0]}, height {hi[2]:.0f} against {st['standing'][2]}, crouch {cr['h']:.0f} against {st['crouch']}, printed {tot_p:.0f} g against {st['grams']}, one more bus servo, lid taken; "
          f"better: tool change without a hand, stance {2*fx:.0f} against {st['stance'][0]} long, free bay {XP-XO:.0f} x {2*YG-5:.0f} x {HC-ZS:.0f} mm at the front")
    if "check" in sys.argv:
        raise SystemExit
    # ---------------------------------------------------------------- export and pictures
    os.makedirs(os.path.join(HERE, "step"), exist_ok=True)
    for n in ("tub", "deck", "coxa", "link", "shin", "t_walk", "t_grip", "g_finger", "t_pad", "t_hook", "carrier", "station1", "pinion", "pawl", "retainer", "basket"):
        sol = s[n].union(s["rail_shin"]) if n == "shin" else s[n].union(s["rail_nose"]) if n == "tub" else s[n]
        cq.exporters.export(sol, os.path.join(HERE, "step", f"{SLUG}_{n}.step"))
    from PIL import Image, ImageDraw
    COLS = ("brick_r", "brick_y", "brick_b")
    def pile(n, seed=4):                                                    # bricks lying in layers, none through another
        rng, got, z = np.random.default_rng(seed), [], BZ0 + WALL + 0.2
        def corners(x, y, a):
            c_, s_ = math.cos(a), math.sin(a)
            return np.array([(x + c_ * u - s_ * v, y + s_ * u + c_ * v) for u, v in ((-16.2, -8.2), (16.2, -8.2), (16.2, 8.2), (-16.2, 8.2))])
        def apart(P, Q):
            for A_ in (P, Q):
                for i in range(2):
                    e_ = A_[i + 1] - A_[i]
                    p, q = P @ e_, Q @ e_
                    if p.max() < q.min() or q.max() < p.min():
                        return True
            return False
        while len(got) < n and z < BZR + 2:
            here, rad = [], (RW - 0.4 - WALL if z < BZS + WALL else BRO - WALL) - 0.3
            for _ in range(4000):
                x, y, a = rng.uniform(-28, 28), rng.uniform(-28, 28), rng.uniform(0, math.pi)
                P = corners(x, y, a)
                if np.hypot(*P.T).max() < rad and all(apart(P, Q) for Q in here) and len(got) < n:
                    here.append(P)
                    got.append((COLS[len(got) % 3], Tr(x, y, z) @ Rz(math.degrees(a))))
            z += 11.6
        return got
    floor_bricks = lambda P: [(COLS[i % 3], Tr(x, y, 0.0) @ Rz(a)) for i, (x, y, a) in enumerate(P)]
    def at(t, d, dist):
        d = np.asarray(d, float)
        return tuple(np.asarray(t, float) + dist * d / np.linalg.norm(d))
    def shot(name, items, t, d, dist, size, **k):
        return lc.shot(f"{rs.PRE}_{name}.png", files, items, cam=at(t, d, dist), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp, size=size, **k)
    def tag(path, text):
        im = Image.open(path).convert("RGB")
        d, f = ImageDraw.Draw(im), lc.font(21, True)
        d.rounded_rectangle((14, 12, 14 + d.textlength(text, font=f) + 18, 46), 6, fill="#ffffff", outline="#333")
        d.text((23, 17), text, fill="#161616", font=f)
        return im
    put = lambda poses, tools, parked=P_BEFORE, phi=HOME, extra=(), dx=0.0, dy=0.0: [(n, Tr(dx, dy, 0) @ U @ M) for n, M in scene(poses, tools, parked, phi, extra)]
    mvd = lambda its, dx, dy, dz=0.0: [(n, Tr(dx, dy, dz) @ M) for n, M in its]
    load = [(n, U @ M) for n, M in pile(bk["bricks"])]
    few = load[:7]
    # 1 hero
    r1 = shot("r1", put(STAND, dict(walk, **{"front left": "grip"})) + load + floor_bricks([(212, 60, 30), (196, 150, 100), (222, 105, 75), (60, 150, 15)]), (34, 30, 44), (0.42, 0.84, 0.66), 1000, (1040, 780))
    # 2 pick
    sh = shifted(*SHIFT)
    rs.mesh("tri", tf3.prism_z([FEET[n][:2] for n in ("front right", "rear left", "rear right")], 0.05, 0.6), files, info, PTS)
    COLOURS["tri"] = "#9cc7ee"
    tri = [("tri", np.eye(4))]
    near = floor_bricks([(235, 75, 100), (228, 28, 75)])
    la = put(dict(sh, **{"front left": (TH_P, 0.0, 90.0)}), dict(walk, **{"front left": "grip_hold"}), extra=("brick_held",), dx=SHIFT[0], dy=SHIFT[1]) + mvd(few, *SHIFT) + tri
    fall = Tr(0, 0, -16) @ leg_M(*DROP)["shin"]
    lb = put(dict(sh, **{"front left": DROP}), dict(walk, **{"front left": "grip_open"}), dx=SHIFT[0], dy=SHIFT[1]) + mvd(few, *SHIFT) + tri + near + [("brick_held", Tr(*SHIFT, 0) @ U @ fall)]
    size2 = (1040, 389)
    p2a = shot("r2a", la, (20, 14, 58), (0.30, 1.0, 0.62), 1480, size2)
    p2b = shot("r2b", lb, (20, 14, 70), (0.30, 1.0, 0.62), 1400, size2)
    jaw = tuple((Tr(*SHIFT, 0) @ U @ leg_M(TH_P, 0.0, 90.0)["shin"] @ np.array([15.0, 0, -TIB + 20, 1.0]))[:3])
    p2z = shot("r2z", [x for x in la if x[0] != "tri"], jaw, (0.62, -0.80, 0.32), 265, (300, 250))
    im = Image.new("RGB", (1040, 780), "#ffffff")
    im.paste(tag(p2a, "1  close on the brick"), (0, 0)); im.paste(tag(p2b, "2  let go over the basket"), (0, 391))
    ImageDraw.Draw(im).rectangle((722, 124, 1029, 381), fill="#333"); im.paste(tag(p2z, "brick in the jaw"), (726, 128))
    r2 = os.path.join(TMP, "rcr_r2.png"); im.save(r2)
    # 3 swap
    F = lambda pose, tool, parked, phi: put(dict(sh, **{"front left": pose}), dict(walk, **{"front left": tool}), parked, phi) + few
    ks = ((F((TH_D - 12.0, AL, 90.0), "grip", P_BEFORE, 150.0), "1  slide the gripper in"), (F((WAITH,) + dock_pose(AL, CLEAR), "bare", P_BOTH, 100.0), "2  leg waits, ring turns"),
          (F((TH_D,) + dock_pose(AL, 15), "bare", P_BOTH, 50.0), "3  push onto the brush"), (F((OUT - 14, AL, 90.0), "pad", P_AFTER, 50.0), "4  take it out"))
    im = Image.new("RGB", (1040, 780), "#ffffff")
    for i, (k, lab) in enumerate(ks):
        im.paste(tag(shot(f"r3{i}", k, (8, 44, 88), (0.10, 1.0, 0.66), 600, (519, 389)), lab), (521 * (i % 2), 391 * (i // 2)))
    r3 = os.path.join(TMP, "rcr_r3.png"); im.save(r3)
    # 4 pulled apart
    m = leg_M(SPLAY, A0, PSI0)
    ap = [(n, U) for n in ("tub", "rail_nose", "board", "board2", "pillars", "cservo", "cdisc")]
    ap += [(n, U @ Tr(0, 0, 34)) for n in ("deck", "pawl")] + [("pinion", U @ Tr(0, 0, 58) @ pinion_M(0))]
    ap += [(n, Tr(0, 0, 78) @ U) for n in ("carrier", "stations", "magnets")] + [(p, Tr(0, 0, 78) @ U @ park_M(k, 0)) for k, t in enumerate(("walk", "pad", "hook")) for p in TS[t]]
    ap += [("retainer", U @ Tr(0, 0, 128)), ("basket", U @ Tr(0, 0, 150))] + mvd(load, 0, 0, 150)
    for n in SGN:
        ap += [(p, U @ SGN[n] @ m["fixed"]) for p in ("hip", "horn_hip")]
    e_ = lambda g, d, z: U @ Tr(d * 0.85, d * 0.53, z) @ m[g]
    ap += [("coxa", e_("coxa", 40, 0)), ("knee", e_("coxa", 40, 36)), ("horn_knee", e_("coxa", 40, 36)), ("link", e_("thigh", 82, 26)), ("foot", e_("thigh", 82, 62)), ("horn_foot", e_("thigh", 82, 62))]
    ap += [(n, e_("shin", 122, 40)) for n in ("shin", "rail_shin", "pogo", "lead")] + [(n, e_("shin", 122, 8)) for n in TS["grip"]]
    r4p = shot("r4", ap, (56, 36, 112), (0.40, 1.0, 0.50), 1300, (1040, 780))
    mg = min(r[3] for r in R["pick"])
    ok = not sb and not ph and not R["open_bad"] and not R["turn"]
    lc.sheet(os.path.join(HERE, f"{SLUG}.png"), "Tool carousel: a ring of tools turns round the basket and brings each one to the same dock",
             [f"Standing {hi[0]-lo[0]:.0f} x {hi[1]-lo[1]:.0f} x {hi[2]:.0f} mm, belly {ZF0-FLOOR:.0f}, about {m_full:.0f} g with tools (no battery). Basket {bk['ml']} ml = {bk['bricks']} loose 2x4 bricks. 13 bus servos + 1 micro servo. 4 tools for the front left leg.",
              f"One docking path for every tool. Ring locked by a spring pawl: about {e['total']:.1f} mm error (assumed plays). {'All checked poses clear' if ok else 'SOME POSES CLASH, see report'}; body shifts {math.hypot(*SHIFT):.0f} mm, {mg:.0f} mm balance margin. Nothing printed yet."],
             [(r1, "Gripper on, basket full, brush, hook and walking tip in the ring\nThe basket stands still; only the green ring turns. Four stations, one kept empty."),
              (r2, "Pick to basket with one leg\nThe body leans back over the other three feet (blue triangle); the shin goes over the top and lets go."),
              (r3, "Tool swap, no hand needed\nThe leg always goes to the same spot; the ring brings the empty station, then the brush."),
              (r4p, "Pulled apart: basket, tool ring, lid with pawl (pink), chassis, one leg\nHip servo flat, knee servo on its side on it, foot servo in the thigh. Brush and hook ends: placeholders.")],
             [("tub, lid", COLOURS["tub"]), ("basket", COLOURS["basket"]), ("tool ring", COLOURS["carrier"]), ("pinion, pawl", COLOURS["pinion"]), ("hip bracket", COLOURS["coxa"]), ("thigh", COLOURS["link"]), ("shin + socket", COLOURS["shin"]),
              ("tools", COLOURS["t_walk"]), ("tool rails", COLOURS["rail_nose"]), ("rubber", COLOURS["boot"]), ("bus servos", COLOURS["hip"]), ("micro servo", COLOURS["g_servo"]), ("boards", COLOURS["board"])], cols=2)
    print("sheet written")
