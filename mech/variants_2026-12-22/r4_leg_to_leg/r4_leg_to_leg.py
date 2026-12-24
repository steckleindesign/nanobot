"""Round-4 design "r4_leg_to_leg" (2026-12-23): THE REAR LEGS ARE THE TOOL BELT, two legs change a tool together.
CONCEPT FOR REVIEW ONLY, nothing is fitted or ordered.

The idea: each REAR thigh carries a saddle with two tool slots on its top face. To change a tool the rear leg steps forward,
PLANTS its foot beside the body and holds its thigh out like a tray; the front leg of the same side swings back over it, lays
its tool in the empty slot, pulls straight off, moves across, pushes straight onto the spare and lifts it out.

Why two legs can push straight where one cannot. All hip axes are plumb. If the two legs turn until their planes are parallel
(front leg pointing back, rear leg pointing forward), the relative motion is flat: along, up, and turn. Those three are
served by front knee, front ankle and REAR KNEE, so a straight push without turn is exact. The two hips together shift the
planes sideways: that picks the slot. One leg alone (rear thigh frozen) leaves a bow; `check` prints both.
The rear foot stays planted, so its thigh can only nod if the body moves a little: the other two standing legs do that.

Balance: three feet always stand on the floor (two standing legs + the presenting leg). Nothing rests on the belly.

What changed against the stock chassis (../sprawl_stacked_knee) and round 3's tool foot (../stack_leg_toolfoot):
  tub, lid   hips 12 mm further out each side (YH 54, stock 42): a leg can now lie along the body beside a basket;
             lid screws and side windows moved forward/back out of the planted foot's way.
  thigh      front legs stock; rear legs get the saddle, in one piece with the thigh.
  shin       round 3's, all four; mouth chamfer and pad ramp added. Plug straight, with lead-in slopes.
  tools      round 3's working ends; tool head with a groove (from ../r4_side_holsters) that hangs in the saddle's fork.
Latch: a cam bump in the slot presses the socket's release pad as the tool is laid in, so the pull and the push are free.
Lifting the tool out leaves the cam after 1.5 mm and the tooth snaps in while the fork still holds the tool.

ASSUMED: everything the stock design and round 3 assume (servo dimensions and holes); board mass from ../r4_common.py; printed
PA12; magnets that keep parked tools in, brush pad, hook end, pogo parts and leads are PLACEHOLDERS. Frames and angles as stock.
Slots: i = inner (towards the body when presented), o = outer.
Run: SHELL_TMP=<dir> uv run --with cadquery --with mitsuba --with numpy --with scipy --with pillow python r4_leg_to_leg.py [spp] [check]
  -> r4_leg_to_leg.png, step/*.step"""
import sys, os, math, json, hashlib, itertools
import numpy as np
import cadquery as cq
from scipy.optimize import least_squares
HERE = os.path.dirname(os.path.abspath(__file__))
for p in ("..", "../r4_side_holsters", "../r4_tip_dump"):
    sys.path.insert(0, os.path.join(HERE, p))
import r4_common as r4
import r4_side_holsters as rs        # tool head, gripper body, helpers; importing builds nothing
tf3, sk, cc, lc, lg = rs.tf3, rs.sk, rs.cc, rs.lc, rs.lg
YH = 54.0                            # hip axes from the centre line (stock 42)
for m_ in (sk, tf3, rs):
    m_.YH = YH
tf3.YG = YH - 13.0
sk.YG, sk.YIN = YH - 13.0, YH - (sk.L - sk.OFF)
sk.WINY = 19.0
from sprawl_stacked_knee import (box, rbox, zc, yc, xc, Rz, Tr, M_thigh, M_shin, mv, tf, vol, boxed, hits, sweep, extent, XK, KZ, FEM, HC, PY0, PY1, XH, XE, XO, XI, NX, YW, YB, YG, YIN,
                                 ZF0, FLR, DZ0, DZ1, BZ, B2Z, POSTS, WINX, WINY, SPLAY, LEGS, ROBOT_KG, RATED, NYLON, OFF, L, W, HY, RAIL_D, RAIL_F, U0, UE, c)
TMP, SLUG, PRE = lc.TMP, "r4_leg_to_leg", "rll"
MZ, LE, PLUG, CL, SQ, PTOP, TIB, G0, G1, NK = tf3.MZ, tf3.LE, tf3.PLUG, tf3.CL, tf3.SQ, tf3.PTOP, rs.TIB, rs.G0, rs.G1, rs.NK
A0, PSI0, FLOOR = 0.0, 90.0, KZ - rs.TIB
wedge_y, prism_z = tf3.wedge_y, tf3.prism_z

# ---- saddle on the rear thigh (thigh frame: u along, y across, v up) ----
SLOT = dict(o=-12.0, i=12.0)         # slot centre lines
UM, TV = 40.0, 25.6                  # socket mouth along the thigh; tool axis above the thigh's centre line
VB0, VB1 = W / 2 + c, W / 2 + c + 2.5                # base plate over the foot servo
VC, FLARE = TV + 8.0, 2.3            # top of the cheeks; how much they open at the top
CG = 0.4                             # cheek to sleeve, each side
FTAP = 1.2                           # taper of the fork's top on each side
LIFT = 11.0                          # tool this far above the slot: its neck is out of the fork

# ---------------------------------------------------------------- plug and socket: straight
def plug(powered=False):
    p = prism_z(tf3.plug_outline(), MZ - 0.5, PTOP)
    t, q, k = PTOP, 1.2, 3.0                                               # lead-in: 1.2 x 3 mm slopes on all four sides of the tip
    for s in (1, -1):
        p = p.cut(wedge_y([(s * 5.1, t - k), (s * (5 - q), t + 0.01), (s * 5.1, t + 0.01)], -6, 6))
        p = p.cut(cq.Workplane("YZ").polyline([(s * 5.1, t - k), (s * (5 - q), t + 0.01), (s * 5.1, t + 0.01)]).close().extrude(14).translate((-7, 0, 0)))
    x0, x1, hw, z0, z1 = tf3.NOTCH
    p = p.cut(box(x0, x1, -hw, hw, z0, z1))
    if powered:
        p = p.cut(box(-1.7, 1.7, -3.4, 3.4, PTOP - 1.2, PTOP + 1)).cut(box(-0.9, 0.9, -2.2, 2.2, MZ - rs.STACK - 1, PTOP))
    return p
rs.plug = tf3.plug = plug

def shin():
    s = tf3.shin()
    s = s.cut(wedge_y([(-SQ - rs.PROUD - 0.1, MZ - 0.1), (-SQ + 0.1, MZ - 0.1), (-SQ - rs.PROUD - 0.1, MZ + 1.6)], -3, 3))
    m = cq.Workplane("XY").workplane(offset=MZ - 0.01).rect(12.3, 12.3).workplane(offset=1.0).rect(10.3, 10.3).loft()       # 1 mm chamfer round the mouth
    return s.cut(m.cut(box(-9, -5.1, -2.6, 2.6, MZ - 1, MZ + 2)))

# ---------------------------------------------------------------- chassis: stock layout, wider hips
SCR = [(XE - 7.5, 0.0), (-(XE - 7.5), 0.0), (32.0, YW + 3.5), (32.0, -(YW + 3.5))]         # lid screws; the side ones 32 mm forward
WIN = ((-39.0, -8.0), (-4.0, 26.0))  # side windows
def tub():
    t = rbox(-XO, XO, -YW, YW, ZF0, HC, 5.0).cut(box(-XI, XI, -YB, YB, ZF0 + FLR, HC + 1))
    for sx in (1.0, -1.0):
        q = lambda a, b: sorted((sx * a, sx * b))
        t = t.union(rbox(*q(XO - 1.0, XE), -YG, YG, -3.0, 0.0, 4.0)).union(box(*q(XE - 4.0, XE), -YG, YG, 0, HC))
        t = t.union(box(*q(XO - 4.0, XO), -YG, YG, -3.0, HC))                                   # bay-side pocket wall, now wider than the bay
        for sy in (1.0, -1.0):
            t = t.union(box(*q(XO, XE - 4.0), *sorted((sy * (YIN - c - 3.0), sy * (YIN - c))), 0, HC))
        t = t.union(box(*q(XE - 11.0, XE - 4.0), -4.5, 4.5, 0, HC))
    for sy in (1.0, -1.0):
        t = t.union(box(27.5, 36.5, *sorted((sy * (YW - 0.5), sy * (YW + 7.0))), 12.0, HC))
    t = t.union(rbox(XE - 1, NX, -15, 15, -3.0, HC + 3.0, 2.0)).union(box(NX, NX + RAIL_D, -RAIL_F / 2, RAIL_F / 2, -3.0, 0.5))
    for x, y in POSTS:
        t = t.union(zc(x, y, 3.5, ZF0 + FLR - 0.1, BZ)).cut(zc(x, y, 1.7, ZF0 - 1, BZ + 1))
        t = t.cut(cq.Workplane("XY").polygon(6, 6.6).extrude(2.0).translate((x, y, ZF0 - 0.01)))
    for sx in (1.0, -1.0):
        q = lambda a, b: sorted((sx * a, sx * b))
        t = t.cut(box(*q(XI - 1, XO + 1), -(YIN - c - 3.0), YIN - c - 3.0, 4.0, HC - 6.0))
        for sy in (1.0, -1.0):
            for z in (8.0, 24.0):
                for a, b in ((XI, XO), (XE - 4.0, XE)):
                    t = t.cut(xc(sy * (YIN + 12.0), z, 1.15, *q(a - 1, b + 1)))
        x = sx * (XE - 7.5)
        t = t.cut(zc(x, 0, 1.7, 14.0, HC + 1)).cut(box(*sorted((x + sx * 2.9, x - sx * 5.0)), -2.9, 2.9, 23.0, 25.7))
    for sy in (1.0, -1.0):
        y = sy * (YW + 3.5)
        t = t.cut(zc(32.0, y, 1.7, 11.0, HC + 1)).cut(box(29.1, 34.9, *sorted((y - sy * 2.9, y + sy * 5.0)), 23.0, 25.7))
        for x0, x1 in WIN:
            t = t.cut(rbox(x0, x1, *sorted((sy * (YB - 1), sy * (YW + 1))), 3.0, 21.0, 3.0, "|Y"))
    zl = HC / 2 + 1
    return t.cut(xc(0, zl, 1.7, XE + 1, NX + 1)).cut(box(NX - 4.7, NX - 2.0, -2.9, 2.9, zl - 2.9, HC + 4))

def deck():
    d = rbox(-XO, XO, -YW, YW, DZ0, DZ1, 5.0)
    for sx in (1.0, -1.0):
        d = d.union(rbox(*sorted((sx * (XO - 4.0), sx * (XE - 1.0))), -YG, YG, DZ0, DZ1, 4.0))
    d = d.union(rbox(27.5, 36.5, -YW - 7.0, YW + 7.0, DZ0, DZ1, 2.0)).cut(rbox(-WINX, WINX, -WINY, WINY, DZ0 - 1, DZ1 + 1, 5.0))
    for sy in (1.0, -1.0):                                                 # bevel: room for the yoke of the planted rear leg
        d = d.cut(wedge_x([(sy * 33.2, 31.9), (sy * 33.2, 35.2), (sy * 28.5, 35.2)], -34.0, 24.0))
    for x, y in SCR:
        d = d.cut(zc(x, y, 1.7, DZ0 - 1, DZ1 + 1)).cut(cq.Workplane("XY").circle(3.2).workplane(offset=-1.6).circle(1.7).loft().translate((x, y, DZ1 + 0.01)))
    return d

def wedge_x(pts, x0, x1):
    return cq.Workplane("YZ").polyline([tuple(map(float, p)) for p in pts]).close().extrude(x1 - x0).translate((x0, 0, 0))

# ---------------------------------------------------------------- basket: a long tray between the two rows of legs
BXL, BYL, BITE, WALL = 78.0, 22.0, 34.5, 1.6
BZ0, BZR = DZ1 + 0.1, 77.0           # floor's underside, rim
def slab(g, z0, z1):                 # the basket's plan shrunk by g, as a plate
    s = rbox(-BXL + g, BXL - g, -BYL + g, BYL - g, z0, z1, 7.0 - g)
    for sx in (1, -1):
        for sy in (1, -1):
            s = s.cut(zc(sx * XH, sy * YH, BITE + g, z0 - 1, z1 + 1))
    return s

def basket():
    b = slab(0, BZ0, BZR).cut(slab(WALL, BZ0 + 1.6, BZR + 1))
    for x in np.arange(-42.0, 42.1, 7.0):                                  # 4 mm slots: no brick gets out
        b = b.cut(rbox(x - 2, x + 2, -60, 60, BZ0 + 7, BZR - 7, 1.9, "|Y"))
    for y in (-10.5, -3.5, 3.5, 10.5):
        b = b.cut(rbox(-90, 90, y - 2, y + 2, BZ0 + 7, BZR - 7, 1.9, "|X"))
    return b.union(rbox(-WINX + 0.4, WINX - 0.4, -WINY + 0.4, WINY - 0.4, DZ0 + 0.6, BZ0 + 0.1, 4.6)
                   .cut(rbox(-WINX + 2.4, WINX - 2.4, -WINY + 2.4, WINY - 2.4, DZ0, BZ0 + 0.05, 3.0)))

# ---------------------------------------------------------------- the saddle
def prism_u(pts, u0, u1):            # outline in y, v
    return cq.Workplane("YZ").polyline([tuple(map(float, p)) for p in pts]).close().extrude(u1 - u0).translate((u0, 0, 0))

def saddle():
    s = box(U0, UE + 1.5, -PY1, PY1, VB0, VB1)
    for sy in (1.0, -1.0):                                                 # sides down onto the thigh's side plates
        s = s.union(box(U0, UE, *sorted((sy * PY0, sy * PY1)), 5.0, VB0 + 0.1))
    u0, u1 = UM + (G0 - MZ) + 0.3, UM + (G1 - MZ) - 0.3
    fork = box(u0, u1, -PY1, PY1, VB0, TV + 5.0)
    cw = SLOT["i"] - SQ - CG                                               # half width of the middle cheek
    co = SLOT["i"] + SQ + CG                                               # inner face of an outer cheek
    ch = prism_u([(-cw, VB0), (cw, VB0), (cw, VC - 6.0), (cw - FLARE, VC), (-cw + FLARE, VC), (-cw, VC - 6.0)], UM - 9.5, UE + 1.5)
    for sy in (1.0, -1.0):
        ch = ch.union(prism_u([(sy * co, VB0), (sy * PY1, VB0), (sy * PY1, VC), (sy * (co + FLARE), VC), (sy * co, VC - 6.0)], UM - 9.5, UE + 1.5))
    for w in SLOT.values():
        g = NK + 0.3
        fork = fork.cut(prism_u([(w - g, TV - NK - 0.3), (w + g, TV - NK - 0.3), (w + g, TV + 2.0), (w + g + 1.5, TV + 5.1), (w - g - 1.5, TV + 5.1), (w - g, TV + 2.0)], u0 - 1, u1 + 1))
    for a_, b_ in ((u0, 1.0), (u1, -1.0)):                                 # thinner at the top: leads the tool's groove onto the fork
        for w in SLOT.values():
            fork = fork.cut(wedge_y([(a_ - b_ * 0.01, TV + 1.0), (a_ + b_ * FTAP, TV + 5.1), (a_ - b_ * 0.01, TV + 5.1)], w - SQ - CG, w + SQ + CG))
    s = s.union(fork).union(ch)
    vc = TV - SQ - 0.15                                                    # cam: 0.15 off the sleeve, so it presses the 1.6 mm pad in
    for w in SLOT.values():
        s = s.union(wedge_y([(UM + 0.4, VB0 + 0.1), (UM + 0.4, vc), (UM + 3.2, vc), (UM + 5.0, VB1 - 0.1), (UM + 5.0, VB0 + 0.1)], w - 2.4, w + 2.4))
        s = s.cut(zc((u0 + u1) / 2, w, 1.45, TV - NK - 2.4, TV - NK))
    return s

def link_t():                        # rear thigh = stock thigh + saddle, one print
    return sk.link().union(saddle())

def magnet(w):                       # bought, PLACEHOLDER: 2.8 x 2 mm magnet under the tool's neck (steel disc in the neck)
    return zc(UM + (G0 + G1) / 2 - MZ, w, 1.4, TV - NK - 2.3, TV - NK - 0.35)

def DOCK(k):
    """Parked tool's frame -> thigh frame (of the front-left-type leg; improper, because the rear leg is the mirror image)."""
    M = np.eye(4)
    M[:3, :3] = [[0, 0, 1], [0, 1, 0], [1, 0, 0]]
    M[:3, 3] = (UM - MZ, SLOT[k] if isinstance(k, str) else k, TV)
    return M

# ---------------------------------------------------------------- assembly
GRIPB = rs.GRIPB
TOOLSET = rs.TOOLSET
BARE, W4 = rs.BARE, rs.W4
CHASSIS = ("tub", "rail_nose", "deck", "board", "board2", "pillars", "basket")
SGN = {n: np.diag([sx, sy, 1.0, 1.0]) for n, sx, sy in LEGS}
FL, FR, RL, RR = SGN
PARK = {("rear left", "o"): "pad", ("rear right", "o"): "hook"}           # spares while the gripper sits on the front left leg
COLOURS = dict(rs.COLOURS, saddle="#74b356", mag_o="#c4c7cb", mag_i="#c4c7cb", tri="#9cc7ee")
FIXED, COXA = ("hip", "horn_hip"), ("coxa", "knee", "horn_knee")
MIR = np.diag([1.0, -1.0, 1.0, 1.0])

def build():
    held = rs.held_brick()
    hold = rs.finger_on(held)
    s = dict(hip=cc.servo_hip(), horn_hip=cc.horns()[0], coxa=sk.coxa(), knee=sk.servo_knee(), horn_knee=sk.discs_y(XK, KZ), link=sk.link(), foot=sk.servo_foot(),
             horn_foot=sk.discs_y(FEM, 0), shin=shin(), rail_shin=tf3.rail_shin(), pogo=tf3.pogo(), lead=tf3.lead(), t_walk=tf3.t_walk(), boot=tf3.boot(), ring=tf3.ring(),
             t_hook=tf3.t_hook(), t_pad=tf3.t_pad(), pad=tf3.pad(), t_grip=rs.t_grip(), pads=rs.pads(), g_servo=tf3.g_servo(), g_finger=tf3.g_finger(lg.STOW), g_fpad=tf3.g_fpad(lg.STOW),
             f_hold=tf3.g_finger(hold), p_hold=tf3.g_fpad(hold), f_open=tf3.g_finger(hold + rs.OPENF), p_open=tf3.g_fpad(hold + rs.OPENF), g_palm=tf3.g_palm(), brick_held=held,
             tub=tub(), rail_nose=sk.rail_nose(), deck=deck(), board=sk.board(BZ), board2=sk.board(B2Z), pillars=sk.pillars(), basket=basket(),
             link_t=link_t(), saddle=saddle(), mag_o=magnet(SLOT["o"]), mag_i=magnet(SLOT["i"]), brick_r=r4.brick(), brick_y=r4.brick(), brick_b=r4.brick())
    s["shin_rigid"] = s["shin"].cut(rs.tongue_zone())
    for k in SLOT:                                                         # parked tools as parts of the rear thigh
        for t in ("walk", "pad", "hook", "grip"):
            for p in TOOLSET[t]:
                if f"{p}@{k}" not in s:
                    s[f"{p}@{k}"] = tf(s[p].mirror("XZ"), DOCK(k) @ MIR)
                    COLOURS[f"{p}@{k}"] = COLOURS[p]
                    if p in lc.ROUGH:
                        lc.ROUGH[f"{p}@{k}"] = lc.ROUGH[p]
    files, info, pts = {}, {}, {}
    for n, sol in s.items():
        rs.mesh(n, sol, files, info, pts)
    return s, files, info, pts, hold
rs.PRE = PRE

def thigh_parts(leg, park):
    if not leg.startswith("rear"):
        return ("link", "foot", "horn_foot")
    return ("link", "saddle", "foot", "horn_foot", "mag_o", "mag_i") + tuple(f"{p}@{k}" for (l_, k), t in park.items() if l_ == leg for p in TOOLSET[t])

def leg_parts(leg, pose, tool, park, extra=()):
    m, S = sk.leg_mats(*pose), SGN[leg]
    out = [(n, S @ m["fixed"]) for n in FIXED] + [(n, S @ m["coxa"]) for n in COXA] + [(n, S @ m["thigh"]) for n in thigh_parts(leg, park)]
    return out + [(n, S @ m["shin"]) for n in BARE + TOOLSET[tool] + tuple(extra)]

def scene(poses, tools, park=PARK, body=CHASSIS, extra=()):
    it = [(n, np.eye(4)) for n in body]
    for n in SGN:
        it += leg_parts(n, poses[n], tools[n], park, extra if n == FL else ())
    return it

STAND = {n: (SPLAY, A0, PSI0) for n in SGN}
def tip(n, pose, z=-TIB):            # walking tip in the chassis frame
    return (SGN[n] @ sk.leg_mats(*pose)["shin"] @ np.array([0, 0, z, 1.0]))[:3]
FEET = {n: tip(n, STAND[n]) for n in SGN}                                  # on the floor, body unshifted
WALK = dict.fromkeys(SGN, "walk")

def stand_on(n, foot):               # joint angles that keep a foot on a chassis-frame point
    return rs.ik((SGN[n] @ np.append(foot, 1.0))[:3])

def shifted(d):                      # all four feet stay, the body moves by d = (x, y, z)
    return {n: stand_on(n, FEET[n] - np.asarray(d, float)) for n in SGN}

base_g = rs.grams
def grams(n, info):
    if "@" not in n:
        return 0.2 if n.startswith("mag") else base_g(n, info)
    return base_g(n.split("@")[0], info)
def mass_com(items, info):
    return r4.com([(grams(n, info), (M @ info[n][3])[:3]) for n, M in items])

def groups_of(leg, pose, tool, park, s, extra=()):
    g = dict(fixed=[], coxa=[], thigh=[], shin=[])
    th = thigh_parts(leg, park)
    for n, M in leg_parts(leg, pose, tool, park, extra):
        k = "fixed" if n in FIXED else "coxa" if n in COXA else "thigh" if n in th else "shin"
        g[k].append(("shin_rigid" if n == "shin" else n, M))
    return {k: rs.solids(v, s) for k, v in g.items()}

def leg_hits(leg, pose, tool, park, s, others, extra=()):
    """A leg against `others` and its own non-neighbouring parts (joint neighbours too)."""
    g = groups_of(leg, pose, tool, park, s, extra)
    out = []
    for a, b in itertools.combinations(("fixed", "coxa", "thigh", "shin"), 2):
        out += hits(g[a], g[b])
    for k in ("coxa", "thigh", "shin"):
        out += hits(g[k], others)
    return out

def placed(items, s, tag=""):
    return {f"{tag}{k}": v for k, v in rs.solids(items, s).items()}

# ---------------------------------------------------------------- two legs together
def rel_target(k, e, d):             # where the socket must be, in the rear thigh's frame: e above the slot, d off the seat
    return DOCK(k) @ Tr(e, 0, d)

def duet(k, e, d, x0=None):
    """Joint angles (front hip, knee, ankle; rear hip, knee) that hold the front socket e above slot k and d mm off its seat, on
    the plug's line without turning. k: slot name or a lateral position. Six pose equations, five joints: solvable exactly
    because the two leg planes stay parallel. Returns angles and the residual (mm, deg)."""
    X = rel_target(k, e, d)
    def f(q):
        A = SGN[RL] @ sk.leg_mats(q[3], q[4], 90.0)["thigh"] @ X
        B = sk.leg_mats(q[0], q[1], q[2])["shin"]
        return np.concatenate([(A - B)[:3, 3], 50.0 * (A - B)[:3, :3].ravel()])
    r = least_squares(f, x0 if x0 is not None else (180.0, 62.0, 76.0, 180.0, 16.0), xtol=1e-12, ftol=1e-12, gtol=1e-12)
    return r.x, float(np.abs(r.fun[:3]).max()), float(np.degrees(np.abs(r.fun[3:]).max() / 50.0))

def solo(k, d):                      # the same with the rear thigh frozen at its seat pose: front leg alone, shin direction held
    q0 = duet(k, 0, 0)[0]
    T = SGN[RL] @ sk.leg_mats(q0[3], q0[4], 90.0)["thigh"] @ rel_target(k, 0, 0)
    best = None
    for a in np.arange(q0[1] - 25, q0[1] + 25, 0.01):
        R = np.linalg.inv(T) @ sk.leg_mats(q0[0], a, q0[2] + a - q0[1])["shin"]
        if best is None or abs(R[2, 3] - d) < best[0]:
            best = (abs(R[2, 3] - d), math.hypot(R[0, 3], R[1, 3]))
    return best[1]

PSI_P, PSI_MAX = 106.0, 113.0         # presenting leg's ankle at the seat: shin plumb; the most it folds under during the lift
DN = 14.0                            # the front shin tips up this much to carry the tool clear once its neck has left the fork
def swap_state(q, foot0):
    """Rear foot planted on the floor. q from duet -> rear pose, and the body offset (x, y, down) that keeps the foot still."""
    f = lambda ps: tip(RL, (q[3], q[4], ps[0]))[2] - foot0[2]
    ps = min(PSI_MAX, float(least_squares(f, (PSI_P,)).x[0]))
    p = (float(q[3]), float(q[4]), ps)
    d = tip(RL, p) - foot0
    return p, np.array([-d[0], -d[1], foot0[2] + d[2] - FLOOR])

def swap_plan(S):
    """Every pose of the gripper -> brush change. S: body shift. List of dicts: label, body offset (x, y, down), rear pose, front
    pose, tool, parked tools, e, d. The gripper goes into the inner slot, the brush comes out of the outer one."""
    q0 = duet("i", 0, 0)[0]
    foot0 = tip(RL, (q0[3], q0[4], PSI_P))
    P0 = dict(PARK)
    P1 = dict(P0); P1[(RL, "i")] = "grip"
    P2 = {k: v for k, v in P1.items() if k != (RL, "o")}
    seq = [("over the empty slot", "i", LIFT, 0, "grip", P0)] + [("lay it in", "i", e, 0, "grip", P0) for e in (9, 7, 5, 3, 2, 1, 0)]
    seq += [("pull straight off", "i", 0, d, "bare", P1) for d in range(0, 16)] + [("clear", "i", 0, 20, "bare", P1)]
    seq += [("move across", w, 0, 20, "bare", P1) for w in (6.0, 0.0, -6.0)] + [("across", "o", 0, 20, "bare", P1)]
    seq += [("push straight on", "o", 0, d, "bare", P1) for d in range(15, -1, -1)]
    seq += [("lift it out", "o", e, 0, "pad", P2) for e in (0, 1, 2, 3, 5, 7, 9, LIFT)]
    out, q = [], q0
    for lab, k, e, d, t, pk in seq:
        q, rp, ra = duet(k, e, d, q)
        rear, off = swap_state(q, foot0)
        out.append(dict(lab=lab, off=off + np.array([S[0], S[1], 0.0]), rear=rear, front=tuple(float(v) for v in q[:3]), tool=t, park=pk, k=k, e=e, d=d, res=(rp, ra), foot0=foot0))
    return out

def swap_poses(st):                  # all four legs in one swap state; the feet of the two standing legs fixed on the floor
    g = lambda n: stand_on(n, FEET[n] - np.array([st["off"][0], st["off"][1], -st["off"][2]]))
    return {FL: st["front"], FR: g(FR), RL: st["rear"], RR: g(RR)}

def swap_feet(st):
    o = st["off"][:2]
    return [FEET[FR][:2] - o, FEET[RR][:2] - o, tip(RL, st["rear"])[:2]]

def between(a, b, n):
    return rs.between(a, b, n)
def offs(S, plan):
    return np.array([S[0], S[1], -(plan[0]["foot0"][2] - FLOOR)])
def rear_steps(S, plan):             # the rear leg's step to where it will present
    p0, p1 = stand_on(RL, FEET[RL] - offs(S, plan)), plan[0]["rear"]
    up0, up1 = (p0[0], 45.0, 100.0), (p1[0] - 8.0, 40.0, 108.0)
    return [p0, *between(p0, up0, 1), up0, *between(up0, up1, 4), up1, *between(up1, p1, 2), p1]
def carry(st):                       # tool carried clear of the saddle: the front shin tips up
    f = st["front"]
    return (f[0], f[1], f[2] - DN)
def front_steps(S, st, plan):        # the front leg from its stand to over the slot (reversed for the way back)
    p0, b = stand_on(FL, FEET[FL] - offs(S, plan)), carry(st)
    a = (p0[0], 70.0, 70.0)
    return [p0, *between(p0, a, 2), a, *between(a, b, 5), b]

# ---------------------------------------------------------------- analysis
def body_solids(s):
    return placed([(n, np.eye(4)) for n in CHASSIS], s)

def rest_solids(s, body, poses, tools, park, skip):
    out = dict(body)
    for n in SGN:
        if n not in skip:
            out.update(placed(leg_parts(n, poses[n], tools[n], park), s, n + " "))
    return out

def margin_of(poses, tools, park, info, feet, extra=()):
    c_ = mass_com(scene(poses, tools, park, extra=extra), info)[1]
    return float(r4.balance_margin(c_, feet)), c_

def swap_run(s, info, S, plan, body):
    """The whole change, pose by pose: [stage, label, moving leg's angles, clashes, balance margin]."""
    rows = []
    steps = rear_steps(S, plan)
    base = {n: stand_on(n, FEET[n] - offs(S, plan)) for n in SGN}
    tl = dict(WALK, **{FL: "grip"})
    oth = rest_solids(s, body, base, tl, PARK, (RL,))
    fe = [FEET[n][:2] - np.array(S) for n in (FL, FR, RR)]
    for i, p in enumerate(steps):
        air = 0 < i < len(steps) - 1
        rows.append(["rear leg steps in", "", [float(v) for v in p], leg_hits(RL, p, "walk", PARK, s, oth), margin_of(dict(base, **{RL: tuple(p)}), tl, PARK, info, fe)[0] if air else None])
    def add(stage, st, front, stand_too):
        po, t_ = dict(swap_poses(st), **{FL: tuple(front)}), dict(WALK, **{FL: st["tool"]})
        h = leg_hits(FL, front, st["tool"], st["park"], s, rest_solids(s, body, po, t_, st["park"], (FL,)))
        if stand_too:
            for n in (RL, FR, RR):
                h += [f"{n}: {x}" for x in leg_hits(n, po[n], "walk", st["park"], s, body)]
        rows.append([stage, st["lab"], [float(v) for v in front], h, margin_of(po, t_, st["park"], info, swap_feet(st))[0]])
    fs_ = front_steps(S, plan[0], plan)[1:]
    for i, p in enumerate(fs_):
        add("front leg swings over", plan[0], p, i == 0)
    for st in plan:
        add("change", st, st["front"], True)
    bk = front_steps(S, plan[-1], plan)[::-1][:-1]
    for i, p in enumerate(bk):
        add("front leg swings back", plan[-1], p, i == 0)
    return rows

def find_shift(info):
    """One body shift (5 mm grid) for the whole change, best smallest margin over the critical poses; standing ankles <= 113 deg."""
    plan, got = swap_plan((0, 0)), []
    ok = lambda ps: all(p is not None and p[2] <= 113 for p in ps)
    tl = dict(WALK, **{FL: "grip"})
    for x in range(-25, 26, 5):
        for y in range(-30, 1, 5):
            o = offs((x, y), plan)
            base = {n: stand_on(n, FEET[n] - o) for n in SGN}
            if not ok(base.values()):
                continue
            pl = [dict(st, off=st["off"] + np.array([x, y, 0])) for st in plan]
            fe = [FEET[n][:2] - o[:2] for n in (FL, FR, RR)]
            m = [margin_of(dict(base, **{RL: q}), tl, PARK, info, fe)[0] for q in ((base[RL][0], 45.0, 100.0), (170.0, 40.0, 108.0))]
            for st, q in ((pl[0], front_steps((x, y), pl[0], pl)[2]), (pl[0], pl[0]["front"]), (pl[-1], pl[-1]["front"]), (pl[-1], front_steps((x, y), pl[-1], pl)[1])):
                m.append(margin_of(dict(swap_poses(st), **{FL: q}), dict(WALK, **{FL: st["tool"]}), st["park"], info, swap_feet(st))[0])
            got.append((min(m), x, y))
    got.sort(reverse=True)
    return got[0]

# ---- pick to basket ----
SP = (-20.0, -20.0)                  # body shift while the front left leg picks
PICK0 = (30.0, 0.0, 90.0)            # gripper's palm on the floor, shin plumb, thigh as standing
OBJ = dict(brick=(15.8, 31.8, 11.4), **{"small brick": (15.8, 15.8, 11.4), "cap": (30.0, 30.0, 12.0), "wrapper": (35.0, 50.0, 20.0), "capsule": (22.0, 31.0, 24.0)})   # across the jaw, along it, tall
X_PALM = lg.PALM_X - cc.XA + 0.2
def obj_corners(name):               # held against the palm, shin frame
    a, b, h = OBJ[name]
    return np.array([(x, y, z) for x in (X_PALM, X_PALM + a) for y in (-b / 2, b / 2) for z in (-TIB, -TIB + h)])
def over_basket(name, pose, inner):  # wholly over the opening? lowest corner above the rim
    C = mv(sk.leg_mats(*pose)["shin"], obj_corners(name))
    return bool(all(inner.isInside(cq.Vector(float(a), float(b), 0.5), 0.01) for a, b, _ in C)), float(C[:, 2].min() - BZR)

def find_drop(s, body, poses):
    """Hip x knee x ankle grid: brick wholly over the opening (2 mm in from the walls), 3 mm over the rim, palm facing down; lowest clean one."""
    inner, got = slab(WALL + 2.0, 0, 1).val(), []
    for th in range(30, 96, 5):
        for a in range(84, 112, 4):
            for ps in range(-110, -49, 5):
                M = sk.leg_mats(th, a, ps)["shin"]
                if M[2, 0] > -0.75:
                    continue
                ok, h = over_basket("brick", (th, a, ps), inner)
                if ok and h > 3.0:
                    got.append((round(h, 1), th, a, ps))
    got.sort()
    oth = rest_solids(s, body, poses, WALK, PARK, (FL,))
    for n, (h, *p) in enumerate(got[:150]):
        p = tuple(map(float, p))
        if not leg_hits(FL, p, "grip_hold", PARK, s, oth, ("brick_held",)) and not leg_hits(FL, p, "grip_open", PARK, s, oth):
            return dict(pose=p, h=h, tried=n + 1, n=len(got))
    return dict(pose=None, n=len(got))

def pick_way(drop):
    a, u = (PICK0[0], 45.0, 90.0), (PICK0[0], 95.0, 0.0)
    v = (drop[0], drop[1], -30.0)
    w = [("on the floor", PICK0)] + [("lifting", p) for p in between(PICK0, a, 1)] + [("lifted", a)] + [("unfolding", p) for p in between(a, u, 2)] + [("shin up", u)]
    return w + [("turning in", p) for p in between(u, v, 1)] + [("over the top", v)] + [("folding down", p) for p in between(v, drop, 1)] + [("over the basket", drop)]

def groups_like(leg, load):          # tf3.GROUPS with this thigh: load = {slot: tool}, None = stock thigh
    th = ("link", "foot", "horn_foot") if load is None else thigh_parts("rear left", {("rear left", k): t for k, t in load.items()})
    return dict(fixed=FIXED, coxa=COXA, thigh=th, shin=BARE + W4)

def insertion_errors(k, d, deg, n=4000):
    """Every joint of the five off by up to +-deg. Worst of the 32 sign combinations, and the 95 % value of uniform random errors:
    sideways mm along x (up from the thigh) and y (across), and tilt of the plug's axis; twist about it; mm along the plug."""
    q0, X = duet(k, 0, d)[0], rel_target(k, 0, 0)
    seat = np.linalg.inv(X)
    def rel(q):
        T = SGN[RL] @ sk.leg_mats(q[3], q[4], 90.0)["thigh"]
        P = seat @ np.linalg.inv(T) @ sk.leg_mats(q[0], q[1], q[2])["shin"]
        return P
    P0 = rel(q0)
    def one(e):
        P = rel(q0 + e)
        row = r4.insertion([P], P0)[0]
        D = np.linalg.inv(P0) @ P
        return abs(D[0, 3]), abs(D[1, 3]), row[1], row[2], abs(row[3]), abs(D[2, 3])
    w = np.array([one(deg * np.array(sg)) for sg in itertools.product((-1, 1), repeat=5)]).max(0)
    rng = np.random.default_rng(1)
    r = np.percentile(np.array([one(rng.uniform(-deg, deg, 5)) for _ in range(n)]), 95, axis=0)
    return [float(v) for v in w], [float(v) for v in r]

def fit_rows(s):
    """Socket against the parked brush, 1 mm steps: insertion() (mm to go, sideways, tilt, twist) in the nominal joint path, overlap of
    the solids, and how far the socket may be off before it touches the plug (up, towards the thigh, across)."""
    X, out = rel_target("o", 0, 0), []
    q = None
    for d in range(15, -1, -1):
        q = duet("o", 0, d, q)[0]
        T = SGN[RL] @ sk.leg_mats(q[3], q[4], 90.0)["thigh"]
        P = np.linalg.inv(T @ X) @ sk.leg_mats(q[0], q[1], q[2])["shin"]
        row = r4.insertion([T @ X @ P], T @ X)[0]
        t = lambda dx, dy: vol(tf(s["shin_rigid"], Tr(dx, dy, 0) @ P), s["t_pad"])
        def lim(ux, uy):
            v = 0.0
            while v < 2.95 and t(ux * (v + 0.05), uy * (v + 0.05)) < 0.02:
                v += 0.05
            return round(v, 2)
        out.append([float(v) for v in row] + [float(t(0, 0)), lim(1, 0), lim(-1, 0), min(lim(0, 1), lim(0, -1)), float(solo("o", d))])
    return out

def analyse(s, info, pts):
    say = lambda *a: print("  ..", *a, flush=True)
    R, body = {}, body_solids(s)
    R["parts"] = hits(body, body, skip=tuple({n, n} for n in body) + ({"tub", "rail_nose"},))
    st = {}
    for n in (FL, RL):
        st[n] = leg_hits(n, STAND[n], "walk" if n == RL else "grip", PARK, s, rest_solids(s, body, STAND, WALK, PARK, (n,)))
    R["stand"] = st
    say("standing", R["parts"], st)
    # tool change
    m, sx, sy = find_shift(info)
    R["S"] = [float(sx), float(sy)]
    plan = swap_plan(R["S"])
    R["swap"] = swap_run(s, info, R["S"], plan, body)
    R["res"] = [max(p["res"][0] for p in plan), max(p["res"][1] for p in plan)]
    R["nod"] = [p["rear"] for p in plan]
    R["off"] = [[float(v) for v in p["off"]] for p in plan]
    say("swap", R["S"], [r for r in R["swap"] if r[3]])
    R["fit"] = fit_rows(s)
    R["err"] = {str(g): {str(d): insertion_errors("o", d, g) for d in (15, 0)} for g in (0.5, 1.0)}
    say("fit")
    # pick
    po = shifted((*SP, 0.0))
    po[FL] = PICK0
    fe = [FEET[n][:2] - np.array(SP) for n in SGN if n != FL]
    dr = find_drop(s, body, po)
    R["drop"] = dr
    say("drop", dr)
    if dr["pose"]:
        oth, tl = rest_solids(s, body, po, WALK, PARK, (FL,)), dict(WALK, **{FL: "grip_hold"})
        R["pick"] = [[lab, [float(v) for v in p], leg_hits(FL, p, "grip_hold", PARK, s, oth, ("brick_held",)), margin_of(dict(po, **{FL: p}), tl, PARK, info, fe, ("brick_held",))[0]] for lab, p in pick_way(dr["pose"])]
        R["pick_stand"] = sum([leg_hits(n, po[n], "walk", PARK, s, body) for n in (FR, RL, RR)], [])
        R["m0"] = margin_of(dict(STAND, **{FL: dr["pose"]}), tl, PARK, info, [FEET[n][:2] for n in SGN if n != FL], ("brick_held",))[0]
        R["m0f"] = margin_of(dict(STAND, **{FL: PICK0}), tl, PARK, info, [FEET[n][:2] for n in SGN if n != FL], ("brick_held",))[0]
        inner = slab(WALL, 0, 1).val()
        R["over"] = {n: over_basket(n, dr["pose"], inner) for n in OBJ}
        say("pick", R["pick"])
        # what it would cost to carry tools on the FRONT thighs too
        front = {}
        for lab, load in (("empty saddle", {}), ("saddle with the brush", {"o": "pad"}), ("saddle with the gripper", {"i": "grip"})):
            gr = groups_like(FL, load)["thigh"]
            def bad(p):
                mm = sk.leg_mats(*p)
                T = rs.solids([(n, mm["thigh"]) for n in gr if n not in ("foot", "horn_foot", "link")], s)
                X = rs.solids([(n, mm["coxa"]) for n in COXA] + [(n, mm["shin"]) for n in ("shin_rigid", "rail_shin") + TOOLSET["grip_hold"] + ("brick_held",)], s)
                return hits(T, dict(oth, **X))
            front[lab] = [bad(dr["pose"]), [w for w, p in pick_way(dr["pose"]) if bad(p)]]
        R["front_cost"] = front
        say("front cost", front)
    # grip on the other objects (contact only)
    R["obj"] = {}
    for n, sol, dx in (("small brick", r4.small_brick(), 7.9), ("cap", r4.cap(), 15.0), ("wrapper", r4.wrapper().rotate((0, 0, 0), (0, 0, 1), 90), 17.5), ("capsule", box(-11, 11, -15.5, 15.5, 0, 24), 11.0)):
        o = sol.translate((X_PALM + dx, 0, -TIB))
        if vol(tf3.g_fpad(110), o) > 0.05 or vol(tf3.g_finger(110), o) > 0.05:
            R["obj"][n] = None
            continue
        a = rs.finger_on(o, 110)
        R["obj"][n] = [float(a), float(tf3.g_fpad(a).val().BoundingBox().zmin + TIB)]
    # ranges: stock-like front leg, rear leg with empty saddle, with a small spare, with the gripper parked
    tf3.BODY = CHASSIS
    mb = boxed({n: v[0].mirror("YZ") for n, v in body.items()})
    g0 = {n: v for g in tf3.leg_placed(s, SPLAY, A0, PSI0, groups_like(FL, None)).values() for n, v in g.items()}
    ot = boxed(dict({f"front right {n}": v[0].mirror("XZ") for n, v in g0.items()}, **{f"rear left {n}": v[0].mirror("YZ") for n, v in g0.items()}))
    R["rng"] = {}
    for lab, load, B in (("front", None, body), ("rear empty", {}, mb), ("rear spare", {"o": "pad"}, mb), ("rear gripper", {"i": "grip"}, mb)):
        G = groups_like(FL, load)
        r = dict(hip=sweep(lambda t: tf3.pose_hits(s, B, t, A0, PSI0, ot, groups=G), SPLAY), knee=sweep(lambda x: tf3.pose_hits(s, B, SPLAY, x, 90.0, groups=G), A0),
                 ankle=sweep(lambda x: tf3.pose_hits(s, B, SPLAY, 20.0, x, only=(("thigh", "shin"),), groups=G), PSI0, span=235))
        r["top"] = max(float(mv(M_thigh(A0), pts[n])[:, 2].max()) for n in G["thigh"]) - FLOOR
        R["rng"][lab] = r
        say(lab, {k: (v[:2] if k != "top" else round(v, 1)) for k, v in r.items()})
    G = groups_like(FL, None)
    R["hip_up"] = {a: sweep(lambda t: tf3.pose_hits(s, body, t, a, 90.0, groups=G), SPLAY)[:2] for a in (30.0, 75.0)}
    keep = dict(tf3.GROUPS)
    for lab, load in (("front", None), ("rear spare", {"o": "pad"})):
        tf3.GROUPS.update(groups_like(FL, load))
        kr, ar = R["rng"][lab]["knee"][:2], R["rng"][lab]["ankle"][:2]
        for mode in ("crouch", "tall"):
            R[f"{mode} {lab}"] = tf3.stance_search(s, body if load is None else mb, pts, info, kr, ar, mode)
        rs.CHASSIS, rs.BZR = CHASSIS, BZR
        R[f"fold {lab}"] = rs.fold(s, body if load is None else mb, pts, info, kr, ar)
        say(lab, "stances", R[f"crouch {lab}"], R[f"tall {lab}"], R[f"fold {lab}"])
    tf3.GROUPS.update(keep)
    R["lid"] = tf3.lid_space(s, R["rng"]["front"]["hip"][:2])
    ga, gbad = tf3.gripper_check(s)
    R["gripper"] = [float(ga), gbad]
    return R

# ---------------------------------------------------------------- main
if __name__ == "__main__":
    s, files, info, PTS, HOLD = build()
    key = hashlib.md5(open(os.path.abspath(__file__)).read().split("# ---------------------------------------------------------------- main")[0].encode()).hexdigest()
    cache = os.path.join(TMP, PRE + "_analysis.json")
    R = json.load(open(cache)) if os.path.exists(cache) else {}
    if R.get("key") != key:
        R = dict(analyse(s, info, PTS), key=key)
        json.dump(R, open(cache, "w"), default=float)
    R = json.load(open(cache))       # keys as strings, whether cached or fresh
    if "back" not in R:              # the rear leg's step back, now with the gripper on its thigh and the brush on the front leg
        pl_, bd_ = swap_plan(R["S"]), body_solids(s)
        pk_, tl_ = pl_[-1]["park"], dict(WALK, **{FL: "pad"})
        base = {n: stand_on(n, FEET[n] - offs(R["S"], pl_)) for n in SGN}
        oth = rest_solids(s, bd_, base, tl_, pk_, (RL,))
        fe = [FEET[n][:2] - np.array(R["S"]) for n in (FL, FR, RR)]
        way = [pl_[-1]["rear"]] + rear_steps(R["S"], pl_)[::-1][1:]
        R["back"] = [["rear leg steps back", "", [float(v) for v in q], leg_hits(RL, q, "walk", pk_, s, oth), margin_of(dict(base, **{RL: tuple(q)}), tl_, pk_, info, fe)[0] if 0 < i < len(way) - 1 else None] for i, q in enumerate(way)]
        json.dump(R, open(cache, "w"), default=float)
    # ------------------------------------------------------------ numbers
    g_of = lambda *n: sum(info[k][0] / 1000 * NYLON for k in n)
    U = Tr(0, 0, -FLOOR)
    st, plan, S = tf3.STOCK, swap_plan(R["S"]), R["S"]
    empty = scene(STAND, WALK, park={})
    FIT = dict(WALK, **{FL: "grip"})
    lo, hi = extent(PTS, [(n, U @ M) for n, M in empty])
    _, hi2 = extent(PTS, [(n, U @ M) for n, M in scene(STAND, WALK, PARK)])
    _, hi3 = extent(PTS, [(n, U @ M) for n, M in scene(STAND, WALK, {(RL, "i"): "grip"})])
    blo, bhi = extent(PTS, [(n, U) for n in CHASSIS])
    legtop = KZ + W / 2 - FLOOR
    legF, legR = g_of("coxa", "link", "shin", "rail_shin", "t_walk"), g_of("coxa", "shin", "rail_shin", "t_walk") + link_t().val().Volume() / 1000 * NYLON
    m_empty, m_full = mass_com(empty, info)[0], mass_com(scene(STAND, FIT), info)[0]
    ml = slab(WALL, BZ0 + 1.6, BZR).val().Volume() / 1000.0
    bk, bi = r4.basket_numbers(0, 0, 0, ml), slab(WALL, 0, 1).val().BoundingBox()
    rg = R["rng"]
    fx, fy = FEET[FL][0], FEET[FL][1]
    belly = ZF0 - FLOOR
    print(f"overall standing: {hi[0]-lo[0]:.0f} x {hi[1]-lo[1]:.0f} x {hi[2]:.0f} mm, walking tips, empty saddles (their cheeks are the top); {hi2[2]:.0f} high with brush and hook parked, {hi3[2]:.0f} with the gripper parked; stock {st['standing'][0]} x {st['standing'][1]} x {st['standing'][2]}")
    print(f"chassis: {bhi[0]-blo[0]:.0f} x {2*(YH+OFF):.0f} x {bhi[2]-blo[2]:.0f} mm with the basket ({DZ1-ZF0:.1f} without); hips 24 mm wider than stock over all ({st['chassis'][0]} x {st['chassis'][1]} x {st['chassis'][2]})")
    print(f"stance: {2*fx:.0f} x {2*fy:.0f} mm")
    print(f"belly: {belly:.1f} mm; {min(belly - o[2] for o in R['off']):.1f} during a tool change (body lowered {max(o[2] for o in R['off']):.1f})")
    print(f"body top: {bhi[2]:.0f} mm (basket rim); lid {DZ1-FLOOR:.1f}")
    print(f"leg top: {legtop:.1f} mm knee servos; rear saddles {rg['rear empty']['top']:.0f} empty, {rg['rear spare']['top']:.0f} with brush or hook, {rg['rear gripper']['top']:.0f} with the gripper")
    print(f"leg height: {legtop:.1f} mm front, {rg['rear spare']['top']:.0f} rear with a small spare")
    for mode, lab in (("crouch", "lowest crouch"), ("tall", "tallest stand")):
        a, b = R[f"{mode} front"], R[f"{mode} rear spare"]
        f = lambda v: "none found" if not v else (f"{max(v['h'], BZR - ZF0 + v['belly']):.0f} mm, belly {v['belly']:.1f}, thigh {v['alpha']:+.0f}, shin {v['psi']:.0f}" if mode == "crouch" else f"belly {v['belly']:.1f} mm, thigh {v['alpha']:+.0f}, shin {v['psi']:.0f}, knee torque {v['tq']:.1f}")
        print(f"{lab}: posed as the front leg allows {f(a)}; as the loaded rear leg allows {f(b)} (stock {st['crouch'] if mode == 'crouch' else st['tall']})")
    spare_g = dict(gripper=g_of("t_grip", "g_finger"), brush=g_of("t_pad"), hook=g_of("t_hook"))
    tot = g_of("tub", "rail_nose", "deck", "basket") + 2 * legF + 2 * legR
    print(f"printed: {tot:.0f} g in 19 pieces walking (tub {g_of('tub', 'rail_nose'):.0f}, lid {g_of('deck'):.0f}, basket {g_of('basket'):.0f}, 4 per leg); spare tools " + ", ".join(f"{k} {v:.1f}" for k, v in spare_g.items()) + f" g (stock {st['grams']} g in {st['pieces']})")
    print(f"per leg: front {legF:.0f} g, rear {legR:.0f} g (saddle +{legR-legF:.0f}); 4 pieces, 0 pin joints, 33 screws; bought: O-ring per tool, two small magnets per saddle, pogo pair and lead for the gripper")
    for lab in ("front", "rear empty", "rear spare", "rear gripper"):
        h, k, a = rg[lab]["hip"], rg[lab]["knee"], rg[lab]["ankle"]
        print(f"hip swing: {lab}: {SPLAY-h[0]:.0f} outward end / {h[1]-SPLAY:.0f} towards the other leg of its side (stops {', '.join(h[2][:3])}; {', '.join(h[3][:3])}) | knee range: {k[0]:+.0f} to {k[1]:+.0f} (stops {', '.join(k[2][:2])}; {', '.join(k[3][:3])}) | ankle range: {a[0]:+.0f} to {a[1]:+.0f}")
    print(f"    lifted front leg: hip {R['hip_up']['30.0'][0]:.0f} to {R['hip_up']['30.0'][1]:.0f} with the thigh 30 up, {R['hip_up']['75.0'][0]:.0f} to {R['hip_up']['75.0'][1]:.0f} with it 75 up")
    tq = tf3.torque(A0, PSI0)
    print(f"knee torque: {tq:.1f} kg.cm of {RATED:.0f} (1.1 kg, trot); {tq*m_full/1000/ROBOT_KG:.1f} at the estimated {m_full:.0f} g")
    for lab in ("front", "rear spare"):
        fo = R[f"fold {lab}"]
        print(f"folded: legs posed as the {lab} leg allows: " + (f"{fo['length']:.0f} x {fo['width']:.0f} x {fo['h']:.0f} mm, basket on" if fo else "no clear pose in the first 500 candidates"))
    kr, ar = rg["front"]["knee"], rg["front"]["ankle"]
    stz = max(tf3.foot_xz(al, ps)[1] for al in np.arange(kr[0], kr[1], 2.0) for ps in np.arange(ar[0], ar[1], 2.0)) - FLOOR
    print(f"reach: {XK+FEM+TIB:.0f} mm from the hip axis; highest touch {stz:.0f} mm above the floor (geometry)")
    pay = [(RATED / 2 * 10000 - tf3.own_moment(s, info, 0.0, 0.0, BARE + t)) / (FEM + TIB) for t in (W4, ("t_grip", "g_servo", "g_finger", "g_palm"))]
    print(f"payload: {pay[0]:.0f} g at the tip, leg level, knee at half rating; {pay[1]:.0f} g with the gripper")
    x0, x1, b = R["lid"]
    print("tool mount: socket at each shin's end (15 mm keyed plug, spring latch, no screws, one tool per leg); two saddle slots on each rear thigh; 22 mm rail on each shin and on the nose")
    print(f"lid space: {x1-x0:.0f} x {2*b:.0f} mm clear of standing legs; the basket stands on it, rim {BZR-KZ-W/2:+.1f} mm against the knee servos; no tool rack on the lid")
    print(f"basket: inside {bi.xlen:.0f} x {bi.ylen:.0f} x {BZR-BZ0-1.6:.0f} mm, {bk['ml']} ml, {bk['bricks']} bricks loose (volume x 0.45 / 5.73 ml), emptied by hand: lifts out of the lid window; rim {BZR-FLOOR:.0f} mm above the floor")
    dr, pk = R["drop"], R.get("pick", [])
    print(f"standing clashes: chassis {R['parts'] or 'none'}, legs {R['stand'][FL] + R['stand'][RL] or 'none'}")
    if pk:
        print(f"pick to basket: front left leg with the gripper, {len(pk)} poses, clashes: {[r for r in pk if r[2]] or 'none'}, standing legs {R['pick_stand'] or 'none'}; drop pose hip {dr['pose'][0]:.0f} thigh {dr['pose'][1]:.0f} shin {dr['pose'][2]:.0f}, brick {dr['h']:.0f} mm over the rim (candidate {dr['tried']} of {dr['n']}); "
              f"body shift {-SP[0]:.0f} mm back, {-SP[1]:.0f} right; margin {min(r[3] for r in pk):.1f} to {max(r[3] for r in pk):.1f} mm (no shift: {R['m0f']:.1f} on the floor, {R['m0']:.1f} at the drop)")
        print("    wholly over the opening, mm over the rim: " + "; ".join(f"{k} {v[0]}, {v[1]:.0f}" for k, v in R["over"].items()))
        print("    finger touches (deg, pad's lower edge above the floor; contact only, force not checked): " + f"brick {HOLD:.0f}; " + "; ".join(f"{k} " + (f"{v[0]:.0f}, {v[1]:.0f}" if v else "does not fit the jaw") for k, v in R["obj"].items()))
        print("    if the FRONT thighs carried tools: " + "; ".join(f"{k}: drop pose {'hits ' + ', '.join(v[0][:4]) if v[0] else 'clear'}, way {'hits in ' + ', '.join(sorted(set(v[1]))) if v[1] else 'clear'}" for k, v in R["front_cost"].items()))
    sw = R["swap"] + R["back"]
    mg = [r[4] for r in sw if r[4] is not None]
    travel = sum(float(np.abs(np.array(b_[2]) - np.array(a_[2])).max()) for a_, b_ in zip(sw, sw[1:]) if a_[0].startswith("rear") == b_[0].startswith("rear"))
    print(f"tool swap: by itself: yes in geometry; {len(sw)} poses, clashes: {[r[:2] + [r[3]] for r in sw if r[3]] or 'none'}; three feet down all the time, margin {min(mg):.1f} to {max(mg):.1f} mm; body shift x {S[0]:+.0f}, y {S[1]:+.0f}, down {max(o[2] for o in R['off']):.0f}; "
          f"while the feet stand the body moves a further {max(math.hypot(o[0]-S[0], o[1]-S[1]) for o in R['off']):.1f} mm to keep the planted foot still")
    for k in ("rear leg steps in", "front leg swings over", "change", "front leg swings back", "rear leg steps back"):
        v = [r[4] for r in sw if r[0] == k and r[4] is not None]
        print(f"    margin, {k}: {min(v):.1f} to {max(v):.1f} mm")
    print(f"    steps: shift and lower, rear leg steps in and plants, front leg over, lay in, pull off, across, push on, lift out, front leg back, rear leg back, rise. Time about {travel/100 + 6*0.3 + 2*0.8:.0f} s (ESTIMATE: {travel:.0f} deg of joint travel at 100 deg/s, 6 pauses of 0.3 s, 2 body shifts of 0.8 s)")
    push = [p for p in plan if p["lab"] == "push straight on"]
    print(f"    push over 15 mm: front hip {push[-1]['front'][0]:.1f} still, front knee {push[0]['front'][1]:.1f} to {push[-1]['front'][1]:.1f}, front ankle {push[0]['front'][2]:.1f} to {push[-1]['front'][2]:.1f}, rear knee {push[0]['rear'][1]:.2f} to {push[-1]['rear'][1]:.2f}; five joints solve the six pose equations to {R['res'][0]:.0e} mm")
    print("    insertion, nominal joints: mm to go | sideways | tilt | twist | overlap mm3 | free play up, down, across (mm) | sideways if the rear thigh were frozen")
    for r in R["fit"]:
        print("    " + " | ".join(f"{v:6.2f}" for v in r))
    e14 = R["fit"][1]
    print(f"    lead-in measured on the solids 14 mm out: {e14[5]:.2f} up, {e14[6]:.2f} down, {e14[7]:.2f} across; cheeks of the slot catch {CG+FLARE:.1f} mm across from above")
    for g in ("0.5", "1.0"):
        for d in ("15", "0"):
            w, p = R["err"][g][d]
            print(f"    every joint off by {g} deg, {d} mm to go: worst of 32 sign cases {w[2]:.2f} mm sideways ({w[0]:.2f} up/down, {w[1]:.2f} across), tilt {w[3]:.2f}, twist {w[4]:.2f} deg; random errors, 95 % {p[2]:.2f} mm ({p[0]:.2f}, {p[1]:.2f}), tilt {p[3]:.2f}")
    al = [R["err"][g]["0"][0][5] for g in ("0.5", "1.0")]
    print(f"    laying the tool in: along the plug the joints are off by at most {al[0]:.2f} / {al[1]:.2f} mm (0.5 / 1 deg, worst sign case); the fork's tapered top leads the groove in over {FTAP + 0.3:.1f} mm; across, the slot's mouth takes 1.8 and the cheeks {CG+FLARE:.1f}")
    print(f"    a plug that is seated has {math.degrees(math.atan(0.3 / 14.7)):.1f} deg of tilt play: any tilt error beyond that must be taken up by the servos giving way (NOT measured)")
    press = rs.PROUD - 0.15
    print(f"    latch: tooth {PLUG/2 + tf3.TOOTH[1][0]:.2f} mm deep, cam presses the pad {press:.2f}; opens as the tool is laid in, shuts within {press:.1f} mm of lift while the neck stays in the fork for 10.6")
    print("tools carried: 4 changeable front tools at once: gripper and walking tip on the front legs, brush on the left rear thigh, hook on the right rear thigh; 2 slots per rear thigh, one kept empty for the tool coming off. Each side can only use its own rear thigh. 2 rear walking tips besides")
    print("servos: 12 Hiwonder bus servos + 1 MG90S-size micro servo in the gripper, own 3-wire lead through the pogo pins to a PWM output of the board; none added for tool changing")
    print(f"mass: {m_empty:.0f} g with empty basket and saddles, {m_full:.0f} g with gripper, brush and hook; servos {12*r4.SERVO_G:.0f}, boards {r4.BOARDS_G:.0f} (ASSUMED); screws, leads and battery NOT included")
    print(f"gripper: yes, as a socket tool (closes empty at {R['gripper'][0]:.0f} deg, {'no clashes' if not R['gripper'][1] else R['gripper'][1]})")
    if "check" in sys.argv:
        raise SystemExit
    # ------------------------------------------------------------ export and pictures
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 48
    os.makedirs(os.path.join(HERE, "step"), exist_ok=True)
    for n in ("tub", "deck", "coxa", "link", "link_t", "shin", "t_walk", "t_grip", "g_finger", "t_pad", "t_hook", "basket"):
        sol = s[n].union(s["rail_shin"]) if n == "shin" else s[n].union(s["rail_nose"]) if n == "tub" else s[n]
        cq.exporters.export(sol, os.path.join(HERE, "step", f"{SLUG}_{'thigh_front' if n == 'link' else 'thigh_rear_with_saddle' if n == 'link_t' else n}.step"))
    from PIL import Image, ImageDraw
    import heap as hp
    COLOURS.update({k: "#e2407f" for k in COLOURS if k.split("@")[0] == "t_pad"})                # the brush in its own colour, so the change can be followed
    COLS = ("brick_r", "brick_y", "brick_b")
    poly = [(x, y) for x, y in ((-73, -14), (-60, -14), (-48, -18.6), (48, -18.6), (60, -14), (73, -14), (73, 14), (60, 14), (48, 18.6), (-48, 18.6), (-60, 14), (-73, 14))]
    heap_ = [(COLS[i % 3], U @ M) for i, M in enumerate(hp.mats(hp.heap(poly, BZ0 + 1.8, lambda x: BZR - 1.0, bk["bricks"], seed=3, tilt=9.0, tries=900)))]
    print(f"bricks placed whole in the picture, centres under the rim: {len(heap_)}", flush=True)
    def loose(pts_):
        return [(COLS[i % 3], Tr(x, y, 0.0) @ Rz(a)) for i, (x, y, a) in enumerate(pts_)]
    def at(target, d, dist):
        d = np.asarray(d, float)
        return tuple(np.asarray(target, float) + dist * d / np.linalg.norm(d))
    only = [a_[5:].split(",") for a_ in sys.argv if a_.startswith("only=")]                    # redraw some pictures, reuse the others
    def shot(name, items, t, d, dist, size, fov=24):
        if only and not any(name.startswith(k) for k in only[0]):
            return os.path.join(TMP, f"{PRE}_{name}.png")
        return lc.shot(f"{PRE}_{name}.png", files, items, cam=at(t, d, dist), target=t, fov=fov, colours=COLOURS, floor=0.0, spp=spp, size=size)
    def tag(im, text, xy):
        d = ImageDraw.Draw(im)
        f = lc.font(21, True)
        d.rounded_rectangle((xy[0], xy[1], xy[0] + d.textlength(text, font=f) + 18, xy[1] + 34), 6, fill="#ffffff", outline="#333")
        d.text((xy[0] + 9, xy[1] + 5), text, fill="#161616", font=f)
    mvd = lambda its, M: [(n, M @ A) for n, A in its]
    few = heap_[:9]
    # 1 hero
    r1 = shot("r1", mvd(scene(STAND, FIT), U) + heap_ + loose([(190, 40, 30), (165, 150, 100), (222, 60, 75), (100, 185, 15)]), (12, 14, 46), (0.52, 0.80, 0.66), 1060, (1040, 780))
    # 2 pick: feet stay, body moves; blue triangle under the three standing feet
    po = shifted((*SP, 0.0))
    Us = Tr(*SP, -FLOOR)
    rs.mesh("tri", prism_z([FEET[n][:2] for n in (FR, RL, RR)], 0.05, 0.6), files, info, PTS)
    hold_t, open_t = dict(WALK, **{FL: "grip_hold"}), dict(WALK, **{FL: "grip_open"})
    body_few = mvd(few, Tr(*SP, 0))
    near = loose([(215, 40, 100), (200, 150, 20)])
    dp = dr["pose"]
    pa = mvd(scene(dict(po, **{FL: PICK0}), hold_t, extra=("brick_held",)), Us) + body_few + near + [("tri", np.eye(4))]
    pm = mvd(scene(dict(po, **{FL: (30.0, 70.0, 45.0)}), hold_t, extra=("brick_held",)), Us) + body_few + near + [("tri", np.eye(4))]
    pb = mvd(scene(dict(po, **{FL: dp}), open_t), Us) + body_few + near + [("tri", np.eye(4)), ("brick_held", Us @ Tr(0, 0, -8) @ sk.leg_mats(*dp)["shin"])]
    im = Image.new("RGB", (1040, 780), "#ffffff")
    jaw = tuple((Us @ sk.leg_mats(*PICK0)["shin"] @ np.array([16.0, 0, -TIB + 18, 1.0]))[:3])
    for i, (it, lab, t, d, dist, size, xy) in enumerate(((pa, "1  grip", jaw, (0.55, -0.75, 0.32), 330, (400, 310), (0, 0)), (pm, "2  lift", (42, 30, 84), (0.35, 1.0, 0.45), 960, (638, 310), (402, 0)),
                                                         (pb, "3  let go over the basket", (0, 10, 66), (-0.55, 0.85, 0.80), 1070, (1040, 468), (0, 312)))):
        if i == 0:
            it = [x for x in it if x[0] != "tri"]
        im.paste(Image.open(shot(f"r2{i}", it, t, d, dist, size, fov=24 if i == 0 else 28)).convert("RGB"), xy)
        tag(im, lab, (xy[0] + 12, xy[1] + 10))
    r2 = os.path.join(TMP, PRE + "_r2.png"); im.save(r2)
    # 3 the change
    def sw_items(st, front, tool, park):
        P = Tr(st["off"][0], st["off"][1], -FLOOR - st["off"][2])
        return mvd(scene(dict(swap_poses(st), **{FL: front}), dict(WALK, **{FL: tool}), park), P) + mvd(few, P @ Tr(0, 0, FLOOR))
    pl = {(p["lab"], p["e"], p["d"]): p for p in plan}
    a, b_, c_, d_ = pl[("over the empty slot", LIFT, 0)], pl[("clear", 0, 20)], pl[("push straight on", 0, 12)], pl[("lift it out", LIFT, 0)]
    def arrow(im, p, q, col="#d11f1f"):
        d = ImageDraw.Draw(im)
        p, q = np.array(p, float), np.array(q, float)
        u = (q - p) / np.linalg.norm(q - p); n = np.array([-u[1], u[0]])
        for w, c_ in ((11, "#ffffff"), (6, col)):
            g_ = 3.0 if c_ == "#ffffff" else 0.0
            d.line([tuple(p - u * g_), tuple(q - u * 14)], fill=c_, width=w)
            d.polygon([tuple(q + u * g_ * 1.6), tuple(q - u * (20 + g_) + n * (12 + g_)), tuple(q - u * (20 + g_) - n * (12 + g_))], fill=c_)
    fr = [(a, carry(a), "grip", a["park"], "1  gripper comes in"), (b_, b_["front"], "bare", b_["park"], "2  gripper stays, leg pulls off"),
          (c_, c_["front"], "bare", c_["park"], "3  straight push onto the brush"), (d_, carry(d_), "pad", d_["park"], "4  brush lifted out")]
    VS = (np.array([2.0, 36.0, 98.0]), np.array([-0.12, 0.90, 0.85]), 545.0)
    def px(P, size=(519, 389)):      # where a room point lands in a swap picture (fov 24 across the width)
        t_, d_v, dist = VS
        w = d_v / np.linalg.norm(d_v); r_ = np.cross([0, 0, 1.0], w); r_ /= np.linalg.norm(r_); u_ = np.cross(w, r_)
        v = np.asarray(P, float) - (t_ + dist * w)
        f_ = size[0] / 2 / math.tan(math.radians(12))
        return np.array([size[0] / 2 + f_ * (v @ r_) / -(v @ w), size[1] / 2 - f_ * (v @ u_) / -(v @ w)])
    im = Image.new("RGB", (1040, 780), "#ffffff")
    for i, (st_, f_, t_, p_, lab) in enumerate(fr):
        q = Image.open(shot(f"r3{i}", sw_items(st_, f_, t_, p_), tuple(VS[0]), VS[1], VS[2], (519, 389))).convert("RGB")
        P = Tr(st_["off"][0], st_["off"][1], -FLOOR - st_["off"][2]) @ sk.leg_mats(*f_)["shin"]
        at_ = lambda x, z: px((P @ np.array([x, 0, z, 1.0]))[:3])
        A = [(at_(34, -58), at_(4, -58)), (at_(24, -52), at_(24, -12)), (at_(24, -12), at_(24, -52)), (at_(16, -72), at_(48, -72))][i]
        arrow(q, *A)
        tool_at = Tr(st_["off"][0], st_["off"][1], -FLOOR - st_["off"][2]) @ SGN[RL] @ sk.leg_mats(*st_["rear"])["thigh"]
        d1 = ImageDraw.Draw(q)
        note = [("rear thigh", (tool_at @ np.array([8.0, -24, 0, 1.0]))[:3], (400, 330)), ("rear foot planted", tip(RL, st_["rear"]) + [st_["off"][0], st_["off"][1], 6.0 - FLOOR - st_["off"][2]], (330, 352)),
                None, ("gripper parked", (tool_at @ DOCK("i") @ np.array([26, 0, -60, 1.0]))[:3], (352, 14))][i]
        if note:
            a0, f0 = px(note[1]), lc.font(17, True)
            wt = d1.textlength(note[0], font=f0)
            bx = note[2]
            d1.line([tuple(a0), (bx[0] + wt / 2, bx[1] + (0 if a0[1] < bx[1] else 26))], fill="#222", width=2)
            d1.rounded_rectangle((bx[0] - 7, bx[1], bx[0] + wt + 7, bx[1] + 26), 5, fill="#fff7dc", outline="#555")
            d1.text((bx[0], bx[1] + 3), note[0], fill="#222", font=f0)
        im.paste(q, (521 * (i % 2), 391 * (i // 2)))
        tag(im, lab, (521 * (i % 2) + 10, 391 * (i // 2) + 8))
    r3 = os.path.join(TMP, PRE + "_r3.png"); im.save(r3)
    # 4 pulled apart: rear left leg and its saddle
    m = sk.leg_mats(SPLAY, A0, PSI0)
    ap = [(n, U) for n in ("tub", "rail_nose", "deck", "board", "board2", "pillars")] + [("basket", U @ Tr(0, 0, 60))] + mvd(heap_, Tr(0, 0, 60))
    for n in SGN:
        ap += [(p, U @ SGN[n] @ m["fixed"]) for p in FIXED]
    e = lambda g, d, z: U @ SGN[RL] @ Tr(d * 0.707, d * 0.707, z) @ m[g]
    ap += [(n, e("coxa", 32, z)) for n, z in (("coxa", 0), ("knee", 38), ("horn_knee", 38))]
    ap += [(n, e("thigh", 82, z)) for n, z in (("foot", 0), ("horn_foot", 0), ("link", 34), ("saddle", 34), ("mag_i", 34), ("mag_o", 34))]
    ap += [(f"{p}@o", e("thigh", 82, 66)) for p in TOOLSET["pad"]] + [(f"{p}@i", e("thigh", 82, 84)) for p in TOOLSET["hook"]]
    ap += [(n, e("shin", 124, 26)) for n in BARE] + [(n, e("shin", 124, 2)) for n in W4]
    ap += [(n, U @ Tr(-20, 46, 0) @ sk.leg_mats(SPLAY, 0, 90)["shin"]) for n in TOOLSET["grip"]]
    r4p = shot("r4", ap, (-44, 62, 66), (0.02, 1.0, 0.62), 1000, (1040, 780))
    e5, e1 = R["err"]["0.5"]["15"][0][2], R["err"]["1.0"]["15"][0][2]
    lc.sheet(os.path.join(HERE, f"{SLUG}.png"), "Leg to leg: a rear leg holds out its thigh as a tool tray, the front leg changes tools on it",
             [f"Standing {hi[0]-lo[0]:.0f} x {hi[1]-lo[1]:.0f} x {hi2[2]:.0f} mm with small spares parked, belly {belly:.0f}, about {m_full:.0f} g (no battery). Basket {bk['ml']} ml = {bk['bricks']} loose 2x4 bricks. 4 front tools carried, no extra servo.",
              f"Both legs move together, so the push is straight (one leg alone bows {R['fit'][0][8]:.1f} mm). Joints 0.5 / 1 deg off: {e5:.1f} / {e1:.1f} mm at worst against a lead-in of {min(e14[5:8]):.1f}. Three feet always down.",
              f"Smallest balance margin {min(mg):.1f} mm in the change, {min(r[3] for r in pk):.0f} mm in the pick. Hips 24 mm wider than stock. Brush and hook ends are placeholders; nothing printed yet."],
             [(r1, "Gripper on the front left leg, brush and hook riding on the rear thighs\nThe basket sits between the two rows of legs; nothing else stands on the lid."),
              (r2, "Pick to basket with one leg\nThe body leans back over the other three feet (blue triangle), the leg folds over the top and lets go."),
              (r3, "Tool change by two legs, no hand needed (seen from above left)\nRear foot planted beside the body. A cam in the green saddle opens the latch; lifting the tool out locks it."),
              (r4p, "Pulled apart: basket, chassis, rear left leg with its saddle, gripper\nHip servo flat, knee servo on its side on it, foot servo in the thigh under the saddle.")],
             [("tub, lid", COLOURS["tub"]), ("basket", COLOURS["basket"]), ("saddle (part of the thigh)", COLOURS["saddle"]), ("hip bracket", COLOURS["coxa"]), ("thigh", COLOURS["link"]), ("shin + socket", COLOURS["shin"]),
              ("brush", COLOURS["t_pad"]), ("other tools", COLOURS["t_walk"]), ("tool rails", COLOURS["rail_nose"]), ("rubber", COLOURS["boot"]), ("bus servos", COLOURS["hip"]), ("micro servo", COLOURS["g_servo"])], cols=2)
    print("sheet written")
