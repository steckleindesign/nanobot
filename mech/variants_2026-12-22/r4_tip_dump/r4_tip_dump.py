"""Round-4 design "r4_tip_dump" (2026-12-23): THE DUMP TRUCK. CONCEPT FOR REVIEW ONLY, nothing is fitted or ordered.

The idea: the basket on the lid is hinged along its LEFT edge. The rear RIGHT foot presses a pedal on the other side of the
lid; the pedal is a see-saw whose inner end runs under the basket floor and lifts it, so the basket tips to the left, between
the front left and rear left hips, and empties itself. No extra motor. The two front legs are the crab claws of
../stack_leg_claw, unchanged; they fill the basket. Rear legs, tub, boards, servos: stock (../sprawl_stacked_knee).

Mechanism, all in one plane across the robot (y left, z up):
  basket   turns on two M3 pins in posts of the lid, 48 mm left of the centre line and 17 mm above the lid.
  gate     the basket's left wall, hung from its top edge. Two short links tie it to the hinge posts (a four-bar), so the gate
           opens in step with the tipping and CANNOT open while the basket is down. That is the tailgate latch.
  pedal    see-saw on an M3 pin at the lid's right edge. Outer arm up at 40 deg with a cup for the round rear foot.
  shut     by weight alone: the load sits well inboard of the hinge (numbers in `check`). No catch is drawn.

Tools: the claw is the tool holder. A tool has a wedge grip shaped to the claw's jaws and a tapered socket; it waits on a
tapered peg on a bumper bar that slides on the nose rail. Because the thigh is a 56 mm link and shin and thigh turn by the same
amount in opposite senses, the shin MOVES WITHOUT TURNING while the thigh swings; near alpha 103 deg that motion is along the
peg. That is how the push-in stays straight. One peg, for the front left claw.
Brush drawn on it; the rake has the same grip and socket (working ends PLACEHOLDERS).

Frames and angles: as stack_leg_claw.py (theta hip, alpha thigh above level, psi shin from the thigh's line, phi finger).
sigma = alpha + 90 - psi = shin lean, 0 plumb. tip = basket angle. Chassis frame: X forward, Y left, z = 0 hip servo underside.
ASSUMED: everything the stock scripts assume about servos; friction figures below; boards 60 g; pins and screws 25 g.
Run: SHELL_TMP=<dir> uv run --with cadquery --with mitsuba --with numpy --with scipy --with pillow python r4_tip_dump.py [spp] [check]"""
import sys, os, math, json, hashlib
import numpy as np
import cadquery as cq
from scipy.spatial import ConvexHull
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..")); sys.path.insert(0, os.path.join(HERE, "..", "stack_leg_claw"))
import stack_leg_claw as d
import r4_common as r4
sk, cc, lc = d.sk, d.cc, d.lc
from stack_leg_claw import (box, rbox, zc, yc, xc, Rz, Ry_up, Tr, mv, tf, vol, boxed, hits, sweep, extent, M_thigh, M_shin, XK, KZ, FEM, TIB,
                            A0, PSI0, FLOOR, XH, YH, XE, XO, NX, YW, YG, ZF0, DZ0, DZ1, SPLAY, RATED, NYLON, SOLE_X, STOCK, PX, PZ, XM, TPU)
TMP = lc.TMP
SLUG, PRE = "r4_tip_dump", "r4td"
G = 9.81
# ---- tipping mechanism, (y, z) in the chassis frame ----
H = np.array([48.0, 52.0])           # basket hinge
K = np.array([46.0, 69.0])           # gate pivot (moves with the basket)
RG = np.array([8.0, -2.0])           # link pin on the gate, from K
Q = H + np.array([10.0, -12.0])      # link pin on the lid's post
PED = np.array([-43.0, 39.0])        # pedal pivot
TIP_MAX = 48.0                       # full tip, deg
XPD = 16.0                           # pedal's plane
ARM_TIP = np.array([20.0, 37.5])     # centre of the see-saw's rounded inner end, basket down (r 2)
PLEN, PANG = 47.0, 40.0              # outer arm: length to the cup, angle above level at rest
# ---- basket ----
W_ = 2.0                             # wall
BX0, BZ0, BZF = 28.0, 35.5, 37.5     # half length at the gate; underside; floor's top
PLAN = [(-28, 46.5), (28, 46.5), (28, 24), (47, 5), (47, -9), (27, -36), (-27, -36), (-47, -9), (-47, 5), (-28, 24)]
RIMF, RIMR, XRIM = 64.0, 84.0, 14.0   # rim height ahead of XRIM and at the rear end (slopes between)
RIB = (XPD - 6.5, XPD + 6.5, 40.0, 42.0)                 # raised channel in the floor over the see-saw arm
MU_B, MU_HI = 0.35, 0.50             # ASSUMED friction: ABS brick on printed nylon, likely and pessimistic
MU_T = 0.50                          # ASSUMED friction: brick on the TPU thumb pad
# ---- tools and docks (front left claw; the front right is the mirror image) ----
PHI_T = 14.0                         # finger angle on a tool's wedge grip
TH_D, SIG_D, AL_SEAT, STROKE = 140.0, 295.0, 110.4, 15.0
CS = np.array([17.0, 0.0, -89.5])    # centre of the tool's socket, shin frame
PEG_L, PEG_B, PEG_T, PEG_C = 14.0, 8.0, 4.0, 0.2         # peg length, root, tip, clearance per side seated

def Rx(a):
    a = math.radians(a); c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0, 0], [0, c, -s, 0], [0, s, c, 0], [0, 0, 0, 1.0]])
def about(p, a):                     # turn a (deg, +y towards +z) about the x axis through (y, z) = p
    return Tr(0, p[0], p[1]) @ Rx(a) @ Tr(0, -p[0], -p[1])
def yz(M, p):
    return (M @ np.array([0, p[0], p[1], 1.0]))[1:3]

# ---------------------------------------------------------------- kinematics of the tipper
def M_basket(tip):
    return about(H, -tip)
L_LINK = float(np.linalg.norm(K + RG - Q))
def gate_open(tip):                  # gate angle against the basket, 0 = shut; follows the root continuously from 0
    g, f = 0.0, lambda t, x: np.linalg.norm(yz(M_basket(t) @ about(K, x), K + RG) - Q) - L_LINK
    for t in np.arange(0.0, tip + 1e-9, 1.0).tolist() + [tip]:
        for _ in range(30):
            e = f(t, g); s = (f(t, g + 0.01) - e) / 0.01
            g -= e / s
            if abs(e) < 1e-9: break
    return float(g)
def M_gate(tip):
    return M_basket(tip) @ about(K, gate_open(tip))
def M_link(tip):                     # link drawn from Q to the shut gate's pin
    p, p0 = yz(M_gate(tip), K + RG) - Q, K + RG - Q
    return about(Q, math.degrees(math.atan2(p[1], p[0]) - math.atan2(p0[1], p0[0])))
ROOF = RIB[2] - 0.5                  # the arm's rounded end touches the channel's roof (0.5 mm of play at rest)
def pedal_turn(tip):                 # see-saw angle that holds the basket at this tip
    lo, hi = -2.0, 60.0
    f = lambda b: yz(np.linalg.inv(M_basket(tip)), yz(about(PED, b), ARM_TIP))[1] - (RIB[2] - 2.0)
    bs = np.arange(0.0, 45.0, 0.5); v = [f(b) for b in bs]
    for a, b, fa, fb in zip(bs, bs[1:], v, v[1:]):
        if fa <= 0 < fb:
            for _ in range(40):
                m = (a + b) / 2
                if f(m) > 0: b = m
                else: a = m
            return float(a)
    return None
def M_pedal(tip):
    return about(PED, 0.0 if tip <= 0 else pedal_turn(tip))
_u = np.array([-math.cos(math.radians(PANG)), math.sin(math.radians(PANG))]); _n = np.array([math.sin(math.radians(PANG)), math.cos(math.radians(PANG))])
CUP = PED + _u * PLEN + _n * (2.5 + 8.5 + 0.1)          # centre of the 8.5 mm rubber foot ball resting in the cup, pedal at rest

# ---------------------------------------------------------------- parts, chassis frame
def exyz(pts, x0, x1):               # y-z outline extruded along x
    return cq.Workplane("YZ").polyline([tuple(map(float, p)) for p in pts]).close().extrude(x1 - x0).translate((x0, 0, 0))
def hull(*P):
    P = np.vstack(P); return P[ConvexHull(P).vertices]
circ = d.circ

def deck():                          # stock lid + two hinge posts (left) + two pedal lugs (right), one print
    p = sk.deck()
    for sx in (1, -1):
        x0, x1 = sorted((sx * 30.3, sx * 32.9))
        post = exyz(hull(circ(*H, 5.0), circ(*Q, 4.5), [(27, DZ0), (52, DZ0), (27, DZ0 + 5)]), x0, x1)
        p = p.union(post.cut(exyz(hull(circ(43, 41.5, 3.0), circ(35.5, 38.8, 2.0)), x0 - 1, x1 + 1)))
        p = p.cut(xc(H[0], H[1], 1.7, x0 - 1, x1 + 1)).cut(xc(Q[0], Q[1], 1.7, x0 - 1, x1 + 1))
    for s in (-1, 1):
        a, b = sorted((XPD + s * 4.8, XPD + s * 7.8))
        p = p.union(exyz(hull(circ(*PED, 4.5), [(-34, DZ0), (-44, DZ0)]), a, b))
    p = p.union(box(XPD - 7.8, XPD + 7.8, -36.5, -30, DZ0, DZ1))
    return p.cut(xc(PED[0], PED[1], 1.7, 0, 40))

def basket_outer():
    b = cq.Workplane("XY").polyline(PLAN).close().extrude(RIMR - BZ0).translate((0, 0, BZ0))
    return b
def rim_cut():
    return cq.Workplane("XZ").polyline([(XRIM, RIMF), (80, RIMF), (80, 120), (-80, 120), (-80, RIMR + (80 - 47) * (RIMR - RIMF) / (47 + XRIM)), ]).close().extrude(200, both=True)
def basket_inner():
    i = [(-26, 60), (26, 60), (26, 23.2), (45, 4.2), (45, -8.3), (26.0, -34), (-26.0, -34), (-45, -8.3), (-45, 4.2), (-26, 23.2)]
    return cq.Workplane("XY").polyline(i).close().extrude(80).translate((0, 0, BZF))
def rib():
    return box(RIB[0] - 2, RIB[1] + 2, -36, 30.0, BZ0, RIB[3])
def basket():
    b = basket_outer().cut(basket_inner()).cut(rim_cut())
    b = b.union(box(-26, 26, 40, 50.0, BZ0, BZF))                                       # floor runs on as a lip under the gate
    r = exyz([(-36, BZ0), (28, BZ0), (36, BZF), (28, RIB[3]), (-36, RIB[3])], RIB[0] - 2, RIB[1] + 2)
    b = b.union(r).cut(box(RIB[0], RIB[1], -40, 26.0, BZ0 - 1, RIB[2]))
    for sx in (1, -1):
        x0, x1 = sorted((sx * 26.0, sx * 28.0))
        b = b.union(exyz(hull(circ(*H, 4.5), [(38, BZ0), (38, 60)]), x0, x1)).union(exyz(hull(circ(*K, 4.0), [(38, 60), (38, 73)]), x0, x1))
        b = b.cut(xc(*H, 1.7, x0 - 1, x1 + 1)).cut(xc(*K, 1.7, x0 - 1, x1 + 1))
    return b
def gate():
    g = box(-25.6, 25.6, 44.5, 46.5, 38.0, 69.0).cut(box(RIB[0] - 2.5, RIB[1] + 2.5, 40, 50, 30, 38.1))
    g = g.union(xc(K[0], K[1], 3.5, -25.6, 25.6))
    for sx in (1, -1):
        x0, x1 = sorted((sx * 22.0, sx * 25.6))
        g = g.union(exyz(hull(circ(*K, 3.5), circ(*(K + RG), 3.0)), x0, x1))
        g = g.cut(xc(*(K + RG), 1.7, x0 - 1, x1 + 1)).cut(xc(*K, 1.7, x0 - 1, x1 + 1))
    return g
def links():
    p = None
    for sx in (1, -1):
        x0, x1 = sorted((sx * 28.4, sx * 30.0))
        l = exyz(hull(circ(*Q, 3.0), circ(*(K + RG), 3.0)), x0, x1).cut(xc(*Q, 1.7, x0 - 1, x1 + 1)).cut(xc(*(K + RG), 1.7, x0 - 1, x1 + 1))
        p = l if p is None else p.union(l)
    return p
def pedal():
    a = xc(*PED, 4.0, XPD - 4.5, XPD + 4.5)
    a = a.union(exyz(hull(circ(*ARM_TIP, 2.0), circ(PED[0] + 1, 37.5, 2.0)), XPD - 4.5, XPD + 4.5))
    e = PED + _u * (PLEN - 6)
    a = a.union(exyz(hull(circ(*PED, 3.5), circ(*e, 2.5)), XPD - 4.5, XPD + 4.5))
    pad = cq.Workplane("XY").circle(11.0).extrude(5.5).edges(">Z").fillet(1.0).cut(cq.Workplane("XY").sphere(9.3).translate((0, 0, 2.5 + 9.3)))
    c = PED + _u * PLEN
    a = a.union(tf(pad, Tr(XPD, c[0], c[1]) @ Rx(math.degrees(math.atan2(-_n[0], _n[1])))))
    return a.cut(xc(*PED, 1.7, 0, 40))
def pins(which):
    out = None
    spec = dict(fixed=[(H, 26.3, 32.9), (Q, 28.4, 32.9)], basket=[(K, 22.2, 28.0)], gate=[(K + RG, 22.2, 30.0)])[which]
    for p, a, b in spec:
        for sx in (1, -1):
            x0, x1 = sorted((sx * a, sx * b)); s = xc(p[0], p[1], 1.5, x0, x1); out = s if out is None else out.union(s)
    if which == "fixed":
        out = out.union(xc(*PED, 1.5, XPD - 8.3, XPD + 8.3))
    return out

# ---------------------------------------------------------------- tools (shin frame) and docks (chassis frame)
def psi_of(al, sig):
    return al + 90.0 - sig
def seat_pose(back=0.0):             # dock pose with the tool pulled back `back` mm along the ankle's arc
    al = AL_SEAT - math.degrees(back / FEM)
    return (TH_D, al, psi_of(al, SIG_D), PHI_T)
M_SEAT = d.leg_mats(*seat_pose())["shin"]
_a, _b = (d.leg_mats(*seat_pose(b))["shin"][:3, 3] for b in (0.0, STROKE))
E_CH = (_a - _b) / np.linalg.norm(_a - _b)                 # push direction, chassis frame
E_SH = M_SEAT[:3, :3].T @ E_CH                             # the same in the shin (= tool) frame
def F_axis(c, e):                    # frame at c with z along e, y kept across the leg
    e = e / np.linalg.norm(e); y = np.array([0, 1.0, 0]); x = np.cross(y, e); M = np.eye(4)
    M[:3, 0], M[:3, 1], M[:3, 2], M[:3, 3] = x, y, e, c
    return M
F_SOCK = F_axis(CS, E_SH)            # socket frame in the tool: peg comes in from +z
def frust(b, t, l):                  # square, side t at z = -l/2, b at +l/2
    return cq.Workplane("XY").workplane(offset=-l / 2).rect(t, t).workplane(offset=l).rect(b, b).loft()
def grip():                          # wedge between the pads: thumb face x = XM, finger face turned PHI_T about the finger's pivot
    f = lambda z: tuple(d.rot2(np.array([[XM, z]]), -PHI_T, (PX, PZ))[0])
    a, b = f(-50.0), f(-75.5)
    w = cq.Workplane("XZ").polyline([(XM - 0.05, -50.0), (XM - 0.05, -83.0), (b[0] + 0.05, -83.0), (b[0] + 0.05, b[1]), (a[0] + 0.05, a[1])]).close().extrude(9.0, both=True)
    return w
def tool_base():
    t = grip().union(box(-15.0, 11.0, -17, 17, -87.0, -82.0).edges("|Z").fillet(3.0))
    s = tf(box(-7.5, 7.5, -7.5, 7.5, -7, 7), F_SOCK)
    t = t.union(box(8.0, 20.0, -7.5, 7.5, -88.5, -82.5)).union(s)
    return t.cut(tf(frust(PEG_B + 2 * PEG_C, PEG_T + 2 * PEG_C, PEG_L + 0.02), F_SOCK))
def brush_b():
    b = box(-13, 3, -16, 16, -104.0, -87.0)
    for y in np.arange(-12, 13, 4.0):
        b = b.cut(box(-14, 4, y - 0.5, y + 0.5, -105, -90))
    return b
def rake():
    t = tool_base()
    for y in (-14.5, -7.25, 0, 7.25, 14.5):
        t = t.union(box(-6, -2, y - 1.5, y + 1.5, -106, -86)).union(box(-14, -2, y - 1.5, y + 1.5, -108, -104))
    return t
def dock():                          # bracket on the nose rail with one peg post, turned to the front left claw
    F = M_SEAT @ F_SOCK
    b = rbox(NX + 0.3, NX + 13.0, -13, 13, 3.0, 28.0, 2.0).cut(cc.slot_x(NX, 0, 0, 30)).cut(xc(0, 17.0, 1.7, NX, NX + 20))
    bx, by, bz = (F @ np.array([0, 0, 10.5, 1.0]))[:3]
    peg = tf(frust(PEG_B, PEG_T, PEG_L), F).union(tf(rbox(-6.5, 6.5, -6.5, 6.5, 7.05, 13.5, 1.5), F))
    col = tf(rbox(-3.5, 3.5, -6.5, 6.5, 5.0, bz + 1.0, 2.0), Tr(bx, by, 0) @ Rz(TH_D))
    ang = np.linspace(0, 2 * math.pi, 24, endpoint=False)
    ring = lambda x, y, r: np.column_stack([x + r * np.cos(ang), y + r * np.sin(ang)])
    pl = lambda P: cq.Workplane("XY").polyline([tuple(map(float, q)) for q in hull(*P)]).close()
    arm = pl([ring(bx, by, 7.5), ring(NX + 8, 8, 5), ring(NX + 8, -8, 5)]).extrude(8.0).translate((0, 0, 5.0))
    hole = pl([ring(NX + 19.5, 3.5, 3), ring(NX + 19.5, -7, 3), ring(NX + 32, by + 6, 3)]).extrude(20)
    return b.union(arm.cut(hole)).union(peg.union(col))

# ---------------------------------------------------------------- whole-robot poses and clashes
MIR = dict(FL=np.diag([1.0, 1, 1, 1]), FR=d.FR_M, RL=d.RL_M, RR=d.RR_M)
FIXB = ("tub", "rail_nose", "deck", "board", "board2", "pillars", "dock", "pins_fixed")
TIPPER = ("basket", "pins_basket", "gate", "pins_gate", "links", "pedal")
def tipper_mats(tip):
    B, Gt = M_basket(tip), M_gate(tip)
    return dict(basket=B, pins_basket=B, gate=Gt, pins_gate=Gt, links=M_link(tip), pedal=M_pedal(tip))
def wrap180(p):                      # hip angle is what it is; only the pose tuple is normalised
    return tuple(float(x) for x in p)
class Pose:
    """legs: FL/FR (theta, alpha, psi, phi), RL/RR (theta, alpha, psi); tip deg; tools: where brush and rake are (dock, claw, off); held: (object, matrix, leg)."""
    def __init__(self, FL=None, FR=None, RL=None, RR=None, tip=0.0, brush="dock", rake="off", held=None):
        st = (SPLAY, A0, PSI0)
        self.legs = dict(FL=FL or st + (0.0,), FR=FR or st + (0.0,), RL=RL or st, RR=RR or st)
        self.tip, self.tools, self.held = tip, dict(brush=brush, rake=rake), held
    def leg_items(self, k):
        p, S = self.legs[k], MIR[k]
        if k[0] == "F":
            m = d.leg_mats(*p)
            out = [(g, n, S @ m[g]) for g in ("fixed", "coxa", "thigh") for n in d.GROUPS_C[g]]
            out += [("shin", n, S @ m["shin"]) for n in d.CLAW_FIXED] + [("finger", n, S @ m["finger"]) for n in d.CLAW_MOVING]
        else:
            m = sk.leg_mats(*p)
            out = [(g, n, S @ m[g]) for g, ns in d.GROUPS_S.items() for n in ns]
        return out
    def tool_items(self):
        out = []
        for t, k in (("brush", "FL"), ("rake", "FR")):
            w = self.tools[t]
            if w == "off": continue
            M = MIR[k] @ (M_SEAT if w == "dock" else d.leg_mats(*self.legs[k])["shin"])
            out += [(t, n, M) for n in (("brush", "bristles") if t == "brush" else ("rake",))]
        return out
    def body_items(self):
        return [(n, np.eye(4)) for n in FIXB] + list(tipper_mats(self.tip).items())
    def items(self, shift=(0, 0), hide=()):
        P = Tr(shift[0], shift[1], -FLOOR)
        it = [(n, P @ M) for n, M in self.body_items()] + [(n, P @ M) for k in self.legs for _, n, M in self.leg_items(k)] + [(n, P @ M) for _, n, M in self.tool_items()]
        if self.held:
            it.append((self.held[0], P @ MIR[self.held[2]] @ d.leg_mats(*self.legs[self.held[2]])["shin"] @ self.held[1]))
        return [i for i in it if i[0] not in hide]

_cache = {}
def P_(s, tag, n, M):
    key = (n, tuple(np.round(np.asarray(M).ravel(), 4)))
    if key not in _cache:
        if len(_cache) > 900: _cache.clear()
        t = tf(s[n], M) if np.linalg.det(np.asarray(M)[:3, :3]) > 0 else tf(s[n].mirror("XZ"), M @ np.diag([1.0, -1, 1, 1])); _cache[key] = (t,) + sk.bb(t)
    return {f"{tag}{n}": _cache[key]}
OWN = (("fixed", "coxa"), ("fixed", "thigh"), ("fixed", "shin"), ("fixed", "finger"), ("coxa", "thigh"), ("coxa", "shin"), ("coxa", "finger"), ("thigh", "shin"), ("thigh", "finger"), ("shin", "finger"))
def clashes(s, pose, moving=("FL", "FR", "RL", "RR"), ok=()):
    """Overlaps above 0.5 mm3: every moving leg against itself, the body, basket, tools and all other legs; plus the tipper's
    own parts against each other, against the lid and tub, and tools against everything."""
    legs = {}
    for k in pose.legs:
        g = {}
        for grp, n, M in pose.leg_items(k):
            g.setdefault(grp, {}).update(P_(s, k + " ", n, M))
        legs[k] = g
    body = {}
    for n, M in pose.body_items():
        if n not in ("pins_fixed", "pins_basket", "pins_gate"): body.update(P_(s, "", n, M))
        else: body.update(P_(s, "", n, M))
    tools = {}
    for t, n, M in pose.tool_items(): tools.update(P_(s, "", n, M))
    out = []
    for k in moving:
        for a, b in OWN:
            if a in legs[k] and b in legs[k]: out += hits(legs[k][a], legs[k][b])
        mine = {n: v for g in ("coxa", "thigh", "shin", "finger") if g in legs[k] for n, v in legs[k][g].items()}
        out += hits(mine, body) + hits(mine, tools)
        for o in legs:
            if o != k and not (o in moving and o < k):
                out += hits(mine, {n: v for g in legs[o].values() for n, v in g.items()})
    if pose.held:
        n, Mo, k = pose.held
        h = P_(s, "held ", n, MIR[k] @ d.leg_mats(*pose.legs[k])["shin"] @ Mo)
        out += hits(h, body) + hits(h, tools)
        for o in legs:
            out += hits(h, {n: v for g, vv in legs[o].items() for n, v in vv.items() if not (o == k and g in ("shin", "finger"))})
    tp = {n: body[n] for n in TIPPER}
    out += hits(tp, {n: body[n] for n in FIXB}) + hits(tools, {n: v for n, v in body.items()})
    ns = list(tp)
    for i, a in enumerate(ns):
        out += hits({a: tp[a]}, {b: tp[b] for b in ns[i + 1:]})
    return [h for h in sorted(set(out)) if not any(all(w in h for w in pr) for pr in ok)]

# ---------------------------------------------------------------- inverse kinematics (each leg's own mirrored frame)
def ik(p, L2, off=0.0, kr=(-36, 112)):   # point p at (r, z) reached by the end of a second link L2 whose direction leads the shin by off
    dx, dy = p[0] - XH, p[1] - YH
    th, r = math.degrees(math.atan2(dy, dx)), math.hypot(dx, dy)
    vx, vz = r - XK, p[2] - KZ
    D = math.hypot(vx, vz)
    if D > FEM + L2 or D < abs(FEM - L2): return None
    g = math.acos((FEM ** 2 + D * D - L2 ** 2) / (2 * FEM * D))
    al = math.atan2(vz, vx) + g
    ax, az = XK + FEM * math.cos(al), KZ + FEM * math.sin(al)
    sig = math.degrees(math.atan2(r - ax, -(p[2] - az))) - off
    al = math.degrees(al)
    return th, al, al + 90.0 - sig
BALL = TIB - 8.5
def ik_ball(p): return ik(p, BALL)
def ik_sole(p, pts):                 # claw: sole centre over (x, y) with the shoe's lowest point on z = p[2]
    z, off, L2 = p[2], math.degrees(math.atan(SOLE_X / TIB)), math.hypot(SOLE_X, TIB)
    for _ in range(6):
        q = ik((p[0], p[1], z), L2, off)
        if q is None: return None
        z += p[2] - mv(M_shin(q[1], q[2]), pts["shoe"])[:, 2].min()
    return q
def foot0(k):                        # drawn stance, mirrored frame
    a = math.radians(SPLAY)
    r = d.sole_pt(A0, PSI0)[0] if k[0] == "F" else d.XA0
    return np.array([XH + r * math.cos(a), YH + r * math.sin(a)])
SG = dict(FL=(1, 1), FR=(1, -1), RL=(-1, 1), RR=(-1, -1))
STEP = dict(tip=dict(FL=18.0))       # mm: feet set further out along the leg by a normal step before the job starts
def foot_at(k, step=None):
    return foot0(k) + (step or {}).get(k, 0.0) * math.sqrt(0.5)
def stance(shift, pts, lifted=None, step=None): # joint angles with the body moved by shift (x, y) and the feet left where they were
    legs = {}
    for k, (sx, sy) in SG.items():
        if k == lifted: continue
        f = foot_at(k, step); p = (f[0] - sx * shift[0], f[1] - sy * shift[1])
        q = ik_sole((p[0], p[1], FLOOR), pts) if k[0] == "F" else ik_ball((p[0], p[1], FLOOR + 8.5))
        if q is None or (k[0] == "F" and q[2] > 83.0): return None      # the claw's ankle stops at 85
        legs[k] = q + (0.0,) if k[0] == "F" else q
    return legs
def feet_xy(shift, lifted, step=None):          # body frame
    return [(SG[k][0] * foot_at(k, step)[0] - shift[0], SG[k][1] * foot_at(k, step)[1] - shift[1]) for k in SG if k != lifted]

# ---------------------------------------------------------------- mass
LEGP = ("coxa", "link", "shin", "rail_shin", "cshin", "cap", "finger")
def grams(n, info):
    if n in ("hip", "knee", "foot"): return r4.SERVO_G
    if n == "micro": return r4.MICRO_G
    if n in ("board", "board2"): return r4.BOARDS_G / 2
    if n.startswith("horn") or n == "pillars": return 0.0
    if n.startswith("pins"): return info[n][0] / 1000 * 7.8
    if n in r4.MASS: return r4.MASS[n]
    if n == "bristles": return info[n][0] / 1000 * 0.6
    return info[n][0] / 1000 * (TPU if n in ("shoe", "fpad", "boot") else NYLON)
SCREWS_G = 25.0
def centre(info, pose, load=0.0):    # load: grams of bricks in the basket (turns with it, at the basket's fill centre)
    it = [(grams(n, info), mv(M, info[n][3][None])[0]) for n, M in pose.items() if n not in OBJ]
    it = [(m, p + np.array([0, 0, FLOOR])) for m, p in it] + [(SCREWS_G, (0, 0, 25.0))]
    if load: it.append((load, mv(M_basket(pose.tip), np.array([[FILL_C[0], FILL_C[1], FILL_C[2]]]))[0]))
    if pose.held: it.append((r4.MASS.get(pose.held[0].replace("_", " "), 2.3), mv(MIR[pose.held[2]] @ d.leg_mats(*pose.legs[pose.held[2]])["shin"] @ pose.held[1], np.zeros((1, 3)))[0]))
    return r4.com(it)
OBJ = ("brick", "brick_y", "brick_b", "small_brick", "cap_", "wrapper")
FILL_C = [0.0, 0.0, 50.0]            # replaced in build() by the fill solid's centre

def fill():                          # inside of the basket up to the rim, gate shut
    return basket_inner().intersect(basket_outer()).cut(rim_cut()).cut(box(-60, 60, 44.5, 80, 0, 200)).cut(rib())

def build():
    s = dict(hip=cc.servo_hip(), horn_hip=cc.horns()[0], coxa=sk.coxa(), knee=sk.servo_knee(), horn_knee=sk.discs_y(XK, KZ), link=sk.link(), foot=sk.servo_foot(),
             horn_foot=sk.discs_y(FEM, 0), shin=sk.shin(), rail_shin=sk.rail_shin(), boot=sk.from_cc_shin(cc.boot()),
             cshin=d.cshin(), cap=d.cap(), shoe=d.shoe(), micro=d.micro(), finger=d.finger(), fpad=d.fpad(),
             tub=sk.tub(), rail_nose=sk.rail_nose(), board=sk.board(d.BZ), board2=sk.board(d.B2Z), pillars=sk.pillars(),
             deck=deck(), basket=basket(), gate=gate(), links=links(), pedal=pedal(), pins_fixed=pins("fixed"), pins_basket=pins("basket"), pins_gate=pins("gate"),
             dock=dock(), brush=tool_base(), bristles=brush_b(), rake=rake(),
             brick=r4.brick(), small_brick=r4.small_brick(), cap_=r4.cap(), wrapper=r4.wrapper())
    s["brick_y"] = s["brick_b"] = s["brick"]
    files, info, pts = {}, {}, {}
    for name, sol in s.items():
        vs, ts = sol.val().tessellate(0.03, 0.15)
        V, F = np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts)
        files[name] = os.path.join(TMP, f"{PRE}_{name}.ply"); lc.write_flat(files[name], V, F)
        cen = sol.val().Center() if len(sol.vals()) == 1 else cq.Shape.CombinedCenter(sol.vals())
        info[name] = (sum(v.Volume() for v in sol.vals()), V.min(0), V.max(0), np.array([cen.x, cen.y, cen.z])); pts[name] = V[ConvexHull(V).vertices]
    c = fill().val().Center(); FILL_C[:] = [c.x, c.y, c.z]
    return s, files, info, pts

COLOURS = dict(d.COLOURS, basket="#7fb2e5", gate="#4f8fd0", links="#8d9095", pedal="#f0662e", dock="#7d8a96", pins_fixed="#8d9095", pins_basket="#8d9095", pins_gate="#8d9095",
               brush="#7ec27a", rake="#7ec27a", bristles="#d9b36c", brick="#d11a12", brick_y="#f3b80d", brick_b="#1149c4", small_brick="#d11a12", cap_="#f3b80d", wrapper="#e9e4d8")
lc.ROUGH.update(basket=0.35, gate=0.35, brick=0.15, brick_y=0.15, brick_b=0.15)

# ================================================================ analysis
d.OBJ2D.update(brick=d.rect(-7.9, 7.9, 0, 9.6), small_brick=d.rect(-7.9, 7.9, 0, 9.6), cap_=d.rect(-15, 15, 0, 12), wrapper=d.rounded(35, 20, 6))
d.OBJ_H.update(brick=9.6, small_brick=9.6, cap_=12.0, wrapper=20.0)
def obj_M(g):                        # objects lie with their long side along the jaws' width (across the leg)
    return d.obj_matrix(g) @ Rz(90.0)
OBJ_CZ = dict(brick=5.0, small_brick=5.0, cap_=6.0, wrapper=10.0)

def press(tip, lift=0.0):            # rear right leg with its rubber foot in the pedal's cup
    c = yz(M_pedal(tip), CUP)
    return tuple(ik_ball((-XPD, -c[0], c[1] + lift)))

def lerp(a, b, t):
    return tuple(float(x + (y - x) * t) for x, y in zip(a, b))
def path(way, n):                    # joint-space way points -> n equal samples per leg of the path (way points included once)
    out = [way[0]]
    for a, b in zip(way, way[1:]):
        out += [lerp(a, b, (i + 1) / n) for i in range(n)]
    return out
def path_time(way, dps=90.0):
    return sum(max(abs(x - y) for x, y in zip(a, b)) for a, b in zip(way, way[1:])) / dps

def best_shift(info, pts, lifted, poses, load, want, step=None):
    """Smallest body shift that keeps the centre of mass `want` mm inside the triangle of the other three feet in every pose."""
    best = None
    for sx in np.arange(-48, 49, 6.0):
        for sy in np.arange(-48, 49, 6.0):
            st = stance((sx, sy), pts, lifted, step)
            if st is None: continue
            f = feet_xy((sx, sy), lifted, step)
            m = []
            for p in poses:
                q = Pose(**{**st, lifted: p["leg"]}, tip=p.get("tip", 0.0), held=p.get("held"), brush=p.get("brush", "dock"))
                m.append(r4.balance_margin(centre(info, q, load)[1], f))
            k = (min(m) < want, math.hypot(sx, sy) if min(m) >= want else -min(m))
            if best is None or k < best[0]: best = (k, (float(sx), float(sy)), [float(x) for x in m])
    return dict(shift=best[1], margins=best[2])

def tip_statics(info, load):
    """Quasi-static work balance: foot force on the pedal (along its motion) at each tip angle, no friction, and the knee / ankle / hip
    torque of the pressing leg for that force."""
    parts = [(grams(n, info), n) for n in TIPPER]
    def pe(t):
        M = tipper_mats(t)
        e = sum(m * mv(M[n], info[n][3][None])[0, 2] for m, n in parts) + load * mv(M["basket"], np.array([FILL_C]))[0, 2]
        return e / 1e6 * G           # joule
    rows = []
    for t in (0.5, 5, 10, 20, 30, 40, 46):
        a, b = max(t - 0.4, 0.05), t + 0.4
        ca, cb = yz(M_pedal(a), CUP), yz(M_pedal(b), CUP)
        ds = np.linalg.norm(cb - ca) / 1000
        F = (pe(b) - pe(a)) / ds
        u = (cb - ca) / np.linalg.norm(cb - ca)
        th, al, ps = press(t)
        R = Rz(th)[:3, :3]
        f = R.T @ np.array([0, -u[0], u[1]]) * F                 # leg frame force the foot applies (mirrored RR frame)
        ank = np.array([XK + FEM * math.cos(math.radians(al)), 0, KZ + FEM * math.sin(math.radians(al))])
        foot = mv(M_shin(al, ps), np.array([[0, 0, -BALL]]))[0]
        tk = lambda p: abs(np.cross(foot - p, f)[1]) / 1000 * 10.197
        rows.append(dict(tip=t, F=float(F), knee=float(tk(np.array([XK, 0, KZ]))), ankle=float(tk(ank)), hip=float(abs(np.cross(foot, f)[2]) / 1000 * 10.197)))
    return rows

def exit_gap(tip):                   # clear opening under the gate, square to the floor, at the lip
    Gm = np.linalg.inv(M_basket(tip)) @ M_gate(tip)
    return min(yz(Gm, (y, 38.0))[1] for y in (44.5, 46.5)) - BZF

def ballistics(tip, mu, run):
    a = math.radians(tip); acc = G * (math.sin(a) - mu * math.cos(a))
    v = math.sqrt(max(2 * acc * run / 1000, 0))
    y, z = yz(M_basket(tip), (50.0, BZF)); h = (z - FLOOR) / 1000
    vy, vz = v * math.cos(a), v * math.sin(a)
    t = (-vz + math.sqrt(vz * vz + 2 * G * h)) / G
    return v, y + vy * t * 1000

say = lambda *a: print("   ..", *a, flush=True)

def an_ranges(s, info, pts, R):
    d.BODY = FIXB + TIPPER
    body = boxed({n: s[n] for n in FIXB + TIPPER}); body.update(boxed({n: tf(s[n], M_SEAT) for n in ("brush", "bristles")}))
    R["drawn"] = clashes(s, Pose()); say("drawn", R["drawn"])
    st = lambda k, th, al=A0, ps=PSI0: {k: (th, al, ps, 0.0) if k[0] == "F" else (th, al, ps)}
    for k in ("FL", "FR", "RL", "RR"):
        R["hip_" + k] = sweep(lambda t: clashes(s, Pose(**st(k, t)), moving=(k,)), SPLAY); say(k, "hip", R["hip_" + k])
    R["knee"] = sweep(lambda a: clashes(s, Pose(**st("FL", SPLAY, a)), moving=("FL",)), A0)
    R["ankle"] = sweep(lambda x: d.claw_hits(s, {}, (SPLAY, 20.0, x, 0.0), pairs=(("thigh", "shin"), ("thigh", "finger"))), PSI0, span=235); say("knee ankle", R["knee"], R["ankle"])

def an_stances(s, info, pts, R):
    d.BODY = FIXB + TIPPER
    body = boxed({n: s[n] for n in FIXB + TIPPER}); body.update(boxed({n: tf(s[n], M_SEAT) for n in ("brush", "bristles")}))
    kr, ar = R["knee"][:2], R["ankle"][:2]
    KG = centre(info, Pose())[0] / 1000
    R["crouch"], R["tall"] = d.stance_search(s, body, pts, info, kr, ar, "crouch", KG), d.stance_search(s, body, pts, info, kr, ar, "tall", KG); d.use(d.GROUPS_C)
    say("crouch", R["crouch"], "tall", R["tall"])
    R["fold"] = sk.fold_search(s, body, pts, kr, ar)
    if R["fold"]:
        d.use(d.GROUPS_S); R["fold_rear"] = [sk.pose_hits(s, body, f["theta"], f["alpha"], f["psi"]) for f in R["fold"]]; d.use(d.GROUPS_C)
        f = R["fold"][-1]; p = (f["theta"], f["alpha"], f["psi"])
        R["fold_all"] = clashes(s, Pose(FL=p + (0.0,), FR=p + (0.0,), RL=p, RR=p))
    say("fold", R["fold"], R.get("fold_all"))

def an_grasp(s, info, pts, R):
    R["grasp"] = {}
    for o in ("brick", "small_brick", "cap_", "wrapper"):
        R["grasp"][o], n = d.best_grasp(o, 125.0, R["knee"][:2], R["ankle"][:2]); say(o, R["grasp"][o])

def drop_search(s, obj, g, pts, kr=(-36, 112), ar=(-111, 85)):
    """Front left claw over the basket: object centre above the basket floor, the thumb (underneath) sloping at least 30 deg so
    that the object slides off when the finger opens; solid check with the finger as gripped and 30 deg wider."""
    Mo = obj_M(g); c0 = mv(Mo, np.array([[0, 0, OBJ_CZ[obj]]])); Po = mv(Mo, pts[obj]); c = []
    for th in np.arange(0.0, 91.0, 5.0):
        for al in np.arange(84.0, kr[1] + 0.1, 2.0):
            for sg in np.arange(300.0, 314.0, 1.0):
                ps = al + 450.0 - sg - 360.0
                if not ar[0] <= ps <= ar[1]: continue
                M = Tr(XH, YH, 0) @ Rz(th) @ M_shin(al, ps); q = mv(M, c0)[0]
                if abs(q[0]) > 22 or not -26 < q[1] < 34: continue
                if mv(M, Po)[:, 2].min() < BZF + 4: continue
                slope = sg - 270.0
                if slope < 30: continue
                c.append((abs(slope - 34.0) + 0.1 * (mv(M, Po)[:, 2].min() - BZF) + 0.05 * abs(q[0]), th, al, ps, slope, q.tolist()))
    c.sort(key=lambda x: x[0]); why = {}
    for n, (_, th, al, ps, sl, q) in enumerate(c[:150]):
        p = (float(th), float(al), float(ps), g["phi"])
        m = d.leg_mats(*p); m30 = d.leg_mats(*p[:3], g["phi"] + 30.0)           # cheap look first: claw against basket and gate only
        q1 = {}
        for nm, M in [("cshin", m["shin"]), ("shoe", m["shin"]), ("finger", m["finger"]), ("finger", m30["finger"]), ("cap", m["shin"])]:
            for bn in ("basket", "gate", "pins_basket"):
                if hits(P_(s, "", nm, M), P_(s, "", bn, np.eye(4))): q1[nm + "/" + bn] = 1
            if q1: break
        for k_ in q1: why[k_] = why.get(k_, 0) + 1
        if q1: continue
        if clashes(s, Pose(FL=p, held=(obj, Mo, "FL")), moving=("FL",)): continue
        if clashes(s, Pose(FL=p[:3] + (g["phi"] + 30.0,)), moving=("FL",)): continue
        return dict(pose=p, slope=float(sl), centre=q, tried=n + 1, n=len(c))
    return dict(pose=None, tried=min(len(c), 150), n=len(c), why=why)

def an_pick(s, info, pts, R):
    kr, ar = R["knee"][:2], R["ankle"][:2]
    # --- picking: grasp in the claw's plane (stack_leg_claw's method), then a drop pose over the basket
    R["pick"] = {}
    for o in ("brick", "small_brick", "cap_", "wrapper"):
        g = R["grasp"][o]
        if not g: R["pick"][o] = None; continue
        g = dict(g); g["alpha"], g["psi"], g["in_range"] = d.leg_for(g, kr, ar)
        g["hits"] = clashes(s, Pose(FL=(SPLAY, g["alpha"], g["psi"], g["phi"]), held=(o, obj_M(g), "FL")), moving=("FL",)) if g["alpha"] is not None else ["out of reach"]
        g["drop"] = drop_search(s, o, g, pts, kr, ar); R["pick"][o] = g; say(o, g["margin"], g["F"], g["hits"], g["drop"])
    g = R["pick"]["brick"]; Mo = obj_M(g); p0 = (SPLAY, g["alpha"], g["psi"], g["phi"]); dp = g["drop"]["pose"]
    if dp:
        way = [p0, (SPLAY, 25.0, 70.0, g["phi"]), (SPLAY, 80.0, 40.0, g["phi"]), (dp[0], 95.0, -30.0, g["phi"]), (dp[0], 100.0, -70.0, g["phi"]), dp]
        ps = path(way, 4)
        R["pick_way"] = way; R["pick_path"] = [(p, clashes(s, Pose(FL=p, held=("brick", Mo, "FL")), moving=("FL",))) for p in ps]
        say("pick path", [h for _, h in R["pick_path"]])
        R["pick_bal"] = best_shift(info, pts, "FL", [dict(leg=p, held=("brick", Mo, "FL")) for p in ps[::2]], 0.0, 12.0)
        st_ = stance(R["pick_bal"]["shift"], pts, "FL")
        R["pick_stance"] = [clashes(s, Pose(**{**st_, "FL": p}, held=("brick", Mo, "FL"))) for p in (ps[0], ps[8], ps[-1])]
        say("pick balance", R["pick_bal"], R["pick_stance"])

def an_tip(s, info, pts, R):
    R["fold_ok"] = []
    for f in R["fold"]:
        p = (f["theta"], f["alpha"], f["psi"]); R["fold_ok"].append(clashes(s, Pose(FL=p + (0.0,), FR=p + (0.0,), RL=p, RR=p)))
    say("fold poses, all four legs", R["fold_ok"])
    ld = R["load"] = 2.3 * r4.basket_numbers(0, 0, 0, fill().val().Volume() / 1000)["bricks"]
    lift = [(SPLAY, 20.0, 95.0), (120.0, 70.0, 100.0), press(0, 15.0)]
    tips = [0, 5, 10, 15, 20, 25, 30, 35, 40, 44, TIP_MAX]
    poses = [dict(leg=p, tip=0.0) for p in lift] + [dict(leg=press(t), tip=float(t)) for t in tips]
    R["tip_bal"] = best_shift(info, pts, "RR", poses, ld, 12.0, STEP["tip"])
    st_ = stance(R["tip_bal"]["shift"], pts, "RR", STEP["tip"])
    R["tip_path"] = [(p["tip"], [float(x) for x in p["leg"]], clashes(s, Pose(**{**st_, "RR": p["leg"]}, tip=p["tip"]))) for p in poses]
    say("tip", R["tip_bal"], [(a, c) for a, b, c in R["tip_path"]])
    R["statics"], R["statics_empty"] = tip_statics(info, ld), tip_statics(info, 0.0); say(R["statics"])

def an_swap(s, info, pts, R):
    op = 40.0; sp = seat_pose(); sb = seat_pose(6.0)          # comes in from the side 6 mm short of the seat, then pushes in
    side = (TH_D + 25.0,) + sb[1:3] + (op,)
    a = [(SPLAY, A0, PSI0, 0.0), (SPLAY, 70.0, 50.0, 0.0), (TH_D + 25.0, 100.0, -20.0, op), side, sb[:3] + (op,), sp[:3] + (op,)]
    R["swap_in"] = [(p, clashes(s, Pose(FL=p), moving=("FL",))) for p in path(a, 5)]
    R["swap_pull"] = [(float(b), clashes(s, Pose(FL=seat_pose(b), brush="claw"), moving=("FL",))) for b in range(0, 16)]
    q = seat_pose(15.0)
    al_w = 8.0; zt = KZ + FEM * math.sin(math.radians(al_w)) - FLOOR; sig_w = 0.0       # working pose: bristles (104 mm below the ankle) on the floor
    P_br = np.array([[-5.0, 0, -104.0]])
    sig_w = min((abs(mv(M_shin(al_w, psi_of(al_w, x)), P_br)[0, 2] - FLOOR), x) for x in np.arange(3.0, 75.0, 0.25))[1]
    work = (SPLAY, al_w, psi_of(al_w, sig_w), PHI_T)
    c = [q, (TH_D, 95.0, -60.0, PHI_T), (110.0, 85.0, 10.0, PHI_T), (SPLAY, 60.0, 45.0, PHI_T), work]
    R["swap_out"] = [(p, clashes(s, Pose(FL=p, brush="claw"), moving=("FL",))) for p in path(c, 5)]
    R["work"] = work
    ins = r4.insertion([d.leg_mats(*seat_pose(b))["shin"] @ F_SOCK for b in range(15, -1, -1)], M_SEAT @ F_SOCK); R["ins"] = [[float(x) for x in r] for r in ins]
    say("swap in", [h for _, h in R["swap_in"]], "pull", [h for _, h in R["swap_pull"]], "out", [h for _, h in R["swap_out"]], R["ins"])
    R["swap_time"] = path_time(a) + path_time([seat_pose(0), seat_pose(15)], 20.0) + path_time(c) + 1.0
    sw = [dict(leg=p) for p in path(a, 3)] + [dict(leg=seat_pose(b), brush="claw") for b in (0, 8, 15)] + [dict(leg=p, brush="claw") for p in path(c, 3)]
    R["swap_bal"] = best_shift(info, pts, "FL", sw, 0.0, 12.0); say("swap balance", R["swap_bal"])
    st_ = stance(R["swap_bal"]["shift"], pts, "FL")
    R["swap_stance"] = [clashes(s, Pose(**{**st_, "FL": x["leg"]}, brush=x.get("brush", "dock"))) for x in (sw[6], sw[12], sw[17], sw[-1])]; say(R["swap_stance"])

def get_analysis(s, info, pts, force=False):
    """Each stage is cached under the hash of the geometry code, the shared analysis helpers and the stage's own code."""
    src = open(os.path.abspath(__file__)).read().split("# ================================================================ report")[0]
    base, R = src.split("say = lambda")[0], {}
    for st in (an_ranges, an_stances, an_grasp, an_pick, an_tip, an_swap):
        own = src.split("def " + st.__name__)[1].split("\ndef ")[0]
        key, cache = hashlib.md5((base + own).encode()).hexdigest(), os.path.join(TMP, f"{PRE}_{st.__name__}.json")
        r = json.load(open(cache)) if os.path.exists(cache) and not force else {}
        if r.get("key") != key:
            r = dict(R); st(s, info, pts, r)
            r = json.loads(json.dumps(r, default=float)); r["key"] = key
            json.dump(r, open(cache, "w"))
        R.update(r)
    return R

# ================================================================ report
PRINTED = (("tub", 1), ("deck", 1), ("basket", 1), ("gate", 1), ("links", 2), ("pedal", 1), ("dock", 1), ("coxa", 4), ("link", 4), ("shin", 2), ("cshin", 2), ("cap", 2), ("finger", 2), ("brush", 1), ("rake", 1))
rng2 = lambda r: f"{r[0]:+.0f}..{r[1]:+.0f}"

def summary(s, info, pts, R):
    S = {}
    g0 = lambda n: (info[n][0] + (info["rail_shin"][0] if n == "shin" else info["rail_nose"][0] if n == "tub" else 0)) / 1000 * NYLON
    S["printed"] = sum(g0(n) * (1 if n == "links" else k) for n, k in PRINTED); S["pieces"] = sum(k for _, k in PRINTED)
    S["mass"], S["com"] = centre(info, Pose()); S["kg"] = S["mass"] / 1000
    S["lo"], S["hi"] = extent(pts, Pose(brush="off").items(hide=("dock",)))
    S["lo_d"], S["hi_d"] = extent(pts, Pose().items())
    ml = fill().val().Volume() / 1000; S.update(r4.basket_numbers(0, 0, 0, ml)); S["ml"] = ml
    S["rim"] = RIMR - FLOOR
    # own weight that keeps the basket shut
    it = [(grams(n, info), mv(tipper_mats(0)[n], info[n][3][None])[0]) for n in ("basket", "gate", "links", "pins_basket", "pins_gate")]
    m, c = r4.com(it); S["shut"] = {}
    for tag, items in (("empty", it), ("full", it + [(R["load"], np.array(FILL_C))])):
        m, c = r4.com(items); a, b = H[0] - c[1], c[2] - H[1]
        S["shut"][tag] = (m, a, b, math.degrees(math.atan2(a, b)), a / b if b > 0 else float("inf"))
    S["gap"] = exit_gap(TIP_MAX)
    S["land"] = [ballistics(TIP_MAX, mu, run) for mu, run in ((MU_HI, 10.0), (MU_B, 80.0))]
    return S

def report(s, info, pts, R, S):
    p = print
    ok = lambda h: "clear" if not h else h
    e, f = S["shut"]["empty"], S["shut"]["full"]
    print("dump truck: basket hinged on the left, tipped by the rear right foot on a pedal; four-bar gate. Front legs claw, rear legs stock")
    size = S["hi"] - S["lo"]; sd = S["hi_d"] - S["lo_d"]
    p(f"overall standing: {size[0]:.0f} x {size[1]:.0f} x {S['hi'][2]:.0f} mm without tool and dock (basket's rear rim is the top); {sd[0]:.0f} x {sd[1]:.0f} x {S['hi_d'][2]:.0f} with the dock and the brush on it (stock 279 x 229 x 102)")
    p(f"chassis: {NX + 4 + XE:.0f} x {2 * (YH + cc.OFF):.0f} x {DZ1 - ZF0:.1f} mm, stock tub; the lid gains two hinge posts (to z +{H[1] + 5 - DZ1:.0f} mm) and two pedal lugs")
    a = math.radians(SPLAY); sp = d.sole_pt(A0, PSI0)[0]
    p(f"stance: {2 * (XH + sp * math.cos(a)):.0f} x {2 * (YH + sp * math.sin(a)):.0f} mm at the claws, {2 * (XH + d.XA0 * math.cos(a)):.0f} x {2 * (YH + d.XA0 * math.sin(a)):.0f} rear")
    p(f"belly: {ZF0 - FLOOR:.1f} mm; body top: {S['rim']:.1f} mm (basket's rear rim; front rim {RIMF - FLOOR:.1f}, lid {DZ1 - FLOOR:.1f}); leg top: {KZ + cc.W / 2 - FLOOR:.1f} mm")
    hd = extent(pts, [(n, M) for g, n, M in Pose().leg_items("FL") if g != "fixed"])
    p(f"leg height: {hd[1][2] - hd[0][2]:.1f} mm")
    cr, tl = R["crouch"], R["tall"]
    p(f"lowest crouch: {RIMR - cr['floor']:.1f} mm with the basket on (legs and body alone {cr['h']:.1f}); thigh {cr['alpha']:+.0f}, shin {cr['psi']:.1f}; grid 1 x 0.5 deg, solid check")
    p(f"tallest stand: belly {tl['belly']:.1f} mm, knee {tl['tq']:.1f} kg.cm")
    p(f"printed: {S['printed']:.0f} g solid nylon in {S['pieces']} pieces, tools included (basket {grams('basket', info):.0f}, gate {grams('gate', info):.0f}, pedal {grams('pedal', info):.0f}, links {grams('links', info):.1f}, dock {grams('dock', info):.0f}, lid {grams('deck', info):.0f}, brush holder {grams('brush', info):.0f}, rake {grams('rake', info):.0f})")
    for k in ("FL", "FR", "RL", "RR"):
        h = R["hip_" + k]; p(f"hip swing: {k} {SPLAY - h[0]:.0f} forward / {h[1] - SPLAY:.0f} backward of the drawn pose for front legs, mirrored for rear legs (stock 51 / 115); stops {h[2]} / {h[3]}")
    p(f"knee range: {rng2(R['knee'])} (stock -36..+112); ankle range: claw {rng2(R['ankle'])}, rear stock -119..+119")
    p(f"knee torque: {S['kg'] / 2 * (sp - XK) / 10:.1f} kg.cm in a trot at {S['kg']:.2f} kg, {(S['kg'] + R['load'] / 1000) / 2 * (sp - XK) / 10:.1f} with a full basket, of {RATED:.0f}")
    for q, h in zip(R["fold"], R["fold_ok"]):
        p(f"folded: {q['length']:.0f} x {q['width']:.0f} mm, {max(q['h'], RIMR - ZF0):.0f} high, hips {q['theta']:.0f} thighs {q['alpha']:.0f} shins {q['psi']:.0f}, dock and tool taken off; all four legs in it: {ok([x for x in h if 'dock' not in x and 'brush' not in x and 'bristles' not in x])}")
    p(f"reach: sole {XK + FEM + TIB:.0f} mm from the hip axis, leg level (stock); payload and highest touch: as stack_leg_claw, not recomputed")
    p("tool mount: claw grip on front legs (wedge between the pads); the claw's own dovetail rail and the rear shin rails stay free (22 mm, one M3)")
    p("per leg: front 5 nylon + 2 TPU pieces and a micro servo (stack_leg_claw), rear 3 pieces (stock)")
    p(f"gripper: rear legs as stock; front legs ARE the gripper")
    p(f"basket: inside {90:.0f} x {78.5:.0f} mm over all (ten-sided; 52 mm wide at the gate) x {RIMF - BZF:.1f} deep in front, {RIMR - BZF:.1f} at the back; {S['ml']:.0f} ml level with the sloping rim, {S['bricks']} bricks loose (volume x 0.45 / 5.73 ml); emptied by tipping with a leg; top {S['rim']:.0f} mm above the floor")
    for o, g in R["pick"].items():
        if not g: p(f"    {o}: NO grasp"); continue
        dr = g["drop"]
        p(f"    {o}: grasp {'holds' if g['margin'] >= 3 else 'marginal' if g['margin'] >= 0 else 'SLIPS'} (margin {g['margin']:+.0f} deg at friction {d.MU}), pinch {g['F']:.1f} N, floor pose {'clear' if not g['hits'] else g['hits']}; "
          + (f"drop pose hip {dr['pose'][0]:.0f}, thigh {dr['pose'][1]:.0f}, shin {dr['pose'][2]:.0f}: thumb slopes {dr['slope']:.0f} deg down, centre over ({dr['centre'][0]:+.0f}, {dr['centre'][1]:+.0f}); candidate {dr['tried']} of {dr['n']}" if dr["pose"] else f"NO clear drop pose ({dr['tried']} of {dr['n']} tried)"))
    if "pick_bal" in R:
        b = R["pick_bal"]
        p(f"pick to basket: front left claw (front right is its mirror image, not run); body shift {b['shift'][0]:+.0f}, {b['shift'][1]:+.0f} mm; smallest balance margin {min(b['margins']):.1f} mm; {len(R['pick_path'])} poses, clashes {[h for _, h in R['pick_path'] if h] or 'none'}; with the other legs shifted, 3 poses: {[h for h in R['pick_stance'] if h] or 'clear'}. The brick slides off if friction on the thumb is under {math.tan(math.radians(R['pick']['brick']['drop']['slope'])):.2f} (assumed {MU_T})")
    b = R["tip_bal"]; F = max(r["F"] for r in R["statics"]); K_ = max(r["knee"] for r in R["statics"]); A_ = max(r["ankle"] for r in R["statics"]); H_ = max(r["hip"] for r in R["statics"])
    p(f"tipping: rear right foot, {len(R['tip_path'])} poses, clashes {[(t, h) for t, _, h in R['tip_path'] if h] or 'none'}; body shift {b['shift'][0]:+.0f}, {b['shift'][1]:+.0f} mm, after the front left foot steps {STEP['tip']['FL']:.0f} mm further out; smallest margin {min(b['margins']):.1f} mm on the other three feet with {R['load']:.0f} g of bricks")
    p(f"    foot force at most {F:.1f} N with {R['load']:.0f} g ({max(r['F'] for r in R['statics_empty']):.1f} N empty), least {min(r['F'] for r in R['statics_empty']):.2f} N empty near full tip, so it falls back by its own weight if pin friction stays under that; no friction counted; joints {K_:.2f} knee / {A_:.2f} ankle / {H_:.2f} hip kg.cm of {RATED:.0f}. Pedal turns {pedal_turn(TIP_MAX):.0f} deg for {TIP_MAX:.0f} deg of tip")
    for r in R["statics"]: p(f"        tip {r['tip']:4.1f}: {r['F']:.2f} N, knee {r['knee']:.2f}, ankle {r['ankle']:.2f}, hip {r['hip']:.2f}")
    p(f"    floor at {TIP_MAX:.0f} deg against slide angle {math.degrees(math.atan(MU_B)):.0f} deg (friction {MU_B} ASSUMED) or {math.degrees(math.atan(MU_HI)):.0f} (pessimistic {MU_HI}); gate open {gate_open(TIP_MAX):.0f} deg, clear opening {S['gap']:.0f} mm high x 52 wide (brick 31.8 x 15.8 x 11.4)")
    p(f"    bricks leave the lip {yz(M_basket(TIP_MAX), (50, BZF))[1] - FLOOR:.0f} mm up and first touch the floor {S['land'][0][1]:.0f} to {S['land'][1][1]:.0f} mm left of the body's centre line; left feet stand {foot0('RL')[1]:.0f} mm out, {foot0('FL')[0] + foot0('RL')[0]:.0f} mm apart. Bounce not modelled")
    p(f"    shut while walking: weight only. Empty {e[0]:.0f} g acting {e[1]:.0f} mm inboard of the hinge, full {f[0]:.0f} g at {f[1]:.0f} mm; opens by itself only beyond {e[3]:.0f} / {f[3]:.0f} deg of roll to the left or {e[4]:.1f} / {f[4]:.1f} g sideways. Gate: tied by the links, {gate_open(1.0):.1f} deg per deg of tip")
    mx = [max(abs(r[i]) for r in R["ins"]) for i in (1, 2, 3)]
    p(f"tool swap: {'by itself yes, on paper' if not any(h for _, h in R['swap_in'] + R['swap_pull'] + R['swap_out']) else 'partly'}; one tool, front left claw; about {R['swap_time']:.0f} s at 90 deg/s, pull 20 deg/s; body shift {R['swap_bal']['shift']}, margin {min(R['swap_bal']['margins']):.1f} mm")
    p(f"    path to the peg {len(R['swap_in'])} poses: {[h for _, h in R['swap_in'] if h] or 'clear'}; pull / push-in 16 poses 1 mm apart: {[(a_, h) for a_, h in R['swap_pull'] if h] or 'clear'}; to the working pose {len(R['swap_out'])}: {[h for _, h in R['swap_out'] if h] or 'clear'}; other legs shifted, 4 poses: {[h for h in R['swap_stance'] if h] or 'clear'}")
    worst = 1e9
    for go, side, tilt, tw in R["ins"]:
        room = PEG_C + min(go, PEG_L) * (PEG_B - PEG_T) / 2 / PEG_L; worst = min(worst, room - side)
        p(f"        {go:4.1f} mm to go: sideways {side:.2f} mm, tilt {tilt:.2f} deg, twist {tw:.2f}; room per side {room:.2f} mm")
    p(f"    worst sideways {mx[0]:.2f} mm, tilt {mx[1]:.2f} deg; least room left {worst:.2f} mm. Servo error is NOT in this: 0.5 deg at each of knee and ankle moves the tip about {math.radians(.5) * 100 + math.radians(.5) * 90:.1f} mm")
    p("tools carried: one, brush on the nose peg (rake fits the same peg, by hand; it is not carried)")
    p(f"servos: 12 Hiwonder bus servos + 2 micro servos (one per claw, three-wire PWM from the board). None for the basket")
    p(f"mass: {S['mass']:.0f} g with servos, boards ({r4.BOARDS_G:.0f} ASSUMED), prints, brush, empty basket, {SCREWS_G:.0f} g screws ASSUMED; no battery, no leads; +{R['load']:.0f} g when full")
    p(f"lid space: the basket takes it all; clashes in the drawn pose: {R['drawn'] or 'none'}")

# ================================================================ pictures
def scenes(s, files, info, pts, R, S, spp, only=None):
    from PIL import Image
    from heap import heap, mats
    at = d.at
    inner = [(-25.5, 43.5), (25.5, 43.5), (25.5, 23.0), (44.5, 4.0), (44.5, -8.0), (25.5, -33.5), (-25.5, -33.5), (-44.5, -8.0), (-44.5, 4.0), (-25.5, 23.0)]
    ribb = [(np.array([XPD, -3.0, (BZF + RIB[3]) / 2]), np.eye(3), np.array([8.5, 33.0, (RIB[3] - BZF) / 2]))]
    rim = lambda x: RIMF + max(0.0, (XRIM - x)) * (RIMR - RIMF) / (47 + XRIM) - 1.0
    cols = ("brick", "brick_y", "brick_b")
    hp = mats(heap(inner, BZF, rim, 14, seed=4, blocks=ribb))
    print(f"    brick heap for the pictures: {len(hp)} bricks placed with their centres below the rim", flush=True)
    F_ = Tr(0, 0, FLOOR)
    def shot(name, it, cam, t, dist, size=(1040, 780), fov=24):
        if only and name not in only: return os.path.join(TMP, f"{PRE}_{name}.png")
        return lc.shot(f"{PRE}_{name}.png", files, it, cam=at(t, cam, dist), target=t, fov=fov, colours=COLOURS, floor=0.0, spp=spp, size=size)
    def bricks(ms, sh, B=np.eye(4), k0=0):
        return [(cols[(i + k0) % 3], Tr(sh[0], sh[1], -FLOOR) @ B @ M) for i, M in enumerate(ms)]
    def floor_brick(x, y, yaw, c, tilt=0.0, z=0.0):
        return (cols[c], Tr(x, y, z) @ Rz(yaw) @ Rx(tilt))
    def pair(name, a, b):
        im = Image.new("RGB", (1040, 780), "#f6f4f0")
        im.paste(Image.open(a).convert("RGB").resize((1040, 387)), (0, 0)); im.paste(Image.open(b).convert("RGB").resize((1040, 387)), (0, 393))
        q = os.path.join(TMP, f"{PRE}_{name}.png"); im.save(q); return q
    lit = [floor_brick(178, 30, 25, 1), floor_brick(120, -128, -40, 2), floor_brick(20, 165, 70, 0)]
    # 1 hero: brush in the front left claw on the floor, basket full
    sh = R["swap_bal"]["shift"]; st = stance(sh, pts, "FL")
    P1 = Pose(**{**st, "FL": tuple(R["work"])}, brush="claw")
    r1 = shot("hero", P1.items(sh) + bricks(hp, sh) + lit, (0.80, 0.42, 0.62), (12, 0, 52), 960)
    # 2 tipped
    sh = R["tip_bal"]["shift"]; st = stance(sh, pts, "RR", STEP["tip"]); B = M_basket(TIP_MAX)
    P2 = Pose(**{**st, "RR": press(TIP_MAX)}, tip=TIP_MAX)
    inb = [Tr(-12, 6, BZF) @ Rz(20), Tr(-13, 30, BZF) @ Rz(80), Tr(9, 38, BZF + 5.0) @ Rz(8), Tr(-15, 53, BZF) @ Rz(-15), Tr(-30, -8, BZF) @ Rz(60)]
    lip = yz(B, (50.0, BZF))
    air = [(8, 12, -10, 0, 55), (-14, 26, 35, 2, 75)]
    it = P2.items(sh) + bricks(inb, sh, B)
    it += [(cols[c], Tr(x + sh[0], lip[0] + dy + sh[1], lip[1] - FLOOR - 1.35 * dy + 4) @ Rx(-tl) @ Rz(yw)) for x, dy, yw, c, tl in air]
    pile = mats(heap([(-42, 74), (40, 72), (48, 118), (-10, 132), (-46, 116)], 0.0, lambda x: 40.0, 8, seed=7))
    it += [(cols[(i + 1) % 3], Tr(*sh, 0) @ M) for i, M in enumerate(pile)]
    r2 = shot("tip", it, (0.42, 0.88, 0.50), (0, 38, 62), 860)
    # 3 pick: on the floor, over the basket
    sh = R["pick_bal"]["shift"]; st = stance(sh, pts, "FL"); Mo = obj_M(R["pick"]["brick"])
    w0, w1 = R["pick_path"][0][0], R["pick_path"][-1][0]
    few = hp[:6]
    ghost_ = lambda w: Pose(**{**st, "FL": tuple(w)}, held=("brick", Mo, "FL")).items(sh) + bricks(few, sh, k0=1)
    a = shot("pick_a", ghost_(w0) + [lit[0]], (-0.42, 0.95, 0.40), (45, 45, 62), 1120, (1040, 387), 24)
    b = shot("pick_b", ghost_(w1) + [lit[0]], (-0.42, 0.95, 0.62), (45, 30, 84), 1120, (1040, 387), 24)
    r3 = pair("pick", a, b)
    # 4 swap: claw on the docked brush; 15 mm pulled back
    sh = R["swap_bal"]["shift"]; st = stance(sh, pts, "FL")
    q = R["swap_in"][-9][0]
    a = shot("swap_a", Pose(**{**st, "FL": tuple(q[:3]) + (40.0,)}).items(sh) + bricks(hp, sh), (0.62, 0.80, 0.34), (84, 10, 96), 960, (1040, 387), 24)
    b = shot("swap_b", Pose(**{**st, "FL": seat_pose(15.0)}, brush="claw").items(sh) + bricks(hp, sh), (0.62, 0.80, 0.34), (84, 10, 96), 960, (1040, 387), 24)
    r4_ = pair("swap", a, b)
    # 5 pulled apart
    U = lambda dz, dx=0.0, dy=0.0: Tr(dx, dy, dz - FLOOR)
    it = [(n, U(0)) for n in ("tub", "board", "board2", "pillars")] + [("rail_nose", U(0))] + [("deck", U(38))] + [("pedal", U(62, 0, -42))]
    it += [("basket", U(96)), ("gate", U(96, 0, 62)), ("links", U(70, 0, 62)), ("dock", U(0, 40))]
    it += [(n, U(40, 62, 10) @ M_SEAT) for n in ("brush", "bristles")] + [("rake", Tr(150, -95, 14) @ Ry_up(-90) @ Tr(0, 0, 82))]
    for g, n, M in Pose().leg_items("RL"): it.append((n, U(0, -62, 30) @ M))
    m = d.leg_mats(SPLAY, A0, PSI0, 0.0)
    L_ = lambda dz, o: U(dz, 40 + o, 45 + o)
    it += [(n, L_(0, 0) @ m["fixed"]) for n in ("hip", "horn_hip")] + [("coxa", L_(22, 8) @ m["coxa"])] + [(n, L_(58, 8) @ m["coxa"]) for n in ("knee", "horn_knee")]
    it += [("link", L_(52, 34) @ m["thigh"])] + [(n, L_(80, 34) @ m["thigh"]) for n in ("foot", "horn_foot")]
    it += [(n, L_(34, 58) @ m["shin"]) for n in ("cshin", "shoe", "finger", "fpad")]
    r5 = shot("apart", it, (0.62, 0.72, 0.62), (35, 40, 72), 1340)
    # 6 the mechanism seen from the front: down, half way, tipped
    ims = []
    for i, t in enumerate((0.0, 25.0, TIP_MAX)):
        P = Pose(RR=press(t), tip=t)
        it = [(n, Tr(0, 0, -FLOOR) @ M) for n, M in P.body_items() if n not in ("dock", "rail_nose", "tub", "board", "board2", "pillars")] + [(n, Tr(0, 0, -FLOOR) @ M) for g, n, M in P.leg_items("RR")]
        ims.append(shot(f"mech{i}", it, (0.95, 0.10, 0.24), (0, 0, 98), 960, (1040, 520), 20))
    im = Image.new("RGB", (1040, 780), "#f6f4f0")
    for q, sz, xy in zip(ims, ((518, 258), (518, 258), (1040, 518)), ((0, 0), (522, 0), (0, 262))):
        im.paste(Image.open(q).convert("RGB").resize(sz), xy)
    r6 = os.path.join(TMP, f"{PRE}_mech.png"); im.save(r6)
    Fm = max(r["F"] for r in R["statics"])
    size = S["hi"] - S["lo"]
    lc.sheet(os.path.join(HERE, f"{SLUG}.png"), "Dump truck: the claws fill the basket, a back foot presses a pedal and tips it out",
             [f"Basket {S['ml']:.0f} ml, about {S['bricks']} loose 2x4 bricks by volume ({len(hp)} drawn). Tips {TIP_MAX:.0f} deg to the left; the foot needs {Fm:.1f} N. No extra motor. The gate is linked to the hinge posts and opens only with the tipping.",
              f"Standing {size[0]:.0f} x {size[1]:.0f} x {S['hi'][2]:.0f} mm (stock 279 x 229 x 102); {S['mass']:.0f} g empty. Clash-checked with solids; friction, servo case sizes and board mass are assumed. Tool ends are placeholders."],
             [(r1, "The robot at work: bricks on its back, brush in the front left claw\nBody shifted so that it stands on the other three feet"),
              (r2, f"Emptying: the rear right foot presses the pedal, the basket tips {TIP_MAX:.0f} deg\nBricks slide out under the gate between the two left legs (brick positions are drawn, not simulated)"),
              (r3, "Pick to basket: pinch the brick on the floor, then drop it in\nTop: claw shut on the brick. Below: arm folded over the basket, thumb sloping down"),
              (r4_, "Tool change by itself: the brush waits on a tapered peg at the nose\nTop: open claw moves in from the side. Below: brush pulled straight back 15 mm, clear of the peg"),
              (r5, "Pulled apart\nBasket, gate and links; lid with hinge posts; pedal; tub with both boards; one claw leg; dock, brush and rake"),
              (r6, "The tipper from the front, other parts hidden: down, half way (top), fully tipped (below)\nOrange pedal is a see-saw: foot down outside, basket floor up inside")],
             [(n, COLOURS[k]) for n, k in (("tub", "tub"), ("lid", "deck"), ("basket", "basket"), ("gate", "gate"), ("pedal", "pedal"), ("dock", "dock"), ("tools", "brush"), ("hip bracket", "coxa"), ("thigh", "link"),
                                           ("shin / claw", "shin"), ("finger", "finger"), ("rubber", "boot"), ("servos", "hip"), ("micro servo", "micro"))], 2)

if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 64
    d.use(d.GROUPS_C)
    s, files, info, pts = build()
    R = get_analysis(s, info, pts)
    S = summary(s, info, pts, R)
    report(s, info, pts, R, S)
    if "check" in sys.argv: raise SystemExit
    os.makedirs(os.path.join(HERE, "step"), exist_ok=True)
    for n in ("tub", "deck", "basket", "gate", "links", "pedal", "dock", "brush", "bristles", "rake", "coxa", "link", "shin", "cshin", "cap", "finger", "shoe", "fpad"):
        cq.exporters.export(s[n], os.path.join(HERE, "step", f"{SLUG}_{n}.step"))
    scenes(s, files, info, pts, R, S, spp, only=[a for a in sys.argv[2:]] or None)
