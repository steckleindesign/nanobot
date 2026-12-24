"""Printable set "boards_in_belly_lx16a" (2026-12-23): the r4_boards_in_belly concept (both boards flat in a pan under the
belly, one deep basket over them, a two-socket tool dock on the nose rail) as a COMPLETE set of printed parts for the
Hiwonder LX-16A. Tool set of 2026-12-24: gripper_leg (the two claws), gripper_chassis, scoop, basket, duster (leg), mop_chassis, mop_leg;
the nose tools come from ../boards_in_belly_xl330/nosetools.py and ride on a second rail on the dock's front. Imports the concept's geo.py, rebuilds every part, adds screws, nut pockets and lead ways (leg and claw:
lxleg.py), writes one STEP per part, checks them, writes PARTS.md and assembly.png.

Run:  SHELL_TMP=<temp> uv run -q --with cadquery --with mitsuba --with numpy --with scipy --with pillow python build.py [check | <samples>]"""
import sys, os, math, json, time
import numpy as np
import cadquery as cq
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import lxkit as K
import lxleg as X
from lxkit import Scr
from scipy.optimize import least_squares
from scipy.spatial import ConvexHull
sys.path.append(os.path.join(os.path.dirname(HERE), "boards_in_belly_xl330"))
import nosetools as nt               # the three nose tools, shared by the boards_in_belly sets
sys.path.insert(0, os.path.join(X.V22, "r4_boards_in_belly"))
import geo as g                      # sets the lower stance (thighs -20 deg) in the modules it imports
b, r4 = g.b, g.r4
d, sk, cc, lc = X.d, X.sk, X.cc, X.lc
from stack_leg_claw import box, rbox, zc, yc, xc, Tr, Rz, mv
NAME = "boards_in_belly_lx16a"
OUT = os.path.join(os.path.dirname(os.path.dirname(HERE)), NAME)
TMP = lc.TMP
T0 = time.time()
log = lambda *a: print(*a, flush=True)

# ---- parameters added for printing (the concept's own are in r4_boards_in_belly/geo.py) ----
LEAD_SLOT = (57.0, 70.0, 4.0)        # slot in the deck ring over the gap between two hip servos' tails
MAG_ROOF = 0.6                       # the dock's roof over each magnet made this much thicker (was 0.6)
NUTBLOCK = (4.6, 2.6)                # block on the pocket floor that holds the pan's end nut: half length, height
MAG = (3.1, 2.2)                     # 6 x 2 mm disc magnet pocket in each tool's taper (the dock has its own)
LEADS_G = 20.0
XH, YH, XE, XI, XO, NX, DZ0, DZ1, HC = g.XH, g.YH, g.XE, g.XI, g.XO, g.NX, g.DZ0, g.DZ1, g.HC
ZP, ZSP = g.ZP, g.ZSP
FLOOR, WALK = g.FLOOR, g.WALK
REAR = WALK[:3]
ZL_NOSE = HC / 2 + 1
DECKSCR = ((XE - 7.5, 0.0), (-(XE - 7.5), 0.0), (0.0, 50.0), (0.0, -50.0))
# ---- tool set of 2026-12-24 ----
DOCKT = 8.5                          # the dock's slider is this thick; a second rail stands on its front face
ZR0 = 4.5                            # ... from here up to 30 (the socket bar's top is at 4.2)
DROP = 12.0                          # CROUCH for the chassis gripper and the scoop: body this far down
A_C = math.degrees(math.asin(math.sin(math.radians(WALK[1])) + DROP / g.FEM))
CROUCH = (WALK[0], A_C, 90.0 + A_C, 0.0)
PADL, CLOTH = 3.0, 10.0              # leg mop's pad thickness; the duster's cloth hangs this far below the tool's underside (which is 2 mm below the thumb's tip)
BYC = g.ST + 2.0                     # duster's clip bar: centre line (tool frame y), 10.6 wide, under the arm
BX0, BX1 = g.SR - 8.0, g.GRIP_U - g.GW / 2 - 2.0
XPIN, ZPIN = BX0 + 5.0, 3.8          # M2 pin through the bar
OPEN = 60.0
MTOOL = d.obj_matrix(g.GR) @ Tr(-g.GRIP_U, 0, 0)                       # tool frame -> shin frame, tool held in the claw
PULL = 15
NOSE_G = dict(pad=0.3, grip_extra=3.0, soft=6.0)                       # ASSUMED: pad g/cm3; chassis gripper's lead, horn, screws; cloth and leg pad


def scr_chassis():                   # two M2 through the outer wall into each hip servo's case. The concept's two more through the basket-side wall
    s = []                           # are left out: the tub's wall round the basket stands in the driver's way (the 2.3 mm holes stay, unused)
    for sx in (1.0, -1.0):
        for sy in (1.0, -1.0):
            for z in (8.0, 24.0):                                          # ASSUMED positions (the concept's)
                s.append(Scr("hip case", 2.0, (sx * XE, sy * (sk.YIN + 12.0), z), (-sx, 0, 0), 8, ("tub",), shown=4.0 + cc.c - 0.05, hole=4.0, into="servo case", later=("bar", "tool_duster", "tool_mopleg")))
    return s


def scr_deck():
    return [Scr("deck ring", 3.0, (x, y, DZ1), (0, 0, -1), 12, (), nut=("slot", DZ1 - 25.7, (-np.sign(x), 0, 0) if x else (0, np.sign(y), 0), 5.5), nut_in="tub", csk=True,
                later=("basket", "handle", "scr_basket")) for x, y in DECKSCR]


def scr_pan():                       # the pan bolts on from below: two at the sides into nut slots, two at the ends into nuts held on the hip pockets' floors
    s = []
    z0 = ZSP - 3.1
    for sy in (1.0, -1.0):
        s.append(Scr("pan, side", 3.0, (0, sy * 37.0, z0), (0, 0, 1), 12, (), nut=("slot", -3.0 - z0, (0, sy, 0), 4.0), nut_in="tub"))
    for sx in (1.0, -1.0):
        s.append(Scr("pan, end", 3.0, (sx * (XO + 5.0), 0, z0), (0, 0, 1), 14, (), nut=("pocket", 0.0 - z0, 0.5), nut_in="tub", later=("hip",)))
    return s


def scr_boards():
    s = []
    for x, y in g.POSTS:                                                   # from under the pan through post and main board into a 12 mm M3 standoff
        s.append(Scr("main board", 3.0, (x, y, ZP), (0, 0, 1), 10, ("pan",), shown=g.BZ + g.PCB - ZP, hole=g.BZ - ZP + 0.2, into="M3 standoff"))
        s.append(Scr("second board", 3.0, (x, y, g.B2Z + g.PCB), (0, 0, -1), 6, (), shown=g.PCB, into="M3 standoff", later=("tub", "deck", "basket", "handle", "parts2")))
    return s


def scr_basket():
    return [Scr("handle pivot", 3.0, (0, sy * b.HW, b.PIVZ), (0, -sy, 0), 12, (), nut=("free", b.WT + 0.4 + b.BT + 0.1)) for sy in (1.0, -1.0)]


def scr_bar():
    x = NX + DOCKT + g.RAIL_D        # the head sits on the dock's front rail (no counterbore: it would leave 1.3 mm in the rail's root)
    return [Scr("dock lock", 3.0, (x, 0, ZL_NOSE), (-1, 0, 0), 18, ("tub",), nut=("slot", x - NX + 2.0, (0, 0, 1), HC + 4.0 - ZL_NOSE), nut_in="tub", hole=x - NX + 6.5)]


def tub():
    t = g.tub().union(sk.rail_nose())
    for sx in (1.0, -1.0):                                                 # block that holds the pan's end nut (it lay loose on the pocket floor)
        x = sx * (XO + 5.0)
        t = t.union(box(x - NUTBLOCK[0], x + NUTBLOCK[0], -4.6, 4.6, -0.1, NUTBLOCK[1])).cut(zc(x, 0, 1.7, -4, NUTBLOCK[1] + 1))
    for sx in (1, -1):                                                     # lead windows: each hip servo's tail stood 0.3 mm from a closed 3 mm wall
        for sy in (1, -1):
            t = t.cut(box(sx * XH - X.LEAD_W / 2, sx * XH + X.LEAD_W / 2, *sorted((sy * (sk.YIN - cc.c - 3.1), sy * (sk.YIN - cc.c + 0.1))), HC / 2 - X.LEAD_H / 2, HC / 2 + X.LEAD_H / 2))
    return t


def pan():
    p = g.pan()
    for x, y in g.POSTS:                                                   # nut pockets under the belly filled: the board screws come up from below
        p = p.union(zc(x, y, 3.4, ZP, ZP + 2.25))
    return p


def deck():
    k = g.deck()
    x0, x1, hw = LEAD_SLOT
    for sx in (1.0, -1.0):
        a, e = sorted((sx * x0, sx * x1))
        k = k.cut(rbox(a, e, -hw, hw, DZ0 - 1, DZ1 + 1, 2.0))
    for sy in (1.0, -1.0):                                                 # wider screw tabs round the countersinks
        k = k.union(rbox(-6.0, 6.0, *sorted((sy * 44.0, sy * 55.0)), DZ0, DZ1, 2.0)).cut(g.low(0.3, DZ0 - 1, DZ1 + 1))
    for x, y in DECKSCR:
        k = k.cut(zc(x, y, 1.7, DZ0 - 1, DZ1 + 1)).cut(cq.Workplane("XY").circle(3.3).workplane(offset=-1.65).circle(1.7).loft().translate((x, y, DZ1 + 0.01)))
    return k


def bar():                           # the concept's dock, redrawn: its two ribs stood where the SECOND RAIL now is, so they are side gussets here
    k = rbox(NX + 0.2, NX + DOCKT, -12, 12, 0.8, 30.0, 2.0)
    q = mv(g.M_TOOL(), np.array([[g.SR, g.ST, 0]]))[0]
    x1, y1 = q[0] + 11.0, q[1] + 11.0
    top = g.ZS + g.CONE + 3.0
    k = k.union(rbox(NX + 0.2, x1, -y1, y1, g.ZS + 0.3, top, 4.0)).cut(box(NX - 1, NX + g.RAIL_D + 0.4, -8, 8, g.ZS - 1, 0.8))
    for y in (-15.0, 12.0):
        k = k.union(cq.Workplane("XZ").polyline([(NX + 0.2, top - 0.5), (x1 - 4, top - 0.5), (x1 - 4, top + 1.5), (NX + 3.2, 24.0), (NX + 0.2, 24.0)]).close().extrude(-3.0).translate((0, y, 0)))
    for sy in (1, -1):
        k = k.union(K.tf(g.side(zc(g.SR, g.ST, 5.0, g.ARM1_ + g.CONE + 2.9, g.ARM1_ + g.CONE + 3.0 + MAG_ROOF), sy), g.M_TOOL(sy)))
    k = k.union(nt.rail(ZR0, 30.0).translate((NX + DOCKT, 0, 0)))                    # second rail: a nose tool rides here over the parked leg tools
    k = k.union(box(NX + DOCKT - 0.1, NX + DOCKT + g.RAIL_D, -7, 7, top - 0.1, ZR0))  # its stop
    for sy in (1, -1):
        k = k.cut(K.tf(g.side(g.socket_cut(), sy), g.M_TOOL(sy)))
        k = k.cut(K.tf(g.side(zc(g.SR, g.ST, 3.1, g.ARM1_ + g.CONE, g.ARM1_ + g.CONE + 2.4), sy), g.M_TOOL(sy)))   # magnet pocket, 6 x 2 disc
    return k.cut(cc.slot_x(NX, 0, 0, 31)).cut(xc(0, ZL_NOSE, 1.7, NX, NX + 40))


def tool(sy):                        # tool frame: the concept's grip block, arm and taper; a magnet pocket in the top of the taper
    t = g.tool_body(sy)
    return t.cut(g.side(zc(g.SR, g.ST, MAG[0], g.ARM1_ + g.CONE - MAG[1], g.ARM1_ + g.CONE + 1), sy))


def duster():                        # LEFT claw's tool: clip bar under the arm; a folded microfibre strip is pushed up into the slot and pinned by one M2 x 12 and nut
    k = tool(1).union(box(BX0, BX1, BYC - 5.3, BYC + 5.3, 0, g.ARM0_ + 0.1))
    k = k.cut(box(BX0 - 1, BX1 + 1, BYC - 1.5, BYC + 1.5, -1, g.ARM1_ - 3.0))
    k = k.cut(K.cyl((XPIN, BYC - 7, ZPIN), (0, 1, 0), 1.2, 14))
    return k.cut(K.hexp((XPIN, BYC + 5.3 - 1.8, ZPIN), (0, 1, 0), 4.25, 2.0, (0, 0, 1)))


def cloth():                         # BOUGHT, soft placeholder (tool frame)
    return box(BX0 - 10, BX1 + 0.5, BYC - 1.4, BYC + 1.4, -CLOTH, g.ARM1_ - 3.2)


def _plate_poly():
    P = np.array([(g.SR - 14, g.ST - 8), (g.SR + 8, g.ST - 8), (g.SR - 14, g.ST + 8), (g.SR + 8, g.ST + 8), (g.GRIP_U + 6, g.GT0 - 6), (g.GRIP_U + 6, g.GT0 + 3), (g.GRIP_U - 6, g.GT0 + 3)])
    return [tuple(map(float, P[i])) for i in ConvexHull(P).vertices]


def mop_leg(sy=-1):                  # RIGHT claw's tool: the arm's outline, 6 mm longer inwards, filled down to the tool's underside = pad plate
    k = cq.Workplane("XY").polyline(_plate_poly()).close().extrude(g.ARM0_ + 0.1).edges("|Z").fillet(1.5)
    return tool(sy).union(g.side(k, sy))


def leg_pad(sy=-1):                  # BOUGHT, soft placeholder: hook-and-loop + microfibre under the plate
    k = cq.Workplane("XY").polyline(_plate_poly()).close().offset2D(-1.0).extrude(PADL - 0.05).translate((0, 0, -PADL))
    return g.side(k, sy)


def nose_config(G):                  # where the nose tools may go down: in front of the parked leg tools, between the two claws
    slab = box(0, 400, -13.5, 13.5, -100, 100)
    x = max(K.bb(G[n].intersect(slab))[1][0] for n in ("tool_duster", "tool_mopleg"))
    return nt.Nose(F=NX + DOCKT, Z0=ZR0 + 0.3, Z1=30.0, ZL=ZL_NOSE, ZF=FLOOR, DROP=DROP, R0=x + 3.0 - (NX + DOCKT), SLOTUP=ZR0 + 0.3 - 0.8)


def build():
    G, S = X.build_leg()
    # 2026-12-24: the tool change seats a tool with the ankle at psi 83.5; the claw shin's fork corner touched the thigh from 83 on (0.6 to 9 mm3). Relieve that corner for psi up to 87.5.
    for ps in (83.5, 85.0, 86.5, 87.5):
        G["cshin"] = G["cshin"].cut(K.tf(G["link"], np.linalg.inv(sk.M_shin(0.0, ps)) @ sk.M_thigh(0.0)))
    S.update(chassis=scr_chassis(), deck=scr_deck(), pan=scr_pan(), boards=scr_boards(), basket=scr_basket(), bar=scr_bar())
    G.update(tub=tub(), pan=pan(), deck=deck(), basket=g.basket(), handle=b.handle(), board=sk.board(g.BZ), board2=sk.board(g.B2Z), parts=g.parts(), parts2=g.parts2(),
             pillars=g.pillars(), bar=bar(), duster0=duster(), mopleg0=mop_leg(-1))
    G["tool_duster"], G["tool_mopleg"] = K.tf(G["duster0"], g.M_TOOL(1)), K.tf(G["mopleg0"], g.M_TOOL(-1))
    G["cloth_d"], G["lpad_d"] = K.tf(cloth(), g.M_TOOL(1)), K.tf(leg_pad(-1), g.M_TOOL(-1))               # soft, pictures only
    G["held_duster"], G["held_cloth"] = K.tf(G["duster0"], MTOOL), K.tf(cloth(), MTOOL)                   # shin frame, in the LEFT claw
    G["held_mopleg"], G["held_lpad"] = K.tf(mop_leg(1), MTOOL), K.tf(leg_pad(1), MTOOL)                   # drawn as the left claw holds it (the right is its mirror image)
    global NOSE
    N = NOSE = nose_config(G)
    G.update(grip_body=N.place(N.gripper_body()), grip_finger=N.place(N.gripper_finger()), grip_finger_open=N.place(N.gripper_finger(OPEN)), grip_micro=N.place(N.micro()),
             scoop=N.place(N.scoop()), mop_chassis=N.place(N.mop()), mop_pad=N.place(N.mop_pad()))
    for k in ("chassis", "deck", "pan", "boards", "bar"):
        K.apply_screws(G, S[k])
    for k in ("chassis", "deck", "pan", "boards", "basket", "bar"):
        G["scr_" + k] = K.screw_solid(S[k])
    return G, S


BODY = ("tub", "pan", "deck", "board", "board2", "parts", "parts2", "pillars", "basket", "handle", "bar", "tool_duster", "tool_mopleg",
        "scr_chassis", "scr_deck", "scr_pan", "scr_boards", "scr_basket", "scr_bar")
DOCKSET = ("bar", "tool_duster", "tool_mopleg", "scr_bar")
SOFT = ("cloth_d", "lpad_d")
NOSE_TOOLS = dict(gripper_chassis=("grip_body", "grip_finger", "grip_micro"), scoop=("scoop",), mop_chassis=("mop_chassis",))
PARTS = [
    ("tub", 1, "nylon", "chassis: four hip pockets, wall round the basket, nose with the tool rail; open below", "upside down, top edge on the bed", (("x", 180),), None, "tub"),
    ("pan", 1, "nylon", "belly pan: carries both boards, bolts on from below", "floor on the bed", (), None, "pan"),
    ("deck", 1, "nylon", "ring: clamps the hip servos, the basket hangs on it; lead slots", "flat", (), None, "deck"),
    ("basket", 1, "nylon", "deep lift-out basket", "floor on the bed, supports under the shoulder", (), None, "basket"),
    ("handle", 1, "nylon", "basket bail on two M3 pivots", "flat", (), None, "handle"),
    ("coxa", 4, "nylon", "hip bracket with the knee servo's cradle (all four legs)", "on one side", (("x", 90),), None, "coxa"),
    ("link", 4, "nylon", "thigh (all four legs)", "on one side plate", (("x", 90),), None, "link"),
    ("shin", 2, "nylon", "rear shin with the tool rail", "on one fork plate", (("x", 90),), None, "shin"),
    ("cshin", 2, "nylon", "claw shin: fork, claw servo housing, thumb, cheek, tool rail", "cap side down, supports in the pocket", (("x", -90),), "LR", "cshin"),
    ("cap", 2, "nylon", "closes the claw servo's pocket; four prongs hold the servo's ears", "outer face down, prongs up", (("x", -90),), "LR", "cap"),
    ("finger", 2, "nylon", "moving jaw on the claw servo's horn", "on the jaw's side face, journal up", (("x", 90),), "LR", "finger"),
    ("tpu_shoe", 2, "TPU", "sole and thumb pad, pushed onto the thumb", "on its side", (("x", 90),), None, "tpu_shoe"),
    ("tpu_fpad", 2, "TPU", "finger pad, glued into the finger's recess", "flat", (("y", 90),), None, "tpu_fpad"),
    ("tpu_boot", 2, "TPU", "rear foot tip, pushed on", "open end up", (), None, "tpu_boot"),
    ("tool_dock", 1, "nylon", "dock for the nose rail: two tapered sockets open downwards (duster left, leg mop right), magnet pockets, a second tool rail on its front", "top face on the bed (sockets up)", (("x", 180),), None, "bar"),
    ("duster_L", 1, "nylon", "DUSTER (leg, left claw): grip block, arm, taper; clip bar with a slot and M2 pin for a microfibre strip", "underside on the bed, taper up", (), None, "duster0"),
    ("mop_leg_R", 1, "nylon", "MOP_LEG (leg, right claw): grip block, taper; the arm is filled down to a pad plate", "underside on the bed, taper up", (), None, "mopleg0"),
    ("gripper_chassis_body", 1, "nylon", "GRIPPER_CHASSIS: rail slider, boom over the dock, shelf for the micro servo, fixed jaw", "upside down, slider top on the bed", (("x", 180),), None, "grip_body"),
    ("gripper_chassis_finger", 1, "nylon", "GRIPPER_CHASSIS: moving jaw on the micro servo's horn", "flat, horn recess up", (), None, "grip_finger"),
    ("scoop", 1, "nylon", "SCOOP (chassis): rail slider, boom, back wall, tray with side walls and a 1.2 mm lip", "tray floor on the bed", (), None, "scoop"),
    ("mop_chassis", 1, "nylon", "MOP_CHASSIS: rail slider, boom, stem, pad plate for a hook-and-loop microfibre pad", "plate on the bed", (), None, "mop_chassis"),
]


TOOLFILES = ("duster_L", "mop_leg_R", "gripper_chassis_body", "gripper_chassis_finger", "scoop", "mop_chassis")
NOSEFILES = dict(gripper_chassis=("gripper_chassis_body", "gripper_chassis_finger"), scoop=("scoop",), mop_chassis=("mop_chassis",))


def files_of(n, q, hand):
    return [(f"{n}_L", q // 2), (f"{n}_R", q // 2)] if hand else [(n, q)]


CLm = lambda q: Tr(XH, YH, 0) @ Rz(q[0]) @ d.M_shin(q[1], q[2])       # front left shin -> chassis


def dock_path(lifts):                # the concept's: claw poses with the tool `i` mm below its seat; the taper's middle stays on the socket's axis
    q, out = np.array([g.GAL, g.GAL + 90 - g.GSIG]), []
    p = np.array([g.SR, 0, g.ARM1_ + g.CONE / 2, 1.0])
    for i in lifts:
        q = least_squares(lambda x: (d.M_shin(*x) @ MTOOL @ p)[[0, 2]] - [g.SR, g.ZG + p[2] - i], q, xtol=1e-12).x
        out.append((g.TH_D, float(q[0]), float(q[1]), float(g.GR["phi"])))
    return out


def floor_pose(theta, h):            # tool held upright, its underside h above the floor
    al = math.degrees(math.asin((FLOOR + h + g.GR["AZ"] - g.KZ) / g.FEM))
    return (theta, al, al + 90 - g.GSIG, float(g.GR["phi"]))


def leg_vs(G, T, poses, extra=None, mirror=False):
    """The front left claw leg (holding `extra`) at each pose against the solids T (mirror: what the right leg sees)."""
    TB = K.boxed({n: (v.mirror("XZ") if mirror else v) for n, v in T.items()})
    bad = []
    for label, pose in poses:
        Pl = X.place_leg(G, "FL", pose, X.CLAW, extra)
        bad += [f"{a.split(':')[1]}/{b} at {label}" for a, b, _ in K.hits(K.boxed(Pl), TB)]
    return bad


def tool_checks(G, rearb, log=print):
    """Docking check of duster and leg mop, the three nose tools against chassis, dock and the docking claws, crouch, chassis gripper. -> dict of lists (JSON)"""
    N, TC = NOSE, {}
    u = lambda L: sorted(set(L))
    lifts = list(range(0, PULL + 1))
    path = dock_path(lifts)
    out = [dock_path([i])[0] for i in (18, 21)]
    swing = [(t,) + tuple(out[-1][1:]) for t in (6.0, 16.0, 26.0, 36.0, 45.0)]
    p0 = path[0]
    openp = [tuple(p0[:3]) + (p0[3] + x,) for x in (4.0, 8.0, 15.0, 25.0)]
    Rd = d.Rd(p0[3])
    claw = K.boxed({n: (K.tf(G[n], Rd) if n in X.CLAW["finger"] else G[n]) for n in X.CLAW["shin"] + X.CLAW["finger"]})
    TC["held"] = [f"{a}/{b} {v} mm3" for a, b, v in K.hits(K.boxed({"held_duster": G["held_duster"], "held_mopleg": G["held_mopleg"]}), claw)]
    log(f"  held tools against their own claw (finger {p0[3]:.1f} deg): {TC['held'] or 'no overlap'}")
    grasp = lambda h: "held_" in h and any(k in h for k in ("finger", "tpu_fpad", "tpu_shoe", "cshin", "cap", "micro", "horn_micro", "scr_"))   # the grip itself, reported above
    TC["dock"], TC["work"] = {}, {}
    for tool, held, parked, mir, h in (("duster", "held_duster", "tool_duster", False, 0.3), ("mop_leg", "held_mopleg", "tool_mopleg", True, PADL - 0.5)):
        body = K.boxed({n: (G[n].mirror("XZ") if mir else G[n]) for n in BODY if n != parked})
        bodyall = K.boxed({n: (G[n].mirror("XZ") if mir else G[n]) for n in BODY})
        ex = {"shin": (held,)}
        hp, op, wk = [], [], []
        for i, q in zip(lifts, path):
            hp += [f"{x} at {i} mm" for x in X.leg_test(G, body, None, q, X.CLAW, ex) if not grasp(x)]
        for q in out:
            hp += [f"{x} pulled out" for x in X.leg_test(G, body, None, q, X.CLAW, ex) if not grasp(x)]
        for q in swing:
            hp += [f"{x} at theta {q[0]:.0f}" for x in X.leg_test(G, body, None, q, X.CLAW, ex) if not grasp(x)]
        for q in openp:
            op += [f"{x} opened to {q[3]:.0f}" for x in X.leg_test(G, bodyall, None, q, X.CLAW)]
        for th in (20.0, 30.0, 40.0, 50.0, 60.0, 70.0):
            wk += [f"{x} at theta {th:.0f}" for x in X.leg_test(G, body, None, floor_pose(th, h), X.CLAW, ex) if not grasp(x)]
        TC["dock"][tool] = dict(path=u(hp), open=u(op))
        TC["work"][tool] = u(wk)
        log(f"  DOCKING CHECK {tool}: seat to {PULL} mm down in 1 mm steps, 18 and 21 mm, swung out to 45 deg: {u(hp) or 'clear'}; empty claw opening 4 to 25 deg round the parked tool: {u(op) or 'clear'}; floor work: {u(wk) or 'clear'}")
    dockposes = [(f"pull {i}", q) for i, q in zip(lifts, path)] + [(f"out {i}", q) for i, q in zip((18, 21), out)] + [(f"swing {q[0]:.0f}", q) for q in swing]
    openposes = [(f"open {q[3]:.0f}", q) for q in openp]
    fixedb = K.boxed({n: G[n] for n in BODY})
    nobolt = K.boxed({n: G[n] for n in BODY if n != "scr_bar"})
    th, al, ps, _ = WALK
    TC["nose"] = {}
    for tool, names in NOSE_TOOLS.items():
        T = {n: G[n] for n in names}
        T0 = {n: G[n].translate((-DOCKT, 0, -N.SLOTUP)) for n in names}       # on the nose's own rail, dock off: 8.5 further back, down on the rail's stop
        r = {}
        long = K.cyl((N.F + N.TS + 0.2, 0, ZL_NOSE), (-1, 0, 0), 1.5, 25.0)              # the M3 x 25 that replaces the dock's M3 x 18 when a nose tool is on
        r["static"] = u([f"{a}/{b}" for a, b, _ in K.hits(K.boxed(T), nobolt) + K.self_hits(K.boxed(T)) + K.hits(K.boxed({"M3x25": long}), K.boxed(dict(T, bar=G["bar"], tub=G["tub"])))])
        r["static0"] = u([f"{a}/{b}" for a, b, _ in K.hits(K.boxed(T0), K.boxed({n: G[n] for n in BODY if n not in DOCKSET}))])
        drv = K.cyl((N.F + N.TS + 2.7, 0, ZL_NOSE), (1, 0, 0), 2.65, 30.0)
        r["driver"] = u([f"{a}/{b}" for a, b, _ in K.hits(K.boxed({"driver": drv}), K.boxed(dict(T, bar=G["bar"])))])
        rng = []
        for TT, lab in ((T, "on the dock"), (T0, "on the nose rail")):
            for mir in (False, True):
                hh = d.sweep(lambda x: leg_vs(G, TT, [("", (x, al, ps, 0.0))], None, mir), th, span=45)
                rng.append([lab, "right" if mir else "left", hh[0], u(hh[2])])
        r["hip"] = rng
        r["dockL"] = u(leg_vs(G, T, dockposes, {"shin": ("held_duster",)}) + leg_vs(G, T, openposes))
        r["dockR"] = u(leg_vs(G, T, dockposes, {"shin": ("held_mopleg",)}, True) + leg_vs(G, T, openposes, None, True))
        if tool != "mop_chassis":
            r["crouch"] = u(leg_vs(G, T, [("crouch", CROUCH)]) + leg_vs(G, T, [("crouch, right", CROUCH)], None, True))
        TC["nose"][tool] = r
        log(f"  NOSE TOOL {tool}: fitted on the dock's rail, against everything fixed and its own parts: {r['static'] or 'clear'}; on the nose rail, dock off: {r['static0'] or 'clear'}; lock screw driver: {r['driver'] or 'clear'}")
        log("    front hip swings forward to " + "; ".join(f"{h:+.0f} ({side}, {lab}{', stop ' + str(st[:2]) if st else ', no stop within 45'})" for lab, side, h, st in rng))
        log(f"    SELF-SWAP with it fitted: left claw and duster {r['dockL'] or 'clear'}; right claw and leg mop {r['dockR'] or 'clear'}" + (f"; front legs in the crouch {r['crouch'] or 'clear'}" if "crouch" in r else ""))
    TC["crouch"] = u(X.leg_test(G, fixedb, None, CROUCH, X.CLAW) + X.leg_test(G, rearb, None, CROUCH[:3], X.STOCK))
    fo = {"grip_finger_open": G["grip_finger_open"]}
    TC["grip_open"] = u([f"{a}/{b}" for a, b, _ in K.hits(K.boxed(fo), fixedb) + K.hits(K.boxed(fo), K.boxed({n: G[n] for n in ("grip_body", "grip_micro")}))] + leg_vs(G, fo, [("walking", WALK), ("crouch", CROUCH)]))
    bx = N.F + N.xs + 8.2 + 15.9
    bk = r4.brick().translate((bx, 0.0, FLOOR + DROP))
    TC["grip_brick"] = float(sum(K.vol(bk, G[n]) for n in ("grip_body", "grip_finger", "grip_micro", "bar", "tub")))
    TC["grip"] = dict(tip=N.jaw_gap(OPEN, N.JAW), mid=N.jaw_gap(OPEN, N.JAW / 2 + 4.0), par=N.jaw_gap(0, 0), under=N.jz0 - FLOOR - DROP, brick_at=bx - NX, reach=N.F + N.xs + N.JAW - NX)
    TC["num"] = dict(R0=N.R0, lip=N.tz - FLOOR - DROP, lip_x=N.F + N.R0 + N.LIP - NX, pad=N.pz - FLOOR, wide=2 * N.WIDE, half=N.HALF, flare=N.FLARE[0])
    log(f"  crouch ({DROP:.0f} mm down, thighs {A_C:.1f}): legs against the body {TC['crouch'] or 'clear'}; chassis gripper open {OPEN:.0f} deg: {TC['grip_open'] or 'clear'}, {TC['grip']['tip']:.1f} mm at the tips; brick between the shut jaws overlaps {TC['grip_brick']:.2f} mm3")
    return TC


def tools_ok(TC):
    bad = TC["crouch"] or TC["grip_open"] or TC["grip_brick"] > 0.3 or any(v["path"] or v["open"] for v in TC["dock"].values()) or any(TC["work"].values())
    return not bad and not any(r["static"] or r["driver"] for r in TC["nose"].values())


def report_tools(TC, log):
    for k, v in TC["dock"].items():
        log(f"docking check {k}: path {v['path'] or 'clear'}; opening {v['open'] or 'clear'}; floor work {TC['work'][k] or 'clear'}")
    for k, r in TC["nose"].items():
        log(f"nose tool {k}: static {r['static'] or 'clear'}; self-swap left {r['dockL'] or 'clear'}, right {r['dockR'] or 'clear'}; crouch {r.get('crouch') or 'clear'}")


def main():
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 0
    G, S = build()
    log(f"built {len(G)} solids in {time.time() - T0:.0f} s")
    for f in os.listdir(OUT) if os.path.isdir(OUT) else []:
        if f.endswith(".step"):
            os.remove(os.path.join(OUT, f))
    rows, bad_step, grams, pieces, nfiles, wall = [], [], {}, 0, 0, []
    for n, q, mat, what, orient, rot, hand, key in PARTS:
        lim = 1.2 if n.startswith("tool_") or n.startswith("tpu_") or n in TOOLFILES else 1.6
        wall.append((n, lim, K.wall_probe(G[key])))
        for fn, k in files_of(n, q, hand):
            sol = G[key].mirror("XZ") if (hand and fn.endswith("_R")) else G[key]
            path, ok, v, size, ns = K.export_step(OUT, fn, sol)
            gm = v / 1000 * (K.TPU if mat == "TPU" else K.NYLON)
            grams[fn] = (gm, k, mat)
            pieces += k
            nfiles += 1
            if not ok:
                bad_step.append((fn, ns))
            rows.append((fn + ".step", k, mat, what + (" (left)" if hand and fn.endswith("_L") else " (right, mirror image)" if hand and fn.endswith("_R") else ""), orient,
                         f"{size[0]:.0f} x {size[1]:.0f} x {size[2]:.0f}", f"{gm:.1f}"))
    log(f"STEP: {nfiles} files, {pieces} pieces; failed re-import check: {bad_step or 'none'}")
    # ---- whole robot, drawn stance, both tools in the dock
    P = {n: G[n] for n in BODY}
    P.update(X.legs_placed(G, WALK, REAR))
    PB = K.boxed(P)
    stance = K.self_hits(PB, X.ALLOW)
    log(f"stance: {len(P)} solids, clashes: {stance or 'none'}")
    lo = np.min([v[1] for v in PB.values()], axis=0)
    hi = np.max([v[2] for v in PB.values()], axis=0)
    nod = {n: v for n, v in PB.items() if n not in DOCKSET}
    lo0, hi0 = np.min([v[1] for v in nod.values()], axis=0), np.max([v[2] for v in nod.values()], axis=0)
    low_tool = min(PB[n][1][2] for n in ("tool_duster", "tool_mopleg")) - FLOOR
    # ---- insertions
    H = Tr(XH, YH, 0) @ Rz(90.0)
    ch = {n: K.tf(G[n], np.linalg.inv(H)) for n in ("tub", "deck")}
    ins = X.leg_insertions(G, ch)
    hipsol = K.tf(G["hip"].union(G["horn_hip"]), H)
    ins.insert(0, ("hip servo with its discs lowered into its pocket in the tub", "-z", 45, K.insertion(hipsol, {"tub": G["tub"]}, (0, 0, -1), 45)))
    hips = {n: P[n] for n in P if n.endswith(":hip") or n.endswith(":horn_hip")}
    ins.append(("deck ring lowered onto the tub over the hip servos", "-z", 20, K.insertion(G["deck"], dict(hips, tub=G["tub"]), (0, 0, -1), 20)))
    stack = G["pan"].union(G["board"]).union(G["board2"]).union(G["parts"]).union(G["parts2"]).union(G["pillars"])
    ins.append(("pan with both boards on it raised into the tub from below", "+z", 30, K.insertion(stack, dict(hips, tub=G["tub"]), (0, 0, 1), 30)))
    legs = {n: v for n, v in P.items() if ":" in n}
    legs.update({n: G[n] for n in ("tub", "deck", "pan", "board2", "parts2", "scr_deck", "scr_chassis", "scr_boards", "scr_pan")})
    bk = G["basket"].union(G["handle"])
    ins.append(("basket with its handle lowered into the tub until its shoulder sits on the ring (and lifted out)", "-z", 90, K.insertion(bk, legs, (0, 0, -1), 90, steps=15)))
    ins.append(("dock slid down the nose rail", "-z", 40, K.insertion(G["bar"], {"tub": G["tub"], "deck": G["deck"]}, (0, 0, -1), 40)))
    for n in ("tool_duster", "tool_mopleg"):
        ins.append((f"{n[5:]} pushed straight up into its socket", "+z", 14, K.insertion(G[n], {"bar": G["bar"], "tub": G["tub"]}, (0, 0, 1), 14, steps=7)))
    ins.append(("chassis gripper's micro servo pushed UP through the shelf from below (finger not yet on)", "+z", 30, K.insertion(G["grip_micro"], {"grip_body": G["grip_body"]}, (0, 0, 1), 30)))
    ins.append(("chassis gripper's finger pushed up onto the horn", "+z", 14, K.insertion(G["grip_finger"], {"grip_body": G["grip_body"], "grip_micro": G["grip_micro"]}, (0, 0, 1), 14, steps=7)))
    for tool, names in NOSE_TOOLS.items():
        mvg = G[names[0]]
        for n in names[1:]:
            mvg = mvg.union(G[n])
        ins.append((f"{tool} slid down the dock's front rail past the parked leg tools", "-z", 45, K.insertion(mvg, {n: G[n] for n in ("tub", "deck", "bar", "tool_duster", "tool_mopleg")}, (0, 0, -1), 45, steps=9)))
    for r in ins:
        log(f"  insert: {r[0]} ({r[1]}, {r[2]} mm): {'free' if not r[3] else 'BLOCKED by ' + str(r[3][:3])}")
    # ---- drivers
    drv = X.leg_drivers(G, S)
    for k in ("chassis", "deck", "pan", "boards", "basket", "bar"):
        drv += X.driver_report(G, S[k], BODY)
    log(f"driver paths blocked: {drv or 'none'}")
    for n, lim, w in wall:
        log(f"  wall {n:12s} thinnest {w['wall']:5.2f} at {w['at']}, under {lim}: {100 * (w['under16'] if lim == 1.6 else w['under12']):.1f} %; wedges {100 * w['wedge']:.1f} %")
    # ---- ranges
    key = f"{sum(round(G[n].val().Volume(), 2) for n in G):.2f}"
    cache = os.path.join(TMP, "ranges.json")
    R = json.load(open(cache)) if os.path.exists(cache) else {}
    if R.get("key") != key:
        bodyb = K.boxed({n: G[n] for n in BODY})
        rearb = K.boxed({n: G[n].mirror("YZ") for n in BODY if n not in DOCKSET})
        others = K.boxed({n: v for n, v in P.items() if n.startswith("FR:") or n.startswith("RL:")})
        log("ranges ...")
        R = X.ranges(G, bodyb, rearb, others, WALK, REAR, log=log)
        R["key"] = key
        log("tool checks ...")
        R["TC"] = tool_checks(G, rearb, log)
        json.dump(R, open(cache, "w"), default=float)
    TC = R["TC"]
    # ---- numbers
    servo_g = 12 * X.SERVO_G + 2 * r4.MICRO_G
    scr, nuts = K.screw_list([(S["coxa"], 4), (S["link"], 4), (S["shin"], 2), (S["claw"], 2), (S["horn"], 2), (S["chassis"], 1), (S["deck"], 1), (S["pan"], 1), (S["boards"], 1), (S["basket"], 1), (S["bar"], 1)])
    nscr = sum(scr.values())
    fix_g = sum(v * (0.25 if k.startswith("M2") else 1.0) for k, v in scr.items()) + sum(v * (0.1 if k.startswith("M2") else 0.35) for k, v in nuts.items()) + 4 * 2.0
    nyl = sum(gm * k for gm, k, m in grams.values() if m == "nylon")
    tpu = sum(gm * k for gm, k, m in grams.values() if m == "TPU")
    nose_g = {k: sum(grams[f][0] for f in v) for k, v in NOSEFILES.items()}
    nose_printed = sum(nose_g.values())
    nose_g["gripper_chassis"] += r4.MICRO_G + NOSE_G["grip_extra"]
    nose_g["mop_chassis"] += G["mop_pad"].val().Volume() / 1000 * NOSE_G["pad"]
    nose_x = {k: float(G[v[0]].val().Center().x) for k, v in NOSE_TOOLS.items()}
    sole = d.sole_pt(WALK[1], WALK[2])
    fx = XH + sole[0] * math.cos(math.radians(WALK[0]))                     # a front foot's X
    heavy = max(nose_g, key=lambda k: nose_g[k] * (1 + nose_x[k] / fx))
    mass = servo_g + r4.BOARDS_G + nyl - nose_printed + tpu + fix_g + LEADS_G + NOSE_G["soft"]     # no nose tool on; duster and leg mop parked
    kg = mass / 1000
    ml = g.cavity().val().Volume() / 1000
    bn = r4.basket_numbers(0, 0, 0, ml)
    kgf = kg + 2.3 * bn["bricks"] / 1000
    worst = kgf * 1000 + nose_g[heavy]
    kge = (worst + nose_g[heavy] * nose_x[heavy] / fx) / 1000                # what a FRONT foot's share corresponds to: the nose tool hangs ahead of the feet
    sole_c = d.sole_pt(CROUCH[1], CROUCH[2])
    num = dict(size=(hi0 - lo0).round(0).tolist(), height=float(hi0[2] - FLOOR), top=float(hi[2] - FLOOR), size_tools=(hi - lo).round(0).tolist(), belly=float(ZP - FLOOR), mass=mass, nyl=nyl, tpu=tpu,
               ml=ml, bricks=bn["bricks"], tk=X.torque_knee(kg, sole[0]), tkf=X.torque_knee(kgf, sole[0]), ta=kg / 2 * abs(d.SOLE_X) / 10, taf=kgf / 2 * abs(d.SOLE_X) / 10,
               rim=float(g.RIM - FLOOR), fix=fix_g, nscr=nscr, low_tool=float(low_tool), depth=float(g.DEPTH), nose_g=nose_g, nose_x=nose_x, heavy=heavy, worst=worst, kge=kge,
               tkw=X.torque_knee(kge, sole[0]), tkc=X.torque_knee(kge, sole_c[0]), nose_printed=nose_printed)
    log(f"standing {num['size'][0]:.0f} x {num['size'][1]:.0f} x {num['height']:.0f} mm, with dock and tools {num['size_tools'][0]:.0f} x {num['size_tools'][1]:.0f}; belly {num['belly']:.0f}; docked tools' lowest point {low_tool:.1f} above the floor")
    log(f"mass {mass:.0f} g without a nose tool (duster and leg mop parked): servos {servo_g:.0f}, boards {r4.BOARDS_G:.0f} ASSUMED, nylon {nyl - nose_printed:.0f}, TPU {tpu:.0f}, {nscr} screws + nuts {fix_g:.0f}, leads {LEADS_G:.0f} ASSUMED, cloth and pad {NOSE_G['soft']:.0f} ASSUMED")
    log("nose tools as fitted: " + ", ".join(f"{k} {v:.0f} g, centre {nose_x[k]:.0f} mm ahead of the middle" for k, v in nose_g.items()))
    log(f"HEAVIEST: basket full + {heavy}: {worst:.0f} g, counted as {1000 * kge:.0f} g for a front foot: knee {num['tkw']:.1f} kg.cm walking, {num['tkc']:.1f} in the crouch, of {X.RATED:.0f}")
    report_tools(TC, log)
    log(f"basket {ml:.0f} ml, {bn['bricks']} bricks; knee {num['tk']:.1f} ({num['tkf']:.1f} full) kg.cm of {X.RATED:.0f}; ankle {num['ta']:.2f}")
    hr, kr, ar, fr = R["hip"], R["knee"], R["ankle"], R["finger"]
    log(f"ranges front: hip {hr[0]:+.0f}..{hr[1]:+.0f}, knee {kr[0]:+.0f}..{kr[1]:+.0f}, ankle {ar[0]:+.0f}..{ar[1]:+.0f}, finger {fr[1]:.0f} / own {R['finger_own'][1]:.0f}; stops {hr[2][:1]} {hr[3][:1]} {kr[2][:1]} {kr[3][:1]} {ar[2][:1]} {ar[3][:1]} {fr[3][:1]}")
    log(f"ranges rear: hip {R['hip_rear'][0]:+.0f}..{R['hip_rear'][1]:+.0f}, knee {R['knee_rear'][0]:+.0f}..{R['knee_rear'][1]:+.0f}, ankle {R['ankle_rear'][0]:+.0f}..{R['ankle_rear'][1]:+.0f}")
    ok_all = not bad_step and not stance and not drv and not any(r[3] for r in ins) and tools_ok(TC)
    log("ALL CHECKS PASSED" if ok_all else "SOME CHECKS FAILED")
    write_parts(rows, scr, nuts, num, R, ins, drv, stance, wall, bad_step, nfiles, pieces, ok_all, TC)
    if spp:
        picture(G, num, TC, nfiles, pieces, spp)
        log("assembly.png written")
    log(f"done in {time.time() - T0:.0f} s")



TOOLC, SOFTC, NOSEC = "#7fb2e5", "#e8589a", "#3fa7a0"


def colour(name):
    n = name.split(":")[-1]
    C = dict(pan="#b9b4a8", parts="#e8e4d8", parts2="#e8e4d8", bar="#f2c230", tool_dock="#f2c230", duster0=TOOLC, mopleg0=TOOLC, duster_L=TOOLC, mop_leg_R=TOOLC, held_duster=TOOLC, held_mopleg=TOOLC,
             cloth_d=SOFTC, lpad_d=SOFTC, held_cloth=SOFTC, held_lpad=SOFTC, mop_pad=SOFTC, grip_body=NOSEC, scoop=NOSEC, mop_chassis=NOSEC, gripper_chassis_body=NOSEC,
             grip_finger="#e9e6dc", grip_finger_open="#e9e6dc", gripper_chassis_finger="#e9e6dc", grip_micro="#2f5fc0", b_red="#d21f1a", b_yellow="#f2c21a", b_blue="#1f48c8")
    return C.get(n) or X.colour(name)


def write_parts(rows, scr, nuts, num, R, ins, drv, stance, wall, bad_step, nfiles, pieces, ok_all, TC):
    hr, kr, ar, fr = R["hip"], R["knee"], R["ankle"], R["finger"]
    L = [f"# {NAME}: printed parts for the boards-in-the-belly robot with the deep basket, Hiwonder LX-16A servos", "",
         "Written by `_src/boards_in_belly_lx16a/build.py`; every number below was computed by that script. Nothing here has been printed or fitted.",
         f"Checks: **{'all passed' if ok_all else 'NOT all passed, see the end'}**.", "",
         "## Printed parts", "",
         K.md_table(["file", "qty", "material", "what it is", "print orientation", "size mm", "g each"], rows), "",
         f"{nfiles} STEP files, {pieces} printed pieces. Nylon {num['nyl']:.0f} g, TPU {num['tpu']:.0f} g (solid).",
         "The `tpu_` files are soft TPU (about 95A) and must NOT be ordered in PA12 nylon; tpu_fpad is a 1.5 mm sheet, under some services' minimum size. Everything else is drawn for nylon.",
         "`_L` / `_R`: the robot's left and right. cshin, cap and finger `_R` are mirror images of `_L`; duster_L is for the left claw and socket, mop_leg_R for the right. coxa, link and shin are the same part left and right. Of the three nose tools (gripper_chassis, scoop, mop_chassis) only ONE is on the robot at a time.", "",
         "## Screws, nuts and bought parts", "",
         K.md_table(["screw", "qty"], sorted(scr.items())), "", K.md_table(["nut", "qty"], sorted(nuts.items())), "",
         "- 4 x M3 female-female hex standoff, 12 mm (between the two boards)",
         "- 4 x disc magnet 6 x 2 mm: two in the dock's sockets, one in each tool's taper (glued, poles to attract)",
         "- dock lock: the M3 x 18 in the table (head on the dock's front rail). With a nose tool on the dock's rail use ONE M3 x 25 instead, through tool, dock and nose into the same nut; a nose tool straight on the nose rail (dock off) takes an M3 x 16",
         "- chassis gripper: 2 x M2 x 8 + M2 nut + M2 washer for the micro servo's ears (from above through the shelf's keyhole notches, loose nuts under the ears)",
         "- duster: 1 x M2 x 12 + M2 nut pins the cloth; a microfibre cloth strip about 90 x 40 mm folded once (bought, soft)",
         "- hook-and-loop, self-adhesive, + microfibre pad under the chassis mop's plate (about 80 x 45 mm, cut to the plate, 4 mm ASSUMED) and under the leg mop's plate (3 mm ASSUMED)",
         "- the claw servos' own single-arm horns and horn screws; glue for the TPU pads; about 8 small cable ties", "",
         "## Servos", "",
         "- 12 x Hiwonder LX-16A / HX-20L (4 hips, 4 knees, 4 ankles), one bus: board -> hip -> knee -> ankle on each leg",
         "- 2 x MG92B / MG90S micro servo (one per front claw), PWM, one 3-wire lead each to the board",
         "- 1 x MG92B / MG90S in the chassis gripper (travels with that tool). LEAD: up the tool's back wall, cable tie through the slot in the +y rib, over the nose and down the deck ring's front lead slot", "",
         "## Lead ways", "",
         f"- Hip servo: a {X.LEAD_W:.0f} x {X.LEAD_H:.1f} mm window in the 3 mm wall behind its tail (the concept's wall was closed) opens into the 9 mm gap between the two hip servos of one end; the tub has an opening from that gap into the board bay under the basket (concept). The pan's end nut block and screw stand in the middle of that gap: leads pass over the block.",
         f"- Knee servo: from the same gap up through the slot in the deck ring ({LEAD_SLOT[1] - LEAD_SLOT[0]:.0f} x {2 * LEAD_SLOT[2]:.0f} mm, on the centre line) in a free loop to the notch in the cradle's end wall.",
         f"- Ankle servo: over the knee to the {X.LEAD_W:.0f} x {X.LEAD_H:.1f} mm window in the thigh's cross bar. Claw servo: notch at either end of its pocket, tie slots in the fork plate, then along the bus lead and down the front slot.",
         "- Board plugs leave sideways through the windows in pan and tub (concept, PLACEHOLDER positions).", "",
         "## Assembly order", "",
         "1. Tub: four hip servos into their pockets, tails inward, two M2 each through the outer walls.",
         "2. Two M3 nuts into the blocks on the pocket floors (between the servo tails), two into the side slots under the tub, four into the deck slots.",
         "3. Pan on the bench: main board on its posts, M3 x 10 from under the pan into the 12 mm standoffs; second board on top, four M3 x 6.",
         "4. Hip leads into the bay, plug them; raise the pan into the tub; two M3 x 12 at the sides, two M3 x 14 at the ends, all from below.",
         "5. Knee (and claw) leads up; deck ring on, four countersunk M3 x 12.",
         "6. Legs as in the claw set: hip bracket onto the hip discs BEFORE the knee servo, knee servo, thigh, ankle servo, shin; the claw assembled on the bench first.",
         "7. Basket: handle on two M3 x 12 with nyloc nuts; lower it in until its shoulder sits on the ring. Dock down the nose rail. Magnets in; cloth pinned into the duster, pads stuck under both mop plates; duster (left) and leg mop (right) pushed up into the sockets.",
         "8. Nose tool (one of three): chassis gripper only: micro servo up through the shelf from below, 2 x M2 x 8 from above, horn in the finger, finger onto the spline, horn screw from below. Slide the tool down the dock's front rail, one M3 x 25 from the front. Without a nose tool the dock is locked by the M3 x 18.", "",
         "## Tools (set of 2026-12-24: exactly these six, no others)", "",
         K.md_table(["tool", "files", "where it mounts", "how fitted", "self-swapped?", "checked"], [
             ["gripper_leg", "cshin_L/R, finger_L/R, cap_L/R, tpu_shoe, tpu_fpad", "both FRONT legs: the claw is the shin", "built in, one MG92B each", "always on; it takes the other leg tools", "ranges, insertions, drivers (below)"],
             ["gripper_chassis", "gripper_chassis_body, gripper_chassis_finger", "nose: the dock's front rail (or the nose rail, dock off)", "slid down the rail, ONE M3 into the nose's nut; one MG92B, shaft down", "no, by hand", nose_row(TC, "gripper_chassis")],
             ["scoop", "scoop", "same rail, in the gripper's place", "same", "no, by hand", nose_row(TC, "scoop")],
             ["basket", "basket, handle", "in the deck ring over the boards", "lowered in, lifts out by its handle", "no (emptied by hand)", "lowering path between the legs"],
             ["duster", "duster_L", "LEFT claw, by its grip block; parks in the dock's left socket", "claw shuts on the block", "YES", dock_row(TC, "duster")],
             ["mop_chassis", "mop_chassis", "same rail as gripper and scoop", "same", "no, by hand", nose_row(TC, "mop_chassis")],
             ["mop_leg", "mop_leg_R", "RIGHT claw, grip block; parks in the dock's right socket", "claw shuts on the block", "YES", dock_row(TC, "mop_leg")]]), "",
         f"**Sharing the nose.** The dock stays on the nose rail and has a second rail of the same section on its front face (the concept's two ribs made way for it and became side gussets). A nose tool rides there on a boom that passes over the dock and goes down "
         f"{TC['num']['R0']:.0f} mm ahead of that rail, in front of the parked leg tools' grip blocks and between the two docking claws ({2 * TC['num']['half']:.0f} mm wide there; scoop and mop widen {TC['num']['flare']:.0f} mm further on). "
         "At the same time the robot carries: both claws, the basket, the dock with duster and leg mop, and ONE of gripper_chassis / scoop / mop_chassis. The price is length: see the reach numbers below. "
         "With the dock taken off, the same tools fit the nose rail directly (their lock hole is a slot for that), 8.5 mm further back; duster and leg mop are then handed to the claws by hand.",
         "- The claws' tool change re-run with each nose tool fitted (seat to 15 mm down, pulled out, swung away, claw opening at the seat): "
         + "; ".join(f"{k}: left {v['dockL'] or 'clear'}, right {v['dockR'] or 'clear'}" for k, v in TC["nose"].items()) + ".",
         "- Front hips in the walking stance: none of the nose tools stops them (" + "; ".join(f"{k}: " + ("no stop down to 0" if not any(h[3] for h in v['hip']) else f"stop at {max(h[2] for h in v['hip']):+.0f}") for k, v in TC["nose"].items())
         + f"). The forward limit stays the parked leg tool: {R['hip'][0]:+.0f} (drawn 45).",
         f"- **Stances.** Chassis gripper and scoop work in the CROUCH: all four thighs at {A_C:.1f} deg instead of {WALK[1]:.0f}, shins plumb, body {DROP:.0f} mm down, belly {num['belly'] - DROP:.1f} mm above the floor; legs against the body there: {TC['crouch'] or 'clear'}. "
         f"The parked leg tools then hang {num['low_tool'] - DROP:.1f} mm above the floor (leg mop's pad {num['low_tool'] - PADL - DROP:.1f}; the duster's cloth lies on the floor). The chassis mop works in the WALKING stance only.",
         f"- gripper_chassis: fixed jaw and one swinging finger, {TC['grip']['par']:.0f} mm apart when parallel (a 2x4 brick across its 15.8 mm), jaws' underside {TC['grip']['under']:.1f} mm above the floor in the crouch. Finger {OPEN:.0f} deg open: {TC['grip']['tip']:.1f} mm at the tips, "
         f"{TC['grip']['mid']:.1f} at mid length; open finger against everything: {TC['grip_open'] or 'clear'}. A brick lying on the floor with its middle {TC['grip']['brick_at']:.0f} mm ahead of the nose, long side fore and aft, sits between the shut jaws with {TC['grip_brick']:.2f} mm3 overlap. "
         f"Jaw tips {TC['grip']['reach']:.0f} mm ahead of the nose. The finger is held on the servo's horn only (one shaft, no far-side pivot).",
         f"- scoop: tray {TC['num']['wide']:.0f} mm wide at the lip, 12 mm walls, lip {TC['num']['lip']:.1f} mm above the floor in the crouch, {TC['num']['lip_x']:.0f} mm ahead of the nose. The robot shuffles forward in the crouch or a claw pushes things in (neither checked).",
         f"- mop_chassis: pad plate {TC['num']['wide']:.0f} mm wide, underside {TC['num']['pad']:.0f} mm above the floor in the walking stance for a pad of that thickness (ASSUMED).",
         f"- duster: clip bar under the tool's arm with a 3 mm slot; the cloth is pinned by one M2 and hangs {CLOTH:.0f} mm below the tool's underside ({CLOTH + 2:.0f} below the thumb's tip) and 10 mm past the bar's inner end. The printed part itself does not pass the foot: it would foul the dock and the nose tools when parked.",
         f"- mop_leg: the tool's arm filled down to a flat plate at the tool's underside (2 mm below the thumb's tip), {PADL:.0f} mm pad under it: the leg wipes with the sole {PADL + 2 - 0.5:.1f} mm off the floor.",
         f"- Mass as fitted: {', '.join(f'{k} {v:.0f} g' for k, v in num['nose_g'].items())}. Heaviest combination = basket full + duster and leg mop parked + {num['heavy']}: {num['worst']:.0f} g; front knee {num['tkw']:.1f} kg.cm walking, {num['tkc']:.1f} in the crouch, "
         f"of {X.RATED:.0f} kg.cm stall ({100 * num['tkc'] / X.RATED:.0f} %; the nose tool's overhang is counted on the front feet).", "",
         "## Headline numbers", "",
         f"- Standing size: {num['size'][0]:.0f} x {num['size'][1]:.0f} x {num['height']:.0f} mm without the dock; {num['size_tools'][0]:.0f} x {num['size_tools'][1]:.0f} mm in plan with dock and both tools. Belly (pan) {num['belly']:.0f} mm above the floor; the docked tools' lowest point is {num['low_tool']:.1f} mm above the floor.",
         f"- Stance: thighs {WALK[1]:.0f} deg (the concept's lower stance for this design), shins plumb.",
         f"- Mass: {num['mass']:.0f} g without a nose tool, {num['worst']:.0f} g with the basket full and the {num['heavy']} on; no battery (12 servos {12 * X.SERVO_G:.0f}, 2 micro servos {2 * r4.MICRO_G:.0f}, boards {r4.BOARDS_G:.0f} ASSUMED, prints {num['nyl'] - num['nose_printed'] + num['tpu']:.0f} solid, {num['nscr']} screws, nuts and standoffs {num['fix']:.0f}, leads {LEADS_G:.0f} ASSUMED).",
         f"- Basket: {num['ml']:.0f} ml, {num['depth']:.0f} mm deep, {num['bricks']} LEGO 2x4 bricks loose (volume x 0.45 / 5.73 ml); rim {num['rim']:.0f} mm above the floor; lifts out by its handle.",
         f"- Knee torque standing in a trot: {num['tk']:.1f} kg.cm, {num['tkf']:.1f} with the basket full, {num['tkw']:.1f} at the heaviest ({num['tkc']:.1f} in the crouch), against 17 kg.cm stall: {'under' if max(num['tkw'], num['tkc']) < 8.5 else 'OVER'} half. Ankle {num['ta']:.2f} kg.cm ({num['taf']:.2f} full), shin plumb.",
         f"- Clear joint ranges, solids with screws, tools docked: front (claw) leg hip {hr[0]:+.0f} to {hr[1]:+.0f} deg (drawn {WALK[0]:.0f}), knee {kr[0]:+.0f} to {kr[1]:+.0f}, ankle {ar[0]:+.0f} to {ar[1]:+.0f}; finger opens {R['finger_own'][1]:.0f} deg against its own shin, {fr[1]:.0f} in the drawn stance. "
         f"Rear leg hip {R['hip_rear'][0]:+.0f} to {R['hip_rear'][1]:+.0f}, knee {R['knee_rear'][0]:+.0f} to {R['knee_rear'][1]:+.0f}, ankle {R['ankle_rear'][0]:+.0f} to {R['ankle_rear'][1]:+.0f}.", "",
         "## Changes from the concept drawings", "",
         "- Leg and claw: as in claw_basket_lx16a (M2 holes 2.4, sunk heads and 6.4 mm shaft hole in the hip bracket, lead window in the thigh's cross bar, claw servo entry cut, squarer housing corners, cap with two screws and four prongs in place of ear screws, horn slot and ring journal in the finger, lead notches and tie slots).",
         "- Tub: a lead window in the wall behind each hip servo's tail (it was closed). The concept's two screws per hip servo through the basket-side wall are left out (no driver path past the wall round the basket; their holes stay): "
         "each hip servo is held by two M2 and the deck ring. A block on each hip pocket floor holds the pan's end nut, which lay loose in the concept; nut slots 0.4 mm longer at their closed end.",
         "- Pan: the nut pockets under the board posts are filled (they cut through the 2 mm floor); the board screws come up from below into standoffs, heads proud under the belly by 2.4 mm.",
         f"- Deck ring: two {LEAD_SLOT[1] - LEAD_SLOT[0]:.0f} x {2 * LEAD_SLOT[2]:.0f} mm lead slots, wider side screw tabs. Tools: a 6 x 2 mm magnet pocket in the top of each taper. Dock: roof over each magnet pocket 0.6 -> {0.6 + MAG_ROOF:.1f} mm. Basket, handle: as drawn.",
         "- 2026-12-24: magnet wand and brush REMOVED. Duster and leg mop keep the concept's grip block, arm and taper (sockets unchanged). Dock: second rail on its front, ribs moved to the sides, lock screw without counterbore. Chassis gripper, scoop and chassis mop added.", "",
         "## Assumed, checked, not checked", "",
         "ASSUMED: all LX-16A details but its three catalogue sizes (case height, shaft offset, discs, every screw hole, sockets on the tail face); micro servo tower, spline and horn sizes; "
         "12 mm between the boards and 6 mm over the upper one (so right-angle servo plugs, no Pi or lidar there); boards 60 g; leads 20 g; the dock magnets hold a tool (not calculated here); "
          "cloth and leg pad 6 g, chassis mop pad 0.3 g/cm3 and 4 mm thick, leg pad 3 mm, chassis gripper's lead, horn and screws 3 g; the chassis gripper's horn fit (single arm, 5.2 x 14 x 1.8 recess) and that bare nylon jaws hold a brick.", "",
         "CHECKED by the script:",
         f"- every STEP re-imported: one valid solid, volume as exported ({nfiles} files): {'all good' if not bad_step else bad_step}",
         f"- whole robot in the drawn stance with both tools docked, every solid against every other (prints, servos, discs, boards with placeholder parts, standoffs, screws, nuts): {'no clash' if not stance else stance}",
         f"- driver path (30 mm straight behind every screw head) against the parts fitted before it: {'all clear' if not drv else drv}",
         "- insertion paths, solids moved along the path in steps:"]
    L += [f"  - {r[0]} ({r[1]}, {r[2]} mm): {'free' if not r[3] else 'BLOCKED: ' + str(r[3][:3])}" for r in ins]
    L += [f"- joint ranges: 5 deg steps refined to 1 deg; stops: hip {hr[2][:1]} / {hr[3][:1]}, knee {kr[2][:1]} / {kr[3][:1]}, ankle {ar[2][:1]} / {ar[3][:1]}, finger {fr[3][:1]}",
          "- wall probe (2500 rays per part; a wall is where the ray leaves by a face within 35 deg of parallel; limit 1.6 mm, 1.2 for tools and TPU):"]
    L += [f"  - {n}: thinnest wall {w['wall']:.2f} mm at {w['at']}, {100 * (w['under16'] if lim == 1.6 else w['under12']):.1f} % of the surface under {lim}; wedge readings near sharp outside edges {100 * w['wedge']:.1f} %" for n, lim, w in wall]
    L += ["", "NOT checked: print warping and supports; strength; the fit of real servos; lead lengths and snagging; the concept's pick-to-basket path and balance on three feet; the EMPTY claw's way in to a parked tool from the front (the concept's search was not re-run: only the seated claw opening is checked, "
          "with and without a nose tool); walking in the crouch; the scoop collecting; grip force of the chassis gripper; stiffness of the long booms; the bought soft parts (drawn, not in any clash check); magnet pull against the tools' weight; TPU fits.", ""]
    open(os.path.join(OUT, "PARTS.md"), "w").write("\n".join(L))


def nose_row(TC, k):
    r = TC["nose"][k]
    return f"on the dock's rail against chassis, dock, parked tools: {r['static'] or 'clear'}; lock screw driver: {r['driver'] or 'clear'}" + (f"; front legs in the crouch: {r['crouch'] or 'clear'}" if "crouch" in r else "")


def dock_row(TC, k):
    v = TC["dock"][k]
    return f"docking check, path: {v['path'] or 'clear'}; claw opening at the seat: {v['open'] or 'clear'}; floor work: {TC['work'][k] or 'clear'}"


def picture(G, num, TC, nfiles, pieces, spp):
    """Six panels: every tool fitted and named, and all of them in the laid-flat view."""
    N = NOSE
    MIRY = np.diag([1.0, -1.0, 1.0, 1.0])
    GRIP = ("grip_body", "grip_micro")
    def world(fl, fr, rear, drop, body, extra=None, more=None):
        Pw = {n: G[n] for n in body}
        for leg, pose, grp in (("FL", fl, X.CLAW), ("FR", fr, X.CLAW), ("RL", rear, X.STOCK), ("RR", rear, X.STOCK)):
            Pw.update(X.place_leg(G, leg, pose, grp, (extra or {}).get(leg)))
        W = {n: s.translate((0, 0, -FLOOR - drop)) for n, s in Pw.items()}
        W.update(more or {})
        return W
    def shot(k, W, t, dvec, dist, labels, fov=24):
        files, cols = {}, {}
        for i, (n, s) in enumerate(W.items()):
            files[n] = os.path.join(TMP, f"bbp{k}_{i}.ply")
            K.mesh(lc, files[n], s)
            cols[n] = colour(n.split("#")[0])
            if cols[n] == SOFTC:
                lc.ROUGH[n] = 0.6
        cam = K.at(t, dvec, dist)
        r = lc.shot(f"bb_p{k}.png", files, [(n, None) for n in W], cam=cam, target=t, fov=fov, colours=cols, floor=0.0, spp=spp)
        return nt.label(r, cam, t, labels, fov=fov)
    up = lambda drop=0.0: Tr(0, 0, -FLOOR - drop)
    pt = lambda M, x, y, z: (M @ np.array([x, y, z, 1.0]))[:3]
    claw = lambda M, q: pt(M @ CLm(q), d.XM + 6.0, 0.0, -g.TIB + 24.0)
    bk = lambda x, y, z, a: r4.brick().rotate((0, 0, 0), (0, 0, 1), a).translate((x, y, z))
    xg = N.F + N.xs
    rear = WALK[:3]
    # 1 walking stance, chassis gripper on, leg tools parked, bricks in the basket
    zf = g.ZIN - FLOOR + 0.05
    more = {"b_red": bk(-22, -10, zf, 8), "b_yellow": bk(14, -14, zf, -5), "b_blue": bk(24, 12, zf, 92), "b_red2": bk(-12, 12, zf + 11.6, 40), "grip_finger_open": G["grip_finger_open"].translate((0, 0, -FLOOR))}
    W = world(tuple(WALK[:3]) + (50.0,), WALK, rear, 0.0, BODY + SOFT + GRIP, more=more)
    r1 = shot(1, W, (50, 0, 40), (0.80, 0.36, 0.36), 1150,
              [("gripper_leg", claw(up(), WALK), (60, 120)), ("gripper_leg", claw(up() @ MIRY, WALK), (-130, 70)), ("basket", pt(up(), 0, 30, g.RIM), (-40, -90)),
               ("gripper_chassis", pt(up(), xg + 20, -6, N.ze + 3), (-170, 120)), ("duster (parked)", pt(up() @ g.M_TOOL(1), g.GRIP_U, 0, 14), (230, 110)),
               ("mop_leg (parked)", pt(up() @ g.M_TOOL(-1), g.GRIP_U, 0, 14), (-10, 215))])
    # 2 every different printed part, laid flat
    flat = [(n, K.turn(G[key], rot)) for n, q, mat, what, orient, rot, hand, key in PARTS]
    laid, (w, dpt) = K.lay_flat(flat, gap=30.0, row=380.0)
    laid = [(n, s.translate((0, -(K.bb(s)[0][1] + K.bb(s)[1][1]), 0))) for n, s in laid]       # rows mirrored to -y: the camera stands on the +y side, away from the light panel
    BL = [K.bb(s) for n, s in laid]
    lo2, hi2 = np.min([b_[0] for b_ in BL], axis=0), np.max([b_[1] for b_ in BL], axis=0)
    xc2 = (lo2[0] + hi2[0]) / 2
    W, lab, k = {}, [], 0
    names = dict(duster_L="duster", mop_leg_R="mop_leg", gripper_chassis_body="gripper_chassis: body", gripper_chassis_finger="gripper_chassis: finger", scoop="scoop", mop_chassis="mop_chassis", basket="basket",
                 cshin="gripper_leg: claw shin", finger="gripper_leg: finger", tool_dock="dock")
    for i, (n, s) in enumerate(laid):
        W[f"{n}#{i}"] = s
        if n in names:
            lo, hi = K.bb(s)
            lab.append((names[n], ((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, hi[2]), (150 if (lo[0] + hi[0]) / 2 < xc2 else -150, (-55, 55, -95, 95)[k % 4])))
            k += 1
    t2 = (xc2, (lo2[1] + hi2[1]) / 2, 0.0)
    r2 = shot(2, W, t2, (0.0, 0.42, 0.90), max((hi2[0] - lo2[0]) * 2.9, (hi2[1] - lo2[1]) * 3.3), lab)
    # 3 chassis gripper at work: crouch, a brick between the jaws
    more = {"b_red": bk(xg + 8.2 + 15.9, 0, 0, 0)}
    W = world(CROUCH, CROUCH, CROUCH[:3], DROP, BODY + SOFT + GRIP + ("grip_finger",), more=more)
    r3 = shot(3, W, (xg + 5, 0, 20), (0.86, -0.30, 0.62), 620,
              [("gripper_chassis", pt(up(DROP), xg - 30, 0, N.ZB + 3), (-60, -130)), ("its micro servo", pt(up(DROP), N.F + N.xb + 6, -6, N.zt + 14), (150, 60)),
               ("dock", pt(up(DROP), NX + 16, -18, 4), (-190, 60)), ("gripper_leg", claw(up(DROP), CROUCH), (120, -70))])
    # 4 scoop: crouch
    xl = N.F + N.R0 + N.LIP
    more = {"b_blue": bk(xl - 22, 14, N.tz + 2.0 - FLOOR - DROP, 25), "b_yellow": bk(xl + 26, -12, 0, -35), "b_red": bk(xl + 20, 40, 0, 70)}
    W = world(CROUCH, CROUCH, CROUCH[:3], DROP, BODY + SOFT + ("scoop",), more=more)
    r4_ = shot(4, W, (xl - 50, 0, 25), (0.70, 0.52, 0.46), 760,
               [("scoop", pt(up(DROP), xl - 6, -30, N.tz + 12), (-110, 110)), ("basket", pt(up(DROP), 0, 30, g.RIM), (-60, -80)), ("gripper_leg", claw(up(DROP), CROUCH), (150, -40))])
    # 5 mops and duster
    qd, qm = floor_pose(62.0, 30.0), floor_pose(40.0, PADL - 0.5)
    body = tuple(n for n in BODY if n not in ("tool_duster", "tool_mopleg")) + ("mop_chassis", "mop_pad")
    W = world(qd, qm, rear, 0.0, body, extra={"FL": {"shin": ("held_duster", "held_cloth")}, "FR": {"shin": ("held_mopleg", "held_lpad")}})
    r5 = shot(5, W, (120, 0, 30), (0.82, -0.30, 0.42), 900,
              [("mop_chassis", pt(up(), N.F + N.R0 + N.MOPL - 8, 20, N.pz + 3), (40, 120)), ("duster", pt(up() @ CLm(qd) @ MTOOL, BX0, BYC, -4), (90, -110)),
               ("mop_leg", pt(up() @ MIRY @ CLm(qm) @ MTOOL, g.SR, g.ST, 4), (-120, 100)), ("dock (empty)", pt(up(), NX + 16, 18, 4), (-190, -60))])
    # 6 self-swap with a nose tool in place
    q = dock_path([8])[0]
    body = tuple(n for n in BODY if n != "tool_duster") + ("lpad_d",) + GRIP + ("grip_finger",)
    W = world(q, WALK, rear, 0.0, body, extra={"FL": {"shin": ("held_duster", "held_cloth")}})
    r6 = shot(6, W, (N.F + 22, 22, 24), (0.50, 0.78, 0.36), 640,
              [("duster", pt(up() @ CLm(q) @ MTOOL, g.GRIP_U - 14, -4, 12), (120, 150)), ("gripper_leg", claw(up(), q), (-190, 90)),
               ("gripper_chassis", pt(up(), xg - 4, 0, N.zt + 22), (170, -130))])
    lc.sheet(os.path.join(OUT, "assembly.png"), "Boards in the belly, LX-16A size: basket over both boards, dock under the nose, the six-tool set of 2026-12-24",
             [f"Tools: gripper_leg (both front claws), gripper_chassis, scoop, basket ({num['ml']:.0f} ml), duster (leg), mop_chassis and mop_leg. Standing {num['size'][0]:.0f} x {num['size'][1]:.0f} x {num['height']:.0f} mm, "
              f"{num['mass']:.0f} g, {num['worst']:.0f} g at the heaviest.",
              f"{pieces} printed pieces from {nfiles} files. 12 LX-16A + 3 micro servos. Front knee {num['tkc']:.1f} of {X.RATED:.0f} kg.cm at the heaviest. Pink = bought soft parts. Servo hole positions ASSUMED. CAD only."],
             [(r1, "Walking stance: gripper_leg x 2, basket, gripper_chassis\nChassis gripper on the dock's front rail; duster and leg mop parked in the dock."),
              (r2, "Every different printed part once, in its print orientation\nQuantities are in PARTS.md. Dark parts are TPU."),
              (r3, f"gripper_chassis at work (crouch, body {DROP:.0f} mm down)\nOne micro servo shuts the finger on a 2x4 brick on the floor. Opens {TC['grip']['tip']:.0f} mm at the tips."),
              (r4_, f"scoop (crouch)\nLip {TC['num']['lip']:.1f} mm above the floor, {TC['num']['wide']:.0f} mm wide. Same rail as the chassis gripper, one at a time."),
              (r5, "mop_chassis, duster, mop_leg (walking stance)\nPad plate on the floor ahead of the nose. Left claw: duster. Right claw: leg mop."),
              (r6, f"Self-swap of a leg tool, nose tool in place\nLeft claw shut on the duster's grip block, pulled 8 of {PULL} mm down out of its socket.")],
             [("tub", colour("tub")), ("deck", colour("deck")), ("basket", colour("basket")), ("dock", colour("bar")), ("leg tools", TOOLC), ("nose tools", NOSEC), ("bought soft parts", SOFTC),
              ("hip bracket", colour("coxa")), ("thigh", colour("link")), ("shin / claw shin", colour("shin")), ("finger", colour("finger")), ("servos", colour("hip")), ("micro servo", colour("micro")), ("TPU", colour("tpu_shoe"))], cols=2)


if __name__ == "__main__":
    main()
