"""Printable set "boards_on_edge_lx16a" (2026-12-23): the r4_boards_on_edge concept (both boards on edge in side pods, sunken
basket, claw-held tools in a dock) as a COMPLETE set of printed parts for the Hiwonder LX-16A. Imports the concept's geo.py
(which imports r4_claw_basket, stack_leg_claw, sprawl_stacked_knee), rebuilds every part, adds screws, nut pockets and lead
ways (leg and claw: lxleg.py), writes one STEP per part, checks them, writes PARTS.md and assembly.png.

TOOL SET of 2026-12-24 (tools6.py): gripper_leg (the two front claws), gripper_chassis, scoop, basket, duster, mop_chassis and
mop_leg, and no others. The concept's dock (a mast on the left cover, standing over the basket's mouth) is replaced by a block on
the NOSE RAIL with two sockets that open downward, as in boards_on_edge_xl330: it parks the duster (left claw) and the leg mop
(right claw) and the basket lifts out freely. The nose rail takes ONE of: dock, gripper_chassis, scoop, mop_chassis.

Run:  SHELL_TMP=<temp> uv run -q --with cadquery --with mitsuba --with numpy --with scipy --with pillow python build.py [check | <samples>]"""
import sys, os, math, json, time
import numpy as np
import cadquery as cq
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import lxkit as K
import lxleg as X
import tools6 as T6
from types import SimpleNamespace as NS
from lxkit import Scr
sys.path.insert(0, os.path.join(X.V22, "r4_boards_on_edge"))
import geo as g                      # sets the longer chassis (hips at +-86) in the modules it imports
b, r4 = g.b, g.r4
d, sk, cc, lc = X.d, X.sk, X.cc, X.lc
from stack_leg_claw import box, rbox, zc, yc, xc, Tr, Rz, Ry_up, mv
NAME = "boards_on_edge_lx16a"
OUT = os.path.join(os.path.dirname(os.path.dirname(HERE)), NAME)
TMP = lc.TMP
T0 = time.time()
log = lambda *a: print(*a, flush=True)

# ---- parameters added for printing (the concept's own are in r4_boards_on_edge/geo.py) ----
STAND_R = 4.8                        # board stand-offs (were 3.5: 0.2 mm of wall round the nut pocket)
BOARD_CB, BOARD_LEN = 2.4, 18        # board / cover screw: head sunk flush in the cover, M3 x 18 (the M3 x 20 stood 1.4 mm into the basket well)
LEADS_G = 22.0                       # ASSUMED: all leads, with the board-to-board cable under the basket
XH, YH, XE, XI, XO, NX, DZ0, DZ1, ZF0, HC = g.XH, g.YH, g.XE, g.XI, g.XO, g.NX, g.DZ0, g.DZ1, g.ZF0, g.HC
CAPX = (XO + 3.5, XE - 7.5)          # hip cap screws
LEADWAY = (4.5, 6.3, 1.4)            # hip leads: half width and top of the opening under the inner column, depth of the groove in the well's end wall
GUS = 1.5                            # well corner gussets
COLW = 8.2                           # inner column, along the body (was 7)
COVER_BOSS = 5.0                     # cover bosses round the sunk screw heads (were 3.5)
EYE_R = 3.3                          # handle eyes (were 2.9: 1.3 mm round the pivot)
PIV = g.RIM - 2.3                    # handle pivot (was 2.9 under the rim: 1.2 mm of basket wall over the hole); the basket gets an ear round it
EAR_R = 3.4
LEAD_SLOT = (XO + COLW + 0.6, XE - 11.6, 4.0)   # slot in each hip cap between its two screw columns, on the centre line
FLOOR, WALK, REAR = sk.FLOOR, d.WALK, (sk.SPLAY, sk.A0, sk.PSI0)
ZL_NOSE = HC / 2 + 1
# ---- dock and claw-held tools, after boards_on_edge_xl330 (shin frame of the front left leg, tool seated) ----
# This claw's ankle stops at psi = 82 deg (housing against the thigh), so the shin cannot hang plumb with the thigh raised: a tool is
# parked and taken with the shin leaning out. The ankle keeps the shin's direction while the knee moves the tool along an arc, and the
# taper and its socket lean in the tool by 90 - PSI_S so that they point along that arc at the seat.
TH_D, AL_S, PSI_S, PHG = -4.0, 8.0, 80.0, 15.0   # hip, thigh and ankle angle with a tool seated; finger angle on a tool's handle
TILT = AL_S + 90.0 - PSI_S           # the shin leans out by this much while it docks
LEAN = 90.0 - PSI_S                  # taper axis against the shin's own axis
CONE, TAN, SLK, CT, MAGT = 9.5, math.tan(math.radians(10.0)), 0.15, 7.5, 2.2   # square taper: height, half angle 10 deg, seated clearance per side, half width at the mouth; magnet pocket (6 x 2 disc)
XC, YT_ = -30.0, -23.2               # taper axis: beside the claw and behind it (under the thigh), on the side away from the finger's root
XARM = -4.0                          # the arm runs from the taper forward to here, beside the wedge handle
TIB = d.TIB
ZA0, ZA1 = -TIB + 7.0, -TIB + 13.0   # tool's arm: underside, top (= taper base)
ZH0, ZH1 = -TIB + 4.0, -TIB + 20.0   # wedge handle between thumb pad and finger pad
YEXT, YJAW = YT_ - CT - 0.5, 0.0     # the handle ends on the line through the hip axis: turning the hip away then only takes the thumb off it
ZTOOL = -TIB - 2.0                   # lowest point of a tool: 2 mm below the claw's sole
XMS = d.XM                           # thumb pad face
SEAT_Q = (TH_D, AL_S, PSI_S, PHG)
M_S = d.leg_mats(*SEAT_Q)["shin"]    # seated tool (hand L): shin frame -> chassis
M_LEAN = Tr(XC, YT_, ZA1) @ Ry_up(-LEAN) @ Tr(-XC, -YT_, -ZA1)   # leans the taper towards +x about the middle of its base
RZ0, RZ1 = 0.8, 30.0                 # a saddle on the nose rail (as the concept's blade)
G6 = NS(NX=NX, RZ0=RZ0, RZ1=RZ1, ZL=ZL_NOSE, FLOOR=FLOOR, RAIL_D=cc.RAIL_D, HEADX=9.0, slot=lambda z0, z1: cc.slot_x(NX, 0, z0, z1),     # nose tools (tools6.py)
        SC_UP=0.5, SC_L=55.0, SC_WB=24.0, SC_WF=42.0, SC_H=14.0, MP_L=48.0, MP_WB=24.0, MP_WF=44.0)
TL = NS(X0=-19.0, X1=XARM, Y0=YEXT, Y1=-14.0, ZA0=ZA0, ZA1=ZA1, YC=YT_, ZT=ZTOOL, XR=36.0, XP=28.0)                                    # claw-held tools
SOFT_G = dict(duster_soft=3.0, mop_leg_pad=2.0, mop_pad=7.0)   # ASSUMED grams of the bought cloth and pads
GRIP_FIX_G = 2.0                     # ASSUMED: chassis gripper's screws, nuts, horn and lead
BRICK_G = 2.3


NOSE_ALL = ("dock", "grip_body", "grip_finger", "grip_servo", "scoop", "mop_chassis", "mop_pad")


def scr_chassis():                   # ASSUMED positions (the concept's): two M2 through the outer wall into each hip servo's case
    s = []
    for sx in (1.0, -1.0):
        for sy in (1.0, -1.0):
            for z in (8.0, 24.0):
                s.append(Scr("hip case", 2.0, (sx * XE, sy * (sk.YIN + 12.0), z), (-sx, 0, 0), 8, ("tub",), shown=4.0 + cc.c - 0.05, hole=4.0, into="servo case", later=NOSE_ALL))
    return s


def scr_caps():                      # two countersunk M3 per hip cap into nut slots in the tub's columns
    s = []
    for sx in (1.0, -1.0):
        s.append(Scr("hip cap", 3.0, (sx * CAPX[0], 0, DZ1), (0, 0, -1), 12, (), nut=("slot", DZ1 - 25.7, (sx, 0, 0), COLW - 3.5 + 0.6), nut_in="tub", csk=True, later=("basket", "handle", "scr_basket")))
        s.append(Scr("hip cap", 3.0, (sx * CAPX[1], 0, DZ1), (0, 0, -1), 12, (), nut=("slot", DZ1 - 25.7, (-sx, 0, 0), 5.0), nut_in="tub", csk=True, later=("basket", "handle", "scr_basket")))
    return s


def scr_boards():                    # one M3 x 18 holds cover, board, stand-off and well wall; nut in a pocket on the well side
    s = []
    for sy, cov in ((1.0, "cover"), (-1.0, "cover2")):
        for x, z in g.SCX:
            y0 = g.HWO - BOARD_CB
            s.append(Scr("cover and board", 3.0, (x, sy * y0, z), (0, -sy, 0), BOARD_LEN, (cov, "tub"), nut=("pocket", y0 - (g.YWI + 2.4), 0.3), nut_in="tub", cb=BOARD_CB,
                         hole=y0 - g.YWI + 0.5))
    return s


def scr_basket():
    return [Scr("handle pivot", 3.0, (0, sy * b.HW, PIV), (0, -sy, 0), 12, (), nut=("free", b.WT + 0.4 + b.BT + 0.1)) for sy in (1.0, -1.0)]


def scr_nose():                      # the one M3 that locks whatever is on the nose rail: dock, gripper_chassis, scoop or mop_chassis
    return [Scr("nose rail lock", 3.0, (NX + 9.0, 0, ZL_NOSE), (-1, 0, 0), 16, ("tub",), nut=("slot", 9.0 + 2.0, (0, 0, 1), DZ1 + 1.0 - ZL_NOSE), nut_in="tub", hole=17.0)]


def tub():
    t = g.tub().union(g.rail_nose())
    for sy in (1, -1):
        for x, z in g.SCX:                                                 # fatter stand-offs (kept under the cover's roof), re-drilled by the screws
            t = t.union(yc(x, z, STAND_R, *sorted((sy * (g.YWO - 0.1), sy * g.YB0))))
        t = t.cut(box(-g.PODX - 1, g.PODX + 1, *sorted((sy * (g.YWO + 0.01), sy * (g.YB0 + 1))), g.PT - 0.2, g.PT + 10))
    for sx in (1, -1):                                                     # gussets in the well's corners: the tub's 4 mm outside rounding left 1.4 mm there
        for sy in (1, -1):
            t = t.union(cq.Workplane("XY").polyline([(sx * XI, sy * g.YWI), (sx * (XI - GUS), sy * g.YWI), (sx * XI, sy * (g.YWI - GUS))]).close().extrude(HC - ZF0 - 2).translate((0, 0, ZF0 + 2)))
    for sx in (1.0, -1.0):                                                 # hip cap columns: 0.6 mm walls round the nut slots, and the outer one's slot was a closed box.
        for x0, x1 in ((XO, XO + COLW), (XE - 11.0, XE - 4.0)):            # Both columns made fatter, both slots cut again (by the screws) open to the lead gap between them
            t = t.union(box(*sorted((sx * x0, sx * x1)), -4.8, 4.8, 0, HC))
        for x in CAPX:
            t = t.cut(zc(sx * x, 0, 1.7, 14, HC + 1))
    for sx in (1, -1):                                                     # lead windows: each hip servo's tail stood 0.3 mm from a closed 3 mm wall
        for sy in (1, -1):
            t = t.cut(box(sx * XH - X.LEAD_W / 2, sx * XH + X.LEAD_W / 2, *sorted((sy * (sk.YIN - cc.c - 3.1), sy * (sk.YIN - cc.c + 0.1))), HC / 2 - X.LEAD_H / 2, HC / 2 + X.LEAD_H / 2))
    for sx in (1, -1):                                                     # from that gap to the boards: under the inner cap column (now a bracket on the wall),
        X_ = lambda a, e: sorted((sx * a, sx * e))                         # through the well's end wall, down a groove in its face to the space under the basket
        t = t.cut(box(*X_(XI - 0.1, XO + COLW + 0.1), -LEADWAY[0], LEADWAY[0], 0.3, LEADWAY[1]))
        t = t.cut(box(*X_(XI - 0.1, XI + LEADWAY[2]), -LEADWAY[0], LEADWAY[0], ZF0 + 2.0, LEADWAY[1]))
    return t


def hipcap(sx):
    p = g.hipcap(sx)
    a, e = sorted((sx * LEAD_SLOT[0], sx * LEAD_SLOT[1]))
    return p.cut(rbox(a, e, -LEAD_SLOT[2], LEAD_SLOT[2], DZ0 - 1, DZ1 + 1, 2.0))


def cover(left):                     # no dock on either cover now: the right one is the mirror image of the left
    p = g.cover(False)
    # the concept's 3.5 mm fillet ran along BOTH top edges of the 1.6 mm roof: the inner one came out as a knife edge, the outer corner 1.1 mm thick
    p = p.union(box(-g.PODX + 1.0, g.PODX - 1.0, g.YWI, g.YWI + 4.0, g.PT, g.RT))
    p = p.union(box(-g.PODX + 2.0, g.PODX - 2.0, g.HWO - g.COVT - 1.3, g.HWO - g.COVT + 0.1, g.PT - 1.3, g.PT + 0.1))
    for sx in (1, -1):                                                     # square ends on the roof: the concept's fillet ran round the ends too and thinned the roof to nothing over the tub's end walls
        p = p.union(rbox(*sorted((sx * (g.PODX - 3.6), sx * g.PODX)), g.YWI, g.HWO, g.PT, g.RT, 1.0))
    for x, z in g.SCX:                                                     # fatter bosses round the sunk heads, kept off the pod's end walls
        p = p.union(yc(x, z, COVER_BOSS, g.YB1, g.HWO - 0.5).intersect(box(-g.PODX + 1.9, g.PODX - 1.9, 0, g.HWO, g.ZF0, g.PT)))
    return p if left else p.mirror("XZ")


def handle():
    h = g.handle()
    y1 = g.HYC - g.WT - 0.4
    for sy in (1, -1):
        h = h.union(yc(0, PIV, EYE_R, *sorted((sy * (y1 - g.BHT), sy * y1))))
    return h.cut(yc(0, PIV, 1.7, -g.HYC, g.HYC))


def basket():                        # as the concept's, without the notch its collar had for the dock's mast
    k = g.low_wire_solid(0, g.ZB, g.RIM).union(g.collar(0, g.ZC0, g.RIM)).cut(g.cavity(g.RIM + 1))
    for y in (-6.0, 0.0, 6.0):                                             # slots in the two ends, between the hip stacks
        k = k.cut(rbox(-g.HXB - 2, g.HXB + 2, y - 1.6, y + 1.6, DZ1 + 5, g.RIM - 9, 1.5, "|X"))
    for sy in (1, -1):
        k = k.union(yc(0, PIV, EAR_R, *sorted((sy * (g.HYC - g.WT), sy * g.HYC))))
    return k.cut(yc(0, PIV, 1.7, -g.HYC - 1, g.HYC + 1))


# ================================================================ claw-held tools and the nose dock (ported from boards_on_edge_xl330)
def frust(h0, h1, z0, z1):           # square frustum, half widths h0 at z0, h1 at z1
    return cq.Workplane("XY").workplane(offset=z0).rect(2 * h0, 2 * h0).workplane(offset=z1 - z0).rect(2 * h1, 2 * h1).loft()


def tool_base(G):
    M = d.Rd(PHG)
    qa, qb = (mv(M, np.array([[XMS, 0, z]]))[0] for z in (ZH1, ZH0))
    poly = [(XMS, ZH1), (XMS, ZH0), (qb[0], qb[2]), (qa[0], qa[2])]
    p = d.ext(poly, -13.5, YJAW)                                           # wedge in the jaw: wider at the bottom, so a shut claw cannot drop it
    for n in ("finger", "tpu_fpad"):                                       # exact seat for the shut finger and the thumb's pad
        p = p.cut(K.tf(G[n], M))
    p = p.cut(G["tpu_shoe"]).cut(G["cshin"])
    p = p.union(box(XC - CT - 0.5, XARM, YEXT, -13.4, ZA0, ZA1))           # arm beside the claw, back to the taper
    t = K.tf(frust(CT + 2.0 * TAN, CT - CONE * TAN, ZA1 - 2.0, ZA1 + CONE).translate((XC, YT_, 0)), M_LEAN)
    p = p.union(t.intersect(box(-200, 200, -200, 200, ZA1 - 0.01, 200)))    # leaning taper, standing on the arm
    return p.cut(K.tf(zc(XC, YT_, 3.1, ZA1 + CONE - MAGT, ZA1 + CONE + 1), M_LEAN))      # magnet pocket in its top


def socket_cut():                    # shin frame
    k = frust(CT + SLK + 3.0 * TAN, CT + SLK - (CONE + 0.5) * TAN, ZA1 - 3.0, ZA1 + CONE + 0.5).translate((XC, YT_, 0))   # starts 3 mm below the mouth: leaning, its lower end must stay under the block's face
    return K.tf(k.union(zc(XC, YT_, 3.1, ZA1 + CONE + 0.4, ZA1 + CONE + 0.5 + MAGT)), M_LEAN)


SOCK = mv(M_S, np.array([[XC, YT_, ZA1]]))[0]                              # left socket's mouth, chassis
BLK_E = CT + SLK + TAN + 2.2
def dock():                          # chassis frame: slides down the nose rail onto its stop, the one M3 from the front
    blk = K.tf(box(XC - BLK_E, XC + BLK_E + 2.0, YT_ - BLK_E, YT_ + BLK_E, ZA1 + 0.3, ZA1 + CONE + 0.5 + MAGT + 2.1), M_S)   # socket block, leaning with the shin
    a, e = K.bb(blk)
    z0, z1 = a[2], a[2] + 12.0                                              # the bar's underside at the blocks' lowest edge: no lip below it
    k = rbox(NX + 0.2, NX + 11.5, -11, 11, RZ0, RZ1, 2.0).union(box(NX + 4.5, a[0] + 8.0, -11, 11, z0, max(z1, RZ0 + 3.0)))      # saddle, bridge
    k = k.union(box(a[0] - 2.0, a[0] + 8.0, -e[1] + 1.0, e[1] - 1.0, z0, z1)).union(blk).union(blk.mirror("XZ"))             # cross bar, the two blocks
    lim = CT + SLK + TAN + 1.8
    trim = box(-90, 90, YT_ + lim, 90, -110, 30).union(box(XC + lim, 90, -90, 90, -110, 30))    # the claw's side and the tools' working ends: nothing of the dock beyond these two faces
    trim = K.tf(trim.union(box(XC - BLK_E - 0.5, 90, -90, 90, -110, ZA1 + 0.3)), M_S)           # nor below the plane of the tool's arm
    trim = trim.intersect(box(-300, 300, 0, 300, -300, 300))                # each claw's faces on its own half only
    k = k.cut(trim).cut(trim.mirror("XZ"))
    k = k.cut(K.tf(socket_cut(), M_S)).cut(K.tf(socket_cut(), M_S).mirror("XZ"))
    k = k.cut(cc.slot_x(NX, 0, 0, RZ1 + 1))
    return k.cut(xc(0, ZL_NOSE, 1.7, NX, NX + 13)).cut(xc(0, ZL_NOSE, 3.2, NX + 9.0, NX + 13))


def q_of(s_):                        # leg pose with the tool s_ mm back along its arc from the seat: the knee turns, the ankle keeps the shin's direction
    al = AL_S - math.degrees(s_ / sk.FEM)
    return (TH_D, al, PSI_S - (AL_S - al), PHG)


LEGTOOLS = dict(duster=("duster", "duster_soft"), mop_leg=("mop_leg", "mop_leg_pad"))         # claw-held: printed part, bought soft part
NOSE = dict(gripper_chassis=("grip_body", "grip_finger", "grip_servo"), scoop=("scoop",), mop_chassis=("mop_chassis", "mop_pad"))   # one at a time on the nose rail
docked = lambda left, right: tuple(n + "@L" for n in LEGTOOLS[left]) + tuple(n + "@R" for n in LEGTOOLS[right])
DOCKSET = ("dock",) + docked("duster", "mop_leg")
CORE = ("tub", "cap_f", "cap_r", "cover", "cover2", "board", "board2", "parts", "parts2", "basket", "handle", "scr_chassis", "scr_caps", "scr_boards", "scr_basket", "scr_nose")
BODY = CORE + DOCKSET
HOLD = dict(FL=LEGTOOLS["duster"], FR=LEGTOOLS["mop_leg"])                 # tools carried in the claws
HOLD_Q = (WALK[0], WALK[1], WALK[2], PHG)


def build():
    G, S = X.build_leg()
    S.update(chassis=scr_chassis(), caps=scr_caps(), boards=scr_boards(), basket=scr_basket(), nose=scr_nose())
    G.update(tub=tub(), cap_f=hipcap(1.0), cap_r=hipcap(-1.0), cover=cover(True), cover2=cover(False), basket=basket(), handle=handle(),
             board=g.board(), parts=g.parts())
    G["board2"], G["parts2"] = G["board"].mirror("XZ"), G["parts"].mirror("XZ")
    for k in ("chassis", "caps", "boards", "nose"):
        K.apply_screws(G, S[k])
    for k in ("chassis", "caps", "boards", "basket", "nose"):
        G["scr_" + k] = K.screw_solid(S[k])
    base = tool_base(G)
    G.update(dock=dock(), duster=T6.duster(base, TL), duster_soft=T6.duster_soft(TL), mop_leg=T6.mop_leg(base, TL), mop_leg_pad=T6.mop_leg_pad(TL),
             grip_body=T6.gripper_body(G6), grip_finger=T6.gripper_finger(G6), grip_servo=T6.gripper_servo(G6), grip_lead=T6.gripper_lead(G6),
             scoop=T6.scoop(G6), mop_chassis=T6.mop_chassis(G6), mop_pad=T6.mop_chassis_pad(G6), brick=r4.brick())
    G["mop_leg_R0"] = G["mop_leg"].mirror("XZ")                           # as exported: the right-hand part
    for n in sum(LEGTOOLS.values(), ()):                                   # parked in the left / right socket, chassis frame
        G[n + "@L"] = K.tf(G[n], M_S)
        G[n + "@R"] = G[n + "@L"].mirror("XZ")
    return G, S


TOOLFILES = ("dock", "duster_L", "mop_leg_R", "gripper_chassis_body", "gripper_chassis_finger", "scoop", "mop_chassis")
PARTS = [
    ("tub", 1, "nylon", "chassis: four hip pockets, basket well, the two side pods' floors and inner walls, nose with the tool rail", "as it stands, belly on the bed", (), None, "tub"),
    ("hipcap_front", 1, "nylon", "front hip cap: clamps two hip servos, lead slot", "flat", (), None, "cap_f"),
    ("hipcap_rear", 1, "nylon", "rear hip cap", "flat", (), None, "cap_r"),
    ("cover_L", 1, "nylon", "left pod cover", "outer face on the bed", (("x", -90),), None, "cover"),
    ("cover_R", 1, "nylon", "right pod cover (mirror image of the left)", "outer face on the bed", (("x", 90),), None, "cover2"),
    ("basket", 1, "nylon", "TOOL basket: sunken lift-out basket with its collar over the pods", "floor on the bed, supports under the collar", (), None, "basket"),
    ("handle", 1, "nylon", "basket bail on two M3 pivots", "flat", (), None, "handle"),
    ("coxa", 4, "nylon", "hip bracket with the knee servo's cradle (all four legs)", "on one side", (("x", 90),), None, "coxa"),
    ("link", 4, "nylon", "thigh (all four legs)", "on one side plate", (("x", 90),), None, "link"),
    ("shin", 2, "nylon", "rear shin with the tool rail", "on one fork plate", (("x", 90),), None, "shin"),
    ("cshin", 2, "nylon", "TOOL gripper_leg: claw shin: fork, claw servo housing, thumb, cheek, tool rail", "cap side down, supports in the pocket", (("x", -90),), "LR", "cshin"),
    ("cap", 2, "nylon", "gripper_leg: closes the claw servo's pocket; four prongs hold the servo's ears", "outer face down, prongs up", (("x", -90),), "LR", "cap"),
    ("finger", 2, "nylon", "gripper_leg: moving jaw on the claw servo's horn", "on the jaw's side face, journal up", (("x", 90),), "LR", "finger"),
    ("tpu_shoe", 2, "TPU", "sole and thumb pad, pushed onto the thumb", "on its side", (("x", 90),), None, "tpu_shoe"),
    ("tpu_fpad", 2, "TPU", "finger pad, glued into the finger's recess", "flat", (("y", 90),), None, "tpu_fpad"),
    ("tpu_boot", 2, "TPU", "rear foot tip, pushed on", "open end up", (), None, "tpu_boot"),
    ("dock", 1, "nylon", "tool dock for the nose rail: two tapered sockets, mouth down; parks the duster and the leg mop", "upside down (socket mouths up)", (("x", 180),), None, "dock"),
    ("duster_L", 1, "nylon", "TOOL duster, for the LEFT claw: wedge handle, taper, slotted tongue for a strip of microfibre", "on its side (tongue flat)", (("x", 90),), None, "duster"),
    ("mop_leg_R", 1, "nylon", "TOOL mop_leg, for the RIGHT claw: wedge handle, taper, pad plate", "pad plate on the bed", (), None, "mop_leg_R0"),
    ("gripper_chassis_body", 1, "nylon", "TOOL gripper_chassis: saddle for the nose rail, mount plate for the micro servo, fixed jaw, lead clip", "upside down (saddle top on the bed)", (("x", 180),), None, "grip_body"),
    ("gripper_chassis_finger", 1, "nylon", "TOOL gripper_chassis: moving jaw on the micro servo's horn", "horn recess up", (), None, "grip_finger"),
    ("scoop", 1, "nylon", "TOOL scoop: dustpan for the nose rail", "as it stands, floor on the bed", (), None, "scoop"),
    ("mop_chassis", 1, "nylon", "TOOL mop_chassis: pad plate for the nose rail (hook-and-loop pad underneath)", "as it stands, plate on the bed", (), None, "mop_chassis"),
]


def files_of(n, q, hand):
    return [(f"{n}_L", q // 2), (f"{n}_R", q // 2)] if hand else [(n, q)]


def robot(G, body, poses=None, held=None):
    """Whole robot in the chassis frame. poses: leg -> (theta, alpha, psi, phi) for a front leg; held: leg -> solids that claw holds."""
    poses, held = poses or {}, held or {}
    P = {n: G[n] for n in body}
    for leg in ("FL", "FR"):
        P.update(X.place_leg(G, leg, poses.get(leg, WALK), X.CLAW, {"shin": held[leg]} if leg in held else None))
    for leg in ("RL", "RR"):
        P.update(X.place_leg(G, leg, poses.get(leg, REAR), X.STOCK))
    return P


def names(h):
    return sorted({f"{a} / {b} ({v})" for a, b, v in h})


def main():
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 0
    G, S = build()
    log(f"built {len(G)} solids in {time.time() - T0:.0f} s")
    import pickle
    CACHE = os.path.join(TMP, "be6_numbers.pkl")
    if "pic" in sys.argv:                # "pic <samples>": redraw assembly.png from the last full run's numbers; no checks, no files
        num, R6, nfiles, pieces = pickle.load(open(CACHE, "rb"))
        picture(G, robot(G, BODY), num, R6, nfiles, pieces, int(sys.argv[-1]))
        return log("assembly.png written (picture only)")
    fails = []
    def verdict(label, bad):
        if bad:
            fails.append(label)
        log(f"{label}: {'clear' if not bad else bad[:6]}")
        return not bad
    for f in os.listdir(OUT) if os.path.isdir(OUT) else []:
        if f.endswith(".step"):
            os.remove(os.path.join(OUT, f))
    rows, bad_step, grams, pieces, nfiles, wall = [], [], {}, 0, 0, []
    for n, q, mat, what, orient, rot, hand, key in PARTS:
        lim = 1.2 if n.startswith("tpu_") else 1.6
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
            if min(size) < 2.0 - 1e-6 or max(size) < 10.0:
                log(f"  {fn}: smaller than 2 x 2 x 10 mm ({size})")
                if n in TOOLFILES:
                    fails.append(f"{fn}: smaller than 2 x 2 x 10")
            rows.append((fn + ".step", k, mat, what + (" (left)" if hand and fn.endswith("_L") else " (right, mirror image)" if hand and fn.endswith("_R") else ""), orient,
                         f"{size[0]:.0f} x {size[1]:.0f} x {size[2]:.0f}", f"{gm:.1f}"))
    log(f"STEP: {nfiles} files, {pieces} pieces; failed re-import check: {bad_step or 'none'}")
    for n, lim, w in wall:
        log(f"  wall {n:22s} thinnest {w['wall']:5.2f} at {w['at']}, under {lim}: {100 * (w['under16'] if lim == 1.6 else w['under12']):.1f} %; wedges {100 * w['wedge']:.1f} %")
        if n in TOOLFILES and w["wall"] < 1.58:
            fails.append(f"{n}: wall {w['wall']:.2f}")
    if "thin" in sys.argv:
        for n in sys.argv[sys.argv.index("thin") + 1:]:
            for sd in range(2, 8):
                w = K.wall_probe(G[n], seed=sd)
                log("   thin", n, round(w["wall"], 2), w["at"])
    # ---- whole robot, drawn stance, dock on the nose with the duster and the leg mop parked
    P = robot(G, BODY)
    PB = K.boxed(P)
    stance = names(K.self_hits(PB, X.ALLOW))
    verdict(f"stance, dock on, duster and leg mop parked: {len(P)} solids, every one against every other", stance)
    ext = lambda Q: (np.min([K.bb(v)[0] for v in Q.values()], axis=0), np.max([K.bb(v)[1] for v in Q.values()], axis=0))
    lo, hi = ext(P)
    lo0, hi0 = ext({n: v for n, v in P.items() if n not in DOCKSET})
    # ---- insertions
    H = Tr(XH, YH, 0) @ Rz(90.0)
    ch = {n: K.tf(G[n], np.linalg.inv(H)) for n in ("tub", "cap_f", "cover")}
    ins = X.leg_insertions(G, ch)
    hipsol = K.tf(G["hip"].union(G["horn_hip"]), H)
    ins.insert(0, ("hip servo with its discs lowered into its pocket in the tub", "-z", 45, K.insertion(hipsol, {"tub": G["tub"]}, (0, 0, -1), 45)))
    hips = {n: P[n] for n in P if n.endswith(":hip") or n.endswith(":horn_hip")}
    ins.append(("front hip cap lowered onto the tub over the two hip servos", "-z", 20, K.insertion(G["cap_f"], dict(hips, tub=G["tub"]), (0, 0, -1), 20)))
    ins.append(("left board pushed sideways onto its stand-offs", "-y", 15, K.insertion(G["board"].union(G["parts"]), {"tub": G["tub"]}, (0, -1, 0), 15)))
    ins.append(("left cover pushed sideways over board and pod", "-y", 25, K.insertion(G["cover"], {n: G[n] for n in ("tub", "board", "parts", "cap_f", "cap_r")}, (0, -1, 0), 25)))
    legs = {n: v for n, v in P.items() if ":" in n}
    around = dict(legs, **{n: G[n] for n in ("tub", "cap_f", "cap_r", "cover", "cover2", "scr_caps", "scr_boards") + DOCKSET})
    bk = G["basket"].union(G["handle"])
    ins.append(("basket with its handle lowered into the well, dock on the nose and both tools parked (and lifted out)", "-z", 90, K.insertion(bk, around, (0, 0, -1), 90, steps=15)))
    ins.append(("dock slid down the nose rail", "-z", 40, K.insertion(G["dock"], {"tub": G["tub"], "cap_f": G["cap_f"]}, (0, 0, -1), 40)))
    for nt, nm in NOSE.items():
        part = G[nm[0]]
        for n in nm[1:]:
            part = part.union(G[n]) if n != "mop_pad" else part
        ins.append((f"{nt} slid down the nose rail", "-z", 40, K.insertion(part, {"tub": G["tub"], "cap_f": G["cap_f"]}, (0, 0, -1), 40)))
    ins.append(("gripper_chassis: micro servo pushed up into the mount plate's window", "+z", 30, K.insertion(G["grip_servo"], {"grip_body": G["grip_body"]}, (0, 0, 1), 30)))
    ins.append(("gripper_chassis: moving jaw pushed up onto the horn", "+z", 8, K.insertion(G["grip_finger"], {n: G[n] for n in ("grip_body", "grip_servo")}, (0, 0, 1), 8)))
    for r in ins:
        log(f"  insert: {r[0]} ({r[1]}, {r[2]} mm): {'free' if not r[3] else 'BLOCKED by ' + str(r[3][:3])}")
    # ---- dock: seated, insertion path, carried away, release; each tool in the LEFT claw with the other parked on the right
    R6 = {}
    path, worst = [], 9.0
    for dz in [float(v) for v in range(1, int(CONE) + 1)] + [CONE + 1.0]:
        dl_ = dz / sk.FEM
        ax, drift = sk.FEM * math.sin(dl_), sk.FEM * (1 - math.cos(dl_))  # along the socket's axis, and sideways off it
        gap = SLK + min(ax, CONE + 0.5) * TAN
        worst = min(worst, gap - abs(drift))
        path.append((dz, q_of(dz)[1], drift, gap))
    R6["path"], R6["path_margin"], R6["dock_ok"] = path, worst, {}
    claw = lambda q, tl=None: K.boxed(X.place_leg(G, "FL", q, X.CLAW, {"shin": tl} if tl else None))
    for tool, other in (("duster", "mop_leg"), ("mop_leg", "duster")):
        tl = LEGTOOLS[tool]
        mine = tuple(n + "@L" for n in tl)
        bodyx = CORE + ("dock",) + docked(tool, other)
        Px = P if tool == "duster" else robot(G, bodyx)
        ok = True
        if tool != "duster":
            ok &= verdict(f"dock: standing with the {tool} parked on the left and the {other} on the right (the mirror image of the drawn robot), whole robot", names(K.self_hits(K.boxed(Px), X.ALLOW)))
        ok &= verdict(f"dock, {tool}: claw shut on the seated tool (hip {TH_D:+.0f}, thigh {AL_S:+.0f}, ankle {PSI_S:.0f}: shin leaning out {TILT:.0f} deg; finger {PHG:.0f} deg), whole robot",
                      names(K.self_hits(K.boxed(robot(G, tuple(n for n in bodyx if n not in mine), dict(FL=SEAT_Q), dict(FL=tl))), X.ALLOW)))
        restb = K.boxed({n: w for n, w in Px.items() if not n.startswith("FL:") and n not in mine})
        bad = []
        for dz, al, drift, gap in path:
            bad += [f"{a}/{b_} at {dz:.0f} mm" for a, b_, v in K.hits(claw(q_of(dz), tl), restb, X.ALLOW)]
        ok &= verdict(f"dock, {tool}: insertion path, tool in the claw {CONE + 1:.1f} mm back along its arc up to 1 mm (1 mm steps), against dock, {other}, chassis and the other legs", bad)
        q0 = q_of(CONE + 1.0)
        away = [f"{a}/{b_} at hip {th}" for th in range(int(TH_D), int(TH_D) + 50, 3) for a, b_, v in K.hits(claw((float(th),) + q0[1:], tl), restb, X.ALLOW)]
        low_pt = min(K.bb(v[0])[0][2] for v in claw(q0, tl).values()) - FLOOR
        R6.setdefault("low", {})[tool] = low_pt
        ok &= verdict(f"dock, {tool}: lowest point of claw and tool at the start of the path {low_pt:.1f} mm above the floor (robot standing as drawn on the other three legs)", [] if low_pt > 1.0 else ["under 1 mm"])
        ok &= verdict(f"dock, {tool}: carried away in the claw, {CONE + 1:.1f} mm back from its seat, hip {TH_D:+.0f} -> {TH_D + 48:+.0f} deg (3 deg steps), against dock, {other}, chassis and the other legs", sorted(set(away)))
        dk = dict(restb, **K.boxed({n: Px[n] for n in mine}))
        rel = []
        for ph in (20.0, 30.0, 45.0):
            rel += [f"{a}/{b_} opening {ph:.0f}" for a, b_, v in K.hits(claw((TH_D, AL_S, PSI_S, ph)), dk, X.ALLOW)]
        for th in range(int(TH_D), int(TH_D) + 34, 3):
            rel += [f"{a}/{b_} at hip {th}" for a, b_, v in K.hits(claw((float(th), AL_S, PSI_S, 45.0)), dk, X.ALLOW)]
        ok &= verdict(f"dock, {tool}: release = finger opens to 45 deg, then the hip alone turns {TH_D:+.0f} -> {TH_D + 33:+.0f} deg (3 deg steps); claw against the parked {tool}, dock, {other}, chassis, other legs", sorted(set(rel)))
        R6["dock_ok"][tool] = ok
    log("    mm back along the arc / thigh deg / sideways off the socket's axis mm / socket clearance per side mm: " + "; ".join(f"{a:.0f} / {al:+.1f} / {dr:+.2f} / {gp:.2f}" for a, al, dr, gp in path))
    log(f"    smallest (clearance - drift) on the path: {worst:.2f} mm" + ("" if worst > 0 else "  DRIFT LARGER THAN THE LEAD-IN"))
    if worst <= 0:
        fails.append("insertion drift")
    R6["tool_floor"] = min(R6["low"].values())
    rth = mv(d.M_shin(AL_S, PSI_S), np.array([[XMS, 0.0, (ZH0 + ZH1) / 2]]))[0][0]            # thumb face at the handle, from the hip axis
    R6["release_deg"] = math.degrees(math.asin((YJAW + d.JW + 1.0) / rth))
    R6["duster_reach"] = TL.XR + T6.SOFT_D - max(K.bb(G[n])[1][0] for n in ("tpu_shoe", "finger", "tpu_fpad"))
    log(f"    the jaw is past the handle's end after {R6['release_deg']:.0f} deg of hip; duster reaches {R6['duster_reach']:.0f} mm beyond the shut claw with its cloth; dock's front {K.bb(G['dock'])[1][0] - NX:.0f} mm ahead of the nose")
    # ---- nose tools: one at a time on the rail, dock off; the claws carry the duster and the leg mop
    others = K.boxed({n: v for n, v in P.items() if n.startswith("FR:") or n.startswith("RL:")})
    lock = S["nose"][0]
    R6["nose"] = {}
    for nt, nm in NOSE.items():
        Pn = robot(G, CORE + nm, dict(FL=HOLD_Q, FR=HOLD_Q), HOLD)
        verdict(f"{nt} on the nose rail (dock off), duster in the left claw and leg mop in the right, standing: every solid against every other", names(K.self_hits(K.boxed(Pn), X.ALLOW)))
        Pe = robot(G, CORE + nm)
        verdict(f"driver {nt} lock, M3 x 16 from the front (robot standing)", names(K.hits(K.boxed({"driver": lock.driver()}), K.boxed({n: v for n, v in Pe.items() if not n.startswith("scr_")}), tol=0.5)))
        bn = K.boxed({n: G[n] for n in CORE + nm})
        h = d.sweep(lambda t: X.leg_test(G, bn, others, (t, WALK[1], WALK[2], 0.0), X.CLAW), WALK[0])
        lo_n, hi_n = ext(Pe)
        R6["nose"][nt] = dict(hip=h, size=hi_n - lo_n, front=hi_n[0] - NX)
        log(f"{nt}: front claw leg's hip clear {h[0]:+.0f}..{h[1]:+.0f} deg (stops {h[2][:2]} | {h[3][:2]}); robot {hi_n[0] - lo_n[0]:.0f} mm long with it, its front {hi_n[0] - NX:.0f} mm ahead of the nose")
    verdict("driver dock lock, M3 x 16 from the front (robot standing, tools parked)", names(K.hits(K.boxed({"driver": lock.driver()}), K.boxed({n: v for n, v in P.items() if not n.startswith("scr_")}), tol=0.5)))
    Pg = robot(G, CORE + NOSE["gripper_chassis"], dict(FL=HOLD_Q, FR=HOLD_Q), HOLD)
    Pgb = K.boxed({n: w for n, w in Pg.items() if n != "grip_finger"})
    go = 0.0
    while go < 90.0 and not K.hits(K.boxed({"grip_finger": K.tf(G["grip_finger"], T6.M_grip(G6, go + 10.0))}), Pgb):
        go += 10.0
    bx, by = T6.grip_brick_xy(G6)
    phb = T6.grip_phi_brick()
    R6["grip"] = dict(open=go, gap=T6.grip_gap(go), phb=phb, ahead=bx - NX, bx=bx, by=by)
    log(f"gripper_chassis: moving jaw opens {go:.0f} deg clear of everything (claws holding their tools); jaws {T6.G_GAP:.1f} mm apart when parallel, {T6.grip_gap(go):.0f} mm at the tips when open; "
        f"jaws {T6.G_F0:.0f}..{T6.G_F1:.0f} mm above the floor in the drawn standing stance")
    if T6.grip_gap(go) < 35.0:
        fails.append("gripper_chassis opens less than 35 mm")
    verdict(f"gripper_chassis: shut on a 2x4 brick lying on the floor, long side forward, centre {bx - NX:.0f} mm ahead of the nose (jaw at {phb:+.1f} deg), brick against body, jaw, servo and the rest of the robot",
            names(K.hits(K.boxed({"brick": G["brick"].translate((bx, by, FLOOR))}), dict(Pgb, **K.boxed({"grip_finger": K.tf(G["grip_finger"], T6.M_grip(G6, phb))})))))
    keepg = {"gripper lead (servo end, beside the saddle, clip)": G["grip_lead"],
             "gripper lead (up beside the saddle)": box(NX + 0.3, NX + 6.2, -14.0, -11.05, RZ1 - 4.9, DZ1 + 2.2),
             "gripper lead (over the saddle and the rail's top)": box(NX + 0.3, NX + 6.2, -14.0, -4.5, DZ1 + 0.2, DZ1 + 2.2),
             "gripper lead (over the nose)": box(LEAD_SLOT[1] - 3.0, NX + 0.4, -11.0, -4.5, DZ1 + 0.2, DZ1 + 2.2),
             "gripper lead (into the front hip cap's slot)": box(LEAD_SLOT[1] - 3.0, LEAD_SLOT[1] - 0.2, -11.0, 0.0, DZ1 + 0.2, DZ1 + 2.2)}
    bad = [f"{kn} / {n} ({K.vol(w, kv):.0f} mm3)" for kn, kv in keepg.items() for n, w in Pg.items() if K.vol(w, kv) > 0.5]
    verdict("gripper_chassis lead way: servo end, saddle clip, over the nose, into the front hip cap's lead slot, against every solid (robot standing, claws holding tools)", bad)
    XSg, YSg = T6.grip_xy(G6)
    YCg = YSg - T6.mL / 2 + T6.mOFF
    rods = {f"driver {i}": K.cyl((XSg, YCg + sy * T6.mHOLE / 2, FLOOR + T6.G_EAR1 + T6.G_PLT + 1.9), (0, 0, 1), 1.7, 30.0) for i, sy in enumerate((1, -1))}
    verdict("driver gripper_chassis ear screws, from above (tool on the bench)", names(K.hits(K.boxed(rods), K.boxed({n: G[n] for n in ("grip_body", "grip_servo")}), tol=0.5)))
    dl = math.degrees(math.asin(math.sin(math.radians(sk.A0)) + G6.SC_UP / sk.FEM))
    R6["scoop"] = dict(up=G6.SC_UP, al=dl, mouth=2 * G6.SC_WF - 4.0, deep=G6.SC_L)
    lowq = dict(FL=(WALK[0], dl, 90.0 + dl, 0.0), FR=(WALK[0], dl, 90.0 + dl, 0.0), RL=(REAR[0], dl, 90.0 + dl), RR=(REAR[0], dl, 90.0 + dl))
    verdict(f"scoop: body lowered {G6.SC_UP} mm onto the scoop's floor (thighs {sk.A0:.1f} -> {dl:.1f} deg, shins plumb), whole robot", names(K.self_hits(K.boxed(robot(G, CORE + NOSE["scoop"], lowq)), X.ALLOW)))
    log(f"scoop: underside {G6.SC_UP} mm above the floor in the drawn stance, lip edge 0.6 mm high then a 45 deg ramp; mouth {2 * G6.SC_WF - 4:.0f} mm wide, {G6.SC_L:.0f} mm deep, walls {G6.SC_H:.0f} mm")
    # ---- drivers
    drv = X.leg_drivers(G, S)
    for k in ("chassis", "caps", "boards", "basket"):
        drv += X.driver_report(G, S[k], CORE)
    verdict("driver paths of the leg, chassis, cap, board and basket screws", drv)
    # ---- ranges
    key = f"{sum(round(G[n].val().Volume(), 2) for n in G):.2f}"
    cache = os.path.join(TMP, "ranges.json")
    R = json.load(open(cache)) if os.path.exists(cache) else {}
    if R.get("key") != key:
        bodyb = K.boxed({n: G[n] for n in BODY})
        rearb = K.boxed({n: G[n].mirror("YZ") for n in CORE if n != "scr_nose"})
        log("ranges ...")
        R = X.ranges(G, bodyb, rearb, others, WALK, REAR, log=log)
        R["key"] = key
        json.dump(R, open(cache, "w"), default=float)
    # ---- numbers
    scr, nuts = K.screw_list([(S["coxa"], 4), (S["link"], 4), (S["shin"], 2), (S["claw"], 2), (S["horn"], 2), (S["chassis"], 1), (S["caps"], 1), (S["boards"], 1), (S["basket"], 1), (S["nose"], 1)])
    nscr = sum(scr.values())
    fix_g = sum(v * (0.25 if k.startswith("M2") else 1.0) for k, v in scr.items()) + sum(v * (0.1 if k.startswith("M2") else 0.35) for k, v in nuts.items())
    nyl = sum(gm * k for gm, k, m in grams.values() if m == "nylon")
    tpu = sum(gm * k for gm, k, m in grams.values() if m == "TPU")
    gt = {f: grams[f][0] for f in TOOLFILES}
    core = 12 * X.SERVO_G + 2 * r4.MICRO_G + r4.BOARDS_G + nyl + tpu - sum(gt.values()) + fix_g + LEADS_G
    sole = d.sole_pt(sk.A0, sk.PSI0)
    M_W = d.leg_mats(*WALK)["shin"]
    foot_x = mv(M_W, np.array([[d.SOLE_X, 0.0, -TIB]]))[0][0]
    cxo = lambda n, M=np.eye(4): mv(M, np.array([[G[n].val().Center().x, G[n].val().Center().y, G[n].val().Center().z]]))[0][0]
    ml = g.cavity().val().Volume() / 1000
    bricks = r4.basket_numbers(0, 0, 0, ml)["bricks"]
    leg_g = gt["duster_L"] + gt["mop_leg_R"] + SOFT_G["duster_soft"] + SOFT_G["mop_leg_pad"]
    grp = gt["gripper_chassis_body"] + gt["gripper_chassis_finger"] + r4.MICRO_G + GRIP_FIX_G
    CFG = dict(dock=("dock with duster and leg mop parked", gt["dock"] + leg_g, gt["dock"] * cxo("dock") + leg_g * cxo("duster", M_S)),
               gripper_chassis=("gripper_chassis on the nose, duster and leg mop in the claws", grp + leg_g, grp * cxo("grip_body") + leg_g * cxo("duster", M_W)),
               scoop=("scoop on the nose, duster and leg mop in the claws", gt["scoop"] + leg_g, gt["scoop"] * cxo("scoop") + leg_g * cxo("duster", M_W)),
               mop_chassis=("mop_chassis on the nose, duster and leg mop in the claws", gt["mop_chassis"] + SOFT_G["mop_pad"] + leg_g, (gt["mop_chassis"] + SOFT_G["mop_pad"]) * cxo("mop_chassis") + leg_g * cxo("duster", M_W)))
    cfg = {}
    for cn, (label, ga, gx) in CFG.items():
        m0, m1 = core + ga, core + ga + bricks * BRICK_G
        share = 0.5 + gx / m1 / (2 * foot_x)
        cfg[cn] = dict(label=label, add=ga, empty=m0, full=m1, xcg=gx / m1, share=share, knee=X.torque_knee(m1 / 1000, sole[0]) * 2 * share, knee0=X.torque_knee(m0 / 1000, sole[0]) * 2 * (0.5 + gx / m0 / (2 * foot_x)),
                       ankle=m1 / 1000 / 2 * abs(d.SOLE_X) / 10 * 2 * share)
        log(f"mass, {label}: {m0:.0f} g empty, {m1:.0f} g with {bricks} bricks; centre of mass {gx / m1:+.1f} mm; front foot carries {100 * share:.0f} % of a trot pair; front knee {cfg[cn]['knee']:.2f} kg.cm = {100 * cfg[cn]['knee'] / X.RATED:.0f} % of {X.RATED:.0f}")
    heavy = max(cfg, key=lambda c: cfg[c]["knee"])
    if cfg[heavy]["knee"] > 0.5 * X.RATED:
        fails.append("knee torque over half of stall")
    num = dict(size=(hi0 - lo0).round(0).tolist(), height=float(hi0[2] - FLOOR), top=float(hi[2] - FLOOR), size_tools=(hi - lo).round(0).tolist(), belly=float(ZF0 - FLOOR), core=core, nyl=nyl, tpu=tpu,
               ml=ml, bricks=bricks, rim=float(g.RIM - FLOOR), fix=fix_g, nscr=nscr, cfg=cfg, heavy=heavy, R6=R6, dock_front=float(K.bb(G["dock"])[1][0] - NX))
    log(f"standing {num['size'][0]:.0f} x {num['size'][1]:.0f} x {num['height']:.0f} mm with nothing on the nose, {num['size_tools'][0]:.0f} x {num['size_tools'][1]:.0f} x {num['top']:.0f} with the dock and parked tools; belly {num['belly']:.0f}")
    log(f"core robot {core:.0f} g without any tool: servos {12 * X.SERVO_G + 2 * r4.MICRO_G:.0f}, boards {r4.BOARDS_G:.0f} ASSUMED, {nscr} screws + nuts {fix_g:.0f}, leads {LEADS_G:.0f} ASSUMED, prints the rest; all prints nylon {nyl:.0f}, TPU {tpu:.0f}")
    log(f"basket {ml:.0f} ml, {bricks} bricks; heaviest on the front knees: {cfg[heavy]['label']}")
    hr, kr, ar, fr = R["hip"], R["knee"], R["ankle"], R["finger"]
    log(f"ranges front: hip {hr[0]:+.0f}..{hr[1]:+.0f}, knee {kr[0]:+.0f}..{kr[1]:+.0f}, ankle {ar[0]:+.0f}..{ar[1]:+.0f}, finger {fr[1]:.0f} / own {R['finger_own'][1]:.0f}; stops {hr[2][:1]} {hr[3][:1]} {kr[2][:1]} {kr[3][:1]} {ar[2][:1]} {ar[3][:1]} {fr[3][:1]}")
    log(f"ranges rear: hip {R['hip_rear'][0]:+.0f}..{R['hip_rear'][1]:+.0f}, knee {R['knee_rear'][0]:+.0f}..{R['knee_rear'][1]:+.0f}, ankle {R['ankle_rear'][0]:+.0f}..{R['ankle_rear'][1]:+.0f}")
    ok_all = not bad_step and not fails and not any(r[3] for r in ins)
    log("ALL CHECKS PASSED" if ok_all else f"SOME CHECKS FAILED: {fails} {[r[0] for r in ins if r[3]]} {bad_step}")
    write_parts(rows, scr, nuts, num, R, ins, drv, stance, wall, bad_step, nfiles, pieces, ok_all, fails)
    pickle.dump((num, R6, nfiles, pieces), open(CACHE, "wb"))
    if spp:
        picture(G, P, num, R6, nfiles, pieces, spp)
        log("assembly.png written")
    log(f"done in {time.time() - T0:.0f} s")


BLUE, CLOTH, PAD, GREEN, PINK = "#7fb2e5", "#f4d21f", "#27a3d6", "#8bc34a", "#e667af"
def colour(name):
    n = name.split(":")[-1].split("@")[0]
    C = dict(cover="#e2ded4", cover2="#e2ded4", cover_L="#e2ded4", cover_R="#e2ded4", hipcap_front="#b3aea3", hipcap_rear="#b3aea3", cap_f="#b3aea3", cap_r="#b3aea3", parts="#e8e4d8", parts2="#e8e4d8", board="#1f7a45", board2="#1f7a45",
             dock="#f3b53a", duster=BLUE, duster_L=BLUE, mop_leg=BLUE, mop_leg_R=BLUE, mop_leg_R0=BLUE, mop_chassis=BLUE, duster_soft=CLOTH, mop_leg_pad=PAD, mop_pad=PAD, grip_body=GREEN, gripper_chassis_body=GREEN,
             grip_finger="#d7ecb5", gripper_chassis_finger="#d7ecb5", grip_servo="#2f5fc0", scoop=PINK, brick="#d0170f", brick2="#f5b50f", brick3="#0f45c4")
    return C.get(n) or X.colour(name)


def picture(G, P0, num, R6, nfiles, pieces, spp):
    """Six panels: every tool fitted and named, then every printed file laid flat."""
    FONT = lc.font(21, True)
    up = lambda s: s.translate((0, 0, -FLOOR))
    count = [0]
    def panel(tag, P, cam_d, dist, target, labels):
        files, cols = {}, {}
        for n, s in P.items():
            files[n] = os.path.join(TMP, f"be6_{tag}_{count[0]}.ply")
            count[0] += 1
            K.mesh(lc, files[n], up(s))
            cols[n] = colour(n)
        cam = K.at(target, cam_d, dist)
        p = lc.shot(f"be6_{tag}.png", files, [(n, None) for n in P], cam=cam, target=target, fov=24, colours=cols, floor=0.0, spp=spp)
        pts = []
        for txt, n, top, off in labels:
            a, e = K.bb(P[n])
            c = (a + e) / 2
            if top:
                c[2] = e[2]
            pts.append((txt, c - np.array([0, 0, FLOOR]), off))
        return T6.annotate(p, cam, target, 24, pts, FONT)
    gr, sc = R6["grip"], R6["scoop"]
    Pa = robot(G, BODY, dict(FL=(WALK[0], WALK[1], WALK[2], 40.0)))
    r1 = panel("a", Pa, (0.78, 0.42, 0.50), 1150, (20, 0, 40),
               [("basket", "basket", True, (-40, -150)), ("gripper_leg (left claw, open)", "FL:cshin", False, (200, 90)), ("gripper_leg (right claw)", "FR:cshin", False, (-120, -120)),
                ("duster, parked", "duster_soft@L", False, (-150, 110)), ("mop_leg, parked", "mop_leg_pad@R", False, (120, 90)), ("dock", "dock", True, (190, -10))])
    Pb = robot(G, CORE + ("dock",) + tuple(n + "@R" for n in LEGTOOLS["mop_leg"]), dict(FL=SEAT_Q), dict(FL=LEGTOOLS["duster"]))
    r2 = panel("b", Pb, (0.88, -0.24, 0.40), 720, (SOCK[0] - 6, 8, 22),
               [("duster in the left claw", "FL:duster_soft", False, (150, 130)), ("gripper_leg (left claw)", "FL:cshin", True, (130, -90)), ("dock", "dock", True, (-60, -170)), ("mop_leg, parked", "mop_leg_pad@R", False, (-150, 130))])
    front = (0.80, 0.46, 0.44)
    Pc = robot(G, CORE + NOSE["gripper_chassis"], dict(FL=HOLD_Q, FR=HOLD_Q), HOLD)
    Pc["grip_finger"] = K.tf(G["grip_finger"], T6.M_grip(G6, 35.0))
    Pc["brick"] = G["brick"].translate((gr["bx"], gr["by"], FLOOR))
    r3 = panel("c", Pc, front, 720, (NX + 6, 0, 36),
               [("gripper_chassis", "grip_body", True, (170, -120)), ("its jaws, open 35 deg", "grip_finger", False, (-60, 130)), ("duster in the left claw", "FL:duster_soft", False, (110, 100)),
                ("mop_leg in the right claw", "FR:mop_leg_pad", False, (-40, 120)), ("basket", "basket", True, (-180, -60))])
    Pd = robot(G, CORE + NOSE["scoop"])
    Pd["brick"] = K.tf(G["brick"], Tr(NX + 44, 6, FLOOR + 2.6) @ Rz(25))
    Pd["brick2"] = K.tf(G["brick"], Tr(NX + 92, -14, FLOOR) @ Rz(-35))
    Pd["brick3"] = K.tf(G["brick"], Tr(NX + 34, -20, FLOOR + 2.6) @ Rz(80))
    r4_ = panel("d", Pd, front, 720, (NX + 6, 0, 36),
                [("scoop", "scoop", True, (190, -110)), ("gripper_leg", "FL:cshin", False, (130, 110)), ("gripper_leg", "FR:cshin", False, (-90, -150)), ("basket", "basket", True, (-180, -60))])
    Pe = robot(G, CORE + NOSE["mop_chassis"], dict(FL=HOLD_Q, FR=HOLD_Q), HOLD)
    r5 = panel("e", Pe, front, 720, (NX + 6, 0, 36),
               [("mop_chassis (plate)", "mop_chassis", True, (190, -110)), ("its pad", "mop_pad", False, (60, 120)), ("duster in the left claw", "FL:duster_soft", False, (110, 100)),
                ("mop_leg in the right claw", "FR:mop_leg_pad", False, (-40, 110))])
    flat = [(n, K.turn(G[key], rot)) for n, q, mat, what, orient, rot, hand, key in PARTS]
    laid, (w, dpt) = K.lay_flat(flat, row=520.0)
    dist = max((w + 60) / 0.40, (dpt + 60) / 0.26)
    if dist > 540.0:                                                       # the camera must stay under lc.shot's light panel: a big layout is drawn smaller instead
        k_ = 540.0 / dist
        laid = [(n, cq.Workplane("XY").newObject([s_.val().scale(k_)])) for n, s_ in laid]
        w, dpt, dist = w * k_, dpt * k_, 540.0
    Pf = {n: s_.translate((-w / 2, -dpt / 2, FLOOR)) for n, s_ in laid}
    camf = K.at((0, 0, 0), (-0.12, -0.45, 0.88), dist)
    r6 = panel("f", Pf, (-0.12, -0.45, 0.88), dist, (0, 0, 0), [])
    def lspot(n):
        a_, e_ = K.bb(Pf[n])
        return (a_ + e_) / 2 - np.array([0, 0, FLOOR])
    T6.annotate_rows(r6, camf, (0, 0, 0), 24, [("basket", lspot("basket")), ("gripper_leg: claw shin", lspot("cshin")), ("gripper_leg: finger", lspot("finger")), ("gripper_chassis: body", lspot("gripper_chassis_body")),
                                               ("gripper_chassis: jaw", lspot("gripper_chassis_finger")), ("scoop", lspot("scoop")), ("mop_chassis", lspot("mop_chassis")), ("duster", lspot("duster_L")),
                                               ("mop_leg", lspot("mop_leg_R")), ("dock", lspot("dock"))], FONT)
    cfg = num["cfg"]
    out = os.path.join(OUT, "assembly.png")
    lc.sheet(out, "Boards on edge either side of a sunken basket, LX-16A: the printed set with the six tools",
             [f"Standing {num['size_tools'][0]:.0f} x {num['size_tools'][1]:.0f} x {num['top']:.0f} mm with the dock, {cfg['dock']['empty']:.0f} g without battery. Basket {num['ml']:.0f} ml, {num['bricks']} loose 2x4 bricks. {pieces} printed pieces from {nfiles} files. 12 x LX-16A + 3 micro servos.",
              f"The nose rail takes ONE of: dock, gripper_chassis, scoop, mop_chassis (one M3 each). The dock parks the duster and the leg mop; a claw takes them by itself. Front knee at most {100 * cfg[num['heavy']]['knee'] / X.RATED:.0f} % of stall in a trot. CAD only."],
             [(r1, "1  Dock on the nose: duster and mop_leg parked, claws free (gripper_leg), basket\nThe claws change these two tools by themselves. Nothing stands over the basket now."),
              (r2, f"2  Left claw shut on the duster's wedge handle, duster seated in its socket\nFrom the front; shin leans {TILT:.0f} deg. In: {CONE + 1:.0f} mm by the knee. Out: finger opens, hip turns {R6['release_deg']:.0f} deg."),
              (r3, f"3  gripper_chassis on the nose rail (dock off): takes a 2x4 brick from the floor\nOne micro servo, shaft down; jaws open to {gr['gap']:.0f} mm. The claws carry the duster and the leg mop."),
              (r4_, f"4  scoop on the nose rail: a front claw or the walk pushes things in\nMouth {sc['mouth']:.0f} mm wide, its floor {sc['up']} mm above the ground when standing."),
              (r5, "5  mop_chassis on the nose rail, its pad on the floor; duster and mop_leg in the claws\nPads (hook-and-loop) and the duster's cloth are bought parts, drawn as placeholders."),
              (r6, f"6  Every different printed part once, in its print orientation (quantities in PARTS.md)\n{nfiles} files. Dark parts are TPU. Drawn smaller than the other panels.")],
             [("tub", colour("tub")), ("covers", colour("cover")), ("basket", colour("basket")), ("boards", colour("board")), ("dock", colour("dock")), ("duster / mop_leg / mop plate", BLUE), ("cloth", CLOTH), ("pads", PAD),
              ("gripper_chassis", GREEN), ("scoop", PINK), ("hip bracket", colour("coxa")), ("thigh", colour("link")), ("shin / claw shin", colour("shin")), ("finger", colour("finger")), ("servos", colour("hip")), ("TPU", colour("tpu_shoe"))], cols=2)


def write_parts(rows, scr, nuts, num, R, ins, drv, stance, wall, bad_step, nfiles, pieces, ok_all, fails):
    hr, kr, ar, fr = R["hip"], R["knee"], R["ankle"], R["finger"]
    R6, cfg = num["R6"], num["cfg"]
    gr, sc, nose = R6["grip"], R6["scoop"], R6["nose"]
    hipr = lambda n: f"{nose[n]['hip'][0]:+.0f} to {nose[n]['hip'][1]:+.0f} deg"
    dk = lambda t: "passed" if R6["dock_ok"][t] else "FAILED"
    hv = cfg[num["heavy"]]
    tools = K.md_table(["tool", "files", "where it mounts", "how fitted", "changed by the robot itself?", "what was checked"], [
        ("gripper_leg", "cshin_L/R, finger_L/R, cap_L/R, tpu_shoe, tpu_fpad", "both front legs: the claw IS the shin", "built into the leg; one MG92B-size micro servo each", "always on",
         f"finger opens {R['finger_own'][1]:.0f} deg against its own shin, {fr[1]:.0f} deg in the drawn stance; finger, servo and cap can be put in (insertion list below)"),
        ("gripper_chassis", "gripper_chassis_body, gripper_chassis_finger", "nose rail", "slides down the rail onto its stop, the one M3 x 16 from the front into the nose's nut; one MG92B-size micro servo, shaft down, on its ears (2 x M2 x 10, washers, nuts)",
         "no: fitted by hand", f"jaws open {gr['open']:.0f} deg = {gr['gap']:.0f} mm at the tips (need 35), clear of the robot with tools in the claws; shut on a 2x4 brick lying on the floor {gr['ahead']:.0f} mm ahead of the nose, robot in the drawn standing stance; "
         f"servo and jaw can be put in; lead way empty; lock driver path; front hips still swing {hipr('gripper_chassis')}"),
        ("scoop", "scoop", "nose rail", "as above, the one M3 x 16", "no: fitted by hand",
         f"standing clash-free; floor {sc['up']} mm above the ground when standing, on the ground with the thighs at {sc['al']:.1f} deg instead of {sk.A0:.1f} (clash-checked); front hips swing {hipr('scoop')}, so a front claw can sweep towards the mouth"),
        ("basket", "basket, handle", "the well between the two board pods", "lowered in; its collar lies over the pods", "no (lifted out by its bail by a person)", "lowered in and lifted out 90 mm with the dock on the nose and both tools parked: nothing stands over the mouth now"),
        ("duster", "duster_L (+ a bought strip of microfibre threaded through its three slots)", "LEFT claw: the claw shuts on the wedge handle; parked in the dock's left socket", "claw-held, no latch; magnet pair holds it in the dock",
         f"YES, at the dock: {dk('duster')}", f"seated, insertion path, carried away, release, each against the whole robot with the leg mop parked beside it; with its cloth it reaches {R6['duster_reach']:.0f} mm beyond the shut claw"),
        ("mop_chassis", "mop_chassis (+ bought hook-and-loop pad)", "nose rail", "as the scoop, the one M3 x 16", "no: fitted by hand",
         f"standing clash-free with the pad drawn {T6.SOFT_P:.0f} mm thick, pad on the ground in the drawn stance; front hips swing {hipr('mop_chassis')}"),
        ("mop_leg", "mop_leg_R (+ bought hook-and-loop pad)", "RIGHT claw, wedge handle; parked in the dock's right socket", "claw-held, no latch; magnet pair holds it in the dock",
         f"YES, at the dock: {dk('mop_leg')}", "the same four checks, run on the left side with the duster parked on the right (the mirror image of the robot as drawn)")])
    L = [f"# {NAME}: printed parts for the boards-on-edge robot with the sunken basket, Hiwonder LX-16A servos", "",
         "Written by `_src/boards_on_edge_lx16a/build.py`; every number below was computed by that script. Nothing here has been printed or fitted.",
         f"Checks: **{'all passed' if ok_all else 'NOT all passed: ' + '; '.join(fails + [r[0] for r in ins if r[3]])}**.", "",
         "## Printed parts", "",
         K.md_table(["file", "qty", "material", "what it is", "print orientation", "size mm", "g each"], rows), "",
         f"{nfiles} STEP files, {pieces} printed pieces. Nylon {num['nyl']:.0f} g, TPU {num['tpu']:.0f} g (solid); they are never all on the robot at once, see Tools.",
         "The `tpu_` files are soft TPU (about 95A) and must NOT be ordered in PA12 nylon; tpu_fpad is a 1.5 mm sheet, under the 2 mm minimum of some services (not changed here). Everything else is drawn for nylon.",
         "`_L` / `_R`: the robot's left and right. cshin, cap and finger `_R` are mirror images of `_L`; cover_R is the mirror image of cover_L. coxa, link and shin are the same part left and right. "
         "duster_L and mop_leg_R are exported in the claw's own frame (as held); each exists in one hand only.",
         f"The tub is {rows[0][5]} mm: check the printer's bed.", "",
         "## Tools (set of 2026-12-24: these six and no others)", "", tools, "",
         "**What shares the nose.** There is one nose rail, and the dock, the chassis gripper, the scoop and the chassis mop all need the same floor space ahead of it, which is also where the claws swing in to take or park a tool. "
         "So ONE of the four is fitted at a time, each with the same single M3 x 16. Checked combinations:",
         "- dock on: duster and leg mop parked or in the claws; the robot changes them by itself. No chassis gripper, scoop or chassis mop.",
         "- gripper_chassis, scoop or mop_chassis on (dock off): the claws work as grippers, or carry the duster (left) and the leg mop (right), put into the claws by hand; standing clash-checked with both carried. The robot cannot put them down by itself until the dock is back.", "",
         "Mass and front knee torque by what is fitted (basket full; the nose weight moves the centre of mass forward, so the front foot of a trot pair carries more than half):", "",
         K.md_table(["fitted", "tools add g", "robot g, basket empty", "basket full", "centre of mass mm", "front foot's share", "front knee kg.cm", "of 17 kg.cm stall"],
                    [(c["label"], f"{c['add']:.0f}", f"{c['empty']:.0f}", f"{c['full']:.0f}", f"{c['xcg']:+.1f}", f"{100 * c['share']:.0f} %", f"{c['knee']:.2f}", f"{100 * c['knee'] / X.RATED:.0f} %") for c in cfg.values()]), "",
         f"Robot without any tool: {num['core']:.0f} g. Cloth and pads are taken as {SOFT_G['duster_soft']:.0f}, {SOFT_G['mop_leg_pad']:.0f} and {SOFT_G['mop_pad']:.0f} g, the chassis gripper's screws, horn and lead as {GRIP_FIX_G:.0f} g (ASSUMED).", "",
         "## Screws, nuts and bought parts", "",
         K.md_table(["screw", "qty"], sorted(scr.items())), "", K.md_table(["nut", "qty"], sorted(nuts.items())), "",
         "- the M3 x 16 and its nut in the nose are the lock for whatever is on the nose rail (dock, gripper_chassis, scoop or mop_chassis)",
         "- 1 x MG92B / MG90S micro servo with its single-arm horn and horn screw for gripper_chassis; 2 x M2 x 10 with washers and nuts for its ears (from above through the mount plate, the holes are slots; loose nuts under the ears)",
         "- 4 x disc magnet 6 x 2 mm: one in each dock socket's roof, one in the taper of the duster and of the leg mop, glued, poles to attract (ASSUMED enough to hold a tool)",
         "- microfibre cloth strip, about 25 x 120 mm, for the duster (threaded through the tongue's three slots and wrapped round it; drawn 4 mm thick, ASSUMED)",
         f"- hook-and-loop tape (hook side, self-adhesive) and a microfibre pad cut to size under mop_chassis ({G6.MP_L:.0f} mm long, {2 * G6.MP_WB:.0f} to {2 * G6.MP_WF:.0f} wide) and under mop_leg ({TL.XP - TL.X0:.0f} x {TL.Y1 - TL.Y0:.0f} mm); drawn 4 mm thick, ASSUMED",
         "- a board-to-board cable about 120 mm long (the boards are 80 mm apart, the cable runs under the basket)",
         "- the claw servos' own single-arm horns and horn screws; glue for the TPU pads; about 8 small cable ties", "",
         "## Servos", "",
         "- 12 x Hiwonder LX-16A / HX-20L (4 hips, 4 knees, 4 ankles), one bus: board -> hip -> knee -> ankle on each leg",
         "- 3 x MG92B / MG90S micro servo (one per front claw, one in gripper_chassis), PWM, one 3-wire lead each to the board", "",
         "## Lead ways", "",
         f"- Hip servo: a {X.LEAD_W:.0f} x {X.LEAD_H:.1f} mm window in the 3 mm wall behind its tail opens into the 9 mm gap between the two hip servos of one end. From there under the inner cap column and through the well's end wall "
         f"({2 * LEADWAY[0]:.0f} x {LEADWAY[1] - 0.3:.0f} mm, a plug passes), down a {LEADWAY[2]} mm groove in that wall's face into the 3 mm space under the basket, and through the slots in the well walls at x = +-22 to the boards. "
         "The concept's two floor openings under each end's servos are left as drawn; with the sockets on the tail face they are not used.",
         f"- Knee servo: from the same gap up through the slot in the hip cap ({LEAD_SLOT[1] - LEAD_SLOT[0]:.0f} x {2 * LEAD_SLOT[2]:.0f} mm, on the centre line between the cap's two screws) in a free loop to the notch in the cradle's end wall.",
         f"- Ankle servo: over the knee to the {X.LEAD_W:.0f} x {X.LEAD_H:.1f} mm window in the thigh's cross bar. Claw servo: notch at either end of its pocket, tie slots in the fork plate, then along the bus lead and down the front hip cap's slot.",
         "- gripper_chassis servo: out of its upper end, back beside the saddle, through the clip (a slit in the saddle's right side), up over the nose and down the front hip cap's slot (checked empty with keep-out solids).", "",
         "## Assembly order", "",
         "1. Tub: four hip servos into their pockets, tails inward, two M2 each through the outer walls. Hip leads down into the space under the basket and out through the well-wall slots.",
         "2. Nuts into the tub's four column slots; knee (and claw) leads up through the hip caps' slots; caps on, two countersunk M3 x 12 each.",
         "3. Each side: four M3 nuts into the pockets on the well side of the wall (tape them, or fit the basket to hold them), board onto its stand-offs with the parts outward, plug the leads, cover over it, four M3 x 18 from outside.",
         "4. Legs as in the claw set: hip bracket onto the hip discs BEFORE the knee servo (it covers four screws), knee servo, thigh, ankle servo, shin. Claw on the bench first: horn in the finger, finger in, servo in, horn screw through the journal, cap with two M2 x 8.",
         "5. Basket: handle on two M3 x 12 with nyloc nuts; lower the basket into the well (it holds the eight board nuts in).",
         "6. Dock: glue the magnets in; slide it down the nose rail onto its stop, M3 x 16 from the front; hang the duster in the left socket and the leg mop in the right from below.",
         "7. gripper_chassis, on the bench: micro servo up into the mount plate's window (shaft down), 2 x M2 x 10 with washers from above into nuts held under the ears; horn on the shaft, moving jaw up onto the horn, horn screw from below. Lead into the saddle's clip.",
         "8. To change what is on the nose: undo the M3, lift the dock or tool up off the rail, slide the other one down, M3 back in. Cloth through the duster's slots; hook tape and pads under the two mop plates.", "",
         "## Headline numbers", "",
         f"- Standing size: {num['size'][0]:.0f} x {num['size'][1]:.0f} x {num['height']:.0f} mm with nothing on the nose; {num['size_tools'][0]:.0f} x {num['size_tools'][1]:.0f} x {num['top']:.0f} with the dock and both tools parked; "
         + ", ".join(f"{nose[n]['size'][0]:.0f} mm long with {n}" for n in nose) + f". Belly {num['belly']:.0f} mm.",
         f"- Mass, no battery: {num['core']:.0f} g with nothing on the nose (12 servos {12 * X.SERVO_G:.0f}, 2 micro servos {2 * r4.MICRO_G:.0f}, boards {r4.BOARDS_G:.0f} ASSUMED, {num['nscr']} screws and nuts {num['fix']:.0f}, leads {LEADS_G:.0f} ASSUMED, prints the rest); "
         f"{cfg['dock']['empty']:.0f} g with the dock and its two tools; heaviest on the front knees: {hv['label']}, {hv['empty']:.0f} g.",
         f"- Basket: {num['ml']:.0f} ml, {num['bricks']} LEGO 2x4 bricks loose (volume x 0.45 / 5.73 ml); rim {num['rim']:.0f} mm above the floor; lifts out by its handle.",
         f"- Front knee torque standing in a trot, heaviest combination: {hv['knee0']:.1f} kg.cm, {hv['knee']:.1f} with the basket full ({hv['full']:.0f} g), against 17 kg.cm stall: {'under' if hv['knee'] < 8.5 else 'OVER'} half. Ankle {hv['ankle']:.2f} kg.cm, shin plumb.",
         f"- Clear joint ranges, solids with screws, dock on and tools parked: front (claw) leg hip {hr[0]:+.0f} to {hr[1]:+.0f} deg (drawn {WALK[0]:.0f}), knee {kr[0]:+.0f} to {kr[1]:+.0f}, ankle {ar[0]:+.0f} to {ar[1]:+.0f}; finger opens {R['finger_own'][1]:.0f} deg against its own shin, {fr[1]:.0f} in the drawn stance. "
         f"Rear leg hip {R['hip_rear'][0]:+.0f} to {R['hip_rear'][1]:+.0f}, knee {R['knee_rear'][0]:+.0f} to {R['knee_rear'][1]:+.0f}, ankle {R['ankle_rear'][0]:+.0f} to {R['ankle_rear'][1]:+.0f}.",
         f"- Tool dock: two socket blocks on a bridge from the nose rail, front {num['dock_front']:.0f} mm ahead of the nose, sockets with their mouths down and out. This claw's ankle stops at 82 deg, so its shin cannot hang plumb with the thigh raised: "
         f"a claw docks with the hip at {TH_D:+.0f} deg (toed in), thigh {AL_S:.0f} deg up, ankle at {PSI_S:.0f} deg, shin leaning out {TILT:.0f} deg; the parked tools hang at that slant, and their tapers lean {LEAN:.0f} deg in the tool to suit. "
         f"The tool goes {CONE + 1:.0f} mm into its socket along an arc, by the knee, the ankle keeping the shin's direction; off the socket's axis on that path at most {max(abs(p[2]) for p in R6['path']):.2f} mm, never less than {R6['path_margin']:.2f} mm inside the socket's clearance (10 deg taper, {SLK} mm per side when seated); "
         f"the lowest point of claw and tool stays {R6['tool_floor']:.1f} mm above the floor with the robot standing as drawn. To let go the finger opens and the hip alone turns {R6['release_deg']:.0f} deg; to take a tool the same backwards. No latch: the handle is a wedge, wider at the bottom, between the thumb's pad and the finger's pad.", "",
         "## Changes from the concept drawings", "",
         "- DOCK MOVED (2026-12-24): the concept's mast on the left cover, which parked a tool over the basket's mouth and blocked lifting the basket out, is gone. The dock is now on the nose rail: two socket blocks on a bridge, after the boards_on_edge_xl330 design but slanted, because this claw docks with its shin leaning out (see Headline numbers). "
         "Both covers are plain (mirror images), the basket's collar has no notch for the mast, and the basket lifts out with both tools parked.",
         "- TOOL SET (2026-12-24): rake, wand, sweep blade and its TPU lip are gone; gripper_chassis, scoop, mop_chassis, duster and mop_leg are new (`tools6.py`). The claw-held tools have a wedge handle and a leaning square taper on an arm that runs back under the thigh, instead of the concept's arc tongue.",
         "- Leg and claw: as in claw_basket_lx16a (M2 holes 2.4, sunk heads and 6.4 mm shaft hole in the hip bracket, lead window in the thigh's cross bar, claw servo entry cut, cap with two screws and four prongs in place of ear screws, horn slot and ring journal in the finger, lead notches and tie slots).",
         f"- Tub, lead way: a window in the wall behind each hip servo's tail (it was closed), the inner cap column cut away below {LEADWAY[1]} mm, an opening through the well's end wall and a groove down its face.",
         f"- Tub: board stand-offs 7 -> {2 * STAND_R:.1f} mm (0.2 mm of wall was left round the nut pocket); the outer hip-cap column's nut slot was a closed box, now open to the lead gap; hip case holes 2.4 mm; nose lock hole 1.5 mm deeper.",
         f"- Covers: board screw heads sunk {BOARD_CB} mm (flush), screws M3 x {BOARD_LEN} instead of M3 x 20, whose tip stood 1.4 mm into the basket well.",
         f"- Basket and handle: pivot 0.6 mm higher ({g.RIM - PIV:.1f} under the rim) with an ear on the basket and {EYE_R} mm eyes (1.2 and 1.3 mm of wall were left round the pivot hole); the ears stand {PIV + EAR_R - g.RIM:.1f} mm over the rim. "
         f"Tub: {GUS} mm gussets in the well's corners. Covers: roof edges squared (the fillets left a knife edge and 1.0 mm), bosses {2 * COVER_BOSS:.0f} mm.",
         f"- Hip caps: a {LEAD_SLOT[1] - LEAD_SLOT[0]:.0f} x {2 * LEAD_SLOT[2]:.0f} mm lead slot each.", "",
         "## Assumed, checked, not checked", "",
         "ASSUMED (parameters at the top of `lxleg.py`, geo.py and `tools6.py`): all LX-16A details but its three catalogue sizes (case height, shaft offset, discs, every screw hole, sockets on the tail face); micro servo tower, spline and horn sizes, and where its lead leaves the case; "
         "12 mm of room on a board's outer face, 3 mm behind; boards 60 g; leads 22 g; a 6 x 2 mm magnet pair holds a tool in its socket; joint accuracy good enough for the 0.15 to 1.9 mm lead-in; cloth and pads 4 mm thick and their weights; a 2x4 brick is 31.8 x 15.8 x 9.6 mm.", "",
         "CHECKED by the script:",
         f"- every STEP re-imported: one valid solid, volume as exported ({nfiles} files): {'all good' if not bad_step else bad_step}",
         f"- whole robot in the drawn stance with the dock on and both tools parked, every solid against every other (prints, servos, discs, boards with placeholder parts, screws, nuts, cloth and pads): {'no clash' if not stance else stance}",
         "- the same with gripper_chassis, scoop and mop_chassis in turn on the rail and the duster and leg mop held in the claws; the lock's driver path and the front hip's clear swing with each; the chassis gripper's opening, its grip on a brick on the floor, its lead way and ear screws; the robot lowered onto the scoop",
         "- dock, for the duster and for the leg mop (each tried in the left claw with the other parked on the right): claw shut on the seated tool; insertion path in 1 mm steps; carried away below the dock by 48 deg of hip; release (finger opening, then 33 deg of hip in 3 deg steps); the tool's lowest point above the floor",
         f"- driver path (30 mm straight behind every screw head) against the parts fitted before it: {'all clear' if not drv else drv}",
         "- insertion paths, solids moved along the path in steps:"]
    L += [f"  - {r[0]} ({r[1]}, {r[2]} mm): {'free' if not r[3] else 'BLOCKED: ' + str(r[3][:3])}" for r in ins]
    L += [f"- joint ranges: 5 deg steps refined to 1 deg; stops: hip {hr[2][:1]} / {hr[3][:1]}, knee {kr[2][:1]} / {kr[3][:1]}, ankle {ar[2][:1]} / {ar[3][:1]}, finger {fr[3][:1]}",
          "- wall probe (2500 rays per part; a wall is where the ray leaves by a face within 35 deg of parallel; limit 1.6 mm, 1.2 for TPU):"]
    L += [f"  - {n}: thinnest wall {w['wall']:.2f} mm at {w['at']}, {100 * (w['under16'] if lim == 1.6 else w['under12']):.1f} % of the surface under {lim}; wedge readings near sharp outside edges {100 * w['wedge']:.1f} %" for n, lim, w in wall]
    L += ["", "NOT checked: print warping and supports; strength (the dock is a long cantilever on one M3 and the rail); the fit of real servos; lead lengths and snagging; the concept's pick-to-basket path and balance; "
          "both leg tools were checked in the left claw only (the right claw is its mirror image); the other claw's approach while one holds a tool; whether the magnets hold a tool while walking; "
          "how well a 0.7 deg over-shut jaw holds a brick (no pad on the chassis gripper's jaws); whether cloth and pads stay on; walking with a tool held in a claw (its underside is 2 mm below the sole, so that foot cannot be stood on flat); "
          "the scoop and the mop plate dragging on a real floor; the front-foot share in the torque table is a plain lever estimate, not a gait simulation; TPU fits.", ""]
    open(os.path.join(OUT, "PARTS.md"), "w").write("\n".join(L))


if __name__ == "__main__":
    main()
