"""Print set "boards_on_edge_xl330" (2026-12-24): the r4_boards_on_edge concept as a complete set of printable parts for the
Dynamixel XL330 size. Both 100 x 60 mm boards stand on edge in side pods; a lift-out basket sinks between them through the
whole body; the tool dock is a block on the nose rail with two sockets that open DOWNWARD (as r4_sorting_bins), one tool per claw.

TOOL SET of 2026-12-24 (tools6.py): gripper_leg (the two front claws), gripper_chassis, scoop, basket, duster, mop_chassis and mop_leg, and
no others. The nose rail takes ONE of: dock, gripper_chassis, scoop, mop_chassis (each one M3 x 14 into the nose's nut). The dock parks the
duster (left claw) and the leg mop (right claw); with a nose tool on, the claws carry their tools or none.

Built on the shared base `_src/base_xl330/base_xl330.py`: its hip pockets, legs, claws and checks are used as they are (the file is
not edited). The chassis is longer, so this script sets the base's layout names (XH, XO, XI, XE, NX, TOPSCREWS) BEFORE anything
is built; the base's functions read them. Base parts are corrected for thin sections by fixes.py (same file as claw_basket_xl330).

  tub        hip pockets (base), a well for the basket, two side pods with board standoffs and captive nuts, nose with the rail
  hip_cap    x2: clamps two hip servos, two countersunk M3 (takes the place of the base's deck)
  cover      x2: side wall and roof of a pod, spacers that press the board on its standoffs
  basket     liner from 3 mm above the pan to the rim; its flange lies on the two roofs and carries it
  handle     bail with two printed pins sprung into the flange's ears (no screws)
  dock       on the nose rail, one M3; two square tapered sockets, mouth down, a 6 x 2 magnet in each roof (ASSUMED to hold the tool)
  duster_L, mop_leg_R        claw-held: wedge handle (no latch), square taper, magnet; tongue for a cloth strip / pad plate
  gripper_chassis_body, gripper_chassis_finger, mop_chassis   nose rail tools (tools6.py)
  scoop_tray                 nose rail: a plain tray open at both sides; a front leg draws things in over a side lip (scoop3.py)

Frames: chassis X forward, Y left, z = 0 the underside of the hip servos (base). Tools are drawn in the SHIN frame of the front left
leg with the tool seated (hand L); the right one is the mirror image.
Run: SHELL_TMP=<temp> uv run -q --with cadquery --with mitsuba --with numpy --with scipy --with pillow python boards_on_edge_xl330.py [check | <samples>]"""
import sys, os, math, time
import numpy as np
import cadquery as cq
HERE = os.path.dirname(os.path.abspath(__file__))
SETS = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(SETS, "_src", "base_xl330"))
sys.path.insert(0, os.path.join(os.path.dirname(SETS), "variants_2026-12-22"))
sys.path.insert(0, HERE)
import base_xl330 as b
import r4_common as r4
from base_xl330 import box, rbox, zc, yc, xc, Tr, Rz, Ry_up, mv, tf, slot_x, dovetail_x, RAIL_D, RAIL_F
lc = b.lc
NAME, PRE = "boards_on_edge_xl330", "bex"
OUT = os.path.join(SETS, NAME)
T0 = time.time()
log = lambda *a: print(*a, flush=True)

# ================================================================= layout (chassis frame)
BL, BH, BT_ = 100.0, 60.0, 1.6       # board: long edge along the robot, short edge upright
RSW = 26.5                           # nothing 27 mm or more above the hip servos' underside may stand inside this radius of a hip axis (cradle sweeps 24.8)
PODW = 2.0                           # pod end walls
PODX = BL / 2 + 0.6 + PODW           # half length of a pod
XH = float(math.ceil(PODX + RSW))    # hip axes move out from 64.8 to here, so that a 60 mm tall board passes between the cradles' circles
XO = XH - b.c - b.W / 2              # well-side face of a hip pocket
XI = XO - 3.0                        # inner face of the well's end wall
XE = XH + b.W / 2 + b.c + 3.0
NX = XE + 7.0
b.XH, b.XO, b.XI, b.XE, b.NX = XH, XO, XI, XE, NX                         # the base's functions read these
CAPSCREWS = [(sx * x, 0.0) for sx in (1, -1) for x in (XE - 6.5, XO + 3.5)]
b.TOPSCREWS = CAPSCREWS
import fixes                         # after the layout is set (sets b.JOUR)
import kit
import tools6 as T6
import scoop3 as S3
from scipy.optimize import fsolve
import elec as EL
from types import SimpleNamespace as NS
YH, YG, YIN, HC, DZ0, DZ1, NUTZ = b.YH, b.YG, b.YIN, b.HC, b.DZ0, b.DZ1, b.NUTZ
ZF0, FLR = -17.0, 2.0                # belly pan under well and pods: 4 mm lower than the base's
BZ0 = ZF0 + FLR + 3.0                # lower edge of the boards: 3 mm for a lead to pass under
HWO = 48.6                           # outer face of the side covers (0.6 further out than before: 12 mm for the main board's parts)
COVT, COMP, STAND, WALLT = 2.0, 12.0, 3.0, 2.0   # cover; room (brief of 2026-12-24: 12 mm on the main board's top face, 3 mm under it)   was: ASSUMED room for the tallest part or plug on a board's outer face; behind the board; well wall
YB1 = HWO - COVT - COMP              # board: outer face
YB0 = YB1 - BT_
YWO = YB0 - STAND                    # well wall: outer face, inner face
YWI = YWO - WALLT
PT = BZ0 + BH + 0.7                  # pod walls end here
RT = PT + 2.0                        # top of the covers' roofs
SCX = [(sx * 46.0, z) for sx in (1, -1) for z in (BZ0 + 4.0, BZ0 + 56.0)]   # board holes, 92 x 52
NUT_AF, NUT_T = 5.7, 2.4
# ---- basket (liner) ----
WT = 2.0
HXB, HYB = XI - 4.45, YWI - 0.45     # lower part, outside: 4 mm lead duct at each end, 0.45 to the well walls
ZB = ZF0 + FLR + 3.0                 # its underside: 3 mm lead space over the pan
ZC0 = RT + 0.05                      # flange underside: lies on the roofs
ZC1 = ZC0 + 2.0
RIM = ZC1 + 3.0
HXC, HYC = PODX - 0.4, HWO
BAR_W, BAR_H, PIN_R, BAILX = 4.5, 4.0, 2.0, 48.0
PIVZ = ZC1 + 0.3 + BAR_H / 2
EAR_R = PIN_R + 0.2 + 1.7
# ---- dock and tools ----
TH_D, AL_S = -4.0, 8.0               # hip and thigh angle with a tool seated (shin plumb); toed in, so that the docked tools hang inside the walking claws' sweep
FOOT_UP, HIP_IN, SWEEP_LIM, RL_PREP, LEG_OUT_G, FLR_B, FOOT_XMAX = 3.5, -5.0, (-29.0, 20.0), 80.0, 45.0, 11.6, 11.0   # leg sweep: sole above the floor; hip no further in than this; thigh and shin angle floors; rear hip while a front foot is up; ASSUMED grams moving with the foot; top of a brick on the tray's floor; the foot goes no further ahead of the tray's middle than this (reach)
PHG = 15.0                           # finger angle on a tool's handle
CONE, TAN, SLK, CT = 9.5, math.tan(math.radians(10.0)), 0.15, 7.5   # square taper: height, half angle 10 deg, seated clearance per side, half width at the mouth
MAGT = 2.2                           # pocket for a 6 x 2 mm disc magnet (socket roof and taper top)
XC, YT_ = -11.5, -23.2               # taper axis in the shin frame: beside the claw, on the side away from the finger's root, under the micro servo's housing
ZA0, ZA1 = -63.0, -57.0              # tool's arm: underside, top (= taper base); low enough for the housing to stay above the dock on the whole way up
ZH0, ZH1 = -66.0, -50.0              # wedge handle between thumb pad and finger pad
YEXT, YJAW = YT_ - CT - 0.5, 0.0             # the handle ends on the line through the hip axis: turning the hip away then only takes the thumb off it
ZTOOL = -b.TIB - 2.0                 # working end: 2 mm below the claw's sole
XMS = b.XM - fixes.SOFT              # thumb pad face
STAND_Q = (b.SPLAY, b.A0, b.PSI0, 0.0)
SEAT_Q = (TH_D, AL_S, 90.0 + AL_S, PHG)
M_S = b.leg_mats(*SEAT_Q)["shin"]    # seated tool (hand L): shin frame -> chassis
MIR = np.diag([1.0, -1.0, 1.0, 1.0])
ELEC_G = dict(main=30.0, pi=EL.PI_G, cam=EL.CAM_G, ribbon=EL.RIB_G)   # ASSUMED grams
BOARDS_G, FIX_G = ELEC_G['main'] + 2 * (ELEC_G['pi'] + ELEC_G['cam'] + ELEC_G['ribbon']), 35.0   # ASSUMED: main board 30, Pi 10, camera 6, ribbon 2 each
BRICK_G, BRICK_ML = 2.3, 5.73
ZL_NOSE = HC / 2 + 1
G = NS(NX=NX, RZ0=0.55, RZ1=DZ1, ZL=ZL_NOSE, FLOOR=b.FLOOR, RAIL_D=RAIL_D, slot=lambda z0, z1: slot_x(NX, 0, z0, z1),     # nose tools (tools6.py)
       SC_UP=5.0, SC_L=68.0, MP_L=45.0, MP_WB=22.0, MP_WF=30.0)                 # scoop (scoop3.py): its tray rides SC_UP above the floor when standing; SC_L back wall to front wall, outside
A_LOW = math.degrees(math.asin(math.sin(math.radians(b.A0)) + G.SC_UP / b.FEM))           # pick-up stance: thighs at this angle, shins plumb, puts the scoop's tray on the floor
LOW = {k: (b.SPLAY, A_LOW, 90.0 + A_LOW, 0.0) for k in ("FL", "FR", "RL", "RR")}
TL = NS(X0=XC - CT, X1=XC + CT, Y0=YEXT, Y1=-14.0, ZA0=ZA0, ZA1=ZA1, YC=YT_, ZT=ZTOOL, XR=34.0, XP=26.0)                    # claw-held tools
# ---- electronics (elec.py): main board in the LEFT pod, both Pis on the RIGHT cover, cameras on a mount over the front hip cap ----
POST = 5.2                           # Pi posts on the cover: 1.8 mm boss behind the nut's pocket, then the post; the Pi's parts (4 mm) face the cover
PI_Y = -(HWO - COVT - POST)          # the Pis' top (component) face
PI_X0, PI_ZT, PI_ZN = -40.5, -13.0, 18.2      # rear end of both Pis; lower edge of the tooling Pi (below) and of the navigation Pi (above)
M_PI = lambda z0: np.array([[1.0, 0, 0, PI_X0], [0, 0, -1.0, PI_Y], [0, 1.0, 0, z0], [0, 0, 0, 1.0]])   # Pi frame -> chassis: camera connector forward, header edge up, parts outward
PITCH_T = 50.0                       # tooling camera looks this far below level
EP = NS(NX=NX, DZ1=DZ1, PL_X0=XO - 1.5, PL_T=2.5, XN=NX - 9.2, CAP_X=XO + 3.5, UP_TOP=62.0, ARM_Z0=-6.6)
EP.M_NAV = EL.M_cam((EP.XN, 0.0, DZ1 + EP.PL_T + 3.2 + EL.C_DN), 0.0)                     # board's lower edge 3.2 mm above the plate: room for its ribbon's bend
EP.M_TOOL = EL.M_cam((NX - 4.3, 0.0, 60.3), PITCH_T)
SOFT_G = dict(duster_soft=3.0, mop_leg_pad=2.0, mop_pad=6.0)   # ASSUMED grams of the bought cloth and pads
GRIP_FIX_G = 2.0                     # ASSUMED: gripper's screws, nuts, horn and lead
X = lambda sx, a, e: sorted((sx * a, sx * e))


def hexy(x, z, af, y0, y1):          # hexagon prism along y, flats up and down
    return cq.Workplane("XZ").polygon(6, af / math.cos(math.radians(30))).extrude(-(y1 - y0)).translate((x, y0, z))


# ================================================================= chassis
def tub():
    t = rbox(-XO, XO, -YWO, YWO, ZF0, HC, 4.0)
    for sy in (1, -1):                                                                        # side pods: pan, well wall up to the roof, end walls
        t = t.union(box(-PODX, PODX, *X(sy, YWI, HWO - COVT), ZF0, ZF0 + FLR)).union(box(-PODX, PODX, *X(sy, YWI, YWO), ZF0, PT))
        for sx in (1, -1):
            t = t.union(box(*X(sx, PODX - PODW, PODX), *X(sy, YWI, HWO - COVT), ZF0, PT))
        for x, z in SCX:                                                                      # board standoffs
            t = t.union(yc(x, z, 5.0, *X(sy, YWO - 0.1, YB0 if sy > 0 else YB1)))            # right pod: no board, the standoff reaches the cover's spacer
        t = t.cut(box(-PODX, PODX, *X(sy, YWO - 0.3, (YB0 if sy > 0 else YB1) + 1), PT, PT + 6))
    t = t.cut(box(-XI, XI, -YWI, YWI, ZF0 + FLR, PT + 1))                                     # the well
    for sx in (1.0, -1.0):                                                                    # hip pockets, as the base
        t = t.union(rbox(*X(sx, XO - 1.0, XE), -YG, YG, -3.0, 0.0, 4.0))
        t = t.union(box(*X(sx, XE - 3.0, XE), -YG, YG, 0, HC))
        for sy in (1.0, -1.0):                                                                # end stop: a tab at the outer end only, the rest of the gap is the leads' way up
            t = t.union(box(*X(sx, XE - 11.0, XE - 3.0), *X(sy, YIN - b.c - 3.0, YIN - b.c), 0, HC))
        t = t.union(box(*X(sx, XE - 10.0, XE - 3.0), -4.7, 4.7, 0, HC)).union(box(*X(sx, XO - 0.1, XO + 7.0), -4.7, 4.7, 0, HC))   # columns for the cap screws (1.8 mm beside the nut slots)
    t = t.union(rbox(XE - 1, NX, -15, 15, -3.0, DZ1, 2.0))                                    # nose, rail and its stop (base)
    t = t.union(box(NX, NX + RAIL_D, -RAIL_F / 2, RAIL_F / 2, -3.0, 0.5)).union(dovetail_x(NX, 0, 0.5, DZ1))
    for sx in (1.0, -1.0):
        for sy in (1.0, -1.0):
            y0, y1 = X(sy, YH + b.CON_Y0 - 1.0, YWO + 1)                                      # LEAD: hip lead into the well's corner, then down under the basket
            t = t.cut(box(*X(sx, XI - 1, XO + 1), y0, y1, -0.2, 8.0))
            y0, y1 = X(sy, YH + b.CON_Y0 - 1.0, YG + 0.1)
            t = t.cut(box(*X(sx, XH - b.CON_X0 + 0.5, XH - b.W / 2 - 0.4), y0, y1, -3.1, 0.1))    # the plug goes in from below
            for sc in (1.0, -1.0):
                x, y = sx * XH + sc * b.CASE_HX, sy * (YH + b.CASE_H1)                        # hip case screws from below
                t = t.cut(zc(x, y, b.M2, -4, 1)).cut(zc(x, y, b.M2H, -4, -1.8))
            t = t.cut(box(*X(sx, XI - 1, XO + 1), *X(sy, 5.0, 10.5), 4.0, HC - 5.0))          # LEAD: knee (and claw) leads from the end duct into the gap between the hips
        for x, out in ((XE - 6.5, -1.0), (XO + 3.5, 1.0)):                                    # cap screws: hole and nut slot open to the gap between the two columns
            t = t.cut(zc(sx * x, 0, b.M3, NUTZ - 3.0, HC + 1)).cut(box(*X(sx, x - out * 2.9, x + out * 5.0), -2.9, 2.9, NUTZ, NUTZ + 2.7))
    for sy in (1, -1):
        for x, z in SCX:                                                                      # one M3 x 20 holds cover, board and wall; nut in a pocket on the well side
            t = t.cut(yc(x, z, b.M3, *X(sy, YWI - 1, YB1 + 1))).cut(hexy(x, z, NUT_AF, *X(sy, YWI - 0.1, YWI + NUT_T)))
        for x in (-22.0, 22.0):                                                               # LEAD: from under the basket to the boards
            t = t.cut(box(x - 9, x + 9, *X(sy, YWI - 1, YWO + 0.5), ZF0 + FLR, ZF0 + FLR + 3.0))
    return t.cut(xc(0, ZL_NOSE, b.M3, XE + 1, NX + RAIL_D + 1)).cut(box(NX - 4.7, NX - 2.0, -2.9, 2.9, ZL_NOSE - 2.9, DZ1 + 1))


def hipcap():                        # front one as drawn; the rear one is the same part turned round
    p = rbox(XI, XE - 1.3, -YG, YG, DZ0, DZ1, 3.0)
    for x in (XE - 6.5, XO + 3.5):
        p = p.cut(zc(x, 0, b.M3, DZ0 - 1, DZ1 + 1)).cut(cq.Workplane("XY").circle(3.2).workplane(offset=-1.6).circle(b.M3).loft().translate((x, 0, DZ1 + 0.01)))
    for sy in (1, -1):                                                                        # LEAD: knee and claw leads come up here (an EH plug passes)
        p = p.cut(rbox(XO + 1.5, XO + 13.5, *X(sy, 5.0, 10.5), DZ0 - 1, DZ1 + 1, 2.0))
    return p


def cover(pi=False):                 # left (over the main board). pi=True: the RIGHT one, which carries the two Pis on posts
    p = box(-PODX, PODX, YWI, HWO, ZF0, RT).edges("|X and >Y and >Z").fillet(2.5)                 # only the outer top edge is rounded: a round running on round the roof
    p = p.intersect(rbox(-PODX, PODX, YWI - 5.0, HWO, ZF0 - 1, RT + 1, 0.5))                      # (as it did) left the roof's other three edges 0.4 to 0.8 mm thin
    p = p.cut(box(-PODX - 1, PODX + 1, YWI - 1, HWO - COVT, ZF0 - 1, PT))
    for x, z in SCX:
        p = p.union(yc(x, z, 3.5, YB1, HWO - 0.5)).cut(yc(x, z, b.M3, YB1 - 1, HWO + 1))
    if not pi:
        for x in (-22.5, 22.5):                                                               # PLACEHOLDER plug windows, along the lower edge
            p = p.cut(rbox(x - 16, x + 16, HWO - 3, HWO + 1, BZ0 + 1.0, BZ0 + 13.0, 3.0, "|Y"))
    for i in range(6 if pi else 7):                                                           # air slots (the Pi cover's front one would cut a post's boss)
        x = -21.0 + i * 7.0
        p = p.cut(rbox(x - 1.5, x + 1.5, HWO - 3, HWO + 1, 20.0, 38.0, 1.4, "|Y"))
    if not pi:
        return p
    p = p.mirror("XZ")
    for x, z in pi_holes():                                                                   # post with a boss; M2.5 x 8 from inside through the Pi, nut in a hex pocket in the outer face
        p = p.union(yc(x, z, EL.M25_AF / math.cos(math.radians(30)) / 2 + 1.8, -(HWO - COVT) - 0.1, -(HWO - COVT) + 1.8)).union(yc(x, z, EL.M25 + 1.65, -(HWO - COVT) - 0.1, PI_Y))
    p = p.intersect(box(-PODX, PODX, -HWO, -YWI, ZF0, RT))
    for x, z in pi_holes():
        p = p.cut(yc(x, z, EL.M25, -HWO - 1, PI_Y + 1)).cut(hexy(x, z, EL.M25_AF, -HWO - 0.1, -HWO + EL.M25_NUT))
    return p


def pi_holes():                      # chassis (x, z) of the eight Pi posts
    return [(PI_X0 + x, z0 + y) for z0 in (PI_ZT, PI_ZN) for x, y in EL.PI_HOLES]


def ribbons():
    """Both camera ribbons and the Pis' leads as keep-out solids. -> (name -> solid, name -> drawn length mm).
    Way: down behind the cameras, back over the mount's plate, down the front end duct between basket and well wall, back under the basket,
    a fold, out through the right front foot slot, up the well wall's outer face, a fold forward, round the Pi's front end into its connector."""
    an, at_ = EP.M_NAV, EP.M_TOOL
    zp = DZ1 + EP.PL_T                                                                        # plate top
    xd, zd = XI + 0.5, ZF0 + FLR + 4.0                                                        # bend centres: over the cap's rear edge; at the duct's foot
    yk = PI_Y - 0.8                                                                           # the ribbon's level in a Pi's connector
    out, length = {}, {}
    for name, lev, pz in (("nav", 0, PI_ZN), ("tool", 1, PI_ZT)):                             # lev 0 lies under lev 1 on the plate
        if name == "nav":
            s = EL.Strip((EP.XN - EL.C_T - 1.4, 0.0, an[2, 3] - EL.C_DN + 2.0), (0, 0, -1), (1, 0, 0))
            s.to(2, zp + 0.35 + EL.RIB_R)
        else:
            a, u = at_[:3, 0], at_[:3, 2]
            s = EL.Strip(at_[:3, 3] - (EL.C_T + 1.4) * a - (EL.C_DN - 2.0) * u, -u, a)
            s.go(4.1).bend(a, deg=PITCH_T)
            s.to(2, zp + 0.35 + 0.6 + EL.RIB_R)
        s.bend((-1, 0, 0)).to(0, xd).bend((0, 0, -1), r=EL.RIB_R + 0.6 * lev)                 # back over the plate, down into the duct
        s.to(2, zd).bend((-1, 0, 0), r=EL.RIB_R + 0.6 * (1 - lev)).to(0, 22.0).fold((0, -1, 0))   # under the basket to the front foot slot
        s.p[2] = ZF0 + FLR + 2.2 - 0.6 * lev                                                  # (the folded pair lies in four layers: 2.4 of the 3 mm)
        s.to(1, -(YWO + 0.6)).bend((0, 0, 1), r=EL.RIB_R + 0.6 * lev)                         # through the slot and up the wall's outer face
        s.to(2, pz + EL.PI_W / 2).fold((1, 0, 0)).to(0, 35.0)
        s.bend((0, -1, 0), r=(s.p[1] - yk) / 2, deg=180.0).to(0, PI_X0 + EL.PI_L - 2.0)       # round the Pi's front end into the connector
        out["plug_rib_" + name], length[name] = s.sol, s.len
    lead = box(-24, -20, PI_Y + EL.PI_T + 0.1, PI_Y + EL.PI_T + 1.9, ZF0 + FLR + 0.1, PI_ZN + 26.5).union(box(-24, -20, PI_Y + EL.PI_T + 0.1, YWO + 1.5, ZF0 + FLR + 0.1, ZF0 + FLR + 1.9))
    out["plug_lead_pi"] = lead                                                                # Pis' leads (soldered to the header pads, underside): down, out through the rear foot slots, under the basket to the main board
    return out, length


def board():                         # left board; outer face carries the parts
    p = box(-BL / 2, BL / 2, YB0, YB1, BZ0, BZ0 + BH)
    for x, z in SCX:
        p = p.cut(yc(x, z, 1.5, YB0 - 1, YB1 + 1))
    return p


def parts():                         # PLACEHOLDER parts and plugs on the outer face
    p = None
    for x0, x1, z0, z1, h in ((-36, -28, 0, 9, 9), (-24, -16, 0, 9, 9), (-12, -4, 0, 9, 9), (4, 12, 0, 9, 9), (16, 24, 0, 9, 9), (28, 36, 0, 9, 9), (-10, 4, 24, 38, 1.8), (18, 34, 28, 42, 6), (-34, -20, 26, 40, 11),
                              (-6, 30, 48, 52, 4)):
        q = box(x0, x1, YB1, YB1 + h, BZ0 + 1.5 + z0, BZ0 + 1.5 + z1)
        p = q if p is None else p.union(q)
    return p


# ================================================================= basket and bail
def low(t, z0, z1):                  # lower outline moved in by t
    s = box(-HXB, HXB, -HYB, HYB, 0, 1)
    for sx in (1, -1):
        for sy in (1, -1):
            s = s.cut(zc(sx * XH, sy * YH, RSW, -1, 2))
    w = s.edges("|Z").fillet(3.0).faces(">Z").val().outerWire()
    if t:
        w = w.offset2D(-t)[0]
    return cq.Workplane(obj=cq.Solid.extrudeLinear(w, [], cq.Vector(0, 0, z1 - z0))).translate((0, 0, z0 - w.Center().z))


def collar(t, z0, z1):
    return rbox(-HXC + t, HXC - t, -HYC + t, HYC - t, z0, z1, max(4.0 - t, 1.0))


def cavity(top=RIM):
    return low(WT, ZB + WT, top).union(collar(WT, ZC1, top))


def basket():
    k = low(0, ZB, RIM).union(collar(0, ZC0, RIM))
    for sy in (1, -1):                                                                        # ears for the bail's pins
        k = k.union(yc(0, PIVZ, EAR_R, *X(sy, HYC - WT, HYC))).union(box(-EAR_R, EAR_R, *X(sy, HYC - WT, HYC), ZC0, PIVZ))
    k = k.cut(cavity(RIM + 6))
    return k.cut(yc(0, PIVZ, PIN_R + 0.2, -HYC - 1, HYC + 1))


def bail():                          # folded: lies on the flange round the rear half of the mouth
    ya, z0, z1 = HYC - WT - 0.4, ZC1 + 0.3, ZC1 + 0.3 + BAR_H
    k = box(-BAILX, -BAILX + BAR_W, -ya, ya, z0, z1)
    for sy in (1, -1):
        k = k.union(box(-BAILX, 0, *X(sy, ya - BAR_W, ya), z0, z1)).union(yc(0, PIVZ, BAR_H / 2, *X(sy, ya - BAR_W, ya)))
        k = k.union(yc(0, PIVZ, PIN_R, *X(sy, ya - 0.1, HYC - 0.1)))
    return k


def M_bail(deg):                     # 0 folded back, 90 upright
    return Tr(0, 0, PIVZ) @ Ry_up(-deg) @ Tr(0, 0, -PIVZ)


# ================================================================= tools (shin frame, hand L) and dock
def frust(h0, h1, z0, z1):           # square frustum, half widths h0 at z0, h1 at z1
    return cq.Workplane("XY").workplane(offset=z0).rect(2 * h0, 2 * h0).workplane(offset=z1 - z0).rect(2 * h1, 2 * h1).loft()


def tool_base():
    M = b.Rd(PHG)
    qa, qb = (mv(M, np.array([[XMS, 0, z]]))[0] for z in (ZH1, ZH0))
    poly = [(XMS, ZH1), (XMS, ZH0), (qb[0], qb[2]), (qa[0], qa[2])]
    p = b.ext(poly, -13.5, YJAW)                                                              # wedge in the jaw: wider at the bottom, so a shut claw cannot drop it
    for n in ("finger", "fpad"):                                                              # exact seat for the shut finger and the thumb's pad
        p = p.cut(tf(_S[n], M))
    p = p.cut(_S["shoe"]).cut(_S["cshin"])
    p = p.union(box(XC - CT, XC + CT, YEXT, -13.5, ZA0, ZA1))                                 # arm beside the claw, under its housing; flush with the wedge's side (a 0.1 mm step there read as a thin section)
    p = p.union(frust(CT, CT - CONE * TAN, ZA1 - 0.01, ZA1 + CONE).translate((XC, YT_, 0)))   # taper
    return p.cut(zc(XC, YT_, 3.1, ZA1 + CONE - MAGT, ZA1 + CONE + 1))                         # magnet pocket in its top


def duster():
    return T6.duster(tool_base(), TL)


def mop_leg():
    return T6.mop_leg(tool_base(), TL)


def socket_cut():                    # shin frame
    k = frust(CT + SLK + TAN, CT + SLK - (CONE + 0.5) * TAN, ZA1 - 1.0, ZA1 + CONE + 0.5).translate((XC, YT_, 0))
    return k.union(zc(XC, YT_, 3.1, ZA1 + CONE + 0.4, ZA1 + CONE + 0.5 + MAGT))


SOCK = mv(M_S, np.array([[XC, YT_, 0.0]]))[0]                                                 # left socket axis, chassis
BLK_E = (CT + SLK + TAN) * (math.cos(math.radians(TH_D)) + abs(math.sin(math.radians(TH_D)))) + 2.2
BLK_Z0, BLK_Z1 = M_S[2, 3] + ZA1 + 0.3, M_S[2, 3] + ZA1 + CONE + 0.5 + MAGT + 1.8
def dock():                          # chassis frame: slides down the nose rail onto its stop, one M3 x 14 from the front
    k = rbox(SOCK[0] - BLK_E, SOCK[0] + BLK_E, -SOCK[1] - BLK_E, SOCK[1] + BLK_E, BLK_Z0, BLK_Z1, 3.0)
    k = k.union(rbox(NX + 0.2, NX + 11.5, -11, 11, 0.55, DZ1, 2.0)).union(box(NX + 4.5, SOCK[0] - BLK_E + 3.0, -11, 11, BLK_Z0, BLK_Z1))
    lim = CT + SLK + TAN + 1.8
    trim = tf(box(-80, 80, YT_ + lim, 80, -90, 0).union(box(XC + lim, 80, -80, 80, -90, 0)), M_S)   # thumb, shoulder and cap tab come down past these two faces
    trim = trim.intersect(box(-300, 300, 0, 300, -300, 300))                                  # each claw's faces on its own half only
    k = k.cut(trim).cut(trim.mirror("XZ"))
    k = k.cut(tf(socket_cut(), M_S)).cut(tf(socket_cut(), M_S).mirror("XZ"))
    k = k.cut(slot_x(NX, 0, 0, DZ1 + 1))
    return k.cut(xc(0, ZL_NOSE, b.M3, NX, NX + 13)).cut(xc(0, ZL_NOSE, 3.2, NX + 8.5, NX + 13))


# ================================================================= the set
_S, R_LEN = {}, {}
def solids():
    s = fixes.apply(b.solids(), tub_too=False)
    for n in ("deck", "board2", "pillars"):
        s.pop(n)
    rb, RIB_LEN = ribbons()
    R_LEN.update(RIB_LEN)
    s.update(rb, cover_pi=cover(True), pi=EL.pi_solid(), cam=EL.cam_solid(), cam_mount=EL.mount(EP), cone=EL.frustum_wire(EP.M_TOOL, b.FLOOR)[0])
    _S.update(s)
    s.update(tub=tub(), cap_f=hipcap(), cover=cover(), board=board(), parts=parts(), basket=basket(), bail=bail(), dock=dock(), duster=duster(), duster_soft=T6.duster_soft(TL), mop_leg=mop_leg(), mop_leg_pad=T6.mop_leg_pad(TL),
             grip_body=T6.gripper_body(G), grip_finger=T6.gripper_finger(G), grip_servo=T6.gripper_servo(G), grip_lead=T6.gripper_lead(G), scoop_tray=S3.tray(G),
             mop_chassis=T6.mop_chassis(G), mop_pad=T6.mop_chassis_pad(G))
    return s


I4 = np.eye(4)
BODY_M = dict(tub=("tub", I4, False), cap_f=("cap_f", I4, False), cap_r=("cap_f", Rz(180.0), False), cover=("cover", I4, False), cover2=("cover_pi", I4, False), board=("board", I4, False),
              parts=("parts", I4, False), pi_nav=("pi", M_PI(PI_ZN), False), pi_tool=("pi", M_PI(PI_ZT), False), cam_nav=("cam", EP.M_NAV, False), cam_tool=("cam", EP.M_TOOL, False),
              cam_mount=("cam_mount", I4, False), plug_rib_nav=("plug_rib_nav", I4, False), plug_rib_tool=("plug_rib_tool", I4, False), plug_lead_pi=("plug_lead_pi", I4, False), basket=("basket", I4, False), bail=("bail", I4, False), dock=("dock", I4, False))
                                                                                              # name -> (solid, matrix, then mirrored left-right)
LEGTOOLS = dict(duster=("duster", "duster_soft"), mop_leg=("mop_leg", "mop_leg_pad"))         # claw-held: printed part, bought soft part
for _n in sum(LEGTOOLS.values(), ()):
    BODY_M[_n + "@L"], BODY_M[_n + "@R"] = (_n, M_S, False), (_n, M_S, True)                  # docked in the left / right socket
NOSE = dict(gripper_chassis=("grip_body", "grip_finger", "grip_servo"), scoop=("scoop_tray",), mop_chassis=("mop_chassis", "mop_pad"))   # one at a time on the nose rail
for _n in sum(NOSE.values(), ()):
    BODY_M[_n] = (_n, I4, False)
BODY_M["cone"] = ("cone", I4, False)                                                         # picture only: the tooling camera's view
CHASSIS = ("tub", "cap_f", "cap_r", "cover", "cover2", "board", "parts", "pi_nav", "pi_tool", "plug_lead_pi")
CAMS = ("cam_mount", "cam_nav", "cam_tool", "plug_rib_nav", "plug_rib_tool")       # over the front hip cap: kept out of CHASSIS, whose checks sweep the knee cradles through every hip angle
docked = lambda left, right: tuple(n + "@L" for n in LEGTOOLS[left]) + tuple(n + "@R" for n in LEGTOOLS[right])
DOCKSET = ("dock",) + docked("duster", "mop_leg")                                            # the dock with the duster for the left claw and the leg mop for the right
CORE = CHASSIS + CAMS + ("basket", "bail")
BODY = CORE + DOCKSET
HOLD = dict(FL=LEGTOOLS["duster"], FR=LEGTOOLS["mop_leg"])                                   # tools carried in the claws
HOLD_Q = dict(FL=(b.SPLAY, b.A0, b.PSI0, PHG), FR=(b.SPLAY, b.A0, b.PSI0, PHG))
LEGDEF = (("FL", 1, 1, "claw"), ("FR", 1, -1, "claw"), ("RL", -1, 1, "stock"), ("RR", -1, -1, "stock"))
EXTRA = (("tub", "tub", None, 1, "nylon"), ("hip_cap", "cap_f", None, 2, "nylon"), ("cover", "cover", None, 1, "nylon"), ("cover_pi", "cover_pi", None, 1, "nylon"), ("cam_mount", "cam_mount", None, 1, "nylon"), ("basket", "basket", None, 1, "nylon"), ("handle", "bail", None, 1, "nylon"),
         ("dock", "dock", None, 1, "nylon"), ("duster_L", "duster", "L", 1, "nylon"), ("mop_leg_R", "mop_leg", "R", 1, "nylon"),
         ("gripper_chassis_body", "grip_body", None, 1, "nylon"), ("gripper_chassis_finger", "grip_finger", None, 1, "nylon"), ("scoop_tray", "scoop_tray", None, 1, "nylon"),
         ("mop_chassis", "mop_chassis", None, 1, "nylon"))
TOOLFILES = ("dock", "duster_L", "mop_leg_R", "gripper_chassis_body", "gripper_chassis_finger", "scoop_tray", "mop_chassis")
PRINTED = EXTRA + tuple(b.PRINTED[2:])
WHAT = dict(tub=("chassis: four hip pockets, well for the basket, two board pods with standoffs and nut pockets, nose with the tool rail", "as it stands, belly on the bed"),
            cap_f=("clamps two hip servos, lead holes; same part front and rear", "flat"), cover=("LEFT cover: side wall and roof of the main board's pod, four spacers, plug windows", "outer face on the bed"),
            cover_pi=("RIGHT cover: side wall and roof of the Pi pod, four spacers, eight posts for the two Pi Zero 2 W (nut pockets in the outer face)", "outer face on the bed"),
            cam_mount=("camera mount on the front hip cap: plate, tongue, sill, two uprights (navigation camera) and two arms (tooling camera)", "on its side"),
            basket=("lift-out basket; its flange lies on the pod roofs", "upside down, rim on the bed"), bail=("basket handle, two printed pins sprung into the flange's ears", "flat"),
            dock=("tool dock for the nose rail: two tapered sockets, mouth down; parks the duster and the leg mop", "upside down (socket mouths up)"),
            duster=("TOOL duster, for the LEFT claw: wedge handle, taper, slotted tongue for a strip of microfibre", "on its side (tongue flat)"),
            mop_leg=("TOOL mop_leg, for the RIGHT claw (drawn left, exported mirrored): wedge handle, taper, pad plate", "pad plate on the bed"),
            grip_body=("TOOL gripper_chassis: saddle for the nose rail, mount plate for the micro servo, fixed jaw, lead clip", "upside down (saddle top on the bed)"),
            grip_finger=("TOOL gripper_chassis: moving jaw on the micro servo's horn", "horn recess up"),
            scoop_tray=("TOOL scoop: saddle for the nose rail and a plain tray: floor, back and front wall, both sides open with a lip (a front leg sweeps things in)", "as it stands, floor on the bed"),
            mop_chassis=("TOOL mop_chassis: pad plate for the nose rail (hook-and-loop pad underneath)", "as it stands, plate on the bed"),
            coxa=("hip bracket with the knee servo's cradle", "as drawn, bottom arm on the bed"), link=("thigh: plates on the knee's horn and idler, clamps the foot servo", "on the horn-side plate"),
            shin=("rear shin with a tool rail", "on its back (rail up)"), cshin=("claw shin: fork, micro servo housing, thumb, cheek, tool rail", "open pocket side up"),
            cap=("closes the micro servo's pocket", "flat"), finger=("moving jaw on the micro servo's horn; pad recess 2.0 mm deep, open at the tip", "on the jaw's side face, journal up"),
            shoe=("sole and thumb pad, pushed onto the thumb", "on its side"), fpad=("finger pad, 2.0 mm thick, glued into the finger's recess", "flat"), boot=("rear foot tip, pushed on", "open end up"))


def body_solid(s, n, lift=None):
    src, M, mir = BODY_M[n]
    w = tf(s[src], M) if M is not I4 else s[src]
    if mir:
        w = w.mirror("XZ")
    return w if lift is None else tf(w, lift)


def groups_of(kind, tools=()):
    g = dict(b.GROUPS_C if kind == "claw" else b.GROUPS_S)
    g["shin"] = g["shin"] + tuple(tools)
    return g


def place_leg(s, key, sx, sy, kind, pose, tools=()):
    m = b.leg_mats(*pose)
    out = {}
    for g, names in groups_of(kind, tools).items():
        for n in names:
            w = tf(s[n], m["finger"] if n in b.CLAW_MOVING else m[g])
            if sy < 0:
                w = w.mirror("XZ")
            if sx < 0:
                w = w.mirror("YZ")
            out[f"{key}:{n}"] = w
    return out


def place_robot(s, poses=None, body=BODY, held=None):
    """held: leg key -> names of the solids that claw holds (give a `body` without them)."""
    held = held or {}
    P = {n: body_solid(s, n) for n in body}
    for key, sx, sy, kind in LEGDEF:
        P.update(place_leg(s, key, sx, sy, kind, (poses or {}).get(key, STAND_Q), held.get(key, ())))
    return P


def skip(a, c):
    la, na = a.split(":") if ":" in a else ("", a)
    lb, nb = c.split(":") if ":" in c else ("", c)
    return (la == lb and frozenset((na, nb)) in b.SKIP) or {na, nb} in ({"board", "parts"}, {"plug_rib_nav", "cam_nav"}, {"plug_rib_tool", "cam_tool"}, {"plug_rib_nav", "pi_nav"}, {"plug_rib_tool", "pi_tool"})


def items(poses=None, body=BODY, held=None, moved=None, extra=(), drop=0.0):
    """(mesh name, matrix) for pictures. moved: body name -> extra matrix applied first in the chassis frame. drop: body lowered by this."""
    held, moved = held or {}, moved or {}
    P = Tr(0, 0, -b.FLOOR - drop)
    it = []
    for n in body:
        src, M, mir = BODY_M[n]
        it.append((src, P @ moved.get(n, I4) @ (MIR if mir else I4) @ M))
    it += [(n, P @ M) for n, M in extra]
    for key, sx, sy, kind in LEGDEF:
        it += b.leg_items(P @ np.diag([float(sx), float(sy), 1.0, 1.0]), (poses or {}).get(key, STAND_Q), groups_of(kind, held.get(key, ())))
    return it


def bricks_in():
    z = ZB + WT
    L = [("b_red", -30, 10, 0, 5), ("b_yellow", 2, 12, 0, -8), ("b_blue", 34, 10, 0, 4), ("b_blue", -32, -12, 0, 90), ("b_red", 0, -12, 0, 3), ("b_yellow", 32, -13, 0, 95),
         ("b_yellow", -18, 0, 1, 30), ("b_red", 16, 2, 1, -25), ("b_blue", -2, 4, 2, 80), ("b_red", -40, 2, 2, 10), ("b_yellow", 36, -2, 2, 60), ("b_blue", 14, -6, 3, 15), ("b_red", -14, 8, 3, -40),
         ("b_yellow", -4, -4, 4, 5), ("b_blue", -34, 4, 4, 70), ("b_red", 30, 6, 4, -15)]
    return [(n, Tr(x, y, z + 11.6 * k) @ Rz(a)) for n, x, y, k, a in L]


def al_of(d):                        # thigh angle with the tool d mm below its seat, shin plumb
    return math.degrees(math.asin(math.sin(math.radians(AL_S)) - d / b.FEM))


# ================================================================= main
if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 0
    R, fails = {}, []
    def verdict(label, bad):
        if bad:
            fails.append(label)
        log(f"{label}: {'clear' if not bad else bad}")
        return not bad
    s = solids()
    s.update(b_red=r4.brick(), b_yellow=r4.brick(), b_blue=r4.brick())
    files, info, PTS = b.meshes(s, PRE)
    log(f"built {len(s)} solids, {time.time() - T0:.0f} s; hips at X +-{XH:.1f} (base 64.8), Y +-{YH:.0f}")
    PIC = "pic" in sys.argv                                                                   # "pic <samples>": redraw assembly.png from the last run's numbers, no checks, no files
    CACHE = os.path.join(b.TMP, PRE + "_numbers.pkl")
    import pickle
    if PIC:
        R, cfg, tq, mass, cav, nbr, pieces, hi, lo, bx, by, fails = pickle.load(open(CACHE, "rb"))
        spp = int(sys.argv[-1])
    else:
        # ---- one solid each, size rule, thinnest section
        rows = []
        for fname, n, hand, k, mat in PRINTED:
            sol = s[n]
            ns = len(sol.solids().vals())
            if ns != 1 or not sol.val().isValid():
                fails.append(f"{fname}: {ns} solids")
            d = sorted(kit.bbdims(sol))
            g = sol.val().Volume() / 1000 * (b.TPU if mat == "TPU" else b.NYLON)
            if hand != "R" or n == "mop_leg":
                R.setdefault("thin", {})[n] = kit.thinnest(sol)
            t, where = R["thin"][n]
            if not (d[0] >= 2.0 - 1e-6 and d[2] >= 10.0):
                fails.append(f"{fname}: smaller than 2 x 2 x 10")
            if t < 1.6 - 0.02:
                fails.append(f"{fname}: section {t:.2f} mm")
            rows.append((fname, n, hand, k, mat, g, kit.bbdims(sol), t, where))
            log(f"    {fname:22s} x{k} {mat:5s} {g:6.1f} g  {kit.bbdims(sol)[0]:5.1f} x {kit.bbdims(sol)[1]:5.1f} x {kit.bbdims(sol)[2]:5.1f}  thinnest section {('%.2f at %s' % (t, tuple(float(v) for v in where))) if where else '> 2.6'}")
        log(f"thickness measured, {time.time() - T0:.0f} s")
        gm = {r[0]: r[5] for r in rows}
        g_nylon = sum(r[3] * r[5] for r in rows if r[4] != "TPU")
        g_tpu = sum(r[3] * r[5] for r in rows if r[4] == "TPU")
        pieces = sum(r[3] for r in rows)
        cav = cavity().val().Volume() / 1000
        nbr = int(cav * 0.45 / BRICK_ML)
        # ---- mass and knee torque by what is fitted (the nose rail takes one thing at a time)
        core = g_nylon + g_tpu - sum(gm[f] for f in TOOLFILES) + 12 * b.SERVO_G + 2 * b.MICRO_G + BOARDS_G + FIX_G
        M_W = b.leg_mats(*STAND_Q)["shin"]
        foot_x = mv(M_W, np.array([[b.SOLE_X, 0.0, -b.TIB]]))[0][0]
        cx = lambda n, M=I4: mv(M, info[n][3][None, :])[0][0]
        leg_g = gm["duster_L"] + gm["mop_leg_R"] + SOFT_G["duster_soft"] + SOFT_G["mop_leg_pad"]
        CFG = dict(dock=("dock with duster and leg mop parked", gm["dock"] + leg_g, (gm["dock"] * cx("dock") + leg_g * cx("duster", M_S))),
                   gripper_chassis=("gripper_chassis on the nose, duster and leg mop in the claws", gm["gripper_chassis_body"] + gm["gripper_chassis_finger"] + b.MICRO_G + GRIP_FIX_G + leg_g,
                                    (gm["gripper_chassis_body"] + gm["gripper_chassis_finger"] + b.MICRO_G + GRIP_FIX_G) * cx("grip_body") + leg_g * cx("duster", M_W)),
                   scoop=("scoop on the nose, duster and leg mop in the claws", gm["scoop_tray"] + leg_g, gm["scoop_tray"] * cx("scoop_tray") + leg_g * cx("duster", M_W)),
                   mop_chassis=("mop_chassis on the nose, duster and leg mop in the claws", gm["mop_chassis"] + SOFT_G["mop_pad"] + leg_g, (gm["mop_chassis"] + SOFT_G["mop_pad"]) * cx("mop_chassis") + leg_g * cx("duster", M_W)))
        cfg = {}
        for cn, (label, g, gx) in CFG.items():
            m0, m1 = core + g, core + g + nbr * BRICK_G
            share = 0.5 + gx / m1 / (2 * foot_x)                                                   # of the two feet down in a trot, the front one's share (nose weight moves the centre of mass forward)
            tk, ta = b.torque(b.A0, b.PSI0, m1 / 1000, x=b.SOLE_X)
            cfg[cn] = dict(label=label, add=g, empty=m0, full=m1, xcg=gx / m1, share=share, knee=tk * 2 * share, ankle=ta * 2 * share, knee0=b.torque(b.A0, b.PSI0, m0 / 1000, x=b.SOLE_X)[0] * 2 * (0.5 + gx / m0 / (2 * foot_x)))
            log(f"mass, {label}: {m0:.0f} g empty, {m1:.0f} g with {nbr} bricks; centre of mass {gx / m1:+.1f} mm; front foot carries {100 * share:.0f} % of a trot pair; "
                f"front knee {cfg[cn]['knee']:.2f} kg.cm = {100 * cfg[cn]['knee'] / b.RATED_KNEE:.0f} % of {b.RATED_KNEE}; ankle {cfg[cn]['ankle']:.2f} = {100 * cfg[cn]['ankle'] / b.RATED_M077:.0f} % of {b.RATED_M077}")
        heavy = max(cfg, key=lambda c: cfg[c]["knee"])
        mass, full = cfg[heavy]["empty"], cfg[heavy]["full"]
        tq = dict(empty=(cfg[heavy]["knee0"], cfg[heavy]["ankle"]), full=(cfg[heavy]["knee"], cfg[heavy]["ankle"]))
        log(f"heaviest on the front knees: {cfg[heavy]['label']}; core robot without any tool {core:.0f} g")
        if max(tq["full"][0] / b.RATED_KNEE, tq["full"][1] / b.RATED_M077) > 0.5:
            fails.append("torque over half of stall")
        P0 = place_robot(s)
        its = items()
        lo, hi = b.extent(PTS, its)
        lo2, hi2 = b.extent(PTS, items(body=CORE))
        log(f"overall standing {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2]:.0f} mm with dock and tools ({hi2[0] - lo2[0]:.0f} long without); body {2 * HWO:.0f} wide; belly {ZF0 - b.FLOOR:.1f}; "
            f"rim {RIM - b.FLOOR:.1f}, bail {ZC1 + 0.3 + BAR_H - b.FLOOR:.1f}, ears {PIVZ + EAR_R - b.FLOOR:.1f}, leg tops {b.KZ + b.W / 2 + 3.0 - b.FLOOR:.1f} above the floor")
        log(f"basket: inside {2 * (HXB - WT):.0f} x {2 * (HYB - WT):.0f} mm less four scallops, {RIM - ZB - WT:.1f} deep, mouth {2 * (HXC - WT):.0f} x {2 * (HYC - WT):.0f}; {cav:.0f} ml, {nbr} bricks loose (volume x 0.45 / 5.73 ml)")
        log(f"printed: nylon {g_nylon:.0f} g, TPU {g_tpu:.0f} g, {pieces} pieces from {len(PRINTED)} files")
        # ---- clashes
        verdict("clash, whole robot standing, dock on, duster and leg mop parked, every solid against every other", kit.all_hits(P0, skip))
        legs = {n: w for n, w in P0.items() if ":" in n}
        legsb = b.boxed(legs)
        chassis = b.boxed({n: P0[n] for n in CHASSIS + DOCKSET})
        # ---- leads: the ways drawn for them must be empty
        keep = {}
        for sx in (1, -1):
            keep[f"end duct {sx}"] = box(*X(sx, HXB + 0.3, XI), -10.5, 10.5, ZF0 + FLR, HC)
            for sy in (1, -1):
                keep[f"window {sx} {sy}"] = box(*X(sx, XI - 0.5, XO + 0.5), *X(sy, 5.1, 10.4), 4.1, HC - 5.1)
                keep[f"gap between the hips {sx} {sy}"] = box(*X(sx, XO + 0.1, XO + 12.4), *X(sy, 5.0, 10.5), 4.0, DZ0 - 0.2)
                keep[f"up through the cap {sx} {sy}"] = box(*X(sx, XO + 2.2, XO + 12.4), *X(sy, 5.7, 9.8), DZ0 - 0.2, DZ1 + 15.0)
        keep["under the basket"] = box(-HXB, HXB, -HYB, HYB, ZF0 + FLR + 0.05, ZB - 0.05)
        for sy in (1, -1):
            for x in (-22.0, 22.0):
                keep[f"under the board {sy} {x:+.0f}"] = box(x - 8.8, x + 8.8, *X(sy, YWI - 0.5, YB1 + 2.0), ZF0 + FLR + 0.05, BZ0 - 0.05)
        def keep_check(keep, P):
            bad = []
            for kn, kv in keep.items():
                for n, w in P.items():
                    if n.split(":")[-1].startswith("plug"):
                        continue
                    v = b.vol(w, kv)
                    if v > 0.5:
                        bad.append(f"{kn} / {n} ({v:.0f} mm3)")
            return bad
        verdict("lead ways (end ducts, gaps between the hips up through the caps, under the basket, under the boards' lower edges) against every solid", keep_check(keep, P0))
        # ---- basket
        bk = {n: s[n] for n in ("basket", "bail")}
        b.use(b.GROUPS_C)
        fx = b.boxed(dict(bk, **{n: P0[n] for n in CHASSIS}))
        cs = sorted({h for t in range(-5, 151, 5) for h in b.hits(b.leg_placed(s, t, b.A0, b.PSI0, groups=("coxa",))["coxa"], fx)})
        verdict("knee cradle swept -5..150 deg against tub, caps, covers, boards, basket and bail", cs)
        hh = []
        for a in range(0, 91, 10):
            h = b.boxed({"bail": tf(s["bail"], M_bail(a))})
            hh += b.hits(h, b.boxed({"basket": s["basket"]})) + b.hits(h, legsb)
        verdict("bail swung 0..90 deg in 10 deg steps against basket and the four legs", sorted(set(hh)))
        lf = []
        for z in (0.5, 1, 2, 3, 5, 10, 20, 30, 45, 60, 80):
            up = b.boxed({n: tf(s[n], Tr(0, 0, z) @ (M_bail(90) if n == "bail" else I4)) for n in bk})
            lf += b.hits(up, legsb) + b.hits(up, chassis)
        verdict("basket lifted straight out, bail up, 0.5..80 mm, against chassis, dock, parked tools and legs", sorted(set(lf)))
        # ---- dock: seated, insertion path, release by the hip alone; each tool in the LEFT claw with the other parked on the right (the right claw is the mirror image)
        path, worst = [], 9.0
        for d in [float(v) for v in range(1, int(CONE) + 1)] + [CONE + 1.0]:
            al = al_of(d)
            drift = b.FEM * (math.cos(math.radians(al)) - math.cos(math.radians(AL_S)))
            gap = SLK + min(d, CONE + 0.5) * TAN
            worst = min(worst, gap - abs(drift))
            path.append((d, al, drift, gap))
        R["path"], R["path_margin"] = path, worst
        R["dock_ok"] = {}
        for tool, other in (("duster", "mop_leg"), ("mop_leg", "duster")):
            tl = LEGTOOLS[tool]
            mine = tuple(n + "@L" for n in tl)
            bodyx = CORE + ("dock",) + docked(tool, other)
            Px = P0 if tool == "duster" else place_robot(s, body=bodyx)
            ok = True
            if tool != "duster":
                ok &= verdict(f"dock: standing with the {tool} parked on the left and the {other} on the right (the mirror image of the drawn robot), whole robot", kit.all_hits(Px, skip))
            ok &= verdict(f"dock, {tool}: claw shut on the seated tool (hip {TH_D:+.0f}, thigh {AL_S:+.0f}, shin plumb, finger {PHG:.0f} deg), whole robot",
                          kit.all_hits(place_robot(s, dict(FL=SEAT_Q), body=tuple(n for n in bodyx if n not in mine), held=dict(FL=tl)), skip))
            rest = {n: w for n, w in Px.items() if not n.startswith("FL:") and n not in mine}
            restb = b.boxed(rest)
            bad = []
            for d, al, drift, gap in path:
                leg = place_leg(s, "FL", 1, 1, "claw", (TH_D, al, 90.0 + al, PHG), tl)
                bad += [f"{h} at {d:.0f} mm" for h in b.hits(b.boxed(leg), restb)]
            ok &= verdict(f"dock, {tool}: insertion path, tool in the claw {CONE + 1:.1f} mm below its seat up to 1 mm (1 mm steps), against dock, {other}, chassis and the other legs", bad)
            al = al_of(CONE + 1.0)
            away = [f"{h} at hip {th}" for th in range(int(TH_D), int(TH_D) + 50, 3) for h in b.hits(b.boxed(place_leg(s, "FL", 1, 1, "claw", (float(th), al, 90.0 + al, PHG), tl)), restb)]
            ok &= verdict(f"dock, {tool}: carried away in the claw, {CONE + 1:.1f} mm below its seat, hip {TH_D:+.0f} -> {TH_D + 48:+.0f} deg (3 deg steps), against dock, {other}, chassis and the other legs", sorted(set(away)))
            rel = []
            dk = b.boxed(dict(rest, **{n: Px[n] for n in mine}))
            for ph in (20.0, 30.0, 45.0):
                rel += [f"{h} opening {ph:.0f}" for h in b.hits(b.boxed(place_leg(s, "FL", 1, 1, "claw", (TH_D, AL_S, 90.0 + AL_S, ph))), dk)]
            for th in range(int(TH_D), int(TH_D) + 34, 3):
                rel += [f"{h} at hip {th}" for h in b.hits(b.boxed(place_leg(s, "FL", 1, 1, "claw", (float(th), AL_S, 90.0 + AL_S, 45.0))), dk)]
            ok &= verdict(f"dock, {tool}: release = finger opens to 45 deg, then the hip alone turns {TH_D:+.0f} -> {TH_D + 33:+.0f} deg (3 deg steps); claw against the parked {tool}, dock, {other}, chassis, other legs", sorted(set(rel)))
            R["dock_ok"][tool] = ok
        log("    mm below seat / thigh deg / sideways drift mm / socket clearance per side mm: " + "; ".join(f"{d:.0f} / {al:+.1f} / {dr:+.2f} / {g:.2f}" for d, al, dr, g in path))
        log(f"    smallest (clearance - drift) on the path: {worst:.2f} mm" + ("" if worst > 0 else "  DRIFT LARGER THAN THE LEAD-IN"))
        if worst <= 0:
            fails.append("insertion drift")
        R["tool_floor"] = M_S[2, 3] + ZTOOL - b.FLOOR - (CONE + 1)
        log(f"    lowest point of a tool (cloth and pad included) above the floor: seated {M_S[2, 3] + ZTOOL - b.FLOOR:.1f} mm, at the start of the path ({CONE + 1:.0f} mm lower) {R['tool_floor']:.1f} mm")
        if R["tool_floor"] < 0.5:
            fails.append("tool meets the floor on the insertion path")
        rth = b.XK + b.FEM * math.cos(math.radians(AL_S)) + XMS
        R["release_deg"] = math.degrees(math.asin((YJAW + b.JW + 1.0) / rth))
        log(f"    the 26 mm jaw is past the handle's end after {R['release_deg']:.0f} deg of hip (thumb face {rth:.1f} mm from the hip axis)")
        reach = TL.XR + T6.SOFT_D - max(info[n][2][0] for n in ("shoe", "finger", "fpad"))
        R["duster_reach"] = reach
        log(f"duster: tongue {TL.XR - TL.X1:.0f} x {ZA1 - ZTOOL - T6.SOFT_D:.0f} x 2.4 mm ahead of the arm; with its cloth it reaches {reach:.0f} mm beyond the shut claw, outward along the leg; "
            f"mop_leg: pad {TL.XP - TL.X0:.0f} x {TL.Y1 - TL.Y0:.0f} mm, its underside {-b.TIB - ZTOOL:.0f} mm below the claw's sole")
        # ---- nose tools: one at a time on the rail, dock off; the claws carry the duster and the leg mop
        b.use(b.GROUPS_C)
        others = b.boxed({n: w for n, w in legs.items() if n.startswith(("FR:", "RL:"))})
        def rod(p, d, M=np.eye(4)):
            return tf(cq.Workplane(cq.Plane(origin=tuple(p), normal=tuple(np.asarray(d, float)))).circle(1.6).extrude(45.0), M)
        def drv(label, rods, fixed):
            F = b.boxed(fixed)
            verdict(f"driver {label}", [f"{h} (screw {i + 1})" for i, r in enumerate(rods) for h in b.hits(b.boxed({"driver": r}), F)])
        def swing_of(Pb, names, holding):
            """Clear hip range of each front leg about the drawn stance, everything else standing: (low, high, stop low, stop high) per side.
            The right leg is tried as the left leg of the mirror image of the body."""
            out = {}
            for side, tools in (("left", HOLD["FL"]), ("right", HOLD["FR"])):
                bx_ = b.boxed({n: (Pb[n] if side == "left" else Pb[n].mirror("XZ")) for n in names})
                b.use(groups_of("claw", tools if holding else ()))
                out[side] = b.sweep(lambda th: b.pose_hits(s, bx_, th, b.A0, b.PSI0, others, phi=PHG if holding else 0.0), b.SPLAY)
            b.use(b.GROUPS_C)
            for side, h_ in out.items():
                log(f"    front {side} hip, {'tool in the claw' if holding else 'claw empty'}: clear {h_[0]:+.0f}..{h_[1]:+.0f} deg about the drawn {b.SPLAY:.0f} (stops {', '.join(h_[2]) or 'none'} | {', '.join(h_[3]) or 'none'})")
                if h_[0] > b.SPLAY - 15.0 or h_[1] < b.SPLAY + 15.0:
                    fails.append(f"front {side} hip swings less than +-15 deg")
            return out
        R["nose"] = {}
        for nt, names in NOSE.items():
            bodyn = CORE + names
            Pn = place_robot(s, HOLD_Q, body=bodyn, held=HOLD)
            verdict(f"{nt} on the nose rail (dock off), duster in the left claw and leg mop in the right, standing: every solid against every other", kit.all_hits(Pn, skip))
            Pe = place_robot(s, body=bodyn)
            verdict(f"{nt}: slid down the nose rail (assembly)", b.slide_check(s, tuple(n for n in names if n not in ("mop_pad",)), I4, (0, 0, 1), dict(tub=s["tub"], cap_f=s["cap_f"])))
            verdict(f"{nt}: the same, first 26 mm (it is off the rail after 25.5), against camera mount and both cameras", b.slide_check(s, tuple(n for n in names if n not in ("mop_pad",)), I4, (0, 0, 1), {n: P0[n] for n in CAMS[:3]}, steps=(2, 5, 9, 14, 20, 26)))
            drv(f"{nt} lock, M3 x 14 from the front (robot standing)", [rod((NX + 8.5, 0, ZL_NOSE), (1, 0, 0))], dict(Pe))
            bn = b.boxed({n: Pe[n] for n in bodyn})
            h = b.sweep(lambda t: b.pose_hits(s, bn, t, b.A0, b.PSI0, others), b.SPLAY)
            lo_n, hi_n = b.extent(PTS, items(body=bodyn))
            R["nose"][nt] = dict(hip=h, size=hi_n - lo_n, front=hi_n[0])
            R.setdefault("swing", {})[nt] = swing_of(Pe, bodyn, True)
            log(f"{nt}: front claw leg's hip clear {h[0]:+.0f}..{h[1]:+.0f} deg (stops {', '.join(h[2]) or 'none'} | {', '.join(h[3]) or 'none'}); robot {hi_n[0] - lo_n[0]:.0f} mm long with it, its front {hi_n[0] - NX:.0f} mm ahead of the nose")
        # gripper_chassis: opening, a brick on the floor, lead
        Pg = place_robot(s, HOLD_Q, body=CORE + NOSE["gripper_chassis"], held=HOLD)
        Pgb = b.boxed({n: w for n, w in Pg.items() if n != "grip_finger"})
        go = 0.0
        while go < 90.0 and not b.hits(b.boxed({"grip_finger": tf(s["grip_finger"], T6.M_grip(G, go + 10.0))}), Pgb):
            go += 10.0
        bx, by = T6.grip_brick_xy(G)
        brick = tf(s["b_red"], Tr(bx, by, b.FLOOR))
        phb = T6.grip_phi_brick()
        R["grip"] = dict(open=go, gap=T6.grip_gap(go), phb=phb, ahead=bx - NX)
        log(f"gripper_chassis: moving jaw opens {go:.0f} deg clear of everything (claws holding their tools); jaws {T6.G_GAP:.1f} mm apart when parallel, {T6.grip_gap(go):.0f} mm at the tips when open; "
            f"jaws {T6.G_F0:.0f}..{T6.G_F1:.0f} mm above the floor in the drawn standing stance")
        if T6.grip_gap(go) < 35.0:
            fails.append("gripper_chassis opens less than 35 mm")
        verdict(f"gripper_chassis: shut on a 2x4 brick lying on the floor, long side forward, centre {bx - NX:.0f} mm ahead of the nose (jaw at {phb:+.1f} deg), brick against body, jaw, servo and the rest of the robot",
                b.hits(b.boxed({"brick": brick}), dict(Pgb, **b.boxed({"grip_finger": tf(s["grip_finger"], T6.M_grip(G, phb))}))))
        XSg, YSg = T6.grip_xy(G)
        keepg = {"gripper lead (servo end, beside the saddle, clip)": s["grip_lead"],
                 "gripper lead (up beside the saddle)": box(NX + 0.3, NX + 6.2, -14.0, -11.05, G.RZ1 - 4.9, DZ1 + 2.2),
                 "gripper lead (over the saddle's edge)": box(NX + 0.3, NX + 6.2, -14.0, -5.7, DZ1 + 0.2, DZ1 + 2.2),
                 "gripper lead (over the nose to the cap's lead hole)": box(XO + 2.2, NX + 0.4, -11.0, -5.7, DZ1 + 0.2, DZ1 + 2.2)}
        verdict("gripper_chassis lead way: servo end, saddle clip, over the nose, down the right hip cap's lead hole, against every solid (robot standing, claws holding tools)", keep_check(keepg, Pg))
        verdict("gripper_chassis assembly: micro servo pushed UP into the mount plate's window", b.slide_check(s, ("grip_servo",), I4, (0, 0, -1), dict(grip_body=s["grip_body"])))
        verdict("gripper_chassis assembly: moving jaw pushed up onto the horn", b.slide_check(s, ("grip_finger",), I4, (0, 0, -1), dict(grip_body=s["grip_body"], grip_servo=s["grip_servo"]), steps=(0.5, 1, 2, 4, 8)))
        YCg = YSg - T6.mL / 2 + T6.mOFF
        drv("gripper_chassis ear screws, from above (tool on the bench)", [rod((XSg, YCg + sy * T6.mHOLE / 2, b.FLOOR + T6.G_EAR1 + T6.G_PLT + 1.6), (0, 0, 1)) for sy in (1, -1)], dict(grip_body=s["grip_body"], grip_servo=s["grip_servo"]))
        # scoop: pick-up stance; a front leg draws a brick in over a side lip
        SCN = NOSE["scoop"]
        x0s, xls, Fs = S3.geo(G)
        xmid = (x0s + xls) / 2
        PREP = dict(LOW, RL=(RL_PREP, A_LOW, 90.0 + A_LOW, 0.0))                              # left leg sweeps: the left REAR foot is first set forward
        PREPR = dict(LOW, RR=(RL_PREP, A_LOW, 90.0 + A_LOW, 0.0))
        verdict(f"scoop: body lowered {G.SC_UP:.0f} mm so that the tray lies on the floor (thighs {b.A0:.1f} -> {A_LOW:.1f} deg, shins plumb), whole robot", kit.all_hits(place_robot(s, LOW, body=CORE + SCN), skip))
        verdict(f"scoop: the same with the left rear hip turned to {RL_PREP:.0f} deg (its foot set forward before the left front foot is lifted), whole robot", kit.all_hits(place_robot(s, PREP, body=CORE + SCN), skip))
        footp = lambda q: mv(b.leg_mats(*q)["shin"], np.array([[b.SOLE_X, 0.0, -b.TIB]]))[0]
        def ik(p_, q0):
            f_ = lambda v: footp((v[0], v[1], v[2], 0.0)) - np.asarray(p_)
            for seed in (q0[:3], LOW["FL"][:3], (20.0, -5.0, 70.0), (50.0, -15.0, 40.0)):
                v, _, ok, _ = fsolve(f_, seed, full_output=True)
                if ok == 1 and np.abs(f_(v)).max() < 1e-6 and SWEEP_LIM[0] <= v[1] <= 60.0 and SWEEP_LIM[1] <= v[2] <= 120.0 and -30.0 <= v[0] <= 120.0:
                    return tuple(float(x) for x in v)
            return None
        floor_s = box(-300, 400, -300, 300, Fs - 20.0, Fs - 0.3)
        HXY = {True: (S3.BRICK[1] / 2, S3.BRICK[0] / 2), False: (S3.BRICK[0] / 2, S3.BRICK[1] / 2)}       # long side across the lip's line (pointing at the tray) / along it
        def leg_sweep(key, xf, held, phi=0.0, xb=None):
            xb = xf if xb is None else xb                                                     # the brick's x (the foot may be up to 4 mm behind its middle)
            """Foot of leg `key` drawn straight inward at x = xf, FOOT_UP above the floor. -> steps [(y, pose, inner face per brick orientation)], clashes, lifted pose"""
            sy = 1.0 if key == "FL" else -1.0
            base = PREP if key == "FL" else PREPR
            q, steps, bad, first = LOW["FL"][:3], [], set(), None
            ys_ = [float(y) for y in np.arange(126.0, 18.0, -1.0)]
            y0 = next((y for y in ys_ if ik((xf, y, Fs + FOOT_UP), q) and ik((xf, y, Fs + FOOT_UP + 25.0), q)), 60.0)       # the furthest spot the foot reaches, to 1 mm
            y1 = YH + (xf - XH) * math.tan(math.radians(HIP_IN + 0.2))                        # where the hip reaches its inward limit
            for y in [float(v) for v in np.arange(y0, y1 + 0.5, -3.0)] + [y1]:
                q2 = ik((xf, y, Fs + FOOT_UP), q)
                if q2 is None:
                    continue
                if q2[0] < HIP_IN:
                    break
                q = q2
                poses = [q + (phi,)]
                if not steps:                                                                 # the way there: the same spot with the foot 25 mm higher
                    up = ik((xf, y, Fs + FOOT_UP + 25.0), q)
                    first = up
                    poses = ([up + (phi,)] if up else []) + poses
                for qq in poses:
                    Pq = place_robot(s, dict(base, **{key: qq}), body=CORE + SCN, held=held)
                    A_ = {n: w for n, w in Pq.items() if n.startswith(key + ":")}
                    B_ = dict({n: w for n, w in Pq.items() if not n.startswith(key + ":")}, floor=floor_s)
                    bad |= set(b.hits(b.boxed(A_), b.boxed(B_)))
                face = {}
                for la, (hx, hy) in HXY.items():
                    sl = box(xb - hx, xb + hx, -300, 300, Fs + 0.1, Fs + FLR_B)
                    ys = []
                    for w in A_.values():
                        try:
                            c = w.intersect(sl)
                            if c.val().Volume() > 0.01:
                                bb_ = c.val().BoundingBox()
                                ys.append(bb_.ymin if sy > 0 else -bb_.ymax)
                        except Exception:
                            pass
                    face[la] = min(ys) if ys else 999.0
                steps.append((y, q, face, Pq))
            return steps, sorted(bad), first
        def brick_runs(key, xf, steps, ds=(20.0, 30.0, 40.0)):
            """Push-out model on the leg's solids: the brick's outer edge is never beyond the leg's inner face. -> {(d, la): (start ok, end y, inside)}, clashes"""
            sy = 1.0 if key == "FL" else -1.0
            out, bad = {}, set()
            for d in ds:
                for la, (hx, hy) in HXY.items():
                    e = S3.HW + d + hy                                                        # outer edge; centre d outside the lip
                    reach = steps[0][2][la] >= e - 0.01
                    for i, (y, q, face, Pq) in enumerate(steps):
                        e = min(e, face[la] - 0.05)
                        yc = e - hy
                        if i % 3 == 0 or i == len(steps) - 1:
                            z = Fs + 0.02 if yc - hy > S3.HW else Fs + S3.FLR + 0.05
                            bad |= set(b.hits(b.boxed({"brick": tf(s["b_red"], Tr(xf, sy * yc, z) @ Rz(90.0 if la else 0.0))}), b.boxed(Pq)))
                    out[(d, la)] = (reach, yc, S3.inside(G, xf, yc, hx, hy))
            return out, sorted(bad)
        SW, firsts, stm = {}, [], None
        for key, xs_, held, label in (("FL", (xmid - 15.0, xmid, xmid + 15.0), {}, "left front leg, claws empty"), ("FR", (xmid - 15.0, xmid, xmid + 15.0), {}, "right front leg, claws empty"),
                                      ("FL", (xmid,), HOLD, "left front leg holding the duster (right claw the leg mop)"), ("FR", (xmid,), HOLD, "right front leg holding the leg mop (left claw the duster)")):
            res, bad, badb, qs, n_ok = {}, [], [], [], 0
            for xf in xs_:
                steps, bd, up = leg_sweep(key, min(xf, xmid + FOOT_XMAX), held, PHG if held else 0.0, xf)
                bad += bd
                if not steps or up is None:
                    bad.append(f"no pose at x {xf:.0f}")
                    continue
                qs += [q for _, q, _, _ in steps] + [up]
                if key == "FL" and not held:
                    firsts.append(steps[0][1])
                    stm = steps if xf == xmid else stm
                rr, bb2 = brick_runs(key, xf, steps)
                badb += bb2
                res.update({(xf,) + k_: v_ for k_, v_ in rr.items()})
            qa = np.array(qs) if qs else np.zeros((1, 3))
            fail_ = [f"x {k_[0] - xmid:+.0f}, {k_[1]:.0f} mm out, {'long side towards the tray' if k_[2] else 'long side along the lip'}: {'beyond the foot' if not v_[0] else 'ends outside'}" for k_, v_ in res.items() if not (v_[0] and v_[2])]
            SW[label] = dict(leg=sorted(set(bad)), brick=sorted(set(badb)), fail=fail_, n=len(res), q=(qa.min(0), qa.max(0)), ends=[v_[1] for v_ in res.values() if v_[0]])
            txt = (f"scoop sweep, {label}: foot {FOOT_UP} mm above the floor drawn straight inward in 3 mm steps, {len(qs)} poses, hip {qa[:, 0].min():+.0f}..{qa[:, 0].max():+.0f}, thigh {qa[:, 1].min():+.0f}..{qa[:, 1].max():+.0f}, "
                   f"shin {qa[:, 2].min():+.0f}..{qa[:, 2].max():+.0f} deg")
            if held:
                log(f"{txt}: leg and tool against everything: {', '.join(sorted(set(bad))) or 'clear'}; brick: {', '.join(sorted(set(badb))) or 'clear'}; {len(res) - len(fail_)} of {len(res)} bricks end in the tray" + (f" ({'; '.join(fail_)})" if fail_ else ""))
            else:
                verdict(f"{txt}: that leg (lifted pose included) against tray, nose, cameras, chassis, the other three legs and the floor", sorted(set(bad)))
                verdict(f"scoop sweep, {label}: the brick, every third step, against leg, tray and the rest of the robot", sorted(set(badb)))
                verdict(f"scoop sweep, {label}: 2x4 brick with its centre 20, 30, 40 mm outside the side lip, both ways round, at the tray's middle and 15 mm ahead of and behind it: all {len(res)} end wholly on the tray's flat floor", fail_)
        # support with one front foot in the air
        fx_, fy_ = footp(LOW["FL"])[:2]
        rx_, ry_ = footp(PREP["RL"])[:2]
        def margin(c, poly):                                                                  # smallest distance from c to an edge of a convex polygon given counter-clockwise; negative = outside
            m_ = 1e9
            for i in range(len(poly)):
                p0, p1 = np.array(poly[i]), np.array(poly[(i + 1) % len(poly)])
                e = (p1 - p0) / np.linalg.norm(p1 - p0)
                m_ = min(m_, e[0] * (c[1] - p0[1]) - e[1] * (c[0] - p0[0]))
            return float(m_)
        xcg0 = cfg["scoop"]["xcg"] * cfg["scoop"]["full"] / cfg["scoop"]["empty"]             # basket empty: the furthest forward
        shifts = [LEG_OUT_G / cfg["scoop"]["empty"] * (np.array(footp(q_ + (0.0,))[:2]) - (fx_, fy_)) for q_ in firsts] or [np.zeros(2)]
        tri0 = [(fx_, -fy_), (-fx_, fy_), (-fx_, -fy_)]
        tri1 = [(fx_, -fy_), (-rx_, ry_), (-fx_, -fy_)]
        SUP = dict(plain=margin((xcg0, 0.0), tri0), prep=margin((xcg0, 0.0), tri1), out=min(margin((xcg0 + sh_[0], sh_[1]), tri1) for sh_ in shifts), xcg=xcg0, rl=RL_PREP,
                   tray=min(margin((xcg0 + sh_[0], sh_[1]), [(fx_, -fy_), (xls, -S3.HW), (xls, S3.HW), (-rx_, ry_), (-fx_, -fy_)]) for sh_ in shifts))
        verdict(f"scoop sweep: centre of mass inside the triangle of the three standing feet with the left front foot out at its furthest (left rear foot set forward, hip {RL_PREP:.0f} deg), by at least 5 mm",
                [] if SUP["out"] >= 5.0 else [f"margin {SUP['out']:.1f} mm"])
        log(f"scoop sweep, support: centre of mass {xcg0:.1f} mm ahead of the middle (basket empty; ASSUMED on the centre line). Three feet as they stand: {SUP['plain']:+.1f} mm from the triangle's edge (negative = outside); "
            f"with the rear foot of the sweeping side set forward: {SUP['prep']:+.1f} mm; with the sweeping leg stretched out as well (ASSUMED {LEG_OUT_G:.0f} g of it moves with the foot): {SUP['out']:+.1f} mm; counting the tray, which lies on the floor: {SUP['tray']:+.1f} mm")
        mid_i = min(range(len(stm)), key=lambda i: abs(stm[i][2][True] - (S3.HW + 10.0 + HXY[True][1]))) if stm else 0
        R["scoop_mid"] = (stm[mid_i][1], stm[mid_i][2][True] - 0.05 - HXY[True][1]) if stm else (LOW["FL"][:3], 60.0)
        R["scoop"] = dict(up=G.SC_UP, al=A_LOW, wide=2 * S3.HW, deep=G.SC_L - 2 * S3.WALL, SW=SW, SUP=SUP, foot_up=FOOT_UP, hip_in=HIP_IN, lim=SWEEP_LIM)
        log(f"scoop: tray {2 * S3.HW:.0f} mm wide, {G.SC_L - 2 * S3.WALL:.0f} mm long inside between a back and a front wall {S3.WH:.0f} mm high; both sides open, each with a lip {S3.LIP} mm high then a 45 deg ramp; rides {G.SC_UP:.0f} mm above the floor when standing")
        log(f"mop_chassis: plate {G.MP_L:.0f} mm long, {2 * G.MP_WB:.0f} to {2 * G.MP_WF:.0f} mm wide, {T6.SOFT_P:.0f} mm above the floor for the pad (ASSUMED thickness): the pad touches the floor in the drawn stance")
        R["swing"]["dock"] = swing_of(P0, BODY, False)
        R["swing"]["cameras only"] = swing_of(place_robot(s, body=CORE), CORE, False)
        # ---- electronics: Pis out with their cover, cameras onto the mount, what the cameras see
        rest = {n: w for n, w in P0.items() if n not in ("cover2", "pi_nav", "pi_tool") and not n.startswith("plug_")}
        bad = []
        for k in (0, 2, 5, 9, 14, 20, 27, 35):
            mvd = b.boxed({n: tf(P0[n], Tr(0, -k, 0)) for n in ("cover2", "pi_nav", "pi_tool")})
            bad += [f"{h} at {k} mm" for h in b.hits(mvd, b.boxed(rest))]
        verdict("assembly: Pi cover with both Pis on it pulled straight off the right side, robot standing with all four legs on, dock and tools on", bad)
        pis = dict(cover_pi=s["cover_pi"], pi_nav=P0["pi_nav"], pi_tool=P0["pi_tool"])
        drv("Pi screws (8 x M2.5 x 8), from the inside of the cover in the hand", [rod((x, PI_Y + EL.PI_T + 0.05, z), (0, 1, 0)) for x, z in pi_holes()], pis)
        verdict("assembly: camera mount lowered onto the front hip cap and the nose", b.slide_check(s, ("cam_mount",), I4, (0, 0, 1), dict(tub=s["tub"], cap_f=s["cap_f"])))
        an, at_ = EP.M_NAV, EP.M_TOOL
        verdict("assembly: navigation camera pushed forward against the uprights (mount on the bench)", b.slide_check(s, ("cam",), an, (-1, 0, 0), dict(cam_mount=s["cam_mount"]), steps=(0.5, 1, 2, 4, 8)))
        verdict("assembly: tooling camera pushed down against the arms (mount on the bench, navigation camera on)", b.slide_check(s, ("cam",), at_, tuple(-at_[:3, 0]), dict(cam_mount=s["cam_mount"], cam_nav=P0["cam_nav"]), steps=(0.5, 1, 2, 4, 8)))
        heads = lambda M: [mv(M, np.array([[-EL.C_T - 0.05, y, z]]))[0] for y, z in EL.C_HOLES]
        drv("navigation camera screws (4 x M2 x 8), from behind (mount on the bench, before the tooling camera)", [rod(p_, (-1, 0, 0)) for p_ in heads(an)], dict(cam_mount=s["cam_mount"], cam_nav=P0["cam_nav"]))
        drv("tooling camera screws (4 x M2 x 8), from above and behind (mount on the bench)", [rod(p_, tuple(-at_[:3, 0])) for p_ in heads(at_)], dict(cam_mount=s["cam_mount"], cam_nav=P0["cam_nav"], cam_tool=P0["cam_tool"]))
        drv("camera mount's M3, from above (robot standing; the two ribbons lifted aside)", [rod((EP.CAP_X, 0, DZ1 + EP.PL_T + 0.2), (0, 0, 1))], {n: w for n, w in P0.items() if not n.startswith("plug_rib")})
        REACH_XY = (NX + 50.0, 66.0)                                                          # a front claw reaching in and forward to pick, finger open: its sole here
        REACH = ik(REACH_XY + (b.FLOOR + 1.0,), STAND_Q) + (40.0,)
        verdict(f"both front claws reaching to pick (sole {REACH_XY[0] - NX:.0f} mm ahead of the nose, {REACH_XY[1]:.0f} mm out: hip {REACH[0]:+.0f}, thigh {REACH[1]:+.0f}, shin {REACH[2]:+.0f} deg, finger open 40), dock on, whole robot",
                kit.all_hits(place_robot(s, {"FL": REACH, "FR": REACH}, body=BODY), skip))
        def spot_pts(pose, sy):
            c = mv(b.leg_mats(*pose)["shin"], np.array([[XMS - 6.0, 0.0, -b.TIB]]))[0]
            c = np.array([c[0], sy * c[1], b.FLOOR + 0.4])
            return np.array([c] + [c + r_ * np.array([math.cos(a_), math.sin(a_), 0]) for r_, n_ in ((5.0, 6), (10.0, 8)) for a_ in np.linspace(0, 2 * math.pi, n_, endpoint=False)])
        def seen(M, pts, B):
            """-> (share in the field of view, share in view and not hidden, what hides)"""
            eye = EL.eye_of(M)
            inv = EL.in_view(M, pts)
            vis, by_ = 0, set()
            for p_, ok in zip(pts, inv):
                if ok:
                    d_ = (p_ - eye) / np.linalg.norm(p_ - eye)
                    blk = EL.blocker(eye, p_ - 0.7 * d_, B)
                    vis += blk is None
                    by_ |= {blk} if blk else set()
            return inv.mean(), vis / len(pts), sorted(by_)
        x0s, xls, Fs = S3.geo(G)
        XSg, YSg = T6.grip_xy(G)
        extra_t = dict(scoop=("tray floor / floor 20..40 mm outside the left lip / the right lip", [np.array([[x, y, Fs + S3.FLR + 0.4] for x in np.linspace(x0s + 6, xls - 6, 7) for y in np.linspace(-15, 15, 5)])]
                              + [np.array([[x, sy_ * (S3.HW + d_), b.FLOOR + 0.4] for x in np.linspace(xmid_ - 31, xmid_ + 31, 7) for d_ in (12.0, 20.0, 30.0, 40.0, 48.0)]) for sy_ in (1, -1) for xmid_ in ((x0s + xls) / 2,)]),
                       gripper_chassis=("floor between the chassis gripper's jaws", [np.array([[x, y, b.FLOOR + 0.4] for x in np.linspace(XSg + 8, XSg + T6.G_LEN - 2, 7) for y in np.linspace(YSg - T6.G_FIX + 2, YSg - T6.G_IN - 2, 3)])]))
        V = {}
        grid = EL.ray_grid(an)
        for cn in ("dock", "gripper_chassis", "scoop", "mop_chassis"):
            bodyc = BODY if cn == "dock" else CORE + NOSE[cn]
            row = {}
            for pn, pose in (("stance", STAND_Q), ("reach", REACH)):
                Bq = b.boxed(place_robot(s, {"FL": pose, "FR": pose}, body=bodyc))
                for side, sy in (("left", 1.0), ("right", -1.0)):
                    row[f"{side} claw, {pn}"] = seen(at_, spot_pts(pose, sy), Bq)
                if pn == "stance" and cn in extra_t:
                    row[extra_t[cn][0]] = [seen(at_, pts_, Bq) for pts_ in extra_t[cn][1]]
            Bw = b.boxed(P0 if cn == "dock" else place_robot(s, HOLD_Q, body=bodyc, held=HOLD))   # walking: tools in the claws (dock: parked)
            eye = EL.eye_of(an)
            blk = [EL.blocker(eye, eye + 400.0 * d_, Bw) for d_ in grid]
            row["nav blocked"] = (sum(x is not None for x in blk) / len(blk), sorted({x.split(":")[-1] for x in blk if x}))
            V[cn] = row
            log(f"cameras, {cn}: " + "; ".join(f"{k_} " + " / ".join(f"{100 * v_[0]:.0f} % in view, {100 * v_[1]:.0f} % seen" + (f" (hidden by {', '.join(v_[2])})" if v_[2] else "") for v_ in (vv if isinstance(vv, list) else [vv])) for k_, vv in row.items() if k_ != "nav blocked")
                + f"; navigation camera: {100 * row['nav blocked'][0]:.0f} % of its view blocked within 400 mm" + (f" (by {', '.join(row['nav blocked'][1])})" if row['nav blocked'][1] else ""))
        ends = EL.frustum_wire(at_, b.FLOOR)[1]
        R["view"] = dict(V=V, nav_h=EL.eye_of(an)[2] - b.FLOOR, tool_h=EL.eye_of(at_)[2] - b.FLOOR, foot=[(float(e[0] - NX), float(e[1])) for e in ends], reach=REACH[0], reach_xy=(REACH_XY[0] - NX, REACH_XY[1]), rib=dict(R_LEN))
        log(f"cameras: navigation lens {R['view']['nav_h']:.0f} mm above the floor, level, lens front {NX - EL.eye_of(an)[0] + 0.6:.1f} mm behind the nose's face; tooling lens {R['view']['tool_h']:.0f} mm up, {PITCH_T:.0f} deg below level; "
            f"it sees the floor from {ends[0][0] - NX:.0f} mm ahead of the nose ({2 * abs(ends[0][1]):.0f} mm wide there) to {ends[2][0] - NX:.0f} mm ahead ({2 * abs(ends[2][1]):.0f} mm wide); ribbons drawn {R_LEN['nav']:.0f} and {R_LEN['tool']:.0f} mm long")
        # ---- ranges
        bodyb = b.boxed({n: P0[n] for n in BODY})
        body_rear = b.boxed({n: P0[n] for n in CORE})
        for label, kind, body in (("claw leg", "claw", bodyb), ("rear leg", "stock", body_rear)):
            b.use(groups_of(kind))
            oth = others if kind == "claw" else None
            h = b.sweep(lambda t: b.pose_hits(s, body, t, b.A0, b.PSI0, oth), b.SPLAY)
            k = b.sweep(lambda x: b.pose_hits(s, body, b.SPLAY, x, 90.0), b.A0)
            j = b.sweep(lambda x: b.pose_hits(s, body, b.SPLAY, b.A0, x), b.PSI0, span=235)
            R[label] = (h, k, j)
            log(f"{label}: hip {h[0]:+.0f}..{h[1]:+.0f} (stops {', '.join(h[2]) or 'none'} | {', '.join(h[3]) or 'none'}); knee {k[0]:+.0f}..{k[1]:+.0f} (stops {', '.join(k[2]) or 'none'} | {', '.join(k[3]) or 'none'}); "
                f"ankle {j[0]:+.0f}..{j[1]:+.0f} with the thigh as drawn (stops {', '.join(j[2]) or 'none'} | {', '.join(j[3]) or 'none'})")
        b.use(b.GROUPS_C)
        fo = 0.0
        while fo < 150.0 and not b.finger_hits(s, fo + 5.0):
            fo += 5.0
        fs = 0.0
        while fs < fo and not b.pose_hits(s, bodyb, b.SPLAY, b.A0, b.PSI0, phi=fs + 5.0):
            fs += 5.0
        R["finger"] = (fo, fs)
        verdict("finger (2 mm pad) shut on the thumb's pad", b.finger_hits(s, 0.0))
        log(f"finger opens {fo:.0f} deg against its own claw, {fs:.0f} deg in the drawn stance")
        # ---- assembly
        s2 = dict(s, deck=s["cap_f"].union(body_solid(s, "cap_r")))                              # the base's proofs take the two caps as its deck
        for label, bad in b.assembly_check(s2):
            verdict(f"assembly {label.replace('deck', 'hip cap')}", bad)
        verdict("assembly: board (with its parts) pushed onto its standoffs from outside", b.slide_check(s, ("board", "parts"), I4, (0, 1, 0), dict(tub=s["tub"])))
        verdict("assembly: cover pushed on from outside, over board and standoffs", b.slide_check(s, ("cover",), I4, (0, 1, 0), dict(tub=s["tub"], board=s["board"], parts=s["parts"])))
        hips = {n: w for n, w in legs.items() if n.split(":")[1] in ("hip", "horn_hip", "plug_hip")}
        verdict("assembly: hip cap lowered onto the two hip servos", b.slide_check(s, ("cap_f",), I4, (0, 0, 1), dict(hips, tub=s["tub"])))
        verdict("assembly: basket (bail folded) lowered into the well, robot standing, covers and caps on", b.slide_check(s, ("basket", "bail"), I4, (0, 0, 1), dict({n: P0[n] for n in CHASSIS + DOCKSET}, **legs),
                                                                                                        steps=(2, 5, 9, 14, 20, 27, 35, 50, 70)))
        verdict("assembly: dock slid down the nose rail", b.slide_check(s, ("dock",), I4, (0, 0, 1), dict(tub=s["tub"], cap_f=s["cap_f"])))
        verdict("assembly: dock, the same, first 26 mm, against camera mount and both cameras", b.slide_check(s, ("dock",), I4, (0, 0, 1), {n: P0[n] for n in CAMS[:3]}, steps=(2, 5, 9, 14, 20, 26)))
        for label, bad in b.driver_check(s2):
            if "knee case screws" not in label:                                                   # the base tries these at 45 deg only, where a pod is in the way; own check below
                verdict(f"driver {label.replace('deck', 'hip cap')}", bad)
        R["knee_screw_deg"] = None
        for th in (45.0, 30.0, 15.0, 0.0, 60.0, 75.0, 90.0):                                      # knee case screws: find a hip angle at which all four can be driven, everything else in place
            Hm = Tr(XH, YH, 0) @ Rz(th)
            rods = {f"driver {i}": rod((b.XK + b.CASE_H1, sy * b.PW, b.KZ + sz * b.CASE_HX), (0, sy, 0), Hm) for i, (sy, sz) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1)))}
            fixed = dict({n: w for n, w in P0.items() if not n.startswith("FL:") and n not in CAMS}, coxa=tf(s["coxa"], Hm), knee=tf(s["knee"], Hm))
            if not b.hits(b.boxed(rods), b.boxed(fixed)):
                R["knee_screw_deg"] = th
                break
        verdict(f"driver knee case screws, from both sides of the cradle: all four reachable with the hip turned to {R['knee_screw_deg']} deg, the robot otherwise assembled and standing but the camera mount off (one M3; it stands in the inner driver's way)", [] if R["knee_screw_deg"] is not None else ["no angle found"])
        drv("board and cover screws, from outside (robot standing, both sides)", [rod((x, sy * (HWO + 1.7), z), (0, sy, 0)) for sy in (1, -1) for x, z in SCX], dict(P0))
        drv("dock lock, from the front (robot standing, tools parked)", [rod((NX + 8.5, 0, ZL_NOSE), (1, 0, 0))], dict(P0))
        log(f"checks done, {time.time() - T0:.0f} s; {'ALL PASSED' if not fails else 'FAILED: ' + str(fails)}")
        if not spp:
            raise SystemExit
        # ================================================================= files
        os.makedirs(OUT, exist_ok=True)
        for f in os.listdir(OUT):
            if f.endswith(".step"):
                os.remove(os.path.join(OUT, f))
        okall = True
        for fname, n, hand, k, mat in PRINTED:
            sol = b.mirror_y(s[n]) if hand == "R" else s[n]
            ok, ns, v = b.export_step(sol, os.path.join(OUT, f"{fname}.step"))
            okall &= ok and abs(v - s[n].val().Volume()) < 1.0
            if not ok:
                log(f"STEP FAILED: {fname}: {ns} solids, {v:.0f} mm3")
        if not okall:
            fails.append("STEP export")
        log(f"STEP: {len(PRINTED)} files written and read back: {'each one valid solid, volume as built' if okall else 'SOME FAILED'}")
        import parts_md
        parts_md.write(sys.modules[__name__], dict(rows=rows, R=R, fails=fails, okall=okall, mass=mass, full=full, cav=cav, nbr=nbr, tq=tq, size=hi - lo, size2=hi2 - lo2, top=hi[2], g_nylon=g_nylon, g_tpu=g_tpu, pieces=pieces,
                                                   cfg=cfg, heavy=heavy, core=core, gm=gm))
        pickle.dump((R, cfg, tq, mass, cav, nbr, pieces, hi, lo, bx, by, fails), open(CACHE, "wb"))
    # ================================================================= picture: six panels, every tool fitted and named
    at = b.at
    BLUE, CLOTH, PAD, GREEN, PINK = "#7fb2e5", "#f4d21f", "#27a3d6", "#8bc34a", "#e667af"
    COL = dict(b.COLOURS, basket="#f7f3e8", bail="#2c3644", cover="#e2ded4", cap_f="#b3aea3", parts="#e8e4d8", dock="#f3b53a", duster=BLUE, mop_leg=BLUE, duster_soft=CLOTH, mop_leg_pad=PAD, mop_pad=PAD,
               mop_chassis=BLUE, grip_body=GREEN, grip_finger="#d7ecb5", grip_servo=b.COLOURS["micro"], scoop_tray=PINK, scoop_finger="#fbd3ea", scoop_servo=b.COLOURS["micro"], cover_pi="#e2ded4", pi="#1f7a45", cam="#2f9e63", cam_mount="#ff8c42", plug_rib_nav="#e6007e", plug_rib_tool="#e6007e", plug_lead_pi="#c23b3b", cone="#ffe600", board="#1f7a45", b_red="#d0170f", b_yellow="#f5b50f", b_blue="#0f45c4")
    FONT = lc.font(21, True)
    W2F = Tr(0, 0, -b.FLOOR)
    def spot(its, name, k=0, top=False):                                                      # world point on the k-th solid of that name in a picture
        Q = [mv(M, PTS[n]) for n, M in its if n == name][k]
        c = (Q.min(0) + Q.max(0)) / 2
        if top:
            c[2] = Q.max(0)[2]
        return c
    def panel(fname, its, cam_d, dist, target, labels):
        cam = at(target, cam_d, dist)
        p = lc.shot(fname, files, its, cam=cam, target=target, fov=24, colours=COL, floor=0.0, spp=spp)
        return T6.annotate(p, cam, target, 24, [(txt, spot(its, n, k, tp), off) for txt, n, k, tp, off in labels], FONT)
    bricks_cfg = [("b_red", Tr(bx, by, b.FLOOR))]
    open40 = dict(FL=(b.SPLAY, b.A0, b.PSI0, 40.0))
    ia = items(open40, extra=bricks_in())
    r1 = panel(f"{PRE}_a.png", ia, (0.78, 0.42, 0.50), 1010, (16, 0, 36),
               [("basket", "basket", 0, True, (-40, -150)), ("gripper_leg (left claw, open)", "cshin", 0, False, (200, 90)), ("gripper_leg (right claw)", "cshin", 1, False, (-120, -120)),
                ("duster, parked", "duster_soft", 0, False, (-150, 110)), ("mop_leg, parked", "mop_leg_pad", 0, False, (120, 90)), ("dock", "dock", 0, True, (190, -10)),
                ("navigation camera", "cam", 0, False, (60, -190)), ("tooling camera", "cam", 1, True, (-80, -200))])
    ib = items(dict(FL=SEAT_Q), body=CORE + ("dock",) + tuple(n + "@R" for n in LEGTOOLS["mop_leg"]), held=dict(FL=LEGTOOLS["duster"]), extra=bricks_in())
    r2 = panel(f"{PRE}_b.png", ib, (0.88, -0.24, 0.40), 600, (124, 8, 26),
               [("duster in the left claw", "duster_soft", 0, False, (150, 130)), ("gripper_leg (left claw)", "cshin", 0, True, (130, -90)), ("dock", "dock", 0, True, (-60, -170)), ("mop_leg, parked", "mop_leg_pad", 0, False, (-150, 130))])
    front = (0.80, 0.46, 0.44)
    gopen = dict(grip_finger=T6.M_grip(G, 35.0))
    ic = items(HOLD_Q, body=CORE + NOSE["gripper_chassis"], held=HOLD, moved=gopen, extra=bricks_in() + bricks_cfg)
    r3 = panel(f"{PRE}_c.png", ic, front, 640, (NX + 6, 0, 34),
               [("gripper_chassis", "grip_body", 0, True, (170, -120)), ("its jaws, open 35 deg", "grip_finger", 0, False, (-60, 130)), ("duster in the left claw", "duster_soft", 0, False, (110, 100)),
                ("mop_leg in the right claw", "mop_leg_pad", 0, False, (-40, 120)), ("basket", "basket", 0, True, (-180, -60))])
    swl = R["scoop"]["SW"]["left front leg, claws empty"]
    x0p, xlp, Fp = S3.geo(G)
    QMID = tuple(R["scoop_mid"][0]) + (0.0,)                                                    # the left leg mid-sweep, robot in the pick-up stance
    loose = [("b_yellow", Tr((x0p + xlp) / 2, R["scoop_mid"][1], Fp + 0.02) @ Rz(90)), ("b_red", Tr(xlp - 20, -3, Fp + S3.FLR + 0.05) @ Rz(90)), ("b_red", Tr(xlp + 30, -60, Fp) @ Rz(-35))]
    id_ = items(dict(LOW, FL=QMID, RL=(RL_PREP, A_LOW, 90.0 + A_LOW, 0.0)), body=CORE + NOSE["scoop"], extra=bricks_in() + loose, drop=G.SC_UP)
    r4_ = panel(f"{PRE}_d.png", id_, (0.74, 0.50, 0.46), 640, (NX + 30, 16, 20),
                [("scoop: tray", "scoop_tray", 0, False, (-170, 150)), ("front leg sweeping", "cshin", 0, False, (190, -120)), ("tooling camera", "cam", 1, True, (-230, 40)), ("basket", "basket", 0, True, (60, -40))])
    ie = items(HOLD_Q, body=CORE + NOSE["mop_chassis"], held=HOLD, extra=bricks_in())
    r5 = panel(f"{PRE}_e.png", ie, front, 640, (NX + 6, 0, 34),
               [("mop_chassis (plate)", "mop_chassis", 0, True, (190, -110)), ("its pad", "mop_pad", 0, False, (60, 120)), ("duster in the left claw", "duster_soft", 0, False, (110, 100)),
                ("mop_leg in the right claw", "mop_leg_pad", 0, False, (-40, 110))])
    ig = items(body=tuple(n for n in BODY if n not in ("cover", "cover2", "basket", "bail", "tub")))      # cut away: both covers and the basket taken off
    r7 = panel(f"{PRE}_g.png", ig, (0.46, -0.66, 0.60), 660, (22, -4, 22),
               [("Pi (navigation)", "pi", 0, False, (-190, 150)), ("Pi (tooling)", "pi", 1, False, (-60, 190)), ("navigation camera", "cam", 0, False, (170, 120)), ("tooling camera", "cam", 1, True, (170, -40)),
                ("camera ribbons (magenta)", "plug_rib_nav", 0, False, (40, 230)), ("Pi leads to the main board (red)", "plug_lead_pi", 0, False, (-200, 200)), ("main board", "board", 0, True, (-200, -160)),
                ("camera mount", "cam_mount", 0, False, (200, 40))])
    ih = items(LOW, body=tuple(n for n in CORE if n != "cover") + NOSE["scoop"] + ("cone",), extra=bricks_in() + [loose[-1]], drop=G.SC_UP)
    r8 = panel(f"{PRE}_h.png", ih, (0.52, 0.62, 0.58), 800, (NX + 26, 6, 16),
               [("main board", "board", 0, False, (-150, 110)), ("tooling camera", "cam", 1, True, (-170, -110)), ("navigation camera", "cam", 0, False, (150, -150)), ("what the tooling camera sees", "cone", 0, False, (120, 150))])
    lay, sizes, rot = [], {}, {}
    down = Ry_up(90.0)
    for fname, n, hand, k, mat in PRINTED:
        Rm = down if n in ("shin", "cshin", "finger", "shoe", "cap", "fpad", "boot") else np.eye(4)
        if hand == "R":
            Rm = Rm @ MIR
        Q = mv(Rm, np.array([[x, y, z] for x in (info[n][1][0], info[n][2][0]) for y in (info[n][1][1], info[n][2][1]) for z in (info[n][1][2], info[n][2][2])]))
        rot[fname] = (n, Rm, Q.min(0), Q.max(0))
        sizes[fname] = tuple((Q.max(0) - Q.min(0))[:2])
    order = sorted(sizes, key=lambda f: -sizes[f][1])
    LW = 520.0
    pos, depth = kit.shelf({f: sizes[f] for f in order}, LW, gap=14.0)
    laid = {}
    for f, (cx_, cy) in pos.items():
        n, Rm, qlo, qhi = rot[f]
        laid[f] = len(lay)
        lay.append((n, Tr(cx_ - (qlo[0] + qhi[0]) / 2 - LW / 2, depth / 2 - cy - (qlo[1] + qhi[1]) / 2, -qlo[2]) @ Rm))
    t = (0, 0, 0)
    cam = at(t, (-0.12, 0.45, 0.88), 0.86 * max((LW + 70) / 0.37, (depth + 70) / 0.235))
    r6 = lc.shot(f"{PRE}_f.png", files, lay, cam=cam, target=t, fov=24, colours=COL, floor=0.0, spp=spp)
    def lspot(f):
        Q = mv(lay[laid[f]][1], PTS[lay[laid[f]][0]])
        return (Q.min(0) + Q.max(0)) / 2
    T6.annotate_rows(r6, cam, t, 24, [("basket", lspot("basket")), ("gripper_leg: claw shin", lspot("cshin_L")), ("gripper_leg: finger", lspot("finger_L")), ("gripper_chassis: body", lspot("gripper_chassis_body")),
                                      ("gripper_chassis: jaw", lspot("gripper_chassis_finger")), ("scoop: tray", lspot("scoop_tray")), ("mop_chassis", lspot("mop_chassis")), ("duster", lspot("duster_L")), ("mop_leg", lspot("mop_leg_R")),
                                      ("dock", lspot("dock"))], FONT)
    gr, sc, vw = R["grip"], R["scoop"], R["view"]
    lc.sheet(os.path.join(OUT, "assembly.png"), "Boards on edge either side of a sunken basket, XL330 size: the printed set with the six tools",
             [f"Standing {(hi - lo)[0]:.0f} x {(hi - lo)[1]:.0f} x {hi[2]:.0f} mm with the dock, {cfg['dock']['empty']:.0f} g without battery. Basket {cav:.0f} ml, {nbr} loose 2x4 bricks. {pieces} printed pieces from {len(PRINTED)} files. 12 x XL330 size servos; 3 micro servos. 1 board, 2 Pi, 2 cameras.",
              f"The nose rail takes ONE of: dock, gripper_chassis, scoop, mop_chassis (one M3 each). The dock parks the duster and the leg mop; a claw takes them by itself. Front knee at most {100 * tq['full'][0] / b.RATED_KNEE:.0f} % of stall in a trot. CAD only."],
             [(r1, "1  Dock on the nose: duster and mop_leg parked, claws free (gripper_leg), basket\nThe claws change these two tools by themselves. The basket sits between the board pod and the Pi pod."),
              (r2, f"2  Left claw shut on the duster's wedge handle, duster seated in its socket (seen from the front)\nIn: up {CONE + 1:.0f} mm with knee and ankle. Out of the claw: finger opens, hip turns {R['release_deg']:.0f} deg."),
              (r3, f"3  gripper_chassis on the nose rail (dock off): takes a 2x4 brick from the floor\nOne micro servo, shaft down; jaws open to {gr['gap']:.0f} mm. The claws carry the duster and the leg mop."),
              (r4_, f"4  scoop (a plain tray, open at both sides), body lowered {sc['up']:.0f} mm: a front leg draws a brick in\nOver the side lip. The left rear foot is set forward first; three feet carry the body."),
              (r5, "5  mop_chassis on the nose rail, its pad on the floor; duster and mop_leg in the claws\nPads (hook-and-loop) and the duster's cloth are bought parts, drawn as placeholders."),
              (r7, f"7  Electronics; tub, covers and basket not drawn: main board, two Pi Zero 2 W\nRibbons (magenta): over the mount, down the front duct, under the basket, up to each Pi. Lenses {vw['nav_h']:.0f} / {vw['tool_h']:.0f} mm up."),
              (r8, f"8  Left cover off: main board. Yellow: the tooling camera's view\n{PITCH_T:.0f} deg down: floor {vw['foot'][0][0]:.0f} to {vw['foot'][2][0]:.0f} mm ahead of the nose. Shares in PARTS.md."),
              (r6, f"6  Every printed file, one of each ({len(PRINTED)} files; quantities in PARTS.md)\nLeft and right hands are separate files.")],
             [("tub", COL["tub"]), ("covers", COL["cover"]), ("basket", COL["basket"]), ("main board, Pis", COL["board"]), ("cameras", COL["cam"]), ("camera mount", COL["cam_mount"]), ("ribbons", COL["plug_rib_nav"]), ("dock", COL["dock"]), ("duster / mop_leg / mop plate", BLUE), ("cloth", CLOTH), ("pads", PAD),
              ("gripper_chassis", GREEN), ("scoop", PINK), ("hip bracket", COL["coxa"]), ("thigh", COL["link"]), ("shin / claw shin", COL["shin"]), ("finger", COL["finger"]), ("servos", COL["hip"]), ("TPU", COL["shoe"])], cols=2)
    log(f"assembly.png written, {time.time() - T0:.0f} s; {'ALL PASSED' if not fails else 'FAILED: ' + str(fails)}")
