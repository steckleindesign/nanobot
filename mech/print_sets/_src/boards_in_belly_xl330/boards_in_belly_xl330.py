"""Print set "boards_in_belly_xl330" (2026-12-24): the r4_boards_in_belly concept on the shared XL330 base, as a COMPLETE set of printable parts.

Idea kept from the concept: both boards lie flat and low in the belly, 12 mm apart; one deep lift-out basket sits over them between the
hips, its rim level with the knee servos' tops; tapered tool sockets that open DOWNWARDS hang in front of the nose and a front claw
docks its tool into them. The thighs stand at -20 deg instead of -10, which lifts the body by what the deeper belly hangs down.

Built on ../base_xl330 (imported, not edited): its hip brackets, thighs, shins, claws and all servo fits are used as they are.
New here: `tub` (deeper bay, no separate pan: the boards go in from above), `deck` (a ring: the basket passes through it), `basket`,
`dock` (on the nose rail, with a second rail on its front), and the 2026-12-24 tool set: `duster_L` and `mop_leg_R` (claw-held, parked in
the dock), `gripper_chassis_body` + `gripper_chassis_finger`, `scoop`, `mop_chassis` (nose tools, see nosetools.py). The claws are `gripper_leg`. Two base values are changed through the module's globals:
RP (finger pad 2.0 mm thick instead of 1.5: JLCPCB's minimum part is 2 x 2 x 10) and the drawn stance A0.

Tools are CLAW-HELD, no latch: each tool has a wedge handle that fills the gap between the thumb pad and the finger pad with the finger
PHI_T open. The wedge is thick at the bottom, so it cannot ride up; a ledge under the finger's tip stops it sliding down; a cheek
against the thumb's side sets it sideways. In the dock the tool hangs by a square 10 deg taper, held by a 6 x 2 magnet pair.

Frames, angles and hands: as base_xl330 (chassis X forward, Y left, z = 0 underside of the hip servos; shin frame: ankle axis at the
origin, stick along -z, x outward when the shin is plumb). Tools are drawn in the shin frame of the FRONT LEFT claw, as held.
Run: SHELL_TMP=<dir> uv run -q --with cadquery --with mitsuba --with numpy --with scipy --with pillow python boards_in_belly_xl330.py [spp] [check]
  check -> numbers and all checks only; otherwise also ../../boards_in_belly_xl330/*.step, PARTS.md, assembly.png"""
import sys, os, math
import numpy as np
import cadquery as cq
from scipy.optimize import least_squares
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.abspath(os.path.join(HERE, "..", "base_xl330")))
import base_xl330 as b
import kit
import nosetools as nt
import eyes
from base_xl330 import box, rbox, zc, yc, xc, dovetail_x, slot_x, Tr, Rz, Ry_up, mv, tf, ext, mirror_y, lc
from base_xl330 import XH, YH, XE, XO, XI, NX, YW, YG, YIN, YB, HC, W, c, DZ0, DZ1, KZ, XK, FEM, TIB, SPLAY, M2, M2H, M3, RAIL_D, RAIL_F, XM, JW, PX, PZ, TOPSCREWS, POSTS, LEADX, NUTZ
SLUG, PRE = "boards_in_belly_xl330", "bbx"
OUT = os.path.abspath(os.path.join(HERE, "..", "..", SLUG))
frust = kit.frust

# ================================================================= changes to the base (module globals; the base file is not edited)
b.RP = 2.0                           # finger pad 2.0 thick (base 1.5): JLCPCB PA12 / TPU minimum part 2 x 2 x 10
A0 = -20.0                           # thighs 20 deg below level in the drawn stance (base -10): lifts the body 7.7 mm
PSI0 = 90.0 + A0
b.A0, b.PSI0 = A0, PSI0
b.ZA0 = KZ + FEM * math.sin(math.radians(A0))
b.XA0 = XK + FEM * math.cos(math.radians(A0))
b.FLOOR = FLOOR = b.ZA0 - TIB
b.WALK = WALK = (SPLAY, A0, PSI0, 0.0)
# ================================================================= what stands under the basket, from below (mm)
PANF, UNDER, PCB, GAP, OVER, AIR, WT = 2.0, 3.0, 1.6, 12.0, 6.0, 0.4, 2.0
#   belly floor; pin tails under the main board; board; between the boards (ASSUMED 12: needs right-angle plugs); parts on the upper board (ASSUMED 6);
#   air; basket floor and walls
ZP = -20.0                           # underside of the belly (base -13)
BZ = ZP + PANF + UNDER               # underside of the main board
B2Z = BZ + PCB + GAP                 # top of the standoffs = underside of the Pi frame (12 mm for parts on the main board, 3 under it)
# ELECTRONICS CHANGE 2026-12-24: the second board is gone. On the four standoffs now stands a printed Pi frame, on it TWO Pi Zero 2 W one above the other (see eyes.py)
PIZ1 = B2Z + eyes.FR_T + eyes.BOSS   # underside of the lower Pi (navigation)
PIZ2 = PIZ1 + eyes.PI_T + eyes.SPACER  # underside of the upper Pi (tooling)
ZBU = PIZ2 + eyes.PI_T + eyes.PI_UP + AIR  # underside of the basket
ZIN = ZBU + WT                       # inside floor of the basket
RIM = KZ + W / 2                     # rim level with the knee servos' tops
SH = DZ1 + 0.1                       # underside of the basket's shoulder: it rests on the deck ring
b.ZF0, b.BZ, b.B2Z, b.PILLAR = ZP, BZ, B2Z, GAP
RCUT = 27.0                          # basket keeps this far from each hip axis (the hip bracket's tail sweeps 24.8)
LOW = (XI - 3.0, YB - 0.5)           # half size of the basket inside the bay: 3 mm lead duct at each end, 0.5 to the side walls
UP = (52.0, 44.0)                    # half size of the basket above the deck
BRICK_ML, BRICK_G = 5.73, 2.3
# ================================================================= tools and dock
PHI_T = 14.0                         # finger opening on a tool's handle
TH_D, AL_D = 0.0, 0.0                # docking pose of the front left leg: hip straight ahead, thigh level, shin plumb
HT1 = -47.0                          # top of the handle's wedge (shin frame)
HA1 = -58.0                          # top of arm and cheek = foot of the taper: low enough for the claw's housing to come down over the dock by PULL
LEDGE = 4.0                          # ledge under the finger's tip
HYE = -3.0                           # the handle ends here inside the jaws (it enters from the -y side): 10.4 mm of the 26 mm jaws, so that a docked
                                     # tool keeps clear of the same leg's claw when it walks
CHK = 2.6                            # cheek against the thumb's -y side
XT_, YT_ = -16.0, -25.5              # taper axis, shin frame
CT, CONE, TAN, SLK = 7.5, 10.0, math.tan(math.radians(10.0)), 0.15    # taper: half width at its foot, height, 10 deg, clearance per side when seated
LEAD = 1.5                           # 45 deg lead-in round the socket's mouth
BH = 11.5                            # half size of a socket block
ARMT = 8.0                           # arm thickness
MAGR, MAGT = 3.1, 2.1                # pockets for 6 x 2 mm disc magnets (taper top and socket roof)
PULL = 12.0                          # the claw pulls a tool this far down before it swings away
ZD0 = HA1 + 0.3                      # underside of the socket block (0.3 above the arm)
ZR = HA1 + CONE + 0.3                # socket roof
ZD1 = ZR + MAGT + 2.0                # top of the socket block
AX0, AX1, AY0 = XT_ - CT, 1.0, YT_ - CT
AZ0 = HA1 - ARMT
BARW, BARX0, BARX1 = 10.6, -30.0, -3.0   # work bar under the arm: width in y, inner and outer end in x
WZ0 = -TIB + 0.5                     # underside of the duster's clip bar (sole at -TIB)
DBX0 = -33.0                         # inner end of the duster's bar
SLOTW, SLOTD = 3.0, 8.5              # duster: slot for the folded cloth strip, open downwards and at both ends
CLOTH = 12.0                         # the cloth hangs this far below the sole (bought, soft)
MPX0, PADL = -38.0, 3.0              # leg mop: inner end of the pad plate; pad thickness under it (hook-and-loop + microfibre, ASSUMED)
DOCKT = 9.0                          # the dock's slider is this thick; its front face carries a second rail for the nose tools
DROP = 12.0                          # CROUCH for the chassis gripper and the scoop: the body this far down (the docked leg mop's pad then 0.7 above the floor)
A_C = math.degrees(math.asin(math.sin(math.radians(A0)) + DROP / FEM))               # thigh angle of the crouch, shins plumb
ZAD = KZ + FEM * math.sin(math.radians(AL_D))                         # ankle height at the docking pose
M_D = Tr(XH, YH, 0) @ Rz(TH_D) @ b.M_shin(AL_D, 90.0 + AL_D)      # shin frame -> chassis at the docking pose (pure turn about z: the shin is plumb)

def _finger_line():                  # the finger pad's face with the finger PHI_T open: x as a function of z (shin frame); lowest point of the finger
    R = b.Rd(PHI_T)
    a, e = [(R @ np.array([XM, 0, z, 1.0]))[[0, 2]] for z in (b.ZTD + 1.0, b.ZPF)]
    xf = lambda z: a[0] + (z - a[1]) * (e[0] - a[0]) / (e[1] - a[1])
    P = b.poly_finger()
    zmin = min((R @ np.array([p[0], 0, p[1], 1.0]))[2] for p in P)
    return xf, zmin
XF, ZTIP = _finger_line()
ZL = ZTIP - 0.4                      # top of the ledge
HB = ZL - 2.5                        # underside of the handle

def handle():                        # shin frame, as held by the front left claw
    xt = XM - 0.05
    P = [(xt, HB), (xt, HT1), (XF(HT1) + 0.05, HT1), (XF(ZL) + 0.05, ZL), (XF(ZL) + 0.05 - LEDGE, ZL), (XF(ZL) + 0.05 - LEDGE, HB)]
    h = ext(P, -JW - 0.4, HYE)                                                       # wedge between the pads + ledge under the finger's tip
    h = h.union(box(XF(ZL) + 0.05 - LEDGE, AX1, -JW - 0.4 - CHK, -JW - 0.4, HB, HA1))  # cheek: stops against the thumb's side
    h = h.union(box(AX0, AX1, AY0, -JW - 0.4, AZ0, HA1))                             # arm, beside the finger
    h = h.union(frust(CT, CT - CONE * TAN, HA1, HA1 + CONE).translate((XT_, YT_, 0)))  # taper
    return h.cut(zc(XT_, YT_, MAGR, HA1 + CONE - MAGT, HA1 + CONE + 1))               # magnet in the taper's top

BYC = AY0 + BARW / 2
XPIN, ZPIN = DBX0 + 5.2, WZ0 + 5.0      # the pin is in the part of the bar that stands clear of the arm (both faces free)
assert XPIN + 3.3 < AX0
def _finger_xmin():                  # the finger's furthest point in -x with the finger PHI_T open on a handle (shin frame)
    R = b.Rd(PHI_T)
    return min((R @ np.array([p[0], 0, p[1], 1.0]))[0] for p in b.poly_finger())
PADDLE, PADH = 30.0, 4.0             # the duster's paddle reaches this far beyond the foot (inwards, the only free side when parked); its thickness
PDX0 = _finger_xmin() - PADDLE       # paddle tip

def duster():                        # left tool: clip bar; a folded strip of microfibre cloth is pushed up into the slot and pinned by one M3 x 12 and its nut
    h = handle().union(box(DBX0, BARX1, AY0, AY0 + BARW, WZ0, HA1))
    h = h.cut(box(DBX0 - 1, BARX1 + 1, BYC - SLOTW / 2, BYC + SLOTW / 2, WZ0 - 1, WZ0 + SLOTD))
    h = h.cut(yc(XPIN, ZPIN, M3, AY0 - 1, AY0 + BARW + 1))
    h = h.cut(nt.hexy(XPIN, ZPIN, 5.7, AY0 + BARW - 2.2, AY0 + BARW + 0.1))          # nut pocket on the claw side; the screw goes in from the free side
    pad = rbox(PDX0, DBX0 + 8.0, AY0, AY0 + BARW, WZ0, WZ0 + PADH, 3.0)               # PADDLE: flat tongue at sole level, continuing the bar; the cloth is folded round it
    return h.union(pad.cut(box(DBX0, DBX0 + 9.0, AY0 - 1, AY0 + BARW + 1, WZ0 - 1, WZ0 + PADH + 1)))

def cloth():                         # BOUGHT, soft placeholder: microfibre strip about 80 x 37 folded once; hangs CLOTH below the sole and 8 mm past the bar's inner end
    k = box(DBX0 + 0.3, BARX1 + 3.0, BYC - SLOTW / 2 + 0.1, BYC + SLOTW / 2 - 0.1, -TIB - CLOTH, WZ0 + SLOTD - 0.2)
    return k.union(box(PDX0 - 4.0, DBX0 + 0.3, AY0 + 0.5, AY0 + BARW - 0.5, -TIB - CLOTH, WZ0 - 0.05))     # under the paddle and 4 mm past its tip

def mop_leg():                       # right tool, drawn as held by the LEFT claw (the STEP is its mirror image): pad plate at sole level beside the foot
    return handle().union(box(MPX0, AX1, AY0, -JW - 0.4, -TIB, AZ0 + 0.1))

def leg_pad():                       # BOUGHT, soft placeholder: hook-and-loop + microfibre under the plate, PADL below the sole
    return box(MPX0 + 0.5, AX1 - 0.5, AY0 + 0.5, -JW - 0.9, -TIB - PADL, -TIB - 0.05)

def socket_block():                  # shin frame at the docking pose
    hs = lambda z: CT + SLK - (z - HA1) * TAN
    k = rbox(XT_ - BH, XT_ + BH, YT_ - BH, YT_ + BH, ZD0, ZD1, 3.0)
    cut = frust(hs(ZD0 - 0.5), hs(ZR), ZD0 - 0.5, ZR).union(frust(hs(ZD0) + LEAD, hs(ZD0 + LEAD), ZD0 - 0.01, ZD0 + LEAD))
    cut = cut.translate((XT_, YT_, 0)).union(zc(XT_, YT_, MAGR, ZR - 0.1, ZR + MAGT))
    return k, cut

ZLOCK = HC / 2 + 1                   # nose rail lock, as the base
def dock():                          # chassis frame: slides down the nose rail, one M3 from the front into the nut in the nose; one bar with both sockets, below the rail's top half
    k, cut = socket_block()
    blk, hole = tf(k, M_D), tf(cut, M_D)
    d = rbox(NX + 0.2, NX + DOCKT, -12.0, 12.0, 0.8, DZ1, 2.0).union(blk).union(blk.mirror("XZ"))
    d = d.union(box(NX + RAIL_D + 0.3, NX + DOCKT, -20.0, 20.0, ZAD + ZD0, 0.9))       # neck: joins the slider to the socket bar, in front of the rail's stop
    d = d.cut(hole).cut(hole.mirror("XZ"))
    d = d.union(nt.rail(0.5, DZ1).translate((NX + DOCKT, 0, 0)))                     # SECOND RAIL on the dock's front: a nose tool rides here over the parked leg tools
    d = d.union(box(NX + DOCKT - 0.1, NX + DOCKT + RAIL_D, -RAIL_F / 2, RAIL_F / 2, ZAD + ZD1 - 0.1, 0.5))   # its stop
    d = d.cut(slot_x(NX, 0, 0, DZ1 + 1))
    return d.cut(xc(0, ZLOCK, M3, NX, NX + 60))                                      # one M3 through both rails into the nose's nut; no counterbore (it would leave 1.3 mm in the rail's root)

R0 = float((M_D @ np.array([AX1, 0, 0, 1.0]))[0]) + 5.0 - (NX + DOCKT)                # nose tools go down 5 mm in front of the docked tools' arms (a held tool's corner swings 4.3 mm forward as the hip turns out)
NOSE = nt.Nose(F=NX + DOCKT, Z0=0.8, Z1=DZ1, ZL=ZLOCK, ZF=FLOOR, DROP=DROP, R0=R0)   # on the dock's front rail
NOSE0 = NOSE.at(NX)                                                                  # the same tools on the nose's own rail (dock taken off)
NOSE_TOOLS = dict(gripper_chassis=("grip_body", "grip_finger", "grip_micro"), scoop=("scoop",), mop_chassis=("mop_chassis",))
OPEN = 60.0                          # chassis gripper drawn open

# ================================================================= chassis
def plan(half, t, z0, z1):           # the basket's outline moved IN by t: a rectangle less a circle round each hip axis
    k = box(-half[0] + t, half[0] - t, -half[1] + t, half[1] - t, z0, z1)
    for sx in (1.0, -1.0):
        for sy in (1.0, -1.0):
            k = k.cut(zc(sx * XH, sy * YH, RCUT + t, z0 - 1, z1 + 1))
    return k

def cavity(top=RIM):
    return plan(LOW, WT, ZIN, SH + WT + 0.1).union(plan(UP, WT, SH + WT, top))

SLOTS = (-30.0, -20.0, -10.0, 0.0, 10.0, 20.0, 30.0)
def basket():
    k = plan(LOW, 0.0, ZBU, SH + 0.1).union(plan(UP, 0.0, SH, RIM)).cut(cavity(RIM + 1))
    for x in SLOTS:                                                                  # slots in the long walls: see the bricks, grip to lift it out
        k = k.cut(rbox(x - 2.0, x + 2.0, -60, 60, SH + WT + 4.0, RIM - 5.0, 1.9, "|Y"))
    return k

def tub():                           # base tub with a deeper bay (ZP) and windows at the new board heights; hip pockets, leads, nose and rail as the base
    t = rbox(-XO, XO, -YW, YW, ZP, HC, 5.0).cut(box(-XI, XI, -YB, YB, ZP + PANF, HC + 1))
    for sx in (1.0, -1.0):
        x0, x1 = sorted((sx * (XO - 1.0), sx * XE))
        t = t.union(rbox(x0, x1, -YG, YG, -3.0, 0.0, 4.0))
        x0, x1 = sorted((sx * (XE - 3.0), sx * XE))
        t = t.union(box(x0, x1, -YG, YG, 0, HC))
        x0, x1 = sorted((sx * XO, sx * (XE - 3.0)))
        for sy in (1.0, -1.0):
            y0, y1 = sorted((sy * (YIN - c - 3.0), sy * (YIN - c)))
            t = t.union(box(x0, x1, y0, y1, 0, HC))
        x0, x1 = sorted((sx * (XE - 10.0), sx * (XE - 3.0)))
        t = t.union(box(x0, x1, -4.5, 4.5, 0, HC))
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * (YW - 0.5), sy * (YW + 7.0)))
        t = t.union(box(-4.5, 4.5, y0, y1, 6.0, HC))
    t = t.union(rbox(XE - 1, NX, -15, 15, -3.0, DZ1, 2.0))
    t = t.union(box(NX, NX + RAIL_D, -RAIL_F / 2, RAIL_F / 2, -3.0, 0.5))
    t = t.union(dovetail_x(NX, 0, 0.5, DZ1))
    for x, y in POSTS:
        t = t.union(zc(x, y, 3.5, ZP + PANF - 0.1, BZ)).union(zc(x, y, 5.0, ZP + PANF - 0.1, ZP + PANF + 1.0))    # post with a foot ring (the head's counterbore ends 0.2 inside it)
    for x, y in POSTS:                                                               # M3 x 8 from below into the 12 mm standoff; head sunk in the belly
        t = t.cut(zc(x, y, M3, ZP - 1, BZ + 1)).cut(zc(x, y, 3.1, ZP - 1, ZP + 2.2))
    for sx in (1.0, -1.0):
        for sy in (1.0, -1.0):
            x0, x1 = sorted((sx * (XI - 1), sx * (XO + 1)))                          # LEAD: hip lead into the bay (above the upper board, under the basket)
            y0, y1 = sorted((sy * (YH + b.CON_Y0 - 1.0), sy * (YW + 1)))
            t = t.cut(box(x0, x1, y0, y1, -0.2, 8.0))
            y0, y1 = sorted((sy * (YH + b.CON_Y0 - 1.0), sy * (YG + 0.1)))
            xa, xb = sorted((sx * (XH - b.CON_X0 + 0.5), sx * (XH - W / 2 - 0.4)))
            t = t.cut(box(xa, xb, y0, y1, -3.1, 0.1))
            for sc in (1.0, -1.0):
                x, y = sx * XH + sc * b.CASE_HX, sy * (YH + b.CASE_H1)
                t = t.cut(zc(x, y, M2, -4, 1)).cut(zc(x, y, M2H, -4, -1.8))
        x = sx * (XE - 6.5)
        x0, x1 = sorted((x + sx * 2.9, x - sx * 5.0))
        t = t.cut(zc(x, 0, M3, NUTZ - 3.0, HC + 1)).cut(box(x0, x1, -2.9, 2.9, NUTZ, NUTZ + 2.7))
        x0, x1 = sorted((sx * (XI - 1), sx * (XO + 1)))
        t = t.cut(box(x0, x1, -(YIN - c - 3.0), YIN - c - 3.0, 4.0, HC - 5.0))       # LEAD: knee leads leave the bay's end duct here, then up through the deck's hole
    for sy in (1.0, -1.0):
        y = sy * (YW + 3.5)
        y0, y1 = sorted((y - sy * 2.9, y + sy * 5.0))
        t = t.cut(zc(0, y, M3, NUTZ - 3.0, HC + 1)).cut(box(-2.9, 2.9, y0, y1, NUTZ, NUTZ + 2.7))
        for x in (-28.0, 28.0):                                                      # PLACEHOLDER: connector windows between the two boards
            y0, y1 = sorted((sy * (YB - 1), sy * (YW + 1)))
            t = t.cut(rbox(x - 16.0, x + 16.0, y0, y1, BZ + PCB + 1.4, B2Z - 1.4, 3.0, "|Y"))
    t = t.cut(box(XI - 1, XO + 1, -8.0, 8.0, 1.5, 4.1))                               # the front lead window 2.5 deeper in the middle: the navigation camera's ribbon to the lower Pi
    return t.cut(xc(0, ZLOCK, M3, XE + 1, NX + RAIL_D + 1)).cut(box(NX - 4.7, NX - 2.0, -2.9, 2.9, ZLOCK - 2.9, DZ1 + 1))

def deck():                          # a ring: holds the hip servos down, the basket hangs in it by its shoulder
    d = rbox(-XO, XO, -YW, YW, DZ0, DZ1, 5.0).union(rbox(-XE, XE - 1.3, -YG, YG, DZ0, DZ1, 4.0))
    d = d.union(rbox(-4.5, 4.5, -YW - 7.0, YW + 7.0, DZ0, DZ1, 2.0))
    d = d.cut(box(-XI, XI, -YB, YB, DZ0 - 1, DZ1 + 1))
    for sx in (1.0, -1.0):
        hw_ = 8.0 if sx > 0 else 6.0                                                 # front lead hole 16 wide: two 11.5 mm camera ribbons go down here with the knee leads
        d = d.cut(rbox(sx * LEADX - 4.0, sx * LEADX + 4.0, -hw_, hw_, DZ0 - 1, DZ1 + 1, 2.0))
    for x, y in TOPSCREWS:
        d = d.cut(zc(x, y, M3, DZ0 - 1, DZ1 + 1)).cut(cq.Workplane("XY").circle(3.2).workplane(offset=-1.6).circle(M3).loft().translate((x, y, DZ1 + 0.01)))
    return d

def brick():
    k = box(-15.9, 15.9, -7.9, 7.9, 0, 9.6)
    for i in range(4):
        for j in range(2):
            k = k.union(zc(-12.0 + 8.0 * i, -4.0 + 8.0 * j, 2.4, 9.5, 11.4))
    return k

# ================================================================= assembly
ELEC = ("pi_frame", "pi1", "pi2", "pi_spacers", "mast", "cam_nav", "cam_tool")
MY_BODY = ("tub", "deck", "board", "pillars", "basket", "dock", "duster_d", "mopleg_d") + ELEC
MAST = eyes.Mast(TOPSCREWS[0][0], NX, DZ1)
PIC, CAMC, EPC, RIBC = "#3d9a50", "#b5452c", "#c9d65b", "#19e3ff"      # RIBC: the camera ribbons, a colour used for nothing else
CUTS = ("tub", "deck", "basket", "dock", "mast")                               # drawn cut in half (y < 0 kept) in the cut-away panel
def ribbons():                       # (x, z) paths in the plane y = 0; -> {name: (solid, length)}
    S = MAST.P(-2.4, eyes.CAM_BOT)
    xt, xn, zr = 58.5, 62.5, sum(MAST.slot) / 2
    tool = eyes.strip([S, (xt, S[1] - (S[0] - xt) / MAST.u[0] * MAST.u[2]), (xt, PIZ2 + eyes.PI_T + 0.65), (eyes.PI_L / 2 + 0.5, PIZ2 + eyes.PI_T + 0.65)])
    nav = eyes.strip([(MAST.cn[0] - 2.4, MAST.zn + eyes.CAM_BOT), (MAST.cn[0] - 2.4, zr), (xn, zr), (xn, PIZ1 + eyes.PI_T + 0.65), (eyes.PI_L / 2 + 0.5, PIZ1 + eyes.PI_T + 0.65)])
    return dict(rib_nav=nav, rib_tool=tool)
def pi_leads():                      # each Pi's 4-wire lead (5 V, GND, serial) from its header pads over the +y edge down to the main board; ASSUMED soldered, no 40-pin header fitted
    k = None
    for x, z in ((-12.0, PIZ1 + eyes.PI_T), (6.0, PIZ2 + eyes.PI_T)):
        seg = eyes.lead([(x, eyes.PI_HY, z + 1.5), (x, 19.5, z + 1.5), (x, 19.5, BZ + PCB + 1.5)])
        k = seg if k is None else k.union(seg)
    return k
# ---- scoop: a front LEG sweeps (2026-12-24 evening). SWEEP STANCE = crouch, left front foot lifted, right front hip at SW_FR, rear hips at SW_RL / SW_RR
SW_FR, SW_RL, SW_RR = 20.0, 115.0, 70.0
SW_Y = (74.0, 89.0, 104.0)           # the foot's three straight paths (chassis y): the middle of the mouth and 15 mm either side
SW_N = 9                             # steps of a stroke
LIPX = NOSE.F + NOSE.TLIP            # the lip (chassis x)
SW_X0, SW_X1 = LIPX - 74.0, LIPX - 9.0                                               # the sole centre's travel
def sw_z(x):                         # sole centre above the crouch floor: 4 mm, rising to 8 over the lip
    return 4.0 + 4.0 * min(1.0, max(0.0, (x - (LIPX - 24.0)) / 14.0))
def sweep_q(x, y, q0):               # joint angles (hip, thigh, shin) that put the LEFT claw's sole centre at (x, y)
    tgt = np.array([x, y, FLOOR + DROP + sw_z(x)])
    r = least_squares(lambda v: (CL(v) @ np.array([b.SOLE_X, 0.0, -TIB, 1.0]))[:3] - tgt, q0, xtol=1e-13, ftol=1e-13)
    return tuple(float(v) for v in r.x), float(np.abs(r.fun).max())
def sweep_path(y):                   # -> [(x, (theta, alpha, psi), position error)], solved outwards from the middle of the stroke
    xs = [float(x) for x in np.linspace(SW_X0, SW_X1, SW_N)]
    out, mid = {}, SW_N // 2
    for rng in (range(mid, SW_N), range(mid - 1, -1, -1)):
        q = out[mid][1] if mid in out else (45.0, A_C, 90.0 + A_C)
        for i in rng:
            q, err = sweep_q(xs[i], y, q)
            out[i] = (xs[i], q, err)
    return [out[i] for i in range(SW_N)]
SOFT = ("cloth_d", "lpad_d", "rib_nav", "rib_tool", "pi_leads")          # bought soft parts: drawn, not in the clash checks
GROUPS_CT = dict(b.GROUPS_C, shin=b.GROUPS_C["shin"] + ("duster",))                  # claw leg holding the duster
GROUPS_CM = dict(b.GROUPS_C, shin=b.GROUPS_C["shin"] + ("mop_leg",))                 # ... the leg mop (drawn as the left claw holds it)
TOOLC, SOFTC, NOSEC = "#7fb2e5", "#e8589a", "#3fa7a0"
COLOURS = dict(b.COLOURS, basket="#f7f3e8", dock="#f2c230", duster=TOOLC, duster_d=TOOLC, mop_leg=TOOLC, mopleg_d=TOOLC, mop_leg_R=TOOLC, cloth=SOFTC, cloth_d=SOFTC, lpad=SOFTC, lpad_d=SOFTC,
               grip_body=NOSEC, grip_finger="#e9e6dc", grip_finger_open="#e9e6dc", grip_micro=b.COLOURS["micro"], scoop=NOSEC, scoop_finger="#e9e6dc", scoop_finger_open="#e9e6dc", scoop_finger_mid="#e9e6dc", scoop_micro=b.COLOURS["micro"], scoop_lead=SOFTC, mop_chassis=NOSEC, mop_pad=SOFTC,
               pi_frame=EPC, pi_spacers=EPC, mast_cut=EPC, dock_cut="#f2c230", basket_cut="#f7f3e8", tub_cut=b.COLOURS["tub"], deck_cut=b.COLOURS["deck"], pi_spacer=EPC, mast=EPC, pi1=PIC, pi2=PIC, cam_nav=CAMC, cam_tool=CAMC, rib_nav=RIBC, rib_tool=RIBC, pi_leads=SOFTC, cone="#ffd400",
               b_red="#d21f1a", b_yellow="#f2c21a", b_blue="#1f48c8")
lc.ROUGH.update(cloth=0.6, cloth_d=0.6, lpad=0.6, lpad_d=0.6, mop_pad=0.6)

b.JOUR = 2.2                         # finger journal 0.3 shorter (1.9 in the cheek): the claw shin's pocket roof gains 0.3 on its outside (roof_fix), the finger still goes in sideways
def roof_fix(s):
    """Claw shin: the housing wall over the micro servo pocket 1.3 -> 1.6 mm by a 0.3 mm skin on its OUTSIDE (as side_holsters_xl330's wall_fixes): the pocket keeps
    0.3 mm over the servo's case; the skin is cut back round the two ear screw heads out to the housing's ends and round the tower channel."""
    xe, xo = (b.XS0 + b.XS1) / 2 - b.mHOLE / 2, (b.XS0 + b.XS1) / 2 + b.mHOLE / 2
    skin = ext(b.poly_housing(), b.HY1 - 0.05, b.HY1 + 0.3).cut(yc(b.PX, b.PZ, 6.2, b.HY1 - 1, b.HY1 + 2))
    skin = skin.cut(box(b.HX0 - 1, xe + 2.4, b.HY1 - 1, b.HY1 + 2, b.PZ - 2.4, b.PZ + 2.4)).cut(box(xo - 2.4, b.HX1 + 1, b.HY1 - 1, b.HY1 + 2, b.PZ - 2.4, b.PZ + 2.4))
    k = s["cshin"].union(skin)
    k = k.cut(box(xe, b.PX, b.YT - b.mED + 0.2, b.HY1 + 2, b.PZ - b.M2, b.PZ + b.M2))
    s["cshin"] = k.cut(box(b.XS1, xo, b.YT - b.mED + 0.2, b.HY1 + 2, b.PZ - b.M2, b.PZ + b.M2))
    return s

def solids():
    s = b.solids()
    kit.patch_base(b, s)
    roof_fix(s)
    s.update(tub=tub(), deck=deck(), basket=basket(), dock=dock(), duster=duster(), mop_leg=mop_leg(), cloth=cloth(), lpad=leg_pad(), board=b.board(BZ), board2=b.board(B2Z), pillars=b.pillars())
    s["duster_d"], s["cloth_d"] = tf(s["duster"], M_D), tf(s["cloth"], M_D)
    s["mopleg_d"], s["lpad_d"] = tf(s["mop_leg"], M_D).mirror("XZ"), tf(s["lpad"], M_D).mirror("XZ")
    s["mop_leg_R"] = mirror_y(s["mop_leg"])
    s.update(grip_body=NOSE.place(NOSE.gripper_body()), grip_finger=NOSE.place(NOSE.gripper_finger()), grip_finger_open=NOSE.place(NOSE.gripper_finger(OPEN)), grip_micro=NOSE.place(NOSE.micro()),
             scoop=NOSE.place(NOSE.leg_tray()), mop_chassis=NOSE.place(NOSE.mop()), mop_pad=NOSE.place(NOSE.mop_pad()))
    del s["board2"]
    sp = eyes.pi_spacer(PIZ1 + eyes.PI_T)
    R = ribbons()
    s.update(pi_frame=eyes.pi_frame(POSTS, B2Z), pi1=eyes.pi().translate((0, 0, PIZ1)), pi2=eyes.pi().translate((0, 0, PIZ2)), pi_spacer=sp, pi_spacers=sp.union(sp.mirror("YZ")),
             mast=MAST.part(), cam_nav=MAST.cam_nav(), cam_tool=MAST.cam_tool(), rib_nav=R["rib_nav"][0], rib_tool=R["rib_tool"][0], pi_leads=pi_leads(),
             pi_access=eyes.pi_access().translate((0, 0, PIZ1)).union(eyes.pi_access().translate((0, 0, PIZ2))))
    for n in CUTS:
        s[n + "_cut"] = s[n].intersect(box(-300, 300, -300, 0, -200, 300))
    s["cone"] = eyes.cone(MAST.frames()["tool"], FLOOR + DROP)[0]
    for n in ("b_red", "b_yellow", "b_blue"):
        s[n] = brick()
    return s

UPR = "as it sits, belly down"
# file, solid, hand, quantity, material, what it is, print orientation
PRINTED = (
    ("tub", "tub", None, 1, "PA12", "chassis: deep board bay, four hip servo pockets, nose with the tool rail", UPR + "; the pocket floors and nose need support (none in MJF)"),
    ("deck", "deck", None, 1, "PA12", "ring on top of the tub: holds the hip servos down, the basket hangs in it", "flat, top face down (countersinks on the bed)"),
    ("basket", "basket", None, 1, "PA12", "lift-out basket: lower part in the bay over the boards, wider part above the deck", "upside down, rim on the bed"),
    ("pi_frame", "pi_frame", None, 1, "PA12", "frame on the four standoffs over the main board: two rails with bosses and M2.5 nut pockets for the Pi stack", "flat, bosses up"),
    ("pi_spacer", "pi_spacer", None, 2, "PA12", "spacer between the two Pis, one at each end: two sleeves and a bar", "flat, bar side up"),
    ("cam_mast", "mast", None, 1, "PA12", "camera mast on the nose: base under the deck's front screw, upright for the navigation camera, inclined plate for the tooling camera", "on its back (upright's rear face on the bed)"),
    ("dock", "dock", None, 1, "PA12", "tool dock on the nose rail: two tapered sockets open downwards (duster left, leg mop right), magnet pocket in each roof, a second tool rail on its front", "upside down, top face on the bed"),
    ("duster_L", "duster", None, 1, "PA12", "DUSTER (leg, left claw): wedge handle, taper, clip bar with a slot and M3 pin for a microfibre strip, paddle 30 mm beyond the foot", "taper up, bar on the bed"),
    ("mop_leg_R", "mop_leg_R", None, 1, "PA12", "MOP_LEG (leg, right claw, mirror-handed): wedge handle, taper, pad plate at sole level", "taper up, plate on the bed"),
    ("gripper_chassis_body", "grip_body", None, 1, "PA12", "GRIPPER_CHASSIS: rail slider, boom over the dock, shelf for the micro servo, fixed jaw", "upside down, slider top on the bed"),
    ("gripper_chassis_finger", "grip_finger", None, 1, "PA12", "GRIPPER_CHASSIS: moving jaw on the micro servo's horn", "flat, horn recess up"),
    ("scoop", "scoop", None, 1, "PA12", "SCOOP: tray only (rail slider, boom, back wall, neck, tray ahead and to the left; its bevelled 1.2 mm lip faces BACK towards the left front leg, which sweeps things in)", "tray floor on the bed"),
    ("mop_chassis", "mop_chassis", None, 1, "PA12", "MOP_CHASSIS: rail slider, boom, stem, pad plate for a hook-and-loop microfibre pad", "plate on the bed"),
    ("coxa_L", "coxa", "L", 2, "PA12", "hip bracket, front left and rear right: platform on the hip horn, arm on the idler, cradle for the knee servo", "as fitted, bottom arm on the bed; support under the platform"),
    ("coxa_R", "coxa", "R", 2, "PA12", "hip bracket, front right and rear left", "as coxa_L"),
    ("link_L", "link", "L", 2, "PA12", "thigh, front left and rear right: plates on the knee's horn and idler, pads for the foot servo", "horn-side plate on the bed"),
    ("link_R", "link", "R", 2, "PA12", "thigh, front right and rear left", "as link_L"),
    ("shin_L", "shin", "L", 1, "PA12", "stock shin, rear right: fork on the ankle's horn and idler, tool rail, peg for the tip", "lying on the face opposite the rail"),
    ("shin_R", "shin", "R", 1, "PA12", "stock shin, rear left", "as shin_L"),
    ("cshin_L", "cshin", "L", 1, "PA12", "claw shin, front left: fork, housing for the finger servo, thumb, cheek with the finger's journal, tool rail", "open pocket up (horn-side plate down)"),
    ("cshin_R", "cshin", "R", 1, "PA12", "claw shin, front right", "as cshin_L"),
    ("cap_L", "cap", "L", 1, "PA12", "cover of the finger servo's pocket, front left", "flat"),
    ("cap_R", "cap", "R", 1, "PA12", "cover, front right", "flat"),
    ("finger_L", "finger", "L", 1, "PA12", "finger, front left: blade, root with the horn recess, journal", "root side down"),
    ("finger_R", "finger", "R", 1, "PA12", "finger, front right", "root side down"),
    ("tpu_shoe_L", "shoe", "L", 1, "TPU 95A", "sole and thumb pad, pushed over the thumb, front left", "profile on the bed"),
    ("tpu_shoe_R", "shoe", "R", 1, "TPU 95A", "sole and thumb pad, front right", "profile on the bed"),
    ("tpu_fpad", "fpad", None, 2, "TPU 95A", "finger pad, 2 mm, glued in the finger's recess", "flat"),
    ("tpu_boot", "boot", None, 2, "TPU 95A", "tip for the stock shins, pushed on the peg", "open end up"),
)
# thinnest section KNOWN BY CONSTRUCTION (the wall probe's reading is printed next to it)
KNOWN = dict(tub="2.0 belly floor; 2.5 bay side walls; 1.8 between a deck-nut slot and the boss face", deck="2.5 x 2.5 ring bars along the bay; 0.9 under a countersink (the screw head bears there)",
             basket="2.0 walls and floor everywhere", pi_frame="2.5 bars and rails; 1.7 over a nut pocket, 2.0 beside it; 2.3 beside an M3 hole", pi_spacer="1.8 sleeve wall; 3.0 x 2.5 bar",
             mast="3.0 base; 3.6 upright and plate, 1.6 under a nut pocket, 2.1 from a pocket to the edge; 1.8 cheeks; 2.5 tongue", dock="2.0 over a magnet pocket; 2.35 round a socket mouth at the lead-in; 2.25 beside the rail slot",
             duster="2.6 round the taper's magnet; 3.8 slot lips; 1.6 behind the nut pocket; 2.1 under it; 1.9 from the nut pocket to the bar's end; 4.0 paddle", mop_leg_R="2.6 round the taper's magnet; 4.0 pad plate",
             grip_body="3.0 shelf, roof and boom; 2.5 back wall, ribs, gussets; 5.7 beside the servo hole; 3.3 in front of the front ear notch; 1.8 between the rear ear notch and the back wall's face", grip_finger="4.0 blade; 2.4 beside the horn slot; 3.2 under the horn recess",
             scoop="2.0 tray floor and walls, 1.2 at the lip (a tool: 1.2 allowed) with a 45 deg bevel to a 0.6 step at its very edge; 2.5 back wall and boom ribs", mop_chassis="2.5 plate, stem, ribs, gussets",
             coxa="2.5 cradle walls; 2.7 web; 2.1 round the idler screws (patched); 2.1 outside the hip horn screws in the 1 mm boss (patched: boss 18.6 mm)", link="3.0 plates; 1.6 round the foot servo's screw heads (patched lugs)", shin="3.0 fork plates; 1.6 beside the lock-nut slot",
             cshin="1.6 housing walls and pocket roof (roof skinned 0.3 on its outside, finger journal 0.3 shorter); the 0.35 and 1.25 webs beside the two ear screw holes are cut away (patched); 2.1 between thumb window and nut slot (patched)",
             cap="2.2 plate", finger="2.2 root plate; lip under the pad 1.6 to 2.6 (patched)", shoe="2.0 pad and sole skin (patched; TPU)", fpad="2.0 thick (26 x 25.4 x 2)", boot="2.8 wall")

def body_items():
    return [(n, np.eye(4)) for n in MY_BODY]

def robot(fl=WALK, fr=WALK, extra=()):
    return b.robot_items(fl=fl, fr=fr, rear=(SPLAY, A0, PSI0), dz=-FLOOR, body=MY_BODY + tuple(extra))

def CL(q):                           # front left shin -> chassis
    return Tr(XH, YH, 0) @ Rz(q[0]) @ b.M_shin(q[1], q[2])

# ---------------------------------------------------------------- docking path (geometry only)
P_T = np.array([XT_, 0.0, HA1 + CONE / 2, 1.0])                                      # middle of the taper, shin frame
def dock_path(lifts):
    """Claw poses with the tool `i` mm below its seat: the taper's middle stays on the socket's axis. -> [(theta, alpha, psi)]"""
    seat = b.M_shin(AL_D, 90.0 + AL_D) @ P_T
    q, out = np.array([AL_D, 90.0 + AL_D]), []
    for i in lifts:
        q = least_squares(lambda v: (b.M_shin(*v) @ P_T)[[0, 2]] - [seat[0], seat[2] - i], q, xtol=1e-12).x
        out.append((TH_D, float(q[0]), float(q[1])))
    return out

def dock_errors(lifts, path):
    """Per step: shin lean (deg), worst sideways error of the part of the taper still inside the socket, free play there."""
    rows = []
    for i, q in zip(lifts, path):
        lean = q[1] + 90.0 - q[2]
        e = max([abs(h - CONE / 2) * math.sin(math.radians(abs(lean))) for h in np.linspace(0, CONE, 21) if h - i >= 0] or [0.0])
        rows.append((i, lean, e, SLK + i * TAN))
    return rows

def offset_pose(dx, dz=0.0):         # the claw `dx` further out than the docking pose (thumb pad that far off the handle), about plumb
    P = np.array([XM, 0.0, (HB + HT1) / 2, 1.0])
    seat = b.M_shin(AL_D, 90.0 + AL_D) @ P
    q = least_squares(lambda v: np.append((b.M_shin(*v) @ P)[[0, 2]] - [seat[0] + dx, seat[2] + dz], 0.02 * (v[0] + 90.0 - v[1])), [AL_D, 90.0 + AL_D], xtol=1e-12).x
    return float(q[0]), float(q[1])

if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 24
    CHECK = "check" in sys.argv
    LOG = []
    def log(t=""):
        print(t, flush=True)
        LOG.append(t)
    s = solids()
    files, info, PTS = b.meshes(s, PRE)
    I4 = np.eye(4)
    sam = lambda L: sorted({"/".join(sorted(h.split("/"))) for h in L})
    body = b.boxed({n: s[n] for n in MY_BODY})
    body_rear = b.boxed({n: s[n].mirror("YZ") for n in MY_BODY})                     # what a rear leg sees, drawn as a front left one
    body_m = b.boxed({n: s[n].mirror("XZ") for n in MY_BODY})                        # what the RIGHT claw sees, drawn as the left one
    N = {}
    # ------------------------------------------------------------ sizes and mass
    lo, hi = b.extent(PTS, robot())
    blo, bhi = b.extent(PTS, [(n, Tr(0, 0, -FLOOR)) for n in MY_BODY])
    a = math.radians(SPLAY)
    fx, fy = XH + b.XA0 * math.cos(a), YH + b.XA0 * math.sin(a)
    rows, printed_g = [], 0.0
    for fname, n, hand, k, mat, what, how in PRINTED:
        v = s[n].val().Volume()
        m = v / 1000 * (b.TPU if mat.startswith("TPU") else b.NYLON)
        lo_, hi_ = b.bb(s[n])
        rows.append((fname, n, hand, k, mat, what, how, m, hi_ - lo_))
        printed_g += k * m
    pieces = sum(r[3] for r in rows)
    gm = {r[1]: r[7] for r in rows}
    PI_G, CAM_G = 11.0, 6.0                                                           # ASSUMED masses of a Pi Zero 2 W and an AI Camera (not in the product briefs)
    PAD_D, GRIP_EXTRA, SOFT_G = 0.3, 3.0, 6.0                                         # ASSUMED: pad density g/cm3; lead, horn, screws of the chassis gripper; cloth strip and leg pad
    nose_g = dict(gripper_chassis=gm["grip_body"] + gm["grip_finger"] + b.MICRO_G + GRIP_EXTRA, scoop=gm["scoop"], mop_chassis=gm["mop_chassis"] + s["mop_pad"].val().Volume() / 1000 * PAD_D)
    nose_x = {k: float(s[v[0]].val().Center().x) for k, v in NOSE_TOOLS.items()}
    nose_printed = gm["grip_body"] + gm["grip_finger"] + gm["scoop"] + gm["mop_chassis"]
    heavy = max(nose_g, key=lambda k: nose_g[k] * (1 + nose_x[k] / fx))
    cav = cavity().val().Volume() / 1000.0
    bricks = int(cav * 0.45 / BRICK_ML)
    FIX_G, BOARDS_G, IDLER_G = 44.0, 30.0 + 2 * PI_G + 2 * CAM_G + 6.0, 12 * 1.0             # screws etc; main board 30 (ASSUMED) + 2 Pi + 2 cameras + ribbons and leads 6
    mass = printed_g - nose_printed + 12 * b.SERVO_G + 2 * b.MICRO_G + BOARDS_G + FIX_G + IDLER_G + SOFT_G        # no nose tool; duster and leg mop parked
    full = mass + bricks * BRICK_G
    worst = full + nose_g[heavy]
    worst_eff = worst + nose_g[heavy] * nose_x[heavy] / fx                           # what a FRONT foot's share corresponds to: the nose tool hangs ahead of the feet
    N.update(nose_g=nose_g, nose_x=nose_x, heavy=heavy, worst=worst, worst_eff=worst_eff, size=hi - lo, top=hi[2], belly=ZP - FLOOR, rim=RIM - FLOOR, stance=(2 * fx, 2 * fy), printed=printed_g, pieces=pieces, cav=cav, bricks=bricks, mass=mass, full=full,
             inside=(2 * (LOW[0] - WT), 2 * (LOW[1] - WT), SH + WT - ZIN, 2 * (UP[0] - WT), 2 * (UP[1] - WT), RIM - SH - WT), depth=RIM - ZIN)
    log(f"overall standing: {N['size'][0]:.0f} x {N['size'][1]:.0f} x {hi[2]:.0f} mm; chassis with dock and tools {bhi[0] - blo[0]:.0f} x {bhi[1] - blo[1]:.0f} mm; stance {2 * fx:.0f} x {2 * fy:.0f}; belly {ZP - FLOOR:.1f} mm; basket rim {RIM - FLOOR:.1f} above the floor")
    log(f"stack in the belly from the floor of the bay: {UNDER:.0f} under the main board, {GAP:.0f} for its parts up to the Pi frame, two Pis stacked on it, basket floor {ZIN - ZP:.1f} above the belly's underside")
    log(f"basket: lower part {N['inside'][0]:.0f} x {N['inside'][1]:.0f} x {N['inside'][2]:.1f} deep (corners cut round the hips), upper part {N['inside'][3]:.0f} x {N['inside'][4]:.0f} x {N['inside'][5]:.1f}, "
        f"{N['depth']:.1f} deep in all, {cav:.0f} ml, {bricks} LEGO 2x4 loose (volume x 0.45 / {BRICK_ML} ml); lifts out by hand")
    for fname, n, hand, k, mat, what, how, m, d in rows:
        log(f"    {fname:13s} x{k} {mat:8s} {m:5.1f} g  {d[0]:.0f} x {d[1]:.0f} x {d[2]:.0f} mm")
    log(f"printed: {printed_g:.0f} g solid in {pieces} pieces ({len(rows)} files)")
    log("nose tools, as fitted: " + ", ".join(f"{k} {v:.0f} g, centre {nose_x[k]:.0f} mm ahead of the middle" for k, v in nose_g.items()) + f"; heaviest for the front knees: {heavy}")
    log(f"mass: {mass:.0f} g empty = printed {printed_g - nose_printed:.0f} (without a nose tool; duster and leg mop parked) + 12 servos {12 * b.SERVO_G:.0f} + 2 micro servos {2 * b.MICRO_G:.0f} + main board, 2 Pi, 2 cameras, ribbons {BOARDS_G:.0f} (ASSUMED) + idlers {IDLER_G:.0f} (ASSUMED) + screws, magnets, leads {FIX_G:.0f} (ASSUMED) + cloth and pad {SOFT_G:.0f} (ASSUMED); "
        f"{full:.0f} g with {bricks} bricks; {worst:.0f} g with {heavy} fitted as well (HEAVIEST: counted as {worst_eff:.0f} g for a front foot). No battery (tethered)")
    for label, kg in (("empty", mass / 1000), ("basket full", full / 1000), ("heaviest", worst_eff / 1000)):
        tk, ta = b.torque(A0, PSI0, kg)
        tkc, tac = b.torque(A0, PSI0, kg, x=b.SOLE_X)
        N["tq_" + label] = (tk, ta, tkc, tac)
        log(f"torque standing in a trot (two feet down), {label} {kg:.2f} kg: knee {tk:.2f} kg.cm = {100 * tk / b.RATED_KNEE:.0f} % of {b.RATED_KNEE} (stock shin), {tkc:.2f} = {100 * tkc / b.RATED_KNEE:.0f} % (claw, on its sole); "
            f"ankle {ta:.2f} / {tac:.2f} kg.cm = {100 * tac / b.RATED_M077:.0f} % of {b.RATED_M077}")
    tkc, tac = b.torque(A_C, 90.0 + A_C, worst_eff / 1000, x=b.SOLE_X)
    N["tq_crouch"] = (tkc, tac)
    log(f"crouch (body {DROP:.0f} mm down, thighs {A_C:.1f} deg, shins plumb, belly {ZP - FLOOR - DROP:.1f} mm above the floor), heaviest: knee {tkc:.2f} kg.cm = {100 * tkc / b.RATED_KNEE:.0f} % of {b.RATED_KNEE} (claw leg)")
    reach = math.hypot(fx - XH, fy - YH)
    N["hipq"] = full / 1000 / 2 * 0.3 * reach / 10
    log(f"    hip: a foot {reach:.0f} mm from the hip axis pushing sideways with 0.3 of its load needs {N['hipq']:.2f} kg.cm = {100 * N['hipq'] / b.RATED_M077:.0f} % of {b.RATED_M077} (basket full)")
    def run_checks():
        # ------------------------------------------------------------ clashes in the drawn stance
        bad = sam(b.hits(body, body))
        for name, groups, bd in (("claw", b.GROUPS_C, body), ("stock", b.GROUPS_S, body_rear)):
            b.use(groups)
            g0 = b.leg_placed(s, SPLAY, A0, PSI0)
            flat = {n: v for gg in g0.values() for n, v in gg.items()}
            bad += [f"{name}: {h}" for h in sam(b.hits(flat, flat)) + b.hits(flat, bd)]
        N["drawn"] = bad
        log(f"clashes in the drawn stance (chassis parts, boards, basket, dock, docked tools against each other; claw leg and stock leg pair by pair and against all of those): {bad or 'none'}")
        # ------------------------------------------------------------ ranges
        for name, groups, bd in (("claw leg (front, tools docked)", b.GROUPS_C, body), ("stock leg (rear)", b.GROUPS_S, body_rear)):
            b.use(groups)
            h = b.sweep(lambda t: b.pose_hits(s, bd, t, A0, PSI0), SPLAY)
            k = b.sweep(lambda x: b.pose_hits(s, bd, SPLAY, x, 90.0), A0)
            j = b.sweep(lambda x: b.pose_hits(s, bd, SPLAY, 20.0, x, only=(("thigh", "shin"),)), PSI0, span=235)
            d = b.sweep(lambda x: b.pose_hits(s, bd, SPLAY, A0, x), PSI0, span=235)
            N["rng_" + name[:4]] = (h, k, j, d)
            st = lambda r: f"(stops: {', '.join(sam(r[2])) or 'none'} | {', '.join(sam(r[3])) or 'none'})"
            log(f"{name}: hip theta {h[0]:+.0f} to {h[1]:+.0f} {st(h)}")
            log(f"    knee alpha {k[0]:+.0f} to {k[1]:+.0f} with the shin square {st(k)}")
            log(f"    ankle psi {j[0]:+.0f} to {j[1]:+.0f} against its own thigh {st(j)}; with the thigh as drawn {d[0]:+.0f} to {d[1]:+.0f} {st(d)}")
        b.use(b.GROUPS_C)
        fo = 0.0
        while fo < 150.0 and not b.finger_hits(s, fo + 5.0):
            fo += 5.0
        f = 0.0
        stop = []
        while f < fo:
            stop = b.pose_hits(s, body, SPLAY, A0, PSI0, phi=f + 5.0)
            if stop:
                break
            f += 5.0
        N["finger"] = (fo, f)
        log(f"finger (2 mm pad): shut {'clear' if not b.finger_hits(s, 0.0) else b.finger_hits(s, 0.0)}; opens {fo:.0f} deg against its own claw, {f:.0f} deg in the drawn stance (stops: {', '.join(sam(stop)) or 'its own claw'})")
        # ------------------------------------------------------------ leg tools in the claw, docking
        held = b.boxed({n: (tf(s[n], b.Rd(PHI_T)) if n in b.CLAW_MOVING else s[n]) for n in ("cshin", "cap", "shoe", "micro", "finger", "fpad")})
        N["held"] = b.hits(b.boxed({"duster": s["duster"], "mop_leg": s["mop_leg"]}), held)
        log(f"leg tool in the claw (finger {PHI_T:.0f} deg open): duster and leg mop against shin, cap, shoe, finger servo, finger and pad: {N['held'] or 'no overlap'}; ledge {ZTIP - ZL:.1f} under the finger's tip; handle {XM - XF(HT1):.1f} mm thick at the top, {XM - XF(ZL):.1f} at the ledge")
        lifts = list(range(0, int(PULL) + 1))
        path = dock_path(lifts)
        errs = dock_errors(lifts, path)
        N["dock_rows"] = errs
        N["dock_ok"] = all(e <= p + 1e-9 for _, _, e, p in errs)
        log(f"docking pose: hip {TH_D:.0f}, thigh {AL_D:.0f}, shin plumb; socket axes at X {mv(M_D, np.array([[XT_, YT_, 0]]))[0][0]:.1f}, Y +-{mv(M_D, np.array([[XT_, YT_, 0]]))[0][1]:.1f}; "
            f"taper {2 * CT:.0f} mm square, {CONE:.0f} high, 10 deg, {SLK} play per side seated, {LEAD} mm lead-in (sockets unchanged: both new tools keep the same handle and taper)")
        for i, lean, e, p in errs:
            log(f"    {i:2d} mm down: thigh {path[i][1]:+6.2f}, ankle {path[i][2]:6.2f}, shin lean {lean:+5.2f} deg, sideways error of the engaged taper {e:.3f} mm, play {p:.2f} mm{'' if e <= p else '  JAMS'}")
        out = dock_path([PULL])[0]
        swing = [(t, out[1], out[2]) for t in (5.0, 10.0, 15.0, 20.0, 25.0, 30.0, 35.0, 40.0, 45.0)]
        PHI_A, GAPR = 40.0, 1.5
        qa = offset_pose(GAPR)
        N["dock_hits"], N["approach"], N["dock_vol"] = {}, {}, 0.0
        for tool, groups, bd, parked, dk in (("duster", GROUPS_CT, body, "duster_d", s["dock"]), ("mop_leg", GROUPS_CM, body_m, "mopleg_d", s["dock"].mirror("XZ"))):
            bnt = {n: v for n, v in bd.items() if n != parked}                       # that tool is in the claw
            b.use(groups)
            hp, tv = [], []
            for i, q in zip(lifts, path):
                hp += [f"{h} at {i}" for h in b.pose_hits(s, bnt, q[0], q[1], q[2], phi=PHI_T) if "dock" not in h or i > CONE]
                tv.append(b.vol(tf(s[tool], CL(q)), dk))
            for q in [out] + swing:
                hp += [f"{h} at theta {q[0]:.0f}" for h in b.pose_hits(s, bnt, q[0], q[1], q[2], phi=PHI_T)]
            b.use(b.GROUPS_C)
            ap = []
            for t in list(np.arange(45.0, TH_D - 0.1, -3.0)):
                ap += [f"{h} at theta {t:.0f}" for h in b.pose_hits(s, bd, float(t), qa[0], qa[1], phi=PHI_A)]
            ap += [f"{h} moved in, open" for h in b.pose_hits(s, bd, TH_D, AL_D, 90.0 + AL_D, phi=PHI_A)]
            ap += [f"{h} shut on the handle" for h in b.pose_hits(s, bd, TH_D, AL_D, 90.0 + AL_D, phi=PHI_T)]
            N["dock_hits"][tool], N["approach"][tool], N["dock_vol"] = hp, ap, max(N["dock_vol"], max(tv))
            log(f"DOCKING CHECK, {tool} ({'left' if tool == 'duster' else 'right claw, checked as a mirror image'}): pull-down held, 1 mm steps to {PULL:.0f} mm, then swung out to 45 deg at that height in 5 deg steps "
                f"(leg, claw and tool against chassis, basket, dock, the other parked tool): {hp or 'clear'}; largest taper-in-socket overlap on the way {max(tv):.2f} mm3")
            log(f"    approach, empty claw {PHI_A:.0f} deg open, thumb pad {GAPR} mm outside the handle's face (thigh {qa[0]:.1f}, ankle {qa[1]:.1f}): hip swung from 45 to {TH_D:.0f} in 3 deg steps, moved in, finger shut to {PHI_T:.0f}: {ap or 'clear'}")
        # work poses: tool on the floor
        N["work"] = {}
        for tool, groups, bd, parked, gap in (("duster", GROUPS_CT, body, "duster_d", 0.5), ("mop_leg", GROUPS_CM, body_m, "mopleg_d", PADL - 0.5)):
            al_w = math.degrees(math.asin((FLOOR + TIB - gap - KZ) / FEM))               # sole `gap` above the floor, shin plumb
            bnt = {n: v for n, v in bd.items() if n != parked}
            b.use(groups)
            wk = []
            for t in (25.0, 35.0, 45.0, 55.0, 65.0):
                wk += [f"{h} at theta {t:.0f}" for h in b.pose_hits(s, bnt, t, al_w, 90.0 + al_w, phi=PHI_T)]
            N["work"][tool] = wk
            log(f"floor work with the {tool} (sole {gap:.1f} above the floor, thigh {al_w:.1f}, hip 25 to 65): {wk or 'clear'}; "
                + (f"the clip bar's underside is {gap + (WZ0 + TIB):.1f} mm above the floor, the cloth hangs {CLOTH - gap:.1f} mm below it" if tool == "duster" else f"the {PADL:.0f} mm pad is pressed {PADL - gap:.1f} mm, the plate is {gap:.1f} above the floor"))
        b.use(b.GROUPS_C)
        low = min(b.bb(s[n])[0][2] for n in ("duster_d", "mopleg_d")) - FLOOR
        N["parked_low"] = low
        log(f"parked leg tools: lowest printed point {low:.1f} mm above the floor in the walking stance, {low - DROP:.1f} in the crouch; leg mop's pad {low - PADL:.1f} / {low - PADL - DROP:.1f}; "
            f"the duster's cloth hangs to {low - 0.5 - CLOTH:.1f} mm (it lies on the floor in the crouch and at the bottom of the pull-down: soft)")
        # ------------------------------------------------------------ nose tools: gripper_chassis, scoop, mop_chassis
        def leg_vs(T, groups, poses, mirror=False):
            """The front left leg (holding what `groups` says) at each pose against the solids T (mirrored: what the right leg sees)."""
            TB = b.boxed({n: (v.mirror("XZ") if mirror else v) for n, v in T.items()})
            b.use(groups)
            bad = []
            for label, q, phi in poses:
                g = b.leg_placed(s, q[0], q[1], q[2], phi)
                for a_ in ("coxa", "thigh", "shin"):
                    bad += [f"{h} at {label}" for h in b.hits(g[a_], TB)]
            b.use(b.GROUPS_C)
            return bad
        dock_poses = [(f"pull {i}", q, PHI_T) for i, q in zip(lifts, path)] + [(f"swing {q[0]:.0f}", q, PHI_T) for q in swing]
        appr_poses = [(f"approach {t:.0f}", (float(t), qa[0], qa[1]), PHI_A) for t in np.arange(45.0, TH_D - 0.1, -3.0)] + [("moved in", (TH_D, AL_D, 90.0 + AL_D), PHI_A)]
        crouch = (SPLAY, A_C, 90.0 + A_C)
        fixedb = b.boxed({n: s[n] for n in MY_BODY})
        up = (2, 5, 9, 14, 20, 27, 35, 45, 60)
        N["nose"] = {}
        for tool, names in NOSE_TOOLS.items():
            T = {n: s[n] for n in names}
            T0 = {n: s[n].translate((-DOCKT, 0, 0)) for n in names}                    # on the nose's own rail, dock off
            r = {}
            r["static"] = sam(b.hits(b.boxed(T), fixedb) + b.hits(b.boxed(T), b.boxed(T)))
            r["static0"] = sam(b.hits(b.boxed(T0), b.boxed({n: s[n] for n in ("tub", "deck", "basket")})))
            r["slide"] = b.slide_check(s, names, I4, (0, 0, 1), dict(tub=s["tub"], deck=s["deck"], dock=s["dock"], duster_d=s["duster_d"], mopleg_d=s["mopleg_d"]), steps=up)
            r["driver"] = b.hits(b.boxed({"driver": kit.rod((NOSE.F + NOSE.TS, 0, ZLOCK), (1, 0, 0))}), b.boxed(dict(T, dock=s["dock"])))
            rng = []
            for TT, lab in ((T, "on the dock"), (T0, "on the nose rail")):
                for mir in (False, True):
                    h = b.sweep(lambda x: leg_vs(TT, b.GROUPS_C, [("", (x, A0, PSI0), 0.0)], mir), SPLAY, span=45)
                    rng.append((lab, "right" if mir else "left", h[0], sam(h[2])))
            r["hip"] = rng
            r["dockL"] = leg_vs(T, GROUPS_CT, dock_poses) + leg_vs(T, b.GROUPS_C, appr_poses)
            r["dockR"] = leg_vs(T, GROUPS_CM, dock_poses, True) + leg_vs(T, b.GROUPS_C, appr_poses, True)
            if tool != "mop_chassis":
                r["crouch"] = leg_vs(T, b.GROUPS_C, [("crouch", crouch, 0.0)]) + leg_vs(T, b.GROUPS_C, [("crouch, right", crouch, 0.0)], True)
            N["nose"][tool] = r
            log(f"NOSE TOOL {tool}, on the dock's front rail with duster and leg mop parked: against chassis, basket, dock, parked tools and its own parts: {r['static'] or 'clear'}; on the nose rail without the dock: {r['static0'] or 'clear'}")
            log(f"    slid down the dock's rail past the parked tools: {r['slide'] or 'clear'}; driver on its lock screw from the front: {r['driver'] or 'clear'}")
            log("    front hip can swing forward to " + "; ".join(f"{h:+.0f} deg ({side}, {lab}{', stops: ' + ', '.join(st) if st else ', no stop within 45 deg'})" for lab, side, h, st in rng) + " in the walking stance (drawn 45)")
            log(f"    SELF-SWAP with it fitted: left claw taking / parking the duster (pull-down, swing, approach): {sam(r['dockL']) or 'clear'}; right claw and leg mop: {sam(r['dockR']) or 'clear'}")
            if "crouch" in r:
                log(f"    front claw legs in the crouch against it: {r['crouch'] or 'clear'}")
        # ------------------------------------------------------------ front hip swing in every nose configuration, cameras on
        def no(bd_names, mirror):
            return b.boxed({n: (s[n].mirror("XZ") if mirror else s[n]) for n in bd_names})
        cases = (("left, empty claw", b.GROUPS_C, MY_BODY, False), ("right, empty claw", b.GROUPS_C, MY_BODY, True),
                 ("left, holding the duster", GROUPS_CT, tuple(n for n in MY_BODY if n != "duster_d"), False), ("right, holding the leg mop", GROUPS_CM, tuple(n for n in MY_BODY if n != "mopleg_d"), True))
        N["swing"] = {}
        for cfg, names in (("dock alone", ()),) + tuple(NOSE_TOOLS.items()):
            T = {n: s[n] for n in names}
            row = []
            for lab, groups, bdn, mir in cases:
                bd = no(bdn, mir)
                def f(x, groups=groups, bd=bd, mir=mir, T=T):
                    h_ = leg_vs(T, groups, [("", (x, A0, PSI0), 0.0)], mir) if T else []
                    b.use(groups)
                    h_ = h_ + b.pose_hits(s, bd, x, A0, PSI0)
                    b.use(b.GROUPS_C)
                    return h_
                h = b.sweep(f, SPLAY)
                row.append((lab, h[0], h[1], sam(h[2]), sam(h[3])))
            N["swing"][cfg] = row
            log(f"FRONT HIP SWING, {cfg} (cameras and mast on; hip angle theta: 0 = leg straight ahead, 90 = straight out to the side, drawn stance {SPLAY:.0f}; thigh and ankle as drawn): " +
                "; ".join(f"{lab}: {lo_:+.0f} to {hi_:+.0f} = {SPLAY - lo_:.0f} forward, {hi_ - SPLAY:.0f} back (stops: {', '.join(a_) or 'none'} | {', '.join(e_) or 'none'})" for lab, lo_, hi_, a_, e_ in row))
        N["swing_min"] = min(min(SPLAY - r[1], r[2] - SPLAY) for rows_ in N["swing"].values() for r in rows_)
        log(f"    smallest free swing either way in any configuration: {N['swing_min']:.0f} deg (wanted: at least 15)")
        b.use(b.GROUPS_C)
        ch = b.pose_hits(s, body, *crouch)
        b.use(b.GROUPS_S)
        ch += b.pose_hits(s, body_rear, *crouch)
        b.use(b.GROUPS_C)
        N["crouch"] = ch
        log(f"crouch pose itself (claw leg and stock leg against chassis, basket, dock, parked tools, own parts): {ch or 'clear'}")
        fo = b.boxed({"grip_finger_open": s["grip_finger_open"]})
        N["grip_open"] = b.hits(fo, fixedb) + b.hits(fo, b.boxed({n: s[n] for n in ("grip_body", "grip_micro")})) + leg_vs({"grip_finger_open": s["grip_finger_open"]}, b.GROUPS_C, [("walking", WALK[:3], 0.0), ("crouch", crouch, 0.0)])
        bk = brick().translate((NOSE.F + NOSE.xs + 8.2 + 15.9, 0.0, FLOOR + DROP))
        N["grip_brick"] = sum(b.vol(bk, s[n]) for n in ("grip_body", "grip_finger", "grip_micro", "dock", "tub"))
        N["grip_gap"] = (NOSE.jaw_gap(OPEN, NOSE.JAW), NOSE.jaw_gap(OPEN, NOSE.JAW / 2 + 4.0), NOSE.jaw_gap(0, 0))
        N["grip_brick_at"] = NOSE.F + NOSE.xs + 8.2 + 15.9 - NX
        log(f"gripper_chassis: finger {OPEN:.0f} deg open: {N['grip_open'] or 'clear'} (body, servo, chassis, dock, parked tools, both front claws walking and crouched); jaws {N['grip_gap'][0]:.1f} mm apart at the tips, "
            f"{N['grip_gap'][1]:.1f} at mid length, {N['grip_gap'][2]:.1f} parallel; jaws' underside {NOSE.jz0 - FLOOR - DROP:.1f} mm above the floor in the crouch ({NOSE.jz0 - FLOOR:.1f} walking); "
            f"a 2x4 brick lying on the floor between the shut jaws, long side fore and aft (it stands {8.2 + 31.8 - NOSE.JAW:.0f} mm out past the jaw tips), overlaps gripper, dock and nose by {N['grip_brick']:.2f} mm3")
        # scoop: the LEFT FRONT LEG sweeps a brick over the lip (solids at SW_N steps of three straight foot paths)
        zfl, XL = FLOOR + DROP, LIPX
        floor_c = box(-80, 330, -160, 160, zfl - 6.0, zfl)
        fr_q = (SW_FR, A_C, 90.0 + A_C)
        b.use(b.GROUPS_C)
        g_ = b.leg_placed(s, *fr_q)
        other = {"right " + n: v[0].mirror("XZ") for gg in g_.values() for n, v in gg.items()}
        rest = dict({n: s[n] for n in MY_BODY}, scoop=s["scoop"], floor=floor_c, **other)
        restb = b.boxed(rest)
        slab = lambda y0, y1: box(-50, 300, y0, y1, zfl + 0.3, zfl + 14.0)
        def leg_parts(q, groups=None):
            b.use(groups or b.GROUPS_C)
            g = b.leg_placed(s, q[0], q[1], q[2], 0.0)
            b.use(b.GROUPS_C)
            return {n: v for gg in g.values() for n, v in gg.items()}                  # name -> (solid, lo, hi)
        def face(parts, y0, y1):         # the leg's furthest point forward within a brick's height and width
            best = None
            for n, (v, lo_, hi_) in parts.items():
                if hi_[2] < zfl + 0.3 or lo_[2] > zfl + 14.0 or hi_[1] < y0 or lo_[1] > y1:
                    continue
                c_ = v.intersect(slab(y0, y1))
                if c_.vals() and c_.val().Volume() > 1e-3:
                    x_ = c_.val().BoundingBox().xmax
                    best = x_ if best is None else max(best, x_)
            return best
        def overlap(bk, groups_):
            lo_, hi_ = b.bb(bk)
            return sum(b.vol(bk, v) for g in groups_ for v, l2, h2 in g.values() if np.all(lo_ < h2) and np.all(l2 < hi_))
        SW = dict(paths={}, cases=[])
        qs = []
        for y in SW_Y:
            steps = []
            for x, q, err in sweep_path(y):
                steps.append(dict(x=x, q=q, err=err, hits=[f"{v} at x {x:.0f}, y {y:.0f}" for v in sam(b.pose_hits(s, restb, *q))], parts=leg_parts(q)))
                qs.append(q)
            SW["paths"][y] = steps
        Q = np.array(qs)
        SW["limits"] = [(float(Q[:, i].min()), float(Q[:, i].max())) for i in range(3)]
        SW["rel"] = (float((Q[:, 2] - Q[:, 1]).min()), float((Q[:, 2] - Q[:, 1]).max()))
        SW["leg_hits"] = [h for st in SW["paths"].values() for k in st for h in k["hits"]]
        SW["ik_err"] = max(k["err"] for st in SW["paths"].values() for k in st)
        othersb = b.boxed(dict({n: s[n] for n in ("scoop", "dock", "tub", "mast", "cam_nav", "cam_tool", "duster_d", "mopleg_d")}, **other))
        floorb = b.boxed(dict(floor=floor_c))
        for lab, hx, hy, rot in (("long side fore and aft", 15.9, 7.9, 0.0), ("long side across", 7.9, 15.9, 90.0)):
            for d in (20.0, 30.0, 40.0):
                for y in SW_Y:
                    xc, worst_v, met, gap0 = XL - d, 0.0, None, None
                    for k in SW["paths"][y]:
                        xf = face(k["parts"], y - hy, y + hy)
                        if gap0 is None:
                            gap0 = 999.0 if xf is None else xc - hx - xf
                        if xf is not None and xf + hx + 0.1 > xc:
                            xc = xf + hx + 0.1
                            met = k["x"] if met is None else met
                        on_floor = xc + hx <= XL
                        bk = brick().rotate((0, 0, 0), (0, 0, 1), rot).translate((xc, y, (zfl if on_floor else NOSE.tz + 2.0) + 0.02))
                        worst_v = max(worst_v, overlap(bk, [othersb, k["parts"]] + ([floorb] if on_floor else [])))
                    SW["cases"].append((lab, d, y - SW_Y[1], met, xc - hx - XL, worst_v, gap0))
        N["sweep_in"] = all(c[3] is not None and c[4] >= 0.0 and c[5] < 0.5 and c[6] >= 0.0 for c in SW["cases"])
        # the same stroke with the claw holding the duster (its place on the dock is then empty), and the stance
        hd = []
        bd_nd = b.boxed({n: v for n, v in rest.items() if n != "duster_d"})
        b.use(GROUPS_CT)
        for k in SW["paths"][SW_Y[1]]:
            hd += [f"{v} at x {k['x']:.0f}" for v in sam(b.pose_hits(s, bd_nd, *k["q"], phi=PHI_T))]
        SW["held"] = hd
        b.use(b.GROUPS_C)
        SW["stance_hits"] = sam(b.pose_hits(s, body_m, *fr_q, others=b.boxed({"scoop": s["scoop"].mirror("XZ")})))
        b.use(b.GROUPS_S)
        SW["stance_hits"] += sam(b.pose_hits(s, body_rear, SW_RL, A_C, 90.0 + A_C)) + sam(b.pose_hits(s, body_rear, SW_RR, A_C, 90.0 + A_C))
        b.use(b.GROUPS_C)
        rad = XK + FEM * math.cos(math.radians(A_C))
        foot = lambda sx, sy, th: np.array([sx * (XH + rad * math.cos(math.radians(th))), sy * (YH + rad * math.sin(math.radians(th)))])
        tri = [foot(1, -1, SW_FR), foot(-1, 1, SW_RL), foot(-1, -1, SW_RR)]
        cen = lambda n: s[n].val().Center()
        items = [(s[n].val().Volume() / 1000 * b.NYLON, cen(n).x, cen(n).y) for n in ("dock", "duster_d", "mopleg_d", "mast", "scoop")]
        items += [(CAM_G, MAST.cn[0], 0.0), (CAM_G, MAST.ct[0], 0.0), (2 * (b.MICRO_G + 10.0), 100.0, 0.0), (40.0, 40.0, 20.0)]      # cameras; what a claw adds to a front shin (ASSUMED 10 g + servo); the sweeping leg stretched out (ASSUMED 40 g moved 40 mm)
        com = np.array([sum(m_ * x_ for m_, x_, y_ in items), sum(m_ * y_ for m_, x_, y_ in items)]) / (N["full"] + gm["scoop"])
        def side(p, a_, e_):
            d_ = (e_ - a_) / np.linalg.norm(e_ - a_)
            return float(d_[0] * (p - a_)[1] - d_[1] * (p - a_)[0])
        ctr = sum(tri) / 3
        SW.update(com=(float(com[0]), float(com[1])), tri=[(float(p[0]), float(p[1])) for p in tri],
                  margin=float(min(side(com, tri[i], tri[(i + 1) % 3]) * np.sign(side(ctr, tri[i], tri[(i + 1) % 3])) for i in range(3))))
        mid_k = SW["paths"][SW_Y[1]][SW_N // 2 + 1]
        fmid = face(mid_k["parts"], SW_Y[1] - 7.9, SW_Y[1] + 7.9)
        SW["pic"] = dict(q=mid_k["q"], brick=(max(XL - 30.0, (fmid or 0.0) + 16.0), SW_Y[1]))
        for st in SW["paths"].values():
            for k in st:
                del k["parts"]
        N["sweep"] = SW
        N["rake_num"] = dict(lip=NOSE.tz + 1.2 - zfl, lip_walk=NOSE.tz + 1.2 - FLOOR, ahead=XL - NX, mouth=(NOSE.TY[0], NOSE.TY[1] - 2.0), deep=NOSE.TDEEP - 2.0, wall=NOSE.TH)
        R_ = N["rake_num"]
        log(f"scoop (TRAY ONLY): lip at chassis x {XL:.0f} = {R_['ahead']:.0f} mm ahead of the nose face, facing BACK, mouth from y {R_['mouth'][0]:.0f} to {R_['mouth'][1]:.0f} (left of the centre line), lip's top {R_['lip']:.1f} mm above the floor in the crouch ({R_['lip_walk']:.1f} walking); "
            f"{R_['deep']:.0f} mm from the lip to the front wall, walls {NOSE.TH:.0f} mm high, closed at the front, at both ends and behind on the right of the mouth")
        log(f"LEG SWEEP CHECK (left front leg, empty claw shut). Sweep stance: crouch, right front hip at {SW_FR:.0f} deg, rear left {SW_RL:.0f}, rear right {SW_RR:.0f}. The left sole's centre goes straight forward from x {SW_X0:.0f} to {SW_X1:.0f} at y = {', '.join(f'{y:.0f}' for y in SW_Y)}, "
            f"4 mm above the floor rising to 8 at the lip, {SW_N} steps each. Joint angles used: hip {SW['limits'][0][0]:+.0f} to {SW['limits'][0][1]:+.0f}, thigh {SW['limits'][1][0]:+.0f} to {SW['limits'][1][1]:+.0f}, shin to plumb {SW['rel'][0] - 90:+.0f} to {SW['rel'][1] - 90:+.0f} "
            f"(XL330: 360 deg, no end stop; the free ranges found above for the walking posture are hip {N['rng_claw'][0][0]:+.0f} to {N['rng_claw'][0][1]:+.0f}, thigh {N['rng_claw'][1][0]:+.0f} to {N['rng_claw'][1][1]:+.0f}); position error of the solved angles at most {SW['ik_err']:.3f} mm")
        log(f"    leg (own parts pair by pair) against tray, floor, chassis, basket, dock, parked duster and leg mop, mast, cameras and the right front leg, at all {3 * SW_N} poses: {SW['leg_hits'] or 'clear'}")
        for lab, d, e, met, inside, v, gap0 in SW["cases"]:
            log(f"    2x4 brick, {lab}, centre {d:.0f} mm behind the lip, {e:+.0f} mm across: foot {gap0:.0f} mm behind it at the start, meets it with the sole at x {'-' if met is None else round(met)}; ends with its rear edge {inside:+.1f} mm past the lip; "
                f"largest overlap with leg, tray, dock, tub, mast, cameras, parked tools, right leg, floor: {v:.2f} mm3")
        log(f"    all {len(SW['cases'])} bricks end wholly past the lip, in the tray, without overlap: {'YES' if N['sweep_in'] else 'NO'} (plan push only: no friction, no turning, the step up the lip not modelled)")
        log(f"    support with the left front foot lifted: feet at {', '.join(f'({p[0]:.0f}, {p[1]:.0f})' for p in SW['tri'])}; centre of mass about ({SW['com'][0]:.0f}, {SW['com'][1]:.0f}) (ESTIMATE: everything symmetric taken at the middle, plus dock, parked tools, mast, cameras, scoop, claws, the stretched leg); "
            f"margin to the nearest edge of the support triangle {SW['margin']:.0f} mm; the three stance legs against the body and tray: {SW['stance_hits'] or 'clear'}")
        log(f"    the same stroke (middle path) with the left claw HOLDING THE DUSTER: {SW['held'] or 'clear'}")
        log(f"mop_chassis: plate {2 * NOSE.WIDE:.0f} mm wide, underside {NOSE.pz - FLOOR:.1f} mm above the floor in the walking stance = the pad's thickness (ASSUMED {NOSE.PADT:.0f}); it cannot be used in the crouch")
        # ------------------------------------------------------------ electronics: ribbons, plug room, what the cameras see
        R = ribbons()
        rb = b.boxed({n: s[n] for n in ("rib_nav", "rib_tool")})
        N["rib_hits"] = sam(b.hits(rb, b.boxed({n: s[n] for n in ("tub", "deck", "basket", "dock", "mast", "pi_frame", "pi_spacers", "board", "pillars", "duster_d", "mopleg_d", "grip_body", "scoop", "mop_chassis")})) + b.hits(rb, rb)
                            + leg_vs({n: s[n] for n in ("rib_nav", "rib_tool")}, b.GROUPS_C, [(f"hip {t_:.0f}", (float(t_), A0, PSI0), 0.0) for t_ in (14, 45, 90, 122)]))
        N["rib_len"] = {k: v[1] for k, v in R.items()}
        N["pi_access"] = sam(b.hits(b.boxed({"plugs and card": s["pi_access"]}), b.boxed({n: s[n] for n in ("tub", "deck", "pi_frame", "pillars", "pi_spacers")})))
        N["pi_room"] = (YB - eyes.PI_W / 2, XI - eyes.PI_L / 2, 2 * YB - 2 * eyes.PI_W)
        log(f"ELECTRONICS: main board underside {BZ - ZP - PANF:.0f} mm above the bay floor, {GAP:.0f} mm for its parts; Pi frame on the standoffs; lower Pi (navigation) underside {PIZ1 - B2Z:.1f} above the standoffs, upper Pi (tooling) {eyes.SPACER:.1f} above it; "
            f"basket underside {ZBU - PIZ2 - eyes.PI_T:.1f} above the upper Pi's board ({eyes.PI_UP} for its parts)")
        log(f"    two Pis SIDE BY SIDE do not fit: 2 x {eyes.PI_W:.0f} = {2 * eyes.PI_W:.0f} in a {2 * YB:.0f} mm bay leaves {N['pi_room'][2]:.0f} mm in all, nothing for a plug or a post -> they are STACKED on the centre line; "
            f"beside the stack {N['pi_room'][0]:.1f} mm to each side wall, {N['pi_room'][1]:.1f} mm at each end")
        log(f"    plugging in place (ASSUMED plugs: mini HDMI 22 long, micro USB 25 long; card pulled 13): {N['pi_access'] or 'clear'}")
        log(f"    camera ribbons (22-way, {eyes.RIB_W} wide, bends {eyes.RIB_R} mm, all in the plane y = 0, no twist, no leg joint crossed): navigation {N['rib_len']['rib_nav']:.0f} mm, tooling {N['rib_len']['rib_tool']:.0f} mm of the standard {eyes.RIB_LEN:.0f} mm cable; "
            f"against tub, deck, basket, dock, mast, frame, nose tools, each other and the front legs at hip 14/45/90/122: {N['rib_hits'] or 'clear'}")
        FR = MAST.frames()
        def legs_at(q, phi=0.0):
            b.use(b.GROUPS_C)
            g_ = b.leg_placed(s, q[0], q[1], q[2], phi)
            L_ = [v[0] for gg in g_.values() for v in gg.values()]
            return L_ + [w.mirror("XZ") for w in L_]
        base_t = eyes.tris([s[n] for n in MY_BODY])
        TOOLSETS = dict(none=(), gripper_chassis=("grip_body", "grip_finger_open", "grip_micro"), scoop=("scoop",), mop_chassis=("mop_chassis", "mop_pad"))
        tool_t = {k: (eyes.tris([s[n] for n in v]) if v else np.zeros((0, 3, 3))) for k, v in TOOLSETS.items()}
        qp = (20.0, A0, PSI0)                                                          # PICK POSE of a front claw: hip swung forward to 20 deg, walking height, finger 40 open
        leg_pick, leg_walk, leg_cr = eyes.tris(legs_at(qp, 40.0)), eyes.tris(legs_at(WALK[:3])), eyes.tris(legs_at(crouch))
        pk = (CL(qp) @ np.array([XM - 6.0, 0.0, -TIB, 1.0]))[:3]
        disc = [(pk[0] + dx, pk[1] + dy, FLOOR + 0.3) for dx in np.arange(-12, 12.1, 4) for dy in np.arange(-12, 12.1, 4) if dx * dx + dy * dy <= 145]
        E = dict(pick_at=(float(pk[0]), float(pk[1])), nav_h=float(MAST.cn[2] - FLOOR), tool_h=float(FR["tool"][0][2] - FLOOR), tilt=MAST.tilt, top=float(b.bb(s["mast"])[1][2] - FLOOR), claw={}, nav={})
        for k in TOOLSETS:
            TR = np.concatenate([base_t, tool_t[k], leg_pick])
            E["claw"][k] = (eyes.share(FR["tool"], disc, TR), eyes.share(FR["tool"], [(x, -y, z) for x, y, z in disc], TR))
            E["nav"][k] = eyes.view_blocked(FR["nav"], np.concatenate([base_t, tool_t[k], leg_walk]))
        mouth = [(XL + dx, dy, (NOSE.tz + 2.3) if dx > 0 else (zfl + 0.3)) for dx in np.arange(-56, 10.1, 6) for dy in np.arange(NOSE.TY[0] + 3, NOSE.TY[1] - 4, 6)]
        E["mouth"] = eyes.share(FR["tool"], mouth, np.concatenate([base_t, tool_t["scoop"], eyes.tris(legs_at(fr_q)[len(legs_at(fr_q)) // 2:])]))
        jaws = [(NOSE.F + NOSE.xs + dx, dy, NOSE.jz0 + NOSE.JAWH / 2) for dx in np.arange(9.0, NOSE.JAW, 3.0) for dy in np.arange(-6.0, 6.1, 2.0)]
        E["jaws"] = eyes.share(FR["tool"], jaws, np.concatenate([base_t, eyes.tris([s[n] for n in ("grip_body", "grip_finger", "grip_micro")]), leg_cr]))
        E["jaws_floor"] = eyes.share(FR["tool"], [(x + 30.0, y, zfl + 0.3) for x, y, z in jaws], np.concatenate([base_t, eyes.tris([s[n] for n in ("grip_body", "grip_finger_open", "grip_micro")]), leg_cr]))
        N["eyes"] = E
        pc = lambda v: f"{100 * v[0]:.0f} % in the field of view, {100 * v[1]:.0f} % seen"
        log(f"TOOLING CAMERA: lens {E['tool_h']:.0f} mm above the floor (walking), axis {MAST.tilt:.0f} deg below level, field {eyes.HFOV} x {eyes.VFOV} deg; rays from the lens to target points, hidden by chassis, basket, dock, parked tools, mast, the other camera, nose tool, both front legs")
        log(f"    scoop's mouth and sweep area (crouch; the floor from 56 mm behind the lip to the tray floor 10 mm inside it, across the mouth; the sweeping leg left out): {pc(E['mouth'])}")
        log(f"    chassis gripper (crouch): between the shut jaws at mid height {pc(E['jaws'])}; the floor 30 mm ahead of the open jaws {pc(E['jaws_floor'])}")
        for k in TOOLSETS:
            log(f"    front claw pick spot (24 mm disc on the floor at the pads, hip at 20 deg = {E['pick_at'][0] - NX:.0f} mm ahead of the nose face, {E['pick_at'][1]:.0f} mm out), nose tool {k}: left {pc(E['claw'][k][0])}; right {pc(E['claw'][k][1])}")
        log(f"NAVIGATION CAMERA: lens {E['nav_h']:.0f} mm above the floor (walking), level; share of its field ending on the robot within 600 mm (walking stance, {25 * 19} rays): " + ", ".join(f"{k} {100 * v:.0f} %" for k, v in E["nav"].items()))
        b.use(b.GROUPS_C)
        # ------------------------------------------------------------ assembly
        asm = list(b.assembly_check(s))
        # all four legs in the drawn stance, as solids
        legs = {}
        for name, groups in (("F", b.GROUPS_C), ("R", b.GROUPS_S)):
            b.use(groups)
            g0 = b.leg_placed(s, SPLAY, A0, PSI0)
            for gg in g0.values():
                for n, v in gg.items():
                    w = v[0] if name == "F" else v[0].mirror("YZ")
                    legs[f"{name}L {n}"] = w
                    legs[f"{name}R {n}"] = w.mirror("XZ")
        b.use(b.GROUPS_C)
        chassis = dict(tub=s["tub"])
        up = (2, 5, 9, 14, 20, 27, 35, 45, 60)
        asm.append(("9 main board down into the bay onto its posts", b.slide_check(s, ("board",), I4, (0, 0, 1), chassis, steps=up)))
        asm.append(("10 standoffs and Pi frame down into the bay", b.slide_check(s, ("pillars", "pi_frame"), I4, (0, 0, 1), dict(chassis, board=s["board"]), steps=up)))
        hips = {f"{k} {n}": v for k in ("FL", "FR", "RL", "RR") for n, v in legs.items() if n.startswith(k) and n.split()[1] in ("hip", "horn_hip")}
        asm.append(("11 deck ring down onto the tub and the four hip servos (brackets not yet on)", b.slide_check(s, ("deck",), I4, (0, 0, 1), dict(chassis, pi_frame=s["pi_frame"], **hips), steps=up)))
        fixed = dict(chassis, deck=s["deck"], board=s["board"], pi_frame=s["pi_frame"], pi2=s["pi2"], pillars=s["pillars"], dock=s["dock"], mast=s["mast"], cam_nav=s["cam_nav"], cam_tool=s["cam_tool"], **legs)
        asm.append(("12 basket lowered into the deck ring between the four legs (and lifted out), legs in the drawn stance", b.slide_check(s, ("basket",), I4, (0, 0, 1), fixed, steps=up)))
        asm.append(("13 dock slid down the nose rail", b.slide_check(s, ("dock",), I4, (0, 0, 1), dict(chassis, deck=s["deck"]), steps=up)))
        asm.append(("14 duster and leg mop pushed up into their sockets (seen as pulled out downwards)", b.slide_check(s, ("duster_d", "mopleg_d"), I4, (0, 0, -1), dict(chassis, dock=s["dock"]), steps=(1, 2, 4, 6, 9, 12, 16, 20))))
        gm_ = {n: s[n] for n in ("grip_body",)}
        asm.append(("15 chassis gripper's micro servo pushed UP through the shelf from below (finger not yet on)", b.slide_check(s, ("grip_micro",), I4, (0, 0, -1), gm_, steps=(2, 5, 9, 14, 20, 27))))
        asm.append(("16 chassis gripper's finger pushed up onto the horn", b.slide_check(s, ("grip_finger",), I4, (0, 0, -1), dict(gm_, grip_micro=s["grip_micro"]), steps=(2, 5, 9, 14))))
        el = dict(chassis, deck=s["deck"], board=s["board"], pillars=s["pillars"], pi_frame=s["pi_frame"], dock=s["dock"])
        asm.append(("17 Pi stack (two Pis, two spacers) down through the deck ring onto the frame, and out again: basket out, legs on", b.slide_check(s, ("pi1", "pi2", "pi_spacers"), I4, (0, 0, 1), dict(el, mast=s["mast"], **legs), steps=up)))
        asm.append(("18 camera mast down onto the nose (dock on, basket in)", b.slide_check(s, ("mast",), I4, (0, 0, 1), dict(el, basket=s["basket"]), steps=up)))
        asm.append(("19 navigation camera onto the mast from the front", b.slide_check(s, ("cam_nav",), I4, (1, 0, 0), dict(mast=s["mast"], dock=s["dock"]), steps=(1, 2, 4, 6))))
        asm.append(("20 tooling camera onto its plate from the front and above (31 deg to the lens axis)", b.slide_check(s, ("cam_tool",), I4, tuple((MAST.a + 0.6 * MAST.u) / math.hypot(1.0, 0.6)), dict(mast=s["mast"], cam_nav=s["cam_nav"]), steps=(1, 2, 4, 6, 10))))
        N["asm"] = asm
        for label, x in asm:
            log(f"assembly {label}: {'clear' if not x else x}")
        drv = list(b.driver_check(s))
        def run(label, rods, fixed):
            F = b.boxed(fixed)
            bad = []
            for i, r in enumerate(rods):
                bad += [f"{h} (screw {i + 1})" for h in b.hits(b.boxed({"driver": r}), F)]
            drv.append((label, bad))
        run("board screws, from below into the standoffs", [kit.rod((x, y, ZP + 2.2), (0, 0, -1)) for x, y in POSTS], dict(tub=s["tub"]))
        run("Pi frame screws, from above (basket out)", [kit.rod((x, y, B2Z + eyes.FR_T), (0, 0, 1)) for x, y in POSTS], dict(tub=s["tub"], deck=s["deck"], pi_frame=s["pi_frame"], pi1=s["pi1"], pi2=s["pi2"]))
        run("Pi stack screws (4 x M2.5 x 10), from above (basket out)", [kit.rod((sx * eyes.PI_HX, sy * eyes.PI_HY, PIZ2 + eyes.PI_T), (0, 0, 1)) for sx in (1, -1) for sy in (1, -1)], dict(tub=s["tub"], deck=s["deck"], mast=s["mast"], cam_tool=s["cam_tool"]))
        run("camera mast screw, 2.5 mm hex key from above (25 mm; ribbons not yet plugged)", [kit.rod((MAST.xs, 0, DZ1 + 3.1), (0, 0, 1), length=25.0)], dict(mast=s["mast"], cam_nav=s["cam_nav"], cam_tool=s["cam_tool"], deck=s["deck"]))
        run("navigation camera screws, from the front", [kit.rod((MAST.cn[0], y, MAST.zn + z), (1, 0, 0), length=30.0) for y, z in eyes.cam_holes()], dict(mast=s["mast"], cam_tool=s["cam_tool"], cam_nav=s["cam_nav"].cut(box(MAST.cn[0] - 0.5, MAST.cn[0] + 40, -13, -8, MAST.zn - 3, MAST.zn + 16)).cut(box(MAST.cn[0] - 0.5, MAST.cn[0] + 40, 8, 13, MAST.zn - 3, MAST.zn + 16))))
        run("tooling camera screws, along the lens axis", [kit.rod(tuple(MAST.ct + y * np.array([0, 1.0, 0]) + z * MAST.u), tuple(MAST.a), length=30.0) for y, z in eyes.cam_holes()], dict(mast=s["mast"], cam_nav=s["cam_nav"], dock=s["dock"]))
        run("dock lock screw, from the front (tools may stay in the dock)", [kit.rod((NX + DOCKT + RAIL_D, 0, ZLOCK), (1, 0, 0))], dict(tub=s["tub"], dock=s["dock"], duster_d=s["duster_d"], mopleg_d=s["mopleg_d"]))
        run("duster's pin screw, from the free side", [kit.rod((XPIN, AY0, ZPIN), (0, -1, 0), length=30.0)], dict(duster=s["duster"]))
        run("chassis gripper's ear screws, from above", [kit.rod((NOSE.F + x, y, NOSE.ze + 3.0), (0, 0, 1)) for x, y in NOSE.ear_screws()], dict(grip_body=s["grip_body"], grip_micro=s["grip_micro"]))
        run("chassis gripper's horn screw, from below", [kit.rod((NOSE.F + NOSE.xs, NOSE.ys, NOSE.jz0), (0, 0, -1), length=30.0)], dict(grip_body=s["grip_body"], grip_micro=s["grip_micro"]))
        N["drv"] = drv
        for label, x in drv:
            log(f"driver {label}: {'clear' if not x else x}")
        # ------------------------------------------------------------ walls and solids
        N["wall"] = {}
        for fname, n, hand, k, mat, what, how, m, d in rows:
            if n in N["wall"]:
                continue
            ns = len(s[n].solids().vals())
            w, at, sh = kit.wall_probe(s[n])
            N["wall"][n] = (w, at, sh)
            dims = sorted(d)
            flag = "" if (dims[0] >= 1.99 and dims[1] >= 1.99 and dims[2] >= 10.0) else "  UNDER 2 x 2 x 10"
            log(f"solid {fname:13s}: {ns} solid{'s' if ns != 1 else ''}, valid {s[n].val().isValid()}; smallest box side {dims[0]:.1f}{flag}; wall probe thinnest {w:.2f} at {at} ({100 * sh:.1f} % of the surface under 1.6); known: {KNOWN.get(n, '-')}")
    import pickle
    CACHE = os.path.join(lc.TMP, PRE + '_checks.pkl')
    if 'pic' in sys.argv and os.path.exists(CACHE):                                  # picture and documents again, from the last run's check results
        keep = dict(N)
        N, LOG = pickle.load(open(CACHE, 'rb'))
        N.update(keep)
    else:
        run_checks()
        pickle.dump((N, LOG), open(CACHE, 'wb'))
    if CHECK:
        raise SystemExit
    # ------------------------------------------------------------ STEP
    os.makedirs(OUT, exist_ok=True)
    for fn in os.listdir(OUT):
        if fn.endswith(".step"):
            os.remove(os.path.join(OUT, fn))
    okall = True
    for fname, n, hand, k, mat, what, how, m, d in rows:
        sol = mirror_y(s[n]) if hand == "R" else s[n]
        ok, ns, v = b.export_step(sol, os.path.join(OUT, f"{fname}.step"))
        okall &= ok
        if not ok:
            log(f"STEP FAILED: {fname}: {ns} solids, {v:.0f} mm3")
    N["step_ok"] = okall
    log(f"STEP: {len(rows)} files written to {OUT} and read back: {'each one valid solid' if okall else 'SOME FAILED'}")
    import bib_doc
    bib_doc.picture(sys.modules[__name__], s, files, info, N, spp)
    bib_doc.parts_md(sys.modules[__name__], rows, N, LOG)
