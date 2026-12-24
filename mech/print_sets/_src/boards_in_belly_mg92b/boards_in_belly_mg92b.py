"""PRINT SET boards_in_belly_mg92b (2026-12-24): r4_boards_in_belly built on the shared MG92B base (base_mg92b, imported, not edited).

  pan      a 9 mm deep tray under the belly carrying BOTH boards (12 mm standoffs between them). It drops off downwards on four M3.
           The tub is the base's tub with its floor and board posts removed and the side windows moved down to the boards.
  basket   lifts out by hand. It hangs by a shoulder on the lid ring and reaches down through it to just above the upper board;
           its rim is level with the knee servos' tops and it stays inside the base's LIDFREE rectangle above the lid.
  ring     the base's lid with the window opened to the basket (the lid of the base carries nothing but itself).
  dock     a block on the nose rail with two square tapered sockets that open DOWNWARDS, one per front claw, magnet above each.
  tools    the six-tool set of 2026-12-24 and no others: gripper_leg (the two claws, base), gripper_chassis, scoop, basket,
           duster (left claw), mop_chassis, mop_leg (right claw). Duster and leg mop have a wedge handle that the base's claw
           closes on (no latch), an arm that leaves the jaws sideways and a taper with a magnet that goes up into the dock.
           Chassis gripper, scoop and chassis mop come from ../boards_in_belly_xl330/nosetools.py and ride, one at a time, on a
           second rail on the dock's front, on a boom over the parked leg tools.
  stance   thighs 20 deg down instead of the base's 10 (as the concept): same parts, body 6.9 mm higher, which pays for the pan.

Frames, angles, joints, servo fits: see base_mg92b/README.md. Tools: toolkit.py.
Run: SHELL_TMP=<dir> uv run -q --with cadquery --with mitsuba --with numpy --with scipy --with pillow python boards_in_belly_mg92b.py [check | spp]
  check -> numbers and every check; a number -> the same (slow part cached), STEP files, PARTS.md and assembly.png in the output folder"""
import sys, os, math, json, hashlib
import numpy as np
import cadquery as cq
from scipy.optimize import least_squares
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "base_mg92b"))
import base_mg92b as bm
import toolkit as tk
sys.path.append(os.path.join(HERE, "..", "boards_in_belly_xl330"))
import nosetools as nt               # the three nose tools, shared by the boards_in_belly sets
from base_mg92b import box, rbox, zc, yc, xc, tf, Tr, Rz, hexz, boxed, hits, mv, MIRY
lc, TMP = bm.lc, bm.lc.TMP
SLUG, PRE = "boards_in_belly_mg92b", "bibm"
OUT = os.path.abspath(os.path.join(HERE, "..", "..", SLUG))
XI, XO, YB, YW, XH, YH, XE, NX, DZ0, DZ1, M3 = bm.XI, bm.XO, bm.YB, bm.YW, bm.XH, bm.YH, bm.XE, bm.NX, bm.DZ0, bm.DZ1, bm.M3
I4 = np.eye(4)

# ---- stance (the base draws -10; this set stands at -20, checked below) ----
A0 = -20.0
PSI0 = 90.0 + A0
SPLAY = bm.SPLAY
FLOOR = bm.KZ + bm.FEM * math.sin(math.radians(A0)) - bm.TIB
WALK = (SPLAY, A0, PSI0, 0.0)
# ---- the stack in the belly, from below ----
ZP, PANF = -17.0, 2.0                # underside of the pan (the base's belly pan is at -8); its floor
BZ = ZP + PANF + 3.0                 # underside of the main board: 3 mm for pin tails and bottom parts
GAP = 15.0                           # ASSUMED: 15 mm between the boards (concept 12, base 22), M2.5 x 15 standoffs: the hip leads enter the bay between the boards
B2Z = BZ + 1.6 + GAP
OVER = 6.0                           # ASSUMED (concept): nothing taller than 6 mm on the upper board
ZBU = B2Z + 1.6 + OVER + 0.4         # underside of the basket
ZSP = bm.ZF0                         # split between pan and tub = the base tub's underside
WT = 2.0                             # basket wall and floor
RIM = bm.KZ + bm.W / 2               # level with the knee servos' tops
BLX, BLY = 38.2, YB - 0.4            # basket below the lid: outer half length, half width
BUX, BUY = bm.LIDFREE[0], YW         # above the lid: the base's free rectangle
WINX, WINY = BLX + 0.4, YB           # the ring's window
PE = XO + 7.0                        # pan end screws at (+-PE, 0); side screws at (0, +-PS)
PS = YW + 3.3
# ---- dock and tools ----
XT, YT = -19.5, -21.5                # taper axis in the claw shin frame
DOCK = (-6.5, 8.0, 98.0)             # claw pose with its tool seated: hip toed in 6.5 deg, thigh +8, shin plumb (the ankle stops at 101)
TRAVEL = 12                          # mm the tool is pulled down before it is carried away (the claw servo's head reaches the dock's top at 13.9)
REL = tk.PHG + 13.0                  # finger opening that lets a seated tool go
BACK = 2.5                           # deg the shin leans out before the empty claw swings away (takes the thumb pad off the handle)
CL = lambda q: Tr(XH, YH, 0) @ Rz(q[0]) @ bm.M_shin(q[1], q[2])       # front left shin -> chassis
MD = CL(DOCK)
MDR = MIRY @ MD
XS, YS, ZM = (MD @ np.array([XT, YT, tk.ZARM, 1.0]))[:3]              # left socket: axis and mouth height, chassis
# ---- tool set of 2026-12-24 ----
DOCKT, ZR1 = 8.5, 21.0               # the dock's riser is this thick; a second rail stands on its front face, up to ZR1
ZTOP = ZM + tk.SOCK_H                # top of the dock's socket block = the stop under that rail
DROP = 12.0                          # CROUCH for the chassis gripper and the scoop: body this far down
A_C = math.degrees(math.asin(math.sin(math.radians(A0)) + DROP / bm.FEM))
CROUCH = (SPLAY, A_C, 90.0 + A_C, 0.0)
PADL, CLOTH, OPEN = 3.0, 10.0, 60.0  # leg mop's pad; the duster's cloth hangs this far below the strip; chassis gripper's finger opening
SOFT_G, GRIP_EXTRA_G, PAD_D = 5.0, 3.0, 0.3   # ASSUMED: cloth + leg pad; chassis gripper's lead, horn, screws; pad g/cm3
MAGNET_G, EXTRA_FAST_G = 0.42, 8.0   # 6 x 2 N35 disc; ASSUMED mass of this set's extra screws, nuts, standoffs beyond the base's 28 g

# ---------------------------------------------------------------- chassis parts (chassis frame)
def tub():
    t = bm.tub()
    t = t.cut(box(-XI, XI, -YB, YB, ZSP - 1, DZ0 + 1))                                    # floor and board posts out: the pan carries the boards
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * YB, sy * YW))
        t = t.union(box(-42.5, 42.5, y0, y1, ZSP, DZ0))                                   # side walls made whole again
        y0, y1 = sorted((sy * (YB - 1), sy * (YW + 1)))
        for sx in (1.0, -1.0):                                                            # PLACEHOLDER connector windows at the two boards' long edges
            x0, x1 = sorted((sx * 6.0, sx * 40.0))
            t = t.cut(box(x0, x1, y0, y1, ZSP - 1, -1.5)).cut(rbox(x0, x1, y0, y1, B2Z + 2.4, B2Z + 8.4, 2.0, "|Y"))
        y0, y1 = sorted((sy * (YW - 0.5), sy * (YW + 6.8)))
        t = t.union(box(-4.5, 4.5, y0, y1, ZSP, -1.0))                                    # boss for a pan side screw
        y0, y1 = sorted((sy * (PS - 3.35), sy * (PS + 6.0)))
        t = t.cut(zc(0, sy * PS, M3, ZSP - 1, 0)).cut(box(-2.95, 2.95, y0, y1, -5.5, -2.8))   # M3 + nut slot open to the outside
    for sx in (1.0, -1.0):                                                                # pan end screws: nut in the floor of the lead well
        t = t.cut(zc(sx * PE, 0, M3, bm.TZ - 1, 1)).cut(hexz(sx * PE, 0, 5.8, -2.6, 0.01))
    return t

def pan():
    p = rbox(-XO, XO, -YW, YW, ZP, ZSP, 4.0).cut(box(-XI, XI, -YB, YB, ZP + PANF, ZSP + 1))
    for sx in (1.0, -1.0):
        x0, x1 = sorted((sx * XI, sx * (XO + 12.0)))
        p = p.union(box(x0, x1, -5, 5, -11.5, ZSP - 0.05))                                # tongue under the hip block's end
        x0, x1 = sorted((sx * (XO + 0.3), sx * (XO + 12.0)))
        p = p.union(box(x0, x1, -5, 5, -11.5, bm.TZ - 0.1)).cut(zc(sx * PE, 0, M3, -13, 0))
        p = p.cut(rbox(sx * 24 - 19, sx * 24 + 19, -22, 22, ZP - 1, ZP + PANF + 1, 4.0))  # belly openings as the base: lighter, air
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * (YW - 0.5), sy * (YW + 6.8)))
        p = p.union(box(-4.5, 4.5, y0, y1, -11.0, ZSP)).cut(zc(0, sy * PS, M3, -12, 0))   # ear under the tub's side boss
        y0, y1 = sorted((sy * (YB - 1), sy * (YW + 1)))
        for sx in (1.0, -1.0):
            x0, x1 = sorted((sx * 6.0, sx * 40.0))
            p = p.cut(box(x0, x1, y0, y1, BZ + 2.1, ZSP + 1))                             # the main board's connector windows start in the pan's rim
    for x, y in bm.POSTS:
        p = p.union(zc(x, y, 3.5, ZP + PANF - 0.1, BZ))
    for x, y in bm.POSTS:                                                                 # M2.5 from under the belly into the standoff; head sunk
        p = p.cut(zc(x, y, 1.45, ZP - 1, BZ + 1)).cut(zc(x, y, 2.7, ZP - 0.01, ZP + 1.7))
    return p

def _csk(x, y):
    return zc(x, y, M3, DZ0 - 1, DZ1 + 1).union(cq.Workplane("XY").circle(3.2).workplane(offset=-1.6).circle(M3).loft().translate((x, y, DZ1 + 0.01)))

def ring():
    d = bm.deck()
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * (YW - 0.2), sy * (YW + 2.4)))
        d = d.union(box(-39.0, 39.0, y0, y1, DZ0, DZ1))                                   # long sides widened outwards to 4 mm
    for x, y in bm.TOPSCREWS:
        sy = 1.0 if y > 0 else -1.0
        y0, y1 = sorted((sy * (YW - 1.0), sy * (YW + 8.4)))
        d = d.union(rbox(x - 5.5, x + 5.5, y0, y1, DZ0, DZ1, 1.5))                        # 1.9 mm of plastic round the countersink (the base has 0.3)
    d = d.cut(rbox(-WINX, WINX, -WINY, WINY, DZ0 - 1, DZ1 + 1, 4.2))
    for x, y in bm.TOPSCREWS:
        d = d.cut(_csk(x, y))
    return d

def cavity(top=RIM):
    return rbox(-BLX + WT, BLX - WT, -BLY + WT, BLY - WT, ZBU + WT, DZ1 + WT + 0.1, 2.5).union(rbox(-BUX + WT, BUX - WT, -BUY + WT, BUY - WT, DZ1 + WT, top, 3.5))

def basket():
    k = rbox(-BLX, BLX, -BLY, BLY, ZBU, DZ1 + 0.1, 4.0).union(rbox(-BUX, BUX, -BUY, BUY, DZ1, RIM, 5.0)).cut(cavity(RIM + 1))
    z0, z1 = DZ1 + WT + 3.5, RIM - 4.5
    for x in np.arange(-27.0, 27.1, 6.75):
        k = k.cut(rbox(x - 2.2, x + 2.2, -60, 60, z0, z1, 2.0, "|Y"))
    for y in (-13.5, -6.75, 0.0, 6.75, 13.5):
        k = k.cut(rbox(-60, 60, y - 2.2, y + 2.2, z0, z1, 2.0, "|X"))
    return k

def board(z):
    return bm.board(z)

def pillars():
    p = None
    for x, y in bm.POSTS:
        k = hexz(x, y, 5.0, BZ + 1.6, B2Z).cut(zc(x, y, 1.3, BZ, B2Z + 1))
        p = k if p is None else p.union(k)
    return p

def dock():
    top = ZM + tk.SOCK_H
    blk = box(XT - tk.SOCK_W, XT + tk.SOCK_W, YT - tk.SOCK_W, YT + tk.SOCK_W, tk.ZARM, tk.ZARM + tk.SOCK_H).edges("|Z").fillet(2.0)
    k = rbox(NX + 0.2, XS + 2.0, -(YS + 2.0), YS + 2.0, ZM, top, 2.0).union(tf(blk, MD)).union(tf(blk, MDR))
    k = k.union(box(NX + 0.2, NX + 8.5, -11.0, 11.0, top - 0.1, 21.0))                    # riser round the nose rail
    k = k.cut(bm.slot_x(NX, 0, -2.0, 22.0))                                               # slides down the rail onto the stop under it
    k = k.cut(box(NX - 0.5, NX + bm.RAIL_D + 0.3, -bm.RAIL_F / 2 - 0.3, bm.RAIL_F / 2 + 0.3, ZM - 1, -1.95))
    k = k.union(nt.rail(top - 0.1, ZR1).translate((NX + DOCKT, 0, 0)))                    # SECOND RAIL: a nose tool rides here; the socket block's top is its stop
    k = k.cut(xc(0, 10.0, M3, NX - 1, NX + DOCKT + bm.RAIL_D + 1))                        # the lock screw's head sits on the rail's face (no counterbore: it would gut the rail's root)
    for M in (MD, MDR):
        k = k.cut(tf(tk.socket_cut(XT, YT), M))
    return k

def hw():                            # this set's screws and nuts as solids (chassis frame)
    p = None
    for x, y in bm.TOPSCREWS:        # lid ring: countersunk M3 x 10 + nut, as the base
        k = cq.Workplane("XY").circle(3.0).workplane(offset=-1.5).circle(1.5).loft().translate((x, y, DZ1)).union(zc(x, y, 1.5, DZ1 - 10.0, DZ1 - 1.4)).union(hexz(x, y, 5.5, 19.15, 21.55, "x"))
        p = k if p is None else p.union(k)
    for x, y in bm.POSTS:            # M2.5 x 10 from below, M2.5 x 6 from above
        p = p.union(zc(x, y, 2.4, ZP, ZP + 1.6)).union(zc(x, y, 1.2, ZP + 1.6, ZP + 11.6)).union(zc(x, y, 1.2, B2Z - 4.4, B2Z + 1.6)).union(zc(x, y, 2.4, B2Z + 1.6, B2Z + 3.4))
    for sx in (1.0, -1.0):           # pan ends: M3 x 12 pan head + nut
        p = p.union(zc(sx * PE, 0, 2.8, -13.5, -11.5)).union(zc(sx * PE, 0, 1.5, -11.5, 0.5)).union(hexz(sx * PE, 0, 5.5, -2.5, -0.1))
    for sy in (1.0, -1.0):           # pan sides: M3 x 10 pan head + nut
        p = p.union(zc(0, sy * PS, 2.8, -13.0, -11.0)).union(zc(0, sy * PS, 1.5, -11.0, -1.0)).union(hexz(0, sy * PS, 5.5, -5.4, -3.0, "x"))
    return p

def hw_lock():                       # dock lock when no nose tool is on: M3 x 16, head on the dock's front rail
    x = NX + DOCKT + bm.RAIL_D
    return xc(0, 10.0, 2.75, x, x + 2.0).union(xc(0, 10.0, 1.5, x - 16.0, x))

def pan_drivers():
    p = None
    for x, y, z in ((PE, 0, -13.6), (-PE, 0, -13.6), (0, PS, -13.1), (0, -PS, -13.1)) + tuple((x, y, ZP - 0.1) for x, y in bm.POSTS):
        k = zc(x, y, 2.0, z - 45.0, z)
        p = k if p is None else p.union(k)
    return p

# ---------------------------------------------------------------- tools (claw shin frame of the LEFT claw; the right-hand tool is mirrored)
YA0, YA1 = -27.0, -16.5              # working strip from .. to in y (with the claw toed in, more would cross the robot's centre line)
YSTR = (YA0 + YA1) / 2               # its centre line
XA0 = XT - 7.2                       # inboard end of arm and strip
XSCR, ZSCR = -13.5, -63.5            # the wiper's clamp screw (M2 x 12 along y)
def tool_body():
    pts = [(2.0, -bm.JW - 0.4), (tk.fline(tk.ZB_H), -bm.JW - 0.4), (XA0, -14.3), (XA0, YT - 7.2), (XT + 7.2, YT - 7.2), (2.0, YA0)]
    t = tk.handle(y0=-bm.JW - 0.6, tab=0).union(tk.plate(pts, tk.ZB_H, tk.ZARM)).union(tk.taper(XT, YT))   # no tab: the dock's socket block stands 1.2 mm beside the handle
    return t.union(box(XA0, 2.0, YA0, YA1, tk.ZSTRIP, tk.ZB_H + 0.1))                     # working strip under the arm

def arm_pts():
    return [(2.0, -bm.JW - 0.4), (tk.fline(tk.ZB_H), -bm.JW - 0.4), (XA0, -14.3), (XA0, YT - 7.2), (XT + 7.2, YT - 7.2), (2.0, YA0)]

def duster():                        # LEFT claw: a folded microfibre strip is pushed up into the slot and clamped by one M2 x 12 and nut
    t = tool_body().cut(box(XA0 + 1.6, 0.4, YSTR - 1.55, YSTR + 1.55, tk.ZSTRIP - 0.1, -59.6))
    return t.cut(yc(XSCR, ZSCR, bm.M2, YA0 - 1, YA1 + 1)).cut(tk.hexy(XSCR, ZSCR, 4.1, YA1 - 1.7, YA1 + 0.1))

def cloth():                         # BOUGHT, soft placeholder: hangs CLOTH below the strip
    return box(XA0 + 1.8, 0.2, YSTR - 1.5, YSTR + 1.5, tk.ZSTRIP - CLOTH, -59.7).cut(yc(XSCR, ZSCR, bm.M2, YA0 - 1, YA1 + 1))

def mop_leg():                       # RIGHT claw (drawn for the left, exported and placed mirrored): the space under the whole arm filled = pad plate
    return tool_body().union(tk.plate(arm_pts(), tk.ZSTRIP, tk.ZB_H + 0.1))

def leg_pad():                       # BOUGHT, soft placeholder: hook-and-loop + microfibre under the plate
    return tk.plate(arm_pts(), tk.ZSTRIP - PADL, tk.ZSTRIP - 0.05).union(box(XA0, 2.0, YA0, YA1, tk.ZSTRIP - PADL, tk.ZSTRIP - 0.05))

def brick():                         # LEGO 2x4, lying on z = 0, long side along x, centred
    k = box(-15.9, 15.9, -7.9, 7.9, 0, 9.6)
    for i in range(4):
        for j in range(2):
            k = k.union(zc(-12.0 + 8.0 * i, -4.0 + 8.0 * j, 2.4, 9.5, 11.3))
    return k

def mags_tool(wand):
    m = zc(XT, YT, tk.MAG_R, tk.ZARM + tk.CONE - tk.MAG_T - 0.3, tk.ZARM + tk.CONE - 0.3)
    return m

def wiper_hw():                      # M2 x 12 + nut, left-claw frame
    return yc(XSCR, ZSCR, 1.0, YA0, YA1 + 1.5).union(yc(XSCR, ZSCR, 1.9, YA0 - 1.6, YA0)).union(tk.hexy(XSCR, ZSCR, 4.0, YA1 - 1.6, YA1))

def mags_dock():
    m = zc(XT, YT, tk.MAG_R, tk.ZARM + tk.CONE + 0.9, tk.ZARM + tk.CONE + 0.9 + tk.MAG_T)
    return tf(m, MD).union(tf(m, MDR))

# ---------------------------------------------------------------- everything
BODY = ("tub", "rail_nose", "pan", "deck", "board", "board2", "pillars", "hw", "hw_lock", "basket", "dock", "mags_dock")
TOOLS = (("tool_L", MD), ("mags_L", MD), ("duster_hw", MD), ("tool_R", MDR), ("mags_R", MDR))
SOFT = (("cloth", MD), ("lpad", MDR))                                   # bought soft parts: pictures only, in no clash check
NOSE_TOOLS = dict(gripper_chassis=("grip_body", "grip_finger", "grip_micro"), scoop=("scoop",), mop_chassis=("mop_chassis",))
COL_TOOL, COL_DOCK, COL_NOSE, COL_SOFT = "#7fb2e5", "#f2b630", "#3fa7a0", "#e8589a"
NOSE = None
def solids():
    s = bm.solids()
    s.update(tub=tub(), pan=pan(), deck=ring(), board=board(BZ), board2=board(B2Z), pillars=pillars(), hw=hw(), basket=basket(), dock=dock(), mags_dock=mags_dock(),
             hw_lock=hw_lock(), tool_L=duster(), mags_L=mags_tool(False), duster_hw=wiper_hw(), tool_R=mop_leg(), mags_R=mags_tool(False), cloth=cloth(), lpad=leg_pad())
    del s["hw_body"]
    global NOSE
    x = max(bm.bb(tf(s[n], MD))[1][0] for n in ("tool_L", "tool_R"))                      # the parked leg tools' front; nose tools go down 5 mm ahead of it
    N = NOSE = nt.Nose(F=NX + DOCKT, Z0=ZTOP + 0.3, Z1=ZR1, ZL=10.0, ZF=FLOOR, DROP=DROP, R0=x + 5.0 - (NX + DOCKT), RIBY=(-7.0, 4.5), BW=9.0)
    s.update(grip_body=N.place(N.gripper_body()), grip_finger=N.place(N.gripper_finger()), grip_finger_open=N.place(N.gripper_finger(OPEN)), grip_micro=N.place(N.micro()),
             scoop=N.place(N.scoop()), mop_chassis=N.place(N.mop()), mop_pad=N.place(N.mop_pad()))
    for c, n in (("#d21f1a", "b_red"), ("#f2c21a", "b_yellow"), ("#1f48c8", "b_blue")):
        s[n] = brick()
    return s

#          (solid, pieces, material, STEP name(s), what, print orientation, thinnest section known)
BASE_NOTE = dict(tub="open face up (as drawn), no supports inside the pockets in MJF", deck="flat", coxa="platform down", link="back plate down", cshin="thumb's outer face down",
                 finger="root plate down", shin="rail up", bush="flange down", shoe="on its side (profile flat)", fpad="flat", boot="open end up")
BASE_THIN = dict(coxa="1.3 mm under each servo ear above the M2 nut slot; 0.8 mm web between the M3 nut and the bush register (base)", link="as the hip bracket (base)",
                 cshin="1.3 mm under each ear (base)", finger="2.5 mm blade edge at the pad recess (base)", shin="2.0 mm round the rail lock nut slot (base)", bush="1.0 mm flange, 2.3 mm journal wall (base)",
                 shoe="2.0 mm pad", fpad="2.0 mm thick", boot="2.0 mm wall")
def part_list(s):
    rows = []
    for n, k, mat, names, note in bm.PRINTED:
        sol = s[n].union(s["rail_shin"]) if n == "shin" else s[n].union(s["rail_nose"]) if n == "tub" else s[n]
        what = {"tub": "chassis tub with the nose rail; floor removed, pan and side bosses added (this set)", "deck": "lid ring: the base's lid opened for the basket, sides widened (this set)"}.get(n, note + " (base)")
        thin = {"tub": "1.3 mm under each hip servo ear and 0.8 mm at the hip pivot register (base); 1.6 mm side walls; 1.6 mm under the pan end nuts; 1.8 mm over the side nut slots",
                "deck": "4.0 x 2.5 mm long sides; 1.9 mm round each countersink"}.get(n, BASE_THIN.get(n, ""))
        rows.append((n, sol, k, mat, names, what, BASE_NOTE.get(n, ""), thin))
    rows += [("pan", s["pan"], 1, "nylon", ("pan",), "belly pan: both boards on four posts, drops off downwards", "floor down", "2.0 mm floor and walls; 2.05 mm post wall; 2.8 mm round the ear holes"),
             ("basket", s["basket"], 1, "nylon", ("basket",), "lift-out basket", "rim down or floor down", "2.0 mm walls and floor; 2.35 mm between slots"),
             ("dock", s["dock"], 1, "nylon", ("dock",), "tool dock on the nose rail: two sockets (duster left, leg mop right), a second tool rail on its front", "sockets up (upside down)", "2.4 mm socket walls; 2.8 mm beside the lock hole in the rail's root"),
             ("tool_L", s["tool_L"], 1, "nylon", ("duster_L",), "DUSTER (leg, left claw): wedge handle, arm, taper; strip with a slot and M2 clamp for a microfibre strip", "handle flat (jaw side face down)", "1.6 mm at the slot's ends; 1.75 mm under the M2 nut pocket; 1.7 mm lip over the thumb pad"),
             ("tool_R", s["tool_R"], 1, "nylon", ("mop_leg_R",), "MOP_LEG (leg, right claw, mirror-handed): wedge handle, taper; the arm filled down to a pad plate", "handle flat", "1.7 mm lip; 2.5 mm round the taper's magnet"),
             ("grip_body", s["grip_body"], 1, "nylon", ("gripper_chassis_body",), "GRIPPER_CHASSIS: rail slider, boom over the dock, shelf for the micro servo, fixed jaw", "upside down, slider top on the bed", "3.0 mm shelf and boom; 2.5 mm back wall, ribs, gussets"),
             ("grip_finger", s["grip_finger"], 1, "nylon", ("gripper_chassis_finger",), "GRIPPER_CHASSIS: moving jaw on the micro servo's horn", "flat, horn recess up", "4.0 mm blade; 2.4 mm beside the horn slot"),
             ("scoop", s["scoop"], 1, "nylon", ("scoop",), "SCOOP (chassis): rail slider, boom, back wall, tray with side walls and a 1.2 mm lip", "tray floor on the bed", "2.0 mm tray, 1.2 mm at the lip's edge (a tool); 2.5 mm elsewhere"),
             ("mop_chassis", s["mop_chassis"], 1, "nylon", ("mop_chassis",), "MOP_CHASSIS: rail slider, boom, stem, pad plate for a hook-and-loop microfibre pad", "plate on the bed", "2.5 mm plate, stem, ribs")]
    return rows

def export_all(rows, folder):
    os.makedirs(folder, exist_ok=True)
    out = []
    for n, sol, k, mat, names, *_ in rows:
        for i, fn in enumerate(names):
            part = sol.mirror("XZ") if (i == 1 or fn.endswith("_R") and len(names) == 1) else sol
            p = os.path.join(folder, f"{fn}.step")
            cq.exporters.export(part, p)
            back = cq.importers.importStep(p)
            b = back.val().BoundingBox()
            dims = sorted((b.xlen, b.ylen, b.zlen))
            ok = back.val().isValid() and len(back.solids().vals()) == 1 and back.val().Volume() > 0
            out.append((fn, ok, len(back.solids().vals()), back.val().Volume(), dims))
    return out

def grams(rows):
    return {r[0]: r[2] * r[1].val().Volume() / 1000 * (bm.NYLON if r[3] == "nylon" else bm.TPU) for r in rows}

# ---------------------------------------------------------------- checks
def placed_body(s, names=BODY, tools=True, skip=()):
    d = {n: s[n] for n in names if n not in skip}
    if tools:
        d.update({n: tf(s[n], M) for n, M in TOOLS if n not in skip})
    return boxed(d)

OWN = tuple(frozenset(p) for p in (("tool_L", "mags_L"), ("tool_R", "mags_R"), ("tool_L", "duster_hw"), ("dock", "mags_dock"),
                                   ("hw", "pillars"), ("tub", "rail_nose")))
def same(L):
    return sorted({"/".join(sorted(h.split("/"))) for h in L})

def others(s, pose=WALK):            # the three other legs standing, chassis frame, boxed
    out = {}
    bm.use(bm.GROUPS_C)
    for g in bm.leg_placed(s, *pose, S=MIRY).values():
        out.update({f"FR {n}": v for n, v in g.items()})
    bm.use(bm.GROUPS_S)
    for tag, S in (("RL", np.diag([-1.0, 1.0, 1.0, 1.0])), ("RR", np.diag([-1.0, -1.0, 1.0, 1.0]))):
        for g in bm.leg_placed(s, *pose[:3], S=S).values():
            out.update({f"{tag} {n}": v for n, v in g.items()})
    bm.use(bm.GROUPS_C)
    return out

TL, TR = ("tool_L", "mags_L", "duster_hw"), ("tool_R", "mags_R")
def held_hits(s, body, oth, q, phi, tool=TL):
    """Front left claw at pose q with the left tool in its jaws: everything it and the tool touch."""
    out = bm.pose_hits(s, body, q[0], q[1], q[2], phi, others=oth)
    T = boxed({n: tf(s[n], CL(q)) for n in tool})
    for grp in bm.leg_placed(s, q[0], q[1], q[2], phi).values():
        out += hits(T, grp)
    return same(out + hits(T, body, skip=OWN) + hits(T, oth))

def dock_path(lifts):
    """Claw poses with the tool i mm below its seat; the middle of the taper stays on the socket's axis."""
    q, out = np.array(DOCK[1:], float), []
    p = np.array([XT, YT, tk.ZARM + tk.CONE / 2, 1.0])
    seat = bm.M_shin(*q) @ p
    for i in lifts:
        q = least_squares(lambda x: (bm.M_shin(*x) @ p)[[0, 2]] - [seat[0], seat[2] - i], q, xtol=1e-12).x
        out.append((DOCK[0], float(q[0]), float(q[1])))
    return out

def dock_errors(path):
    """Per step: tilt (deg) and the smallest gap between the engaged part of the taper and the socket wall (mm; negative = jams)."""
    inv, rows = np.linalg.inv(bm.M_shin(*DOCK[1:])), []
    for q in path:
        M = inv @ bm.M_shin(q[1], q[2])
        gap = 9.9
        for h in np.linspace(0, tk.CONE, 12):
            for sgn in (-1.0, 1.0):
                p = M @ np.array([XT + sgn * (tk.CT - h * tk.TAN), YT, tk.ZARM + h, 1.0])
                if p[2] >= tk.ZARM - 1.0:
                    gap = min(gap, tk.CT + tk.SLK - (p[2] - tk.ZARM) * tk.TAN - abs(p[0] - XT))
        rows.append((q[1] + 90.0 - q[2], gap))
    return rows

def drop_candidates(kr, ar):
    """Claw poses that hold a brick over the basket: pinch point inside the inner rectangle less 9 mm, everything of the claw's tip above the rim."""
    out = []
    for th in (10.0, 20.0, 30.0, 45.0):
        for al in np.arange(30.0, kr[1] + 0.1, 10.0):
            for ps in np.arange(ar[0], ar[1] + 0.1, 10.0):
                M = CL((th, al, ps))
                P = [M @ np.array(v + (1.0,)) for v in ((bm.XM - 4.0, 0.0, -52.0), (bm.XM - 2.0, 0.0, bm.ZTD), (bm.SOLE_X, 0.0, -bm.TIB))]
                if abs(P[0][0]) < BUX - WT - 9 and abs(P[0][1]) < BUY - WT - 9 and P[0][2] - 10.0 > RIM + 1 and min(P[1][2], P[2][2]) > RIM + 1:
                    out.append((float(P[0][2]), th, float(al), float(ps)))
    return sorted(out)

def analysis(s, key):
    cp = os.path.join(TMP, f"{PRE}_analysis.json")
    R = json.load(open(cp)) if os.path.exists(cp) else {}
    if R.get("key") == key:
        return R
    R = dict(key=key)
    say = lambda *a: print("   ", *a, flush=True)
    bm.use(bm.GROUPS_C)
    body, oth = placed_body(s), others(s)
    bare = placed_body(s, tools=False)
    R["hip"] = bm.sweep(lambda t: bm.pose_hits(s, body, t, A0, PSI0, others=oth), SPLAY)
    R["hip_empty"] = bm.sweep(lambda t: bm.pose_hits(s, bare, t, A0, PSI0, others=oth), SPLAY)
    say("hip", R["hip"], R["hip_empty"])
    R["knee"] = bm.sweep(lambda x: bm.pose_hits(s, body, SPLAY, x, 90.0), A0)
    say("knee", R["knee"])
    R["ankle"] = bm.sweep(lambda x: bm.pose_hits(s, body, SPLAY, 20.0, x, only=(("thigh", "shin"), ("thigh", "finger"), ("coxa", "shin"), ("coxa", "finger"))), 90.0, span=235)
    R["ankle_stance"] = bm.sweep(lambda x: bm.pose_hits(s, body, SPLAY, A0, x), PSI0, span=235)
    R["finger"] = bm.sweep(lambda x: bm.pose_hits(s, body, SPLAY, A0, PSI0, phi=x, only=(("shin", "finger"), ("thigh", "finger"))), 0.0, span=150)
    say("ankle", R["ankle"], R["ankle_stance"], "finger", R["finger"])
    # --- tool swap: seated, the last 15 mm, release, and the empty claw leaving by a hip swing
    nt = placed_body(s, skip=TL)
    path = dock_path(range(0, TRAVEL + 1))
    R["dock_path"], R["dock_err"] = path, dock_errors(path)
    R["dock_hits"] = {str(i): held_hits(s, nt, oth, path[i], tk.PHG) for i in (0, 1, 3, 5, 8, 10, TRAVEL)}
    say("dock", R["dock_hits"])
    R["finger_stance"] = bm.sweep(lambda x: bm.pose_hits(s, body, *WALK[:3], phi=x, others=oth), 0.0, span=150)
    R["finger_dock"] = bm.sweep(lambda x: bm.pose_hits(s, nt, *DOCK, phi=x, others=oth), tk.PHG, span=150)
    R["release_hits"] = same(bm.pose_hits(s, body, *DOCK, REL, others=oth) + bm.pose_hits(s, body, DOCK[0], DOCK[1], DOCK[2] - BACK, REL, others=oth))
    R["leave_hits"] = {f"{t:.0f}": same(bm.pose_hits(s, body, DOCK[0] + t, DOCK[1], DOCK[2] - BACK, REL, others=oth)) for t in (3.0, 6.0, 10.0, 14.0, 18.0, 23.0, 28.0, 34.0, 40.0)}
    R["carry_hits"] = {f"{t:.0f}": held_hits(s, nt, oth, (t, path[TRAVEL][1], path[TRAVEL][2]), tk.PHG) for t in (DOCK[0], 5.0, 15.0, 30.0, 45.0, 60.0)}
    say("release", R["release_hits"], "leave", R["leave_hits"], "carry", R["carry_hits"])
    # --- pick to basket: a drop pose over the basket and a joint-space way to it
    cand, R["drop"], R["drop_tried"] = drop_candidates(R["knee"], R["ankle"]), None, 0
    R["drop_n"] = len(cand)
    for z, th, al, ps in cand[:14]:
        R["drop_tried"] += 1
        if not bm.pose_hits(s, body, th, al, ps, tk.PHG, others=oth):
            R["drop"] = (th, al, ps, z)
            break
    say("drop", R["drop"], "of", R["drop_n"], "tried", R["drop_tried"])
    R["way"] = []
    if R["drop"]:
        th, al, ps, _ = R["drop"]
        way = [(SPLAY, A0 + f * (al - A0), PSI0 + f * (ps - PSI0)) for f in (0.25, 0.5, 0.75, 1.0)] + [(SPLAY + f * (th - SPLAY), al, ps) for f in (0.33, 0.67)]
        R["way"] = [(q, same(bm.pose_hits(s, body, *q, tk.PHG, others=oth))) for q in way]
        say("way", R["way"])
    json.dump(R, open(cp, "w"), default=float)
    return json.load(open(cp))

def floor_pose(theta, h):            # tool held upright (shin plumb) with the strip's underside h above the floor
    al = math.degrees(math.asin((FLOOR + h - tk.ZSTRIP - bm.KZ) / bm.FEM))
    return (theta, al, 90.0 + al)

def leg_vs(s, TB, poses, held=()):
    """The front left claw leg (and what it holds) at each (label, pose, phi) against the boxed solids TB."""
    bad = []
    for lab, q, phi in poses:
        for grp in bm.leg_placed(s, q[0], q[1], q[2], phi).values():
            bad += [f"{h} at {lab}" for h in hits(grp, TB)]
        if held:
            bad += [f"{h} at {lab}" for h in hits(boxed({n: tf(s[n], CL(q)) for n in held}), TB)]
    return sorted(set(bad))

def tool_checks(s, key):
    """Tool set of 2026-12-24: the leg mop's docking (the duster's is in analysis), floor work, the three nose tools against chassis, dock, parked tools and
    the docking claws, crouch, chassis gripper. Cached."""
    cp = os.path.join(TMP, f"{PRE}_tools.json")
    R = json.load(open(cp)) if os.path.exists(cp) else {}
    if R.get("key") == key:
        return R
    R = dict(key=key)
    say = lambda *a: print("   ", *a, flush=True)
    bm.use(bm.GROUPS_C)
    N, u = NOSE, lambda L: sorted(set(L))
    oth = others(s)
    mir = lambda d: {n: tf(v, MIRY) for n, v in d.items()}
    path = dock_path(range(0, TRAVEL + 1))
    low = path[TRAVEL]
    lean = (DOCK[0], DOCK[1], DOCK[2] - BACK)
    # --- the RIGHT claw and the leg mop, as the mirror image: the left-drawn leg and tool_R against the mirrored body (the standing legs are symmetric)
    placed = dict({n: s[n] for n in BODY}, **{n: tf(s[n], M) for n, M in TOOLS})
    bodyR = boxed(mir({n: v for n, v in placed.items() if n not in TR}))
    bodyRall = boxed(mir(placed))
    bodyL = placed_body(s, skip=TL)
    R["mop_dock"] = u([f"{h} at {i} mm" for i in range(TRAVEL + 1) for h in held_hits(s, bodyR, oth, path[i], tk.PHG, tool=TR)])
    R["mop_release"] = same(bm.pose_hits(s, bodyRall, *DOCK, REL, others=oth) + bm.pose_hits(s, bodyRall, *lean, REL, others=oth))
    R["mop_leave"] = u([f"{h} at {t:.0f}" for t in (3.0, 6.0, 10.0, 14.0, 18.0, 23.0, 28.0, 34.0, 40.0) for h in bm.pose_hits(s, bodyRall, DOCK[0] + t, lean[1], lean[2], REL, others=oth)])
    R["mop_carry"] = u([f"{h} at theta {t:.0f}" for t in (DOCK[0], 5.0, 15.0, 30.0, 45.0, 60.0) for h in held_hits(s, bodyR, oth, (t, low[1], low[2]), tk.PHG, tool=TR)])
    say("leg mop docking", R["mop_dock"], R["mop_release"], R["mop_leave"], R["mop_carry"])
    R["work_duster"] = u([f"{h} at theta {t:.0f}" for t in (20.0, 30.0, 45.0, 60.0, 75.0) for h in held_hits(s, bodyL, oth, floor_pose(t, 2.0), tk.PHG, tool=TL)])
    R["work_mop"] = u([f"{h} at theta {t:.0f}" for t in (20.0, 30.0, 45.0, 60.0, 75.0) for h in held_hits(s, bodyR, oth, floor_pose(t, PADL - 0.5), tk.PHG, tool=TR)])
    say("floor work", R["work_duster"], R["work_mop"])
    R["low_tool"] = float(min(bm.bb(tf(s[n], M))[0][2] for n, M in TOOLS) - FLOOR)
    # --- nose tools
    fixed = placed_body(s, skip=("hw_lock",))
    bare = placed_body(s, tools=False, skip=("dock", "mags_dock", "hw_lock"))
    swapL = [(f"{i} mm", path[i], tk.PHG) for i in range(TRAVEL + 1)] + [(f"carry {t:.0f}", (t, low[1], low[2]), tk.PHG) for t in (DOCK[0], 5.0, 15.0, 30.0, 45.0, 60.0)]
    empty = [("release", DOCK, REL), ("lean", lean, REL)] + [(f"leave {t:.0f}", (DOCK[0] + t, lean[1], lean[2]), REL) for t in (3.0, 6.0, 10.0, 14.0, 18.0, 23.0, 28.0, 34.0, 40.0)]
    xh = N.F + N.TS                                                                        # where the lock screw's head sits with a nose tool on
    R["nose"] = {}
    for tool, names in NOSE_TOOLS.items():
        T = {n: s[n] for n in names}
        TB, TBm = boxed(T), boxed(mir(T))
        T0 = boxed({n: v.translate((-DOCKT, 0, 0)) for n, v in T.items()})               # straight on the nose rail, dock off, at the same height
        r = {}
        own = (frozenset(("grip_finger", "grip_micro")),)                                # the spline in the finger's bore
        long = xc(0, 10.0, 1.5, xh - 25.0, xh)                                           # the M3 x 25 that replaces the dock's M3 x 16
        r["static"] = same(hits(TB, fixed) + hits(TB, TB, skip=own) + hits(boxed(dict(M3x25=long)), dict(TB, **{n: fixed[n] for n in ("dock", "tub", "rail_nose")})))
        r["static0"] = same(hits(T0, bare))
        r["standing"] = u(leg_vs(s, TB, [("walk", WALK, 0.0)]) + leg_vs(s, TBm, [("walk, right", WALK, 0.0)]) + hits(TB, oth))
        r["driver"] = same(hits(boxed(dict(driver=xc(0, 10.0, 2.0, xh + 2.2, xh + 90.0))), dict(TB, **{n: fixed[n] for n in ("dock", "tool_L", "tool_R")})))
        key_ = xc(0, 10.0, 1.5, xh + 0.5, xh + 20.5).union(zc(xh + 19.0, 0, 1.5, 10.0, 80.0))   # 2.5 mm hex key, short arm, from above between the ribs
        r["driver_L"] = same(hits(boxed(dict(hexkey=key_)), dict(TB, **{n: fixed[n] for n in ("dock", "tool_L", "tool_R", "basket", "deck", "tub")})))
        al, ps = WALK[1], WALK[2]
        r["hip"] = [bm.sweep(lambda x: leg_vs(s, B_, [("", (x, al, ps), 0.0)]), SPLAY, span=45)[0] for B_ in (TB, TBm, T0)]
        r["dockL"] = u(leg_vs(s, TB, swapL, TL) + leg_vs(s, TB, empty))
        r["dockR"] = u(leg_vs(s, TBm, swapL, TR) + leg_vs(s, TBm, empty))
        if tool != "mop_chassis":
            r["crouch"] = u(leg_vs(s, TB, [("crouch", CROUCH, 0.0)]) + leg_vs(s, TBm, [("crouch, right", CROUCH, 0.0)]))
        R["nose"][tool] = r
        say("nose tool", tool, r)
    othC = others(s, CROUCH)
    body = placed_body(s)
    R["crouch"] = same(bm.pose_hits(s, body, *CROUCH[:3], others=othC) + hits(othC, body))
    fo = boxed(dict(grip_finger_open=s["grip_finger_open"]))
    R["grip_open"] = u(hits(fo, fixed) + hits(fo, boxed({n: s[n] for n in ("grip_body",)})) + leg_vs(s, fo, [("walk", WALK, 0.0), ("crouch", CROUCH, 0.0)]) + hits(fo, oth))
    bx = N.F + N.xs + 8.2 + 15.9
    bk = s["b_red"].translate((bx, 0.0, FLOOR + DROP))
    R["grip_brick"] = float(sum(bm.vol(bk, s[n]) for n in ("grip_body", "grip_finger", "grip_micro", "dock", "tub")))
    R["grip"] = dict(tip=N.jaw_gap(OPEN, N.JAW), mid=N.jaw_gap(OPEN, N.JAW / 2 + 4.0), par=N.jaw_gap(0, 0), under=N.jz0 - FLOOR - DROP, brick_at=bx - NX, reach=N.F + N.xs + N.JAW - NX)
    R["num"] = dict(R0=N.R0, lip=N.tz - FLOOR - DROP, lip_x=N.F + N.R0 + N.LIP - NX, pad=N.pz - FLOOR, wide=2 * N.WIDE, half=N.HALF, flare=N.FLARE[0], servo_top=N.zt + 25.0)
    say("crouch", R["crouch"], "open", R["grip_open"], "brick", R["grip_brick"])
    json.dump(R, open(cp, "w"), default=float)
    return json.load(open(cp))

def service_proof(s, say=print):
    """This set's own assembly steps, by moving the solids in 1 mm steps (the leg's steps are the base's assembly_proof)."""
    oth = {k: v[0] for k, v in others(s).items()}
    bm.use(bm.GROUPS_C)
    fl = {f"FL {n}": v[0] for g in bm.leg_placed(s, *WALK).values() for n, v in g.items()}
    legs = dict(oth, **fl)
    tools = {n: tf(s[n], M) for n, M in TOOLS}
    up, fails = np.array([0, 0, 1.0]), 0
    def step(text, bad):
        nonlocal fails
        fails += bool(bad)
        say(f"    {'ok  ' if not bad else 'FAIL'} {text}" + (f": {', '.join(bad[:4])}" if bad else ""))
    chassis = dict(tub=s["tub"].union(s["rail_nose"]), deck=s["deck"], basket=s["basket"], dock=s["dock"])
    hwp = hw()
    stack = dict(pan=s["pan"], board=s["board"], board2=s["board2"], pillars=s["pillars"])
    nolead = {k: v for k, v in legs.items() if "lead_" not in k}
    step("pan with both boards drops 30 mm straight down, robot standing, tools docked (servo leads unplugged from the boards first)", bm.path(stack, dict(chassis, **nolead, **tools), -up, 30))
    step("  driver reaches the four pan screws and the four board screws from below", hits(boxed(dict(driver=pan_drivers())), boxed(dict(chassis, **stack, **legs, **tools)), tol=0.3))
    step("basket lifts 45 mm straight up out of the ring", bm.path(dict(basket=s["basket"]), dict(tub=chassis["tub"], deck=s["deck"], board2=s["board2"], hw=hwp, **legs), up, 45))
    step("dock slides 30 mm up off the nose rail (tools taken off)", bm.path(dict(dock=s["dock"]), dict(tub=chassis["tub"], **legs), up, 30))
    step("  driver reaches the dock's lock screw from the front, tools docked", hits(boxed(dict(driver=xc(0, 10.0, 2.0, NX + DOCKT + bm.RAIL_D + 2.1, NX + 70))), boxed(dict(dock=s["dock"], **tools, **legs)), tol=0.3))
    step("left tool drops 20 mm straight down out of its socket", bm.path(dict(tool_L=tools["tool_L"], mags_L=tools["mags_L"]), dict(dock=s["dock"], tub=chassis["tub"], pan=s["pan"], tool_R=tools["tool_R"], **legs), -up, 20))
    return fails

def nose_row(TC, k):
    r = TC["nose"][k]
    return (f"on the dock's rail against chassis, dock, parked tools: {r['static'] or 'clear'}; lock screw: {'straight driver' if not r['driver'] else 'hex key from above' if not r['driver_L'] else 'BLOCKED'}; "
            f"self-swap with it on: left {r['dockL'] or 'clear'}, right {r['dockR'] or 'clear'}" + (f"; crouch: {r['crouch'] or 'clear'}" if "crouch" in r else ""))

if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 0
    s = solids()
    files, info, PTS = bm.meshes(s, pre=PRE)
    rows = part_list(s)
    g = grams(rows)
    nose_printed = sum(g[n] for n in ("grip_body", "grip_finger", "scoop", "mop_chassis"))
    prints = sum(g.values()) - nose_printed                    # as it walks without a nose tool; the three nose tools are counted one at a time below
    base_names = [r[0] for r in rows[:len(bm.PRINTED)]]
    n_mag = 4
    tot = prints + 14 * bm.SERVO_G + bm.BOARDS_G + bm.FAST_G + EXTRA_FAST_G + n_mag * MAGNET_G + SOFT_G
    bm.ROBOT_KG = tot / 1000.0
    ml = cavity().val().Volume() / 1000.0
    bricks = int(ml * 0.45 / 5.73)
    a = math.radians(SPLAY)
    reach = bm.XK + bm.FEM * math.cos(math.radians(A0)) + bm.SOLE_X
    fx, fy = XH + reach * math.cos(a), YH + reach * math.sin(a)
    P0 = Tr(0, 0, -FLOOR)
    def robot_items(fl=WALK, tools=TOOLS, body=BODY):
        it = [(n, P0) for n in body] + [(n, P0 @ M) for n, M in tools]
        it += bm.leg_items(P0, fl, bm.GROUPS_C) + bm.leg_items(P0 @ MIRY, WALK, bm.GROUPS_C)
        return it + bm.leg_items(P0 @ np.diag([-1.0, 1.0, 1.0, 1.0]), WALK[:3], bm.GROUPS_S) + bm.leg_items(P0 @ np.diag([-1.0, -1.0, 1.0, 1.0]), WALK[:3], bm.GROUPS_S)
    lo, hi = bm.extent(PTS, robot_items())
    tq, atq, cap = bm.torque(A0, PSI0), bm.ankle_torque(A0, PSI0), bm.carry_kg(A0, PSI0)
    spare = 1000 * cap - tot
    L = []
    def say(t=""):
        print(t, flush=True)
        L.append(t)
    say(f"servo: MG92B, 14 (12 leg + 2 claw), all PWM; stall {bm.STALL} kg.cm used (ASSUMED in the base)")
    say(f"stance: thighs {A0:.0f}, shins plumb (psi {PSI0:.0f}); feet {2 * fx:.0f} x {2 * fy:.0f} mm; floor {-FLOOR:.1f} mm under the hip servos' undersides")
    say(f"overall standing: {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2]:.0f} mm (tools docked); belly: {ZP - FLOOR:.1f} mm under the pan, {-13.5 - FLOOR:.1f} under its screw heads; lid {DZ1 - FLOOR:.1f}; basket rim {RIM - FLOOR:.1f}")
    say(f"boards: main board underside {BZ - FLOOR:.1f} mm above the floor, upper board {GAP:.0f} mm above it (ASSUMED sufficient), {OVER:.0f} mm for parts on the upper board, then the basket")
    say(f"basket: inside {2 * (BLX - WT):.0f} x {2 * (BLY - WT):.0f} x {DZ1 + WT - ZBU - WT:.1f} mm below the lid and {2 * (BUX - WT):.0f} x {2 * (BUY - WT):.0f} x {RIM - DZ1 - WT:.1f} above it, {ml:.0f} ml, "
        f"{bricks} LEGO 2x4 loose (volume x 0.45 / 5.73 ml) = {bricks * 2.3:.0f} g; emptied by lifting it out by hand; rim {RIM - FLOOR:.1f} mm above the floor")
    for n, sol, k, mat, names, what, orient, thin in rows:
        b = sol.val().BoundingBox()
        say(f"    {', '.join(names):28s} x{k:<2d} {mat:5s} {g[n] / k:5.1f} g each  {b.xlen:.0f} x {b.ylen:.0f} x {b.zlen:.0f} mm")
    say(f"mass: {tot:.0f} g estimated = prints {prints:.0f} (solid) + 14 servos {14 * bm.SERVO_G:.0f} + boards {bm.BOARDS_G:.0f} (ASSUMED) + fasteners {bm.FAST_G + EXTRA_FAST_G:.0f} (ASSUMED) + {n_mag} magnets {n_mag * MAGNET_G:.0f} + cloth and leg pad {SOFT_G:.0f} (ASSUMED); "
        f"no battery, empty basket, duster and leg mop docked, no nose tool")
    say(f"knee torque: {tq:.2f} kg.cm standing in a trot at {tot:.0f} g = {100 * tq / bm.STALL:.0f} % of the {bm.STALL} kg.cm stall; ankle torque: {atq:.2f} kg.cm = {100 * atq / bm.STALL:.0f} %; hip: no standing load")
    say(f"load: half of stall at the knee is reached at {1000 * cap:.0f} g total, so this robot can honestly carry {spare:.0f} g more (basket contents + battery); a full basket of bricks is {bricks * 2.3:.0f} g")
    nose_g = dict(gripper_chassis=g["grip_body"] + g["grip_finger"] + bm.MICRO_G + GRIP_EXTRA_G, scoop=g["scoop"], mop_chassis=g["mop_chassis"] + s["mop_pad"].val().Volume() / 1000 * PAD_D)
    nose_x = {k: float(s[v[0]].val().Center().x) for k, v in NOSE_TOOLS.items()}
    heavy = max(nose_g, key=lambda k: nose_g[k] * (1 + nose_x[k] / fx))
    worst_g = tot + bricks * 2.3 + nose_g[heavy]
    eff = worst_g + nose_g[heavy] * nose_x[heavy] / fx                                # what a front foot's share corresponds to: the nose tool hangs ahead of the feet
    tqh, tqc = bm.torque(A0, PSI0, kg=eff / 1000), bm.torque(A_C, 90.0 + A_C, kg=eff / 1000)
    say("nose tools as fitted: " + ", ".join(f"{k} {v:.0f} g ({nose_x[k]:.0f} mm ahead of the middle)" for k, v in nose_g.items()) + "; the chassis gripper includes its 15th MG92B")
    say(f"heaviest: basket full + duster and leg mop docked + {heavy} = {worst_g:.0f} g, counted as {eff:.0f} g on the front feet: knee {tqh:.2f} kg.cm = {100 * tqh / bm.STALL:.0f} % of stall walking, "
        f"{tqc:.2f} = {100 * tqc / bm.STALL:.0f} % in the crouch ({'under' if max(tqh, tqc) <= bm.STALL / 2 else 'OVER'} half of stall)")
    # --- drawn stance, every pair
    body = placed_body(s)
    bad = same(hits(body, body, skip=OWN))
    oth = others(s)
    for kind, G, S in (("claw leg", bm.GROUPS_C, I4), ("stock leg", bm.GROUPS_S, np.diag([-1.0, -1.0, 1.0, 1.0]))):
        bm.use(G)
        g0 = bm.leg_placed(s, *WALK[:3], S=S)
        fl = {n: v for grp in g0.values() for n, v in grp.items()}
        bad += [f"{kind}: {h}" for h in same(hits(fl, fl)) + hits(fl, body)]
    bm.use(bm.GROUPS_C)
    say(f"clashes standing (every pair inside a claw leg and a stock leg with servos, horns, screws, bushes, leads; legs against tub, pan, ring, boards, basket, dock, docked tools, screws; body parts pair by pair): {bad if bad else 'none'}")
    say("assembly, front left leg on this set's tub and ring (the base's proof, solids moved in 1 mm steps):")
    nf = bm.assembly_proof(s, say=say)
    say("assembly, this set's parts:")
    nf += service_proof(s, say=say)
    say(f"assembly: {'all steps clear' if not nf else f'{nf} step(s) FAILED'}")
    cut = lambda p: open(p).read().split('if __name__ == "__main__":')[0]
    key = hashlib.md5((cut(os.path.abspath(__file__)) + cut(tk.__file__) + cut(bm.__file__) + cut(nt.__file__)).encode()).hexdigest()
    R = analysis(s, key)
    TC = tool_checks(s, key)
    st = lambda v: ", ".join(v) or "nothing"
    h0, h1, hs0, hs1 = R["hip"]
    e0, e1, es0, es1 = R["hip_empty"]
    k0, k1, ks0, ks1 = R["knee"]
    j0, j1, js0, js1 = R["ankle"]
    d0, d1, ds0, ds1 = R["ankle_stance"]
    f0, f1, fs0, fs1 = R["finger"]
    say(f"hip swing (front claw leg, neighbours standing): theta {h0:+.0f} to {h1:+.0f} with both tools docked ({SPLAY - h0:.0f} forward, {h1 - SPLAY:.0f} back of the stance); {e0:+.0f} to {e1:+.0f} with the dock empty. Stops: {st(hs0)} | {st(hs1)}; empty: {st(es0)} | {st(es1)}")
    say(f"knee range: alpha {k0:+.0f} to {k1:+.0f} (shin square to the thigh). Stops: {st(ks0)} | {st(ks1)}")
    say(f"ankle range: psi {j0:+.0f} to {j1:+.0f} against thigh and hip bracket (thigh at +20); at the stance {d0:+.0f} to {d1:+.0f}. Stops: {st(js0)} | {st(js1)}; {st(ds0)} | {st(ds1)}")
    say(f"finger: phi {f0:+.0f} to {f1:+.0f}; a tool handle is held at phi {tk.PHG:.0f}. Stops: {st(fs0)} | {st(fs1)}")
    err = R["dock_err"]
    worst = min(e[1] for e in err)
    dh = sorted({h for v in R["dock_hits"].values() for h in v})
    lh = sorted({h for v in R["leave_hits"].values() for h in v})
    ch = sorted({h for v in R["carry_hits"].values() for h in v})
    in_range = all(k0 <= q[1] <= k1 and j0 <= q[2] <= j1 for q in R["dock_path"])
    fd, fst = R["finger_dock"], R["finger_stance"]
    gap = lambda ph: (bm.XM - bm.PX) * (1 - math.cos(math.radians(ph))) + 30.0 * math.sin(math.radians(ph))
    say(f"finger at the stance, every pair: phi {fst[0]:+.0f} to {fst[1]:+.0f} (stop: {st(fst[3])}), so a standing claw takes things up to {gap(fst[1]):.0f} mm across at the pads' middle; with a tool in the dock pose: {fd[0]:+.0f} to {fd[1]:+.0f} (stops: {st(fd[2])} | {st(fd[3])})")
    say(f"tool swap: seat pose theta {DOCK[0]:.1f}, alpha {DOCK[1]:.0f}, psi {DOCK[2]:.0f}; {TRAVEL} mm below it alpha {R['dock_path'][TRAVEL][1]:.1f}, psi {R['dock_path'][TRAVEL][2]:.1f}; all {TRAVEL + 1} poses inside the knee and ankle ranges: {'yes' if in_range else 'NO'}")
    say(f"    insertion, 1 mm steps over the last {TRAVEL} mm ({tk.CONE:.0f} mm taper): tilt {min(e[0] for e in err):+.2f} to {max(e[0] for e in err):+.2f} deg, smallest gap taper to socket wall {worst:+.2f} mm ({'never jams' if worst >= 0 else 'JAMS'}; seated clearance {tk.SLK} a side)")
    say(f"    clashes with the tool in the claw at 0, 1, 3, 5, 8, 10, {TRAVEL} mm below the seat: {dh or 'none'}; finger opened to {REL:.0f} at the seat, and with the shin leant out {BACK} deg: {R['release_hits'] or 'none'}")
    say(f"    empty claw leaving by a hip swing, 3 to 40 deg outwards of the seat, finger at {REL:.0f}: {lh or 'none'}; tool carried {TRAVEL} mm low at theta {DOCK[0]:.1f}, 5, 15, 30, 45, 60: {ch or 'none'}")
    say(f"    NOT checked: balance on three feet while a front leg docks (the concept needed a 29 mm body shift), magnet force (ASSUMED enough for a {g['tool_L']:.0f} g tool), servo accuracy")
    if R["drop"]:
        th, al, ps, z = R["drop"]
        wh = sorted({h for _, v in R["way"] for h in v})
        say(f"pick to basket: drop pose theta {th:.0f}, alpha {al:.0f}, psi {ps:.0f} holds the pinch point {z - RIM:.0f} mm above the rim, clear "
            f"({R['drop_n']} candidate poses, {R['drop_tried']} tried); 6 poses between the stance and it in joint space: {wh or 'clear'}. Balance and body shift NOT checked")
    else:
        say(f"pick to basket: NO clear drop pose over the basket found ({R['drop_n']} candidates inside the joint ranges, {R['drop_tried']} tried with solids)")
    N = NOSE
    say(f"docking check, duster (left claw): the tool swap lines above. Leg mop (right claw, as the mirror image): tool in the claw at every mm from the seat to {TRAVEL} below: {TC['mop_dock'] or 'none'}; "
        f"release: {TC['mop_release'] or 'none'}; empty claw leaving: {TC['mop_leave'] or 'none'}; carried: {TC['mop_carry'] or 'none'}")
    say(f"floor work, tool upright, theta 20 to 75: duster with its strip 2 mm above the floor: {TC['work_duster'] or 'clear'}; leg mop with its pad on the floor: {TC['work_mop'] or 'clear'}")
    say(f"parked leg tools: lowest point {TC['low_tool']:.1f} mm above the floor walking, {TC['low_tool'] - DROP:.1f} in the crouch (leg mop's pad {PADL:.0f} mm lower; the duster's cloth lies on the floor in the crouch)")
    for k, r in TC["nose"].items():
        say(f"nose tool {k}: on the dock's rail against tub, pan, ring, basket, dock, parked tools, screws, its own parts and the M3 x 25: {r['static'] or 'clear'}; legs standing: {r['standing'] or 'clear'}; "
            f"on the nose rail with the dock off: {r['static0'] or 'clear'}; lock screw: straight driver {r['driver'] or 'clear'}, 2.5 mm hex key from above {r['driver_L'] or 'clear'}")
        say(f"    front hip swings forward to theta {r['hip'][0]:+.0f} (left), {r['hip'][1]:+.0f} (right), {r['hip'][2]:+.0f} (tool on the nose rail) before a leg touches it")
        say(f"    SELF-SWAP with it fitted (every mm of the pull, carry, release, leave): left claw and duster {r['dockL'] or 'clear'}; right claw and leg mop {r['dockR'] or 'clear'}"
            + (f"; front legs in the crouch: {r['crouch'] or 'clear'}" if "crouch" in r else ""))
    say(f"crouch: body {DROP:.0f} mm down, thighs {A_C:.1f}, shins plumb (psi {90 + A_C:.1f}); belly {ZP - FLOOR - DROP:.1f} mm above the floor; all four legs against the body and each other: {TC['crouch'] or 'clear'}")
    say(f"chassis gripper: jaws {TC['grip']['par']:.0f} mm apart parallel, {TC['grip']['tip']:.1f} at the tips and {TC['grip']['mid']:.1f} at mid length with the finger {OPEN:.0f} deg open (open finger against everything: {TC['grip_open'] or 'clear'}); "
        f"underside {TC['grip']['under']:.1f} mm above the floor in the crouch; a 2x4 brick on the floor {TC['grip']['brick_at']:.0f} mm ahead of the nose between the shut jaws: overlap {TC['grip_brick']:.2f} mm3; jaw tips {TC['grip']['reach']:.0f} mm ahead of the nose")
    say(f"scoop: lip {TC['num']['lip']:.1f} mm above the floor in the crouch, {TC['num']['wide']:.0f} mm wide, {TC['num']['lip_x']:.0f} mm ahead of the nose. Chassis mop: plate {TC['num']['pad']:.0f} mm above the floor walking (pad thickness ASSUMED)")
    if "check" in sys.argv:
        raise SystemExit
    for f in os.listdir(OUT) if os.path.isdir(OUT) else ():
        if f.endswith(".step"):
            os.remove(os.path.join(OUT, f))
    res = export_all(rows, OUT)
    small = [f"{fn} {d[0]:.1f} x {d[1]:.1f} x {d[2]:.1f}" for fn, ok, ns, v, d in res if d[0] < 2.0 or d[2] < 10.0]
    say(f"STEP: {len(res)} files, {'all valid single solids' if all(r[1] for r in res) else 'SOME BAD: ' + str([r[0] for r in res if not r[1]])}; smaller than 2 x 2 x 10 mm: {small or 'none'}")
    import parts_md, picture
    COL = dict(bm.COLOURS, pan="#8d949c", basket="#efebe2", dock=COL_DOCK, tool_L=COL_TOOL, tool_R=COL_TOOL, hw=bm.STEEL, hw_lock=bm.STEEL, duster_hw=bm.STEEL, cloth=COL_SOFT, lpad=COL_SOFT, mop_pad=COL_SOFT,
               grip_body=COL_NOSE, scoop=COL_NOSE, mop_chassis=COL_NOSE, grip_finger="#e9e6dc", grip_finger_open="#e9e6dc", grip_micro="#2f5fc0", b_red="#d21f1a", b_yellow="#f2c21a", b_blue="#1f48c8", mags_dock="#b9bcc2", mags_L="#b9bcc2", mags_R="#b9bcc2",
               wiper_hw=bm.STEEL, board2="#3f7d58", pillars=bm.STEEL)
    LEGEND = [("tub", COL["tub"]), ("pan", COL["pan"]), ("lid ring", COL["deck"]), ("basket", COL["basket"]), ("boards", COL["board"]), ("hip bracket", COL["coxa"]), ("thigh", COL["link"]),
              ("shin / claw", COL["shin"]), ("finger", COL["finger"]), ("tool dock", COL_DOCK), ("leg tools", COL_TOOL), ("nose tools", COL_NOSE), ("bought soft parts", COL_SOFT), ("bush, rails", "#f2c230"), ("servos", "#2f5fc0"), ("leads", "#c8372d"), ("TPU", "#141416")]
    INTRO = (f"`r4_boards_in_belly` redrawn for the MG92B / MG90S micro servo on the shared base `_src/base_mg92b` (stacked-knee chassis, claw legs in front, stock legs behind). "
             f"Both boards sit in a pan under the belly, a {ml:.0f} ml lift-out basket stands over them, and a dock on the nose rail parks the duster and the leg mop in tapered sockets that open downwards. Tool set of 2026-12-24, exactly these: gripper_leg (both front claws), gripper_chassis, scoop, basket, duster, mop_chassis, mop_leg; "
             f"the three nose tools are in `_src/boards_in_belly_xl330/nosetools.py`, shared by the three boards_in_belly sets. "
             f"Generated by `_src/{SLUG}/{SLUG}.py`; every number below was printed by that script.")
    nfile = len(res)
    DOC = ["## Bought parts and fasteners", "",
           "| Item | Qty | Where |", "|---|---|---|",
           "| MG92B / MG90S servo with its single-arm horn and horn screw | 15 | 12 leg joints, 2 claws, 1 in the chassis gripper (travels with that tool) |",
           "| M2 x 12 pan head + M2 nut | 29 + 29 | two per servo through its ears into nut slots (28); duster cloth clamp (1) |",
           "| M2 x 8 pan head + M2 nut + M2 washer | 2 + 2 + 2 | chassis gripper: its micro servo's ears, from above through the shelf's keyhole notches |",
           "| M3 x 8 pan head + M3 nut | 12 + 12 | one per joint: the bush opposite the horn (hip, knee, ankle of each leg) |",
           "| M3 x 10 countersunk + M3 nut | 4 + 4 | lid ring onto the tub |",
           "| M3 x 12 pan head + M3 nut | 2 + 2 | pan ends, nut in the floor of the lead well between the hips |",
           "| M3 x 10 pan head + M3 nut | 2 + 2 | pan sides |",
           "| M3 x 16 pan head + M3 nut | 1 + 1 | dock lock when no nose tool is on: head on the dock's front rail, nut in the nose's slot |",
           "| M3 x 25 socket head cap screw | 1 | replaces the M3 x 16 while a nose tool is on the dock's rail: through tool, dock and nose into the same nut (a nose tool straight on the nose rail, dock off, takes the M3 x 16) |",
           "| M2.5 x 10 machine screw | 4 | from under the pan through the post and main board into the standoff |",
           f"| M2.5 x {GAP:.0f} standoff, female-female | 4 | between the boards |",
           "| M2.5 x 6 machine screw | 4 | upper board onto the standoffs |",
           "| 6 x 2 mm disc magnet (N35 or stronger), glued | 4 | 2 in the dock, 1 in each leg tool's taper; mind the polarity of each dock / taper pair |",
           "| microfibre cloth strip about 50 x 40 mm, folded once | 1 | duster: pushed up into the strip's slot, clamped by the M2 x 12 (bought, soft) |",
           "| self-adhesive hook-and-loop + microfibre pad | 2 | under the chassis mop's plate (about 80 x 45 mm, 4 mm ASSUMED) and the leg mop's plate (3 mm ASSUMED) |",
           "", "Servo count: 15 x MG92B (all PWM, one 3-wire lead each): 14 on the robot, 1 in the chassis gripper. No other servo type. "
           "The chassis gripper's lead runs up its back wall, is cable-tied through the slot in one of the boom's ribs, goes over the nose and in at the front lead well.", "",
           "## Assembly order", "",
           "1. Legs and hips exactly as the base (`_src/base_mg92b/README.md`, steps 1-13); this script re-ran the base's solid-by-solid proof on this set's tub and ring.",
           "2. Press an M3 nut into each lead-well floor pocket and each side slot of the tub (both reachable before the pan is on).",
           f"3. Boards onto the pan: M2.5 x 10 from below through the posts, main board, {GAP:.0f} mm standoffs, upper board, M2.5 x 6.",
           "4. Offer the pan up from below, plug the servo leads (they enter the bay between the boards at both ends), four M3 from below.",
           "5. Lid ring: four countersunk M3. Basket drops through the ring and hangs on its shoulder; it lifts out by hand.",
           "6. Dock slides down the nose rail onto the stop, one M3 x 16 from the front. Glue the magnets. Cloth into the duster's slot, M2 x 12 across; pads under both mop plates. Duster up into the left socket, leg mop into the right.",
           "7. Nose tool (one of three). Chassis gripper only: micro servo up through the shelf from below, 2 x M2 x 8 from above, horn in the finger, finger onto the spline, horn screw from below. "
           "Take the M3 x 16 out, slide the tool down the dock's front rail onto the socket block, one M3 x 25 socket head from the front, turned with a 2.5 mm hex key reaching down between the boom's ribs (a straight driver does not fit: the tool's own front part stands in its line).",
           "", "## Tools (set of 2026-12-24: exactly these six, no others)", "",
           "| tool | files | where it mounts | how fitted | self-swapped? | checked |", "|---|---|---|---|---|---|",
           "| gripper_leg | cshin_L/R, finger_L/R, tpu_shoe, tpu_fpad | both FRONT legs: the claw is the shin (base) | built in, one MG92B each | always on; it takes the other leg tools | base ranges and assembly proof |",
           f"| gripper_chassis | gripper_chassis_body, gripper_chassis_finger | nose: the dock's front rail (or the nose rail with the dock off) | slid down the rail, ONE M3 into the nose's nut; one MG92B, shaft down | no, by hand | {nose_row(TC, 'gripper_chassis')} |",
           f"| scoop | scoop | same rail, in the gripper's place | same | no, by hand | {nose_row(TC, 'scoop')} |",
           "| basket | basket | in the lid ring over the boards | lowered in, lifts out by hand | no (emptied by hand) | lift-out path |",
           f"| duster | duster_L | LEFT claw, by its wedge handle; parks in the dock's left socket | claw shuts on the handle | YES | docking check (tool swap lines): path {sorted({h for v in R['dock_hits'].values() for h in v}) or 'clear'}; floor work {TC['work_duster'] or 'clear'} |",
           f"| mop_chassis | mop_chassis | same rail as gripper and scoop | same | no, by hand | {nose_row(TC, 'mop_chassis')} |",
           f"| mop_leg | mop_leg_R | RIGHT claw, wedge handle; parks in the dock's right socket | claw shuts on the handle | YES | docking check as the mirror image: path {TC['mop_dock'] or 'clear'}, release {TC['mop_release'] or 'clear'}, leave {TC['mop_leave'] or 'clear'}, carry {TC['mop_carry'] or 'clear'}; floor work {TC['work_mop'] or 'clear'} |",
           "",
           f"**Sharing the nose.** The dock stays on the nose rail and has a second rail of the same section on the front of its riser. A nose tool rides there on a boom that passes over the socket block and the parked tools' arms and goes down "
           f"{TC['num']['R0']:.0f} mm ahead of that rail, in front of the parked leg tools and between the two docking claws ({2 * TC['num']['half']:.0f} mm wide there; scoop and mop widen {TC['num']['flare']:.0f} mm further on). "
           "At the same time the robot carries: both claws, the basket, the dock with duster and leg mop, and ONE of gripper_chassis / scoop / mop_chassis. With the dock taken off the same tools fit the nose rail directly, 8.5 mm further back "
           "(held at their height by the lock screw alone); duster and leg mop are then handed to the claws by hand.",
           f"- Stances: chassis gripper and scoop work in the CROUCH (thighs {A_C:.1f} deg instead of {A0:.0f}, shins plumb, body {DROP:.0f} mm down, belly {ZP - FLOOR - DROP:.1f} mm above the floor). The chassis mop works in the walking stance only.",
           f"- gripper_chassis: fixed jaw and one swinging finger; a 2x4 brick lying on the floor ahead of the nose, long side fore and aft, is taken across its 15.8 mm. The finger is held on the servo's horn only. "
           f"Its servo's top stands {TC['num']['servo_top'] - 10.0:.0f} mm above the lock screw's line, hence the hex key.",
           f"- duster: the printed strip ends 0.7 mm above the sole plane; only the cloth reaches beyond the foot ({CLOTH - 0.7:.1f} mm below the sole). mop_leg: plate 0.7 mm above the sole plane, {PADL:.0f} mm pad: the leg wipes with its sole {PADL - 0.7:.1f} mm off the floor.",
           f"- Heaviest combination: see the `heaviest` line below; the front knees are then {'under' if max(tqh, tqc) <= bm.STALL / 2 else 'OVER'} half of stall ({100 * tqh / bm.STALL:.0f} % walking, {100 * tqc / bm.STALL:.0f} % in the crouch). "
           "With the scoop or the chassis mop instead of the gripper it is about 15 g lighter at the nose.",
           "", "## Headline numbers", ""] + [f"- {t.strip()}" for t in L if t.split(":")[0].strip() in ("overall standing", "mass", "basket", "knee torque", "load", "heaviest", "nose tools as fitted", "crouch", "chassis gripper", "scoop", "parked leg tools", "hip swing (front claw leg, neighbours standing)", "knee range", "tool swap")] + [
           "", "## Assumed", "",
           "- Everything the base assumes: horn arm height above the case (7 mm), lead exit at the shaft end, 2.5 kg.cm stall, boards 60 g, fasteners 28 g (+8 g for this set).",
           f"- {GAP:.0f} mm between the boards and {OVER:.0f} mm for parts on the upper board are enough (the real rev E board's upright plugs were not measured here; no Raspberry Pi or lidar fits under the basket).",
           "- Connector windows in tub and pan are placeholders. 6 x 2 magnets hold a tool in its socket about 0.6 mm apart: force not calculated.",
           "- Print masses are solid volume at 1.01 g/cm3 (nylon) and 1.21 (TPU).",
           "", "## Checked by the script", "",
           "- Every STEP file re-imported: valid, one solid, volume > 0, at least 2 x 2 x 10 mm.",
           "- No two solids overlap standing (legs with servos, horns, screws, nuts, bushes, leads; tub, pan, ring, boards, standoffs, basket, dock, both docked tools, magnets, this set's screws).",
           "- Tool set: both leg tools' docking (the leg mop as the mirror image) and floor work; each nose tool on the dock's rail and on the nose rail, the claws' tool swap re-run with each of them fitted, front hip swing, crouch, lock screw access; "
           "the chassis gripper open and shut on a brick. The bought soft parts (cloth, pads) are drawn but are in no clash check.",
           "- The base's 20-step assembly proof for a leg, on this set's tub and ring; pan drop, basket lift, dock removal, tool drop and driver access for this set's screws.",
           "- Hip, knee, ankle and finger ranges of a front claw leg against this set's body with the other three legs standing.",
           f"- Tool swap: seat pose, the last {TRAVEL} mm in 1 mm steps (alignment against the taper) and solids at seven of them, release, the empty claw swinging away, the tool carried.",
           "- One drop pose over the basket and six poses on the way to it.",
           "", "## Not checked", "",
           "- Balance on three feet while a front leg docks or drops into the basket, and the body shift it needs. Nothing about walking, in the stance or in the crouch.",
           "- Grip force of the chassis gripper (bare nylon jaws), its horn fit (single arm, 5.2 x 14 x 1.8 recess ASSUMED), the scoop actually collecting, stiffness of the long booms, pad and cloth thicknesses.",
           "- Strength of any part; wall thickness was not measured by a tool (the thinnest sections in the table are the designed ones).",
           "- The free loops of the servo leads across the joints, and their slack. No battery is drawn or counted.",
           "- The rear (stock) legs' ranges against this body; they were only checked standing.",
           "- The approach of the EMPTY claw to a docked tool is the leaving path reversed; it was not searched separately."]
    parts_md.write(os.path.join(OUT, "PARTS.md"), rows, res, g, L, dict(SLUG=SLUG, INTRO=INTRO, DOC=DOC))
    if spp:
        num = dict(size=hi - lo, tot=tot, worst=worst_g, ml=ml, bricks=bricks, tqh=tqh, tqc=tqc, nfile=nfile, pieces=sum(r[2] for r in rows))
        picture.render6(os.path.join(OUT, "assembly.png"), sys.modules[__name__], s, rows, COL, LEGEND, TC, num, spp)
        print("assembly.png written")
