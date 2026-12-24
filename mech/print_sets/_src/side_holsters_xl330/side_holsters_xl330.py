"""Print set "side_holsters_xl330" (2026-12-24): the r4_side_holsters concept on the shared XL330 base, as a COMPLETE set of printable parts.

Idea kept from the concept: a tool belt. Each front leg has its own holster on the chassis side, just behind its hip; the leg swings
its hip back and parks or fetches its tool by itself, on a path that is an arc round the hip axis. Only the basket stands on the lid.

WHICH COUPLING, AND WHY. The concept's quick-change foot has a spring latch that cannot release (pressing its pad drives the tooth
deeper). Here the base's CLAW legs hold WEDGE-HANDLED tools and the holsters are ARC-SHAPED: no latch, no spring, no extra moving
part, the claws (which the base already gives, with checked assembly and lead paths) do the holding, and the same claws still pick
bricks. A tool's flat tongue is a piece of a ring round the hip axis and the holster's slot is the same ring, so ONE servo (the hip)
pushes it home with no alignment error from the leg's geometry; a 6 x 2 magnet pair keeps it there.
The handle is a wedge that fills the gap between thumb pad and finger pad with the finger PHI_T open: thick at the bottom, so it
cannot ride up; a ledge under the finger's tip stops it sliding down; the tool's spine stops against the thumb's side.

TOOL SET of 2026-12-24 (the owner's six, no others): gripper_leg = the two claw front legs; gripper_chassis, scoop, mop_chassis on the nose
rail (tool6.py, one at a time, one M3); basket on the lid; duster (left claw) and mop_leg (right claw) are the two wedge-handled tools the
claws park in the holsters by themselves. Brush, comb and hook are gone.

Built on ../base_xl330 (imported, not edited). New here: `basket`, `holster_L/_R`, `duster_L`, `mop_leg_R`, the three nose tools; the
tub gets one boss per side for a holster (added to the base's solid in this script). Base value changed through the module's
globals: RP (finger pad 2.0 mm instead of 1.5, JLCPCB minimum part 2 x 2 x 10). kit.patch_base thickens four thin spots of the legs.

Frames, angles, hands: as base_xl330. Tools are drawn in the shin frame of the FRONT LEFT claw, as held.
Run: SHELL_TMP=<dir> uv run -q --with cadquery --with mitsuba --with numpy --with scipy --with pillow python side_holsters_xl330.py [spp] [check]"""
import sys, os, math
import numpy as np
import cadquery as cq
from scipy.optimize import least_squares
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.abspath(os.path.join(HERE, "..", "base_xl330")))
sys.path.insert(0, os.path.abspath(os.path.join(HERE, "..", "boards_in_belly_xl330")))     # kit.py only
import base_xl330 as b
import kit
import tool6
from base_xl330 import box, rbox, zc, yc, xc, Tr, Rz, Ry_up, mv, tf, ext, mirror_y, lc
from base_xl330 import XH, YH, XE, XO, XI, NX, YW, YG, YB, HC, W, c, DZ0, DZ1, KZ, XK, FEM, TIB, SPLAY, M3, XM, JW, WINX, WINY, POSTS, A0, PSI0, FLOOR, ZF0
SLUG, PRE = "side_holsters_xl330", "shx"
OUT = os.path.abspath(os.path.join(HERE, "..", "..", SLUG))

b.JOUR = 2.2                         # finger journal 0.3 shorter (1.9 in the cheek): the claw shin's pocket roof gains 0.3 on its outside, see wall_fixes
b.RP = 2.0                           # finger pad 2.0 thick (base 1.5): JLCPCB minimum part 2 x 2 x 10
WALK = (SPLAY, A0, PSI0, 0.0)
BZ, B2Z, PCB = b.BZ, b.B2Z, 1.6
# ================================================================= basket: alone on the lid
WT = 2.0
RCUT = 27.0                          # keeps this far from each hip axis (the hip bracket's tail sweeps 24.8)
UP = (52.0, 44.0)                    # half size
ZBU = DZ1 + 0.1                      # its underside: it stands on the deck
ZIN = ZBU + WT
RIM = KZ + W / 2 + 8.0               # 8 mm above the knee servos' tops
BRICK_ML, BRICK_G = 5.73, 2.3
# ================================================================= tools and holsters
PHI_T = 14.0                         # finger opening on a tool's handle
TH_H, AL_H, PSI_H = 114.0, 20.0, 100.0   # parking pose of the front left leg: hip, thigh, ankle. The claw's ankle stops at 105, so the shin cannot be
LEAN = AL_H + 90.0 - PSI_H           # plumb with the thigh up: it leans out by this much, and the tongue is built LEVEL in that pose
RAD = XK + FEM * math.cos(math.radians(AL_H))      # hip axis to ankle axis at the parking pose
ZAH = KZ + FEM * math.sin(math.radians(AL_H))      # ankle height at the parking pose
HT1 = -47.0                          # top of handle and spine (shin frame)
LEDGE = 4.0                          # ledge under the finger's tip
HYS = 3.0                            # the handle starts here inside the jaws (it enters from the +y side) ...
SY0, SPW = JW + 0.4, 10.6            # ... and the spine lies against the thumb's +y side: 10.4 mm of handle in the 26 mm jaws
SY1 = SY0 + SPW
SX1 = 1.0                            # outer end of the spine
SXB, SXH = -24.0, -24.0              # inner end of the spine: brush, hook
XTC = -18.0                          # the tongue's middle leaves the spine here
ZTC = -56.0                          # ... at this height (shin frame)
_cl, _sl = math.cos(math.radians(LEAN)), math.sin(math.radians(LEAN))
RT = RAD + XTC * _cl - ZTC * _sl     # tongue and slot: radius of the middle line round the hip axis
TW, TT, TL = 10.0, 4.0, 15.0         # tongue: radial width, thickness, length beyond the spine
TZ0 = ZAH + XTC * _sl + ZTC * _cl - TT / 2          # tongue underside and top at the parking pose, CHASSIS z (= leg frame z)
TZ1 = TZ0 + TT
FIT, LEADIN, WALL = 0.3, 1.0, 3.0    # slot clearance per side; step lead-in at the mouth; holster walls
MAGR, MAGT = 3.1, 2.1                # pockets for 6 x 2 mm disc magnets (tongue top, slot roof)
DREACH, DPT = 12.0, 3.0              # duster: the paddle reaches this far below the sole; paddle thickness
MPT, MPADT, MPGAP = 2.5, 4.0, 0.4    # leg mop: plate under the sole, pad under it (bought, ASSUMED 4 mm compressed), gap sole to plate
MPX0, MPX1 = -14.0, 12.0             # ... its extent along the shin's x (under finger tip, thumb and sole)
XB_ = 24.0                           # holster boss on the tub wall, X of its screw
M_SH = b.M_shin(AL_H, PSI_H)         # shin frame -> leg frame at the parking pose
M_L = Tr(XH, YH, 0) @ Rz(TH_H)       # leg frame -> chassis at the parking pose
M_H = M_L @ M_SH                     # shin frame -> chassis at the parking pose
ANG = lambda y: math.asin(y / RT)                   # angle (rad, from the leg's line) of the point of the middle line at this y
A_ROOT, A_FACE = ANG(SY1 - 4.0), ANG(SY1)
A_TIP = A_FACE + TL / RT
A_MAG = A_TIP - 5.0 / RT
ZB0, ZB1 = TZ0 - FIT - WALL, TZ1 + FIT + MAGT + 2.0  # holster block, chassis z
ZT = ZB1 - 3.0                       # top of the tub's boss = underside of the holster's tab

def _finger_line():                  # the finger pad's face with the finger PHI_T open: x as a function of z (shin frame); lowest point of the finger
    R = b.Rd(PHI_T)
    a, e = [(R @ np.array([XM, 0, z, 1.0]))[[0, 2]] for z in (b.ZTD + 1.0, b.ZPF)]
    xf = lambda z: a[0] + (z - a[1]) * (e[0] - a[0]) / (e[1] - a[1])
    zmin = min((R @ np.array([p[0], 0, p[1], 1.0]))[2] for p in b.poly_finger())
    return xf, zmin
XF, ZTIP = _finger_line()
ZL = ZTIP - 0.4                      # top of the ledge
HB = ZL - 2.5                        # underside of the handle

def sector(r0, r1, a0, a1, z0, z1):  # piece of a ring round the hip axis, LEG frame; angles in rad from the leg's line towards +y
    ring = zc(0, 0, r1, z0, z1).cut(zc(0, 0, r0, z0 - 1, z1 + 1))
    R = r1 + 30.0
    pts = [(0.0, 0.0)] + [(R * math.cos(t), R * math.sin(t)) for t in np.linspace(a0, a1, 12)]
    return ring.intersect(cq.Workplane("XY").polyline(pts).close().extrude(z1 - z0 + 2).translate((0, 0, z0 - 1)))

def at_ang(a, r=None):               # point of the ring at angle a, leg frame
    r = RT if r is None else r
    return r * math.cos(a), r * math.sin(a)

def handle(sx0, z0):                 # shin frame, as held by the front left claw: wedge, ledge, spine, tongue
    xt = XM - 0.05
    P = [(xt, HB), (xt, HT1), (XF(HT1) + 0.05, HT1), (XF(ZL) + 0.05, ZL), (XF(ZL) + 0.05 - LEDGE, ZL), (XF(ZL) + 0.05 - LEDGE, HB)]
    h = ext(P, HYS, SY0 + 0.1)                                                       # wedge between the pads + ledge under the finger's tip
    h = h.union(box(sx0, SX1, SY0, SY1, z0, HT1))                                    # spine: stops against the thumb's side
    x, y = at_ang(A_MAG)
    tongue = sector(RT - TW / 2, RT + TW / 2, A_ROOT, A_TIP, TZ0, TZ1).cut(zc(x, y, MAGR, TZ1 - MAGT, TZ1 + 1))    # leg frame, level; magnet pocket in its top
    return h.union(tf(tongue, np.linalg.inv(M_SH)))                                  # ... and tilted by LEAN in the shin's own frame

def duster():                        # LEFT tool: a paddle beside the claw, reaching below the sole; a strip of microfibre cloth is threaded through its two slots
    z0 = -TIB - DREACH
    h = handle(SXB, HB).union(box(SXB, SX1 - 3.0, SY1 - 6.0, SY1 - 6.0 + DPT, z0, HB + 0.1))
    for z in (z0 + 3.5, z0 + 9.0):
        h = h.cut(box(SXB + 4.0, SX1 - 7.0, SY1 - 7.0, SY1 - 2.0, z, z + 2.5))
    return h

def cloth():                         # bought, soft: the cloth strip wrapped round the paddle's lower end (2 mm each side)
    z0 = -TIB - DREACH
    return box(SXB - 2.0, SX1 - 1.0, SY1 - 8.0, SY1 - 1.0, z0 - 2.0, z0 + 13.0).cut(box(SXB - 0.05, SX1 - 2.95, SY1 - 6.05, SY1 - 2.95, z0 - 0.05, z0 + 17.0))

def mopleg():                        # RIGHT tool, drawn as held by the LEFT claw (the STEP is its mirror image): a pad plate UNDER the sole, so the leg's push goes straight into the pad
    z1 = -TIB - MPGAP
    h = handle(SXH, HB).union(box(MPX0, SX1, SY0, SY1, z1 - MPT, HB + 0.1))
    return h.union(box(MPX0, MPX1, -JW - 0.5, SY1, z1 - MPT, z1))

def mpad():                          # bought, soft: microfibre pad on hook-and-loop under the plate
    z1 = -TIB - MPGAP - MPT
    return box(MPX0, MPX1, -JW - 0.5, SY1, z1 - MPADT, z1 - 0.05)

def holster_local():                 # leg frame at the parking pose -> (block, cut)
    R0, R1 = RT - TW / 2 - FIT, RT + TW / 2 + FIT
    a_end = A_TIP + 0.5 / RT
    half = box(-80, 160, SY1 + 1.0, 120, -100, 100)                                  # the block starts 1 mm beyond the spine's face
    blk = sector(R0 - WALL, R1 + WALL, 0.0, a_end + WALL / RT, ZB0, ZB1).intersect(half)
    cut = sector(R0, R1, 0.0, a_end, TZ0 - FIT, TZ1 + FIT)
    lead = sector(R0 - LEADIN, R1 + LEADIN, 0.0, A_TIP, TZ0 - FIT - LEADIN, TZ1 + FIT + LEADIN).intersect(box(-80, 160, SY1, SY1 + 1.0 + 1.5, -100, 100))
    x, y = at_ang(A_MAG)
    return blk, cut.union(lead).union(zc(x, y, MAGR, TZ1 + FIT - 0.1, TZ1 + FIT + MAGT))

YS = YW + 3.6                        # holster screw. WALL FIX: was YW + 3.5 with the tab from YW + 0.3, which left 1.5 mm between the hole and the tab's inner edge; now 1.7 there and 1.7 in the boss outside the hole
def holster():                       # chassis frame, LEFT side: on a boss of the tub, one countersunk M3 x 12 from above into the boss's nut
    blk, cut = holster_local()
    z0, z1 = ZB0, ZB1
    h = tf(blk, M_L)
    h = h.union(box(XB_ - 4.5, XB_ + 6.0, YW + 7.2, YW + 11.0, z0, z1))              # bridge: lies against the boss's outer face
    h = h.union(box(XB_ - 4.5, XB_ + 4.5, YW + 0.2, YW + 7.3, z1 - 3.0, z1))         # tab on the boss
    h = h.cut(tf(cut, M_L))
    h = h.cut(zc(XB_, YS, M3, z1 - 4, z1 + 1))
    return h.cut(cq.Workplane("XY").circle(3.2).workplane(offset=-1.6).circle(M3).loft().translate((XB_, YS, z1 + 0.01)))

# ================================================================= chassis
def tub():                           # the base's tub + one holster boss per side (nut slot open to the outside, as the deck bosses)
    t = b.tub()
    for x, y in POSTS:               # foot ring round each board post: the screw head's counterbore ends 0.2 mm inside the post (0.4 mm wall there)
        t = t.union(zc(x, y, 5.0, ZF0 + b.FLR - 0.1, ZF0 + b.FLR + 1.0).cut(zc(x, y, 3.4, ZF0, ZF0 + b.FLR + 2.0)))
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * (YW - 0.5), sy * (YW + 7.0)))
        t = t.union(box(XB_ - 4.5, XB_ + 4.5, y0, y1, ZT - 14.0, ZT))
        y0, y1 = sorted((sy * YB, sy * (YW - 0.4)))                                   # WALL FIX: the base's connector window is made whole behind the boss (it left 1.1 mm behind the nut slot)
        t = t.union(box(XB_ - 4.5, XB_ + 4.5, y0, y1, ZT - 14.0, ZT))
        y = sy * YS
        y0, y1 = sorted((y - sy * 2.9, y + sy * 5.0))
        t = t.cut(zc(XB_, y, M3, ZT - 11.5, ZT + 1)).cut(box(XB_ - 2.9, XB_ + 2.9, y0, y1, ZT - 8.5, ZT - 5.8))
    return t

def plan(half, t, z0, z1):           # the basket's outline moved IN by t: a rectangle less a circle round each hip axis
    k = box(-half[0] + t, half[0] - t, -half[1] + t, half[1] - t, z0, z1)
    for sx in (1.0, -1.0):
        for sy in (1.0, -1.0):
            k = k.cut(zc(sx * XH, sy * YH, RCUT + t, z0 - 1, z1 + 1))
    return k

def cavity(top=RIM):
    return plan(UP, WT, ZIN, top)

SLOTS = (-30.0, -20.0, -10.0, 0.0, 10.0, 20.0, 30.0)
def basket():                        # stands on the deck; a skirt under it drops into the deck's window
    k = plan(UP, 0.0, ZBU, RIM).cut(cavity(RIM + 1))
    k = k.union(rbox(-WINX + 0.4, WINX - 0.4, -WINY + 0.4, WINY - 0.4, DZ0 + 0.3, ZBU + 0.1, 4.6).cut(rbox(-WINX + 2.4, WINX - 2.4, -WINY + 2.4, WINY - 2.4, DZ0 - 1, ZBU + 0.05, 2.6)))
    for x in SLOTS:
        k = k.cut(rbox(x - 2.0, x + 2.0, -60, 60, ZIN + 5.0, RIM - 5.0, 1.9, "|Y"))
    return k

brick = tool6.brick
NOSE = tool6.Nose(NX, 0.5, DZ1, HC / 2 + 1, FLOOR)                                  # the nose rail of the base's tub; floor of the drawn stance
PHI_G = 50.0                         # nose gripper: finger opening used in the checks and pictures
NOSE_SETS = (("gripper_chassis", ("grip", "gfinger", "gmicro", "glead", "nlock")), ("scoop", ("scoop", "sfinger_c", "smicro", "slead", "nlock")), ("mop_chassis", ("mopc", "mpadc", "nlock")))
NSKIP = tuple(frozenset(p) for p in (("grip", "glead"), ("scoop", "slead"), ("mopc", "mpadc"), ("duster", "cloth"), ("duster_p", "cloth_p"), ("mop", "mpad"), ("mop_p", "mpad_p"), ("mop_pl", "mpad_pl")))

# ================================================================= assembly
PARKED_L, PARKED_R = ("duster_p", "cloth_p"), ("mop_p", "mpad_p")
MY_BODY = ("tub", "deck", "board", "board2", "pillars", "basket", "holster", "holster_R") + PARKED_L + PARKED_R
GROUPS_CD = dict(b.GROUPS_C, shin=b.GROUPS_C["shin"] + ("duster", "cloth"))          # claw leg holding the duster
GROUPS_CM = dict(b.GROUPS_C, shin=b.GROUPS_C["shin"] + ("mop", "mpad"))              # claw leg holding the leg mop (left-handed copy)
TOOLC, SOFT, NOSEC = "#7fb2e5", "#f2a23a", "#e8795a"
COLOURS = dict(b.COLOURS, basket="#f7f3e8", holster="#6fb85a", holster_R="#6fb85a", b_red="#d21f1a", b_yellow="#f2c21a", b_blue="#1f48c8", gmicro=b.COLOURS["micro"], glead="#c8372d", nlock=b.STEEL,
               gfinger=b.COLOURS["finger"], gfinger_o=b.COLOURS["finger"], sfinger=b.COLOURS["finger"], sfinger_c=b.COLOURS["finger"], sfinger_m=b.COLOURS["finger"], smicro=b.COLOURS["micro"], slead="#c8372d", **{n: TOOLC for n in ("duster", "duster_p", "mop", "mop_p", "mop_R", "mop_pl")},
               **{n: SOFT for n in ("cloth", "cloth_p", "mpad", "mpad_p", "mpad_R", "mpad_pl", "mpadc")}, **{n: NOSEC for n in ("grip", "scoop", "mopc")})
lc.ROUGH.update({n: 0.6 for n in ("cloth", "cloth_p", "mpad", "mpad_p", "mpad_R", "mpad_pl", "mpadc")})
b.SKIP = tuple(b.SKIP) + NSKIP

def wall_fixes(s):
    """Thin walls of the base's claw shin found by _src/wall_probe on 2026-12-24 that kit.patch_base (items 5-8: hip-horn boss, inner ear-screw web, finger lip,
    shoe skins) does not cover. Applied AFTER patch_base; the base and kit are not edited. Each step only cuts a web away or adds a skin, so it does no harm
    if patch_base or the base later treats the same place.
    1 0.35 mm web between the inner ear screw hole and the tower channel (patch_base 6 cuts the same slot) and 1.25 mm between the OUTER ear screw hole and
      the servo pocket's end wall -> both webs cut away right through (2.4 mm slots; each screw head still bears on three sides).
    2 the housing wall over the servo pocket was 1.3 mm -> 1.6 mm by a 0.3 mm skin on its OUTSIDE; the pocket keeps its 0.3 mm over the micro servo's case.
      The finger's root then has 2.4 mm to go in sideways (assembly step 7), so its journal is 0.3 shorter (b.JOUR 2.2: 1.9 mm in the cheek). The skin is cut back round the
      two ear screw heads, out to the housing's ends, so the heads keep their seat and no thin rim is left."""
    xe, xo = (b.XS0 + b.XS1) / 2 - b.mHOLE / 2, (b.XS0 + b.XS1) / 2 + b.mHOLE / 2
    skin = ext(b.poly_housing(), b.HY1 - 0.05, b.HY1 + 0.3).cut(yc(b.PX, b.PZ, 6.2, b.HY1 - 1, b.HY1 + 2))
    skin = skin.cut(box(b.HX0 - 1, xe + 2.4, b.HY1 - 1, b.HY1 + 2, b.PZ - 2.4, b.PZ + 2.4)).cut(box(xo - 2.4, b.HX1 + 1, b.HY1 - 1, b.HY1 + 2, b.PZ - 2.4, b.PZ + 2.4))
    k = s["cshin"].union(skin)
    k = k.cut(box(xe, b.PX, b.YT - b.mED + 0.2, b.HY1 + 2, b.PZ - b.M2, b.PZ + b.M2))
    s["cshin"] = k.cut(box(b.XS1, xo, b.YT - b.mED + 0.2, b.HY1 + 2, b.PZ - b.M2, b.PZ + b.M2))
    return s

SWEEP_PIC = 60.0                     # finger angle shown in the picture
def scoop_sweep(s, hull, log):
    """SWEEP CHECK of the scoop's raking finger, with solids. (1) The finger alone at every 5 deg of its stroke against tray, servo, lead, chassis and both front legs
    standing. (2) A 2x4 brick lying across, its centre 20, 30 and 40 mm ahead of the lip on the centre line: the finger is turned until it touches it; from 15 deg
    later the brick is taken to lie along the finger's inner face (KINEMATIC model, no friction or tipping), at the radius it had or inside the tip's tooth, and is pushed along the finger
    (1 mm steps) or lifted (0.5 mm steps, the ramp) only as far as the tray's solids force it. It counts as swept in if, with the finger closed, it lies wholly
    behind the lip, between the side walls, on the tray floor."""
    R, out = NOSE._rs(), {}
    tray = b.boxed({n: s[n] for n in ("scoop", "smicro", "slead", "nlock")})
    MIR = np.diag([1.0, -1.0, 1.0, 1.0])
    b.use(b.GROUPS_C)
    bad, low = [], 1e9
    for a in np.arange(0.0, NOSE.RA1 + 0.1, 5.0):
        f = NOSE.rturn(s["sfinger"], a)
        F = b.boxed({"sfinger": f})
        low = min(low, b.bb(f)[0][2] - FLOOR)
        h = b.hits(F, tray) + b.hits(F, hull) + [f"{x} (left front leg)" for x in b.pose_hits(s, F, SPLAY, A0, PSI0)]
        h += [f"{x} (right front leg, mirrored)" for x in b.pose_hits(s, b.boxed({"sfinger": f.mirror("XZ")}), SPLAY, A0, PSI0)]
        bad += [f"{x} at {a:.0f} deg" for x in h]
    out["finger"], out["low"] = bad, low
    log(f"SWEEP CHECK, scoop finger alone, 0 to {NOSE.RA1:.0f} deg in 5 deg steps, against tray, its servo, lead keep-out, lock screw, tub, deck, basket, holsters and both front legs in the drawn stance: {bad or 'clear'}; "
        f"its lowest point stays {low:.1f} mm above the floor ({R['BZ0'] - FLOOR - 3.5:.1f} above the tray floor's top)")
    T = b.boxed(dict(scoop=s["scoop"]))
    out["bricks"] = {}
    for d in (20.0, 30.0, 40.0):
        c0 = np.array([R["x1"] + d, (R["ya"] + R["yb"]) / 2])                     # on the TRAY's centre line (the tray sits 8 mm right of the robot's)
        b0 = tool6.rotz(tool6.brick(), 0, 0, 90).translate((c0[0], c0[1], FLOOR))
        touch = 0.0
        while touch < NOSE.RA1 and b.vol(NOSE.rturn(s["sfinger"], touch + 1.0), b0) < 0.05:
            touch += 1.0
        r0 = float(np.hypot(c0[0] - R["xp"], c0[1] - R["yp"]))
        r = min(r0, NOSE.RL - 3.0 - 16.1)                                         # the tooth at the tip draws it in along the blade
        a0 = 5.0 * math.ceil((touch + 15.0) / 5.0)
        steps, fail = [], []
        for a in list(np.arange(a0, NOSE.RA1, 5.0)) + [NOSE.RA1]:
            placed = None
            rr = r
            while placed is None and rr > 33.0:
                for z in (0.0, 0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 3.5):
                    k = NOSE.rbrick(rr, a, z)
                    if b.vol(k, s["scoop"]) < 0.05:
                        placed = (rr, z, k)
                        break
                else:
                    rr -= 1.0
            if placed is None:
                fail.append(f"no place for the brick at {a:.0f} deg")
                break
            r, z, k = placed
            f = NOSE.rturn(s["sfinger"], a)
            if b.vol(k, f) > 0.05 or b.vol(k, s["smicro"]) > 0.05:
                fail.append(f"brick into finger or servo at {a:.0f} deg")
            steps.append((float(a), r, z))
        lo, hi = b.bb(k)
        inside = bool(hi[0] <= R["x1"] + 0.01 and lo[0] >= R["x0"] + 2.0 - 0.01 and hi[1] <= R["yb"] - 2.0 + 0.01 and lo[1] >= R["ya"] + 2.0 - 0.01 and abs(steps[-1][2] - 3.5) < 0.01) and not fail
        out["bricks"][d] = dict(touch=touch, steps=steps, fail=fail, inside=inside, behind=float(R["x1"] - hi[0]), end=(float((lo[0] + hi[0]) / 2), float((lo[1] + hi[1]) / 2)))
        log(f"SWEEP CHECK, brick centre {d:.0f} mm ahead of the lip: finger touches it at {touch:.0f} deg; carried along the finger from {a0:.0f} deg: " + ", ".join(f"{a:.0f} deg r {rr:.0f} z {z:.1f}" for a, rr, z in steps)
            + f"; {fail or 'no overlap at any step'}; with the finger closed the brick is {'wholly in the tray, on its floor, ' + format(R['x1'] - hi[0], '.0f') + ' mm behind the lip' if inside else 'NOT wholly in the tray'}")
    out["ok"] = not bad and all(v["inside"] for v in out["bricks"].values())
    g3 = b.slide_check(s, ("smicro",), I4, (0, 0, -1), dict(scoop=s["scoop"]), steps=(2, 5, 9, 14))
    g4 = b.slide_check(s, ("sfinger",), I4, (0, 0, -1), dict(scoop=s["scoop"], smicro=s["smicro"]), steps=(2, 5, 9))
    out["servo"], out["fing"] = g3, g4
    log(f"scoop: micro servo up into the shelf from below: {g3 or 'clear'}; finger with the horn up onto the shaft: {g4 or 'clear'}")
    return out

def solids():
    s = b.solids()
    kit.patch_base(b, s)
    wall_fixes(s)
    s.update(tub=tub(), basket=basket(), holster=holster(), duster=duster(), cloth=cloth(), mop=mopleg(), mpad=mpad())
    s["holster_R"] = s["holster"].mirror("XZ")
    s["duster_p"], s["cloth_p"] = tf(s["duster"], M_H), tf(s["cloth"], M_H)
    s["mop_pl"], s["mpad_pl"] = tf(s["mop"], M_H), tf(s["mpad"], M_H)                # the leg mop parked on the LEFT (for the checks; body is symmetric)
    s["mop_p"], s["mpad_p"] = s["mop_pl"].mirror("XZ"), s["mpad_pl"].mirror("XZ")    # ... and where it lives, on the right
    s["mop_R"], s["mpad_R"] = mirror_y(s["mop"]), mirror_y(s["mpad"])
    s.update(grip=NOSE.gripper(), gfinger=NOSE.gfinger(), gmicro=NOSE.gmicro(), glead=NOSE.glead(), scoop=NOSE.rscoop(), sfinger=NOSE.rfinger(), smicro=NOSE.rmicro(), slead=NOSE.rlead(), mopc=NOSE.mop(), mpadc=NOSE.mop_pad(), nlock=NOSE.lock_screw())
    s["gfinger_o"] = NOSE.gopen(s["gfinger"], PHI_G)
    s["sfinger_c"], s["sfinger_m"] = NOSE.rturn(s["sfinger"], NOSE.RA1), NOSE.rturn(s["sfinger"], SWEEP_PIC)      # scoop finger closed (the gate, as carried) and mid-stroke (picture)
    for n in ("b_red", "b_yellow", "b_blue"):
        s[n] = brick()
    return s

UPR = "as it sits, belly down"
# file, solid, hand, quantity, material, what it is, print orientation
PRINTED = (
    ("tub", "tub", None, 1, "PA12", "chassis: board bay, four hip servo pockets, nose with the tool rail, a holster boss on each side", UPR + "; pocket floors, nose and bosses need support (none in MJF)"),
    ("deck", "deck", None, 1, "PA12", "lid: holds the hip servos down, window over the second board, the basket stands on it", "flat, top face down (countersinks on the bed)"),
    ("basket", "basket", None, 1, "PA12", "lift-off basket; the skirt under it drops into the deck's window", "upside down, rim on the bed"),
    ("holster_L", "holster", None, 1, "PA12", "left tool holster: arc slot round the front left hip axis, magnet pocket in its roof, tab for the boss screw", "upside down, top face on the bed"),
    ("holster_R", "holster_R", None, 1, "PA12", "right tool holster (mirror image)", "as holster_L"),
    ("duster_L", "duster", None, 1, "PA12", "TOOL duster (left claw): wedge handle, spine, arc tongue, slotted paddle reaching below the sole for a microfibre strip", "spine's outer face down; support under the tongue"),
    ("mop_leg_R", "mop_R", None, 1, "PA12", "TOOL mop_leg (right claw, mirror-handed): wedge handle, spine, arc tongue, pad plate under the sole", "pad plate on the bed"),
    ("gripper_chassis_body", "grip", None, 1, "PA12", "TOOL gripper_chassis: rail block, neck, ear plate for the micro servo, fixed jaw, lead clip", "front face of the block down; support under the plate"),
    ("gripper_chassis_finger", "gfinger", None, 1, "PA12", "TOOL gripper_chassis: moving jaw on the micro servo's horn", "flat, horn recess up"),
    ("scoop_tray", "scoop", None, 1, "PA12", "TOOL scoop: rail block, neck, tray with a blunt lip, walls, shelf for the finger's micro servo, lead clip", "floor plate on the bed; support under the shelf"),
    ("scoop_finger", "sfinger", None, 1, "PA12", "TOOL scoop: raking finger on the micro servo's horn (64 mm blade with a tooth at its tip)", "flat, horn recess up"),
    ("mop_chassis", "mopc", None, 1, "PA12", "TOOL mop_chassis: rail block, neck, two ribs, pad plate", "pad plate on the bed"),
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
KNOWN = dict(tub="2.0 belly floor; 2.5 bay side walls; 1.8 between a nut slot and its boss face", deck="2.5 plate; 0.9 under a countersink (the screw head bears there)",
             basket="2.0 walls, floor and skirt", holster="2.0 slot walls at the stepped lead-in, 3.0 elsewhere; 2.0 over the magnet pocket; 1.4 under the countersink in the 3 mm tab",
             holster_R="as holster_L", duster="1.9 under and beside the tongue's magnet; tongue 4.0 x 10; paddle 3.0 thick, 4.0 beside and between its slots",
             mop_R="1.9 under and beside the tongue's magnet; pad plate 2.5", grip="3.0 ear plate; 2.5 in front of the case opening; ear screw holes are U notches open to the case opening (no web); 2.0 clip walls, 1.2 lips at the slit; 3.75 beside the rail slot; 2.6 beside the lock screw",
             gfinger="3.0 jaw blade; 2.6 web under the horn recess; 2.0 beside the horn slot", scoop="2.0 floor, walls and beam; 3.0 shelf; 4.0 pylon; lip 1.6 thick at its blunt front edge", sfinger="3.0 blade; 2.6 web under the horn recess; 2.0 beside the horn slot", mopc="2.5 pad plate; 2.4 ribs; 3.5 neck",
             coxa="2.5 cradle walls; 2.7 web; 2.1 round the idler screws (patched); 1.3 outside the hip horn screws in the 1 mm boss", link="3.0 plates; 1.6 round the foot servo's screw heads (patched lugs)",
             shin="3.0 fork plates; 1.6 beside the lock-nut slot",
             cshin="1.6 housing wall and pocket roof (roof thickened, webs beside the ear screw holes cut away: wall_fixes); tapering edges only at the rounded corner beside the ear slot; 2.1 between thumb window and nut slot (patched)",
             cap="2.2 plate", finger="2.2 root plate; 1.6 lip under the pad (thickened by kit.patch_base)", shoe="2.0 pad and sole skin (TPU; the part is 26 x 13 x 34)", fpad="2.0 thick (26 x 25.4 x 2)", boot="2.8 wall")

def robot(fl=WALK, fr=WALK, extra=(), body=None):
    return b.robot_items(fl=fl, fr=fr, rear=(SPLAY, A0, PSI0), dz=-FLOOR, body=(MY_BODY if body is None else body) + tuple(extra))

def CL(q):                           # front left shin -> chassis
    return Tr(XH, YH, 0) @ Rz(q[0]) @ b.M_shin(q[1], q[2])

def offset_pose(dx, dz=0.0):         # the claw `dx` further out than the parking pose (thumb pad that far off the handle), same lean
    P = np.array([XM, 0.0, (HB + HT1) / 2, 1.0])
    seat = M_SH @ P
    q = least_squares(lambda v: np.append((b.M_shin(*v) @ P)[[0, 2]] - [seat[0] + dx, seat[2] + dz], 0.02 * (v[0] + 90.0 - v[1] - LEAN)), [AL_H, PSI_H], xtol=1e-12).x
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
    body_nt = {n: v for n, v in body.items() if n not in PARKED_L}                   # the left tool is in the claw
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
    cav = cavity().val().Volume() / 1000.0
    bricks = int(cav * 0.45 / BRICK_ML)
    FIX_G, BOARDS_G, IDLER_G, SOFT_G = 40.0, 60.0, 12 * 1.0, 3.0 + 3.0 + 6.0     # soft bought parts: cloth strip, leg pad, chassis pad (ASSUMED)
    gr = {r[0]: r[7] for r in rows}
    nose_g = {"gripper_chassis": gr["gripper_chassis_body"] + gr["gripper_chassis_finger"] + b.MICRO_G + 2.0, "scoop": gr["scoop_tray"] + gr["scoop_finger"] + b.MICRO_G + 2.0, "mop_chassis": gr["mop_chassis"] + 6.0 + 1.0}
    heavy = max(nose_g, key=nose_g.get)
    printed_nose = gr["gripper_chassis_body"] + gr["gripper_chassis_finger"] + gr["scoop_tray"] + gr["scoop_finger"] + gr["mop_chassis"]
    mass = printed_g - printed_nose + 12 * b.SERVO_G + 2 * b.MICRO_G + BOARDS_G + FIX_G + IDLER_G + 6.0 + nose_g[heavy]     # both leg tools on board (6 g of soft parts), the heaviest nose tool fitted
    full = mass + bricks * BRICK_G
    N.update(nose_g=nose_g, heavy=heavy)
    N.update(size=hi - lo, top=hi[2], belly=ZF0 - FLOOR, rim=RIM - FLOOR, stance=(2 * fx, 2 * fy), printed=printed_g, pieces=pieces, cav=cav, bricks=bricks, mass=mass, full=full,
             inside=(2 * (UP[0] - WT), 2 * (UP[1] - WT), RIM - ZIN), depth=RIM - ZIN, body=(bhi[0] - blo[0], bhi[1] - blo[1]))
    log(f"overall standing: {N['size'][0]:.0f} x {N['size'][1]:.0f} x {hi[2]:.0f} mm; chassis with holsters and parked tools {bhi[0] - blo[0]:.0f} x {bhi[1] - blo[1]:.0f} mm; stance {2 * fx:.0f} x {2 * fy:.0f}; belly {ZF0 - FLOOR:.1f} mm; "
        f"basket rim {RIM - FLOOR:.1f} above the floor ({RIM - KZ - W / 2:.0f} above the knee servos)")
    log(f"basket: {N['inside'][0]:.0f} x {N['inside'][1]:.0f} x {N['depth']:.1f} deep inside (corners cut round the hips), {cav:.0f} ml, {bricks} LEGO 2x4 loose (volume x 0.45 / {BRICK_ML} ml); stands on the lid, lifts off by hand")
    for fname, n, hand, k, mat, what, how, m, d in rows:
        log(f"    {fname:13s} x{k} {mat:8s} {m:5.1f} g  {d[0]:.0f} x {d[1]:.0f} x {d[2]:.0f} mm")
    log(f"printed: {printed_g:.0f} g solid in {pieces} pieces ({len(rows)} files)")
    log("nose tools ready to fit (printed + servo, screws, pad): " + ", ".join(f"{k} {v:.0f} g" for k, v in nose_g.items()) + f"; duster {gr['duster_L'] + 3:.0f} g with its cloth, mop_leg {gr['mop_leg_R'] + 3:.0f} g with its pad")
    log(f"mass with the HEAVIEST tool load (duster and mop_leg on board, {heavy} on the nose): {mass:.0f} g, basket empty = printed {printed_g - printed_nose:.0f} (without the nose tools) + {heavy} {nose_g[heavy]:.0f} + 12 servos {12 * b.SERVO_G:.0f} + 2 micro servos {2 * b.MICRO_G:.0f} "
        f"+ boards {BOARDS_G:.0f} (ASSUMED) + idlers {IDLER_G:.0f} (ASSUMED) + screws, magnets, leads {FIX_G:.0f} (ASSUMED) + cloth and leg pad 6 (ASSUMED); {full:.0f} g with {bricks} bricks. No battery (tethered)")
    xn = NOSE.xp + 15.0
    N["front"] = nose_g[heavy] / 1000 * xn / (2 * fx) / 2                             # extra load on ONE front foot from the nose tool's overhang, kg (two front feet share it)
    tkf = b.torque(A0, PSI0, full / 1000, x=b.SOLE_X)[0] + N["front"] * (b.foot_xz(A0, PSI0, b.SOLE_X)[0] - XK) / 10.0
    N["tq_front"] = tkf
    log(f"front knee with the {heavy} hanging about {xn:.0f} mm ahead of the centre, basket full, trot: {tkf:.2f} kg.cm = {100 * tkf / b.RATED_KNEE:.0f} % of {b.RATED_KNEE} (the nose tool's overhang adds {1000 * N['front']:.0f} g to each front foot)")
    for label, kg in (("empty", mass / 1000), ("basket full", full / 1000)):
        tk, ta = b.torque(A0, PSI0, kg)
        tkc, tac = b.torque(A0, PSI0, kg, x=b.SOLE_X)
        N["tq_" + label] = (tk, ta, tkc, tac)
        log(f"torque standing in a trot (two feet down), {label} {kg:.2f} kg: knee {tk:.2f} kg.cm = {100 * tk / b.RATED_KNEE:.0f} % of {b.RATED_KNEE} (stock shin), {tkc:.2f} = {100 * tkc / b.RATED_KNEE:.0f} % (claw, on its sole); "
            f"ankle {ta:.2f} / {tac:.2f} kg.cm = {100 * tac / b.RATED_M077:.0f} % of {b.RATED_M077}")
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
        log(f"clashes in the drawn stance (chassis parts, boards, basket, holsters, parked tools against each other; claw leg and stock leg pair by pair and against all of those): {bad or 'none'}")
        # ------------------------------------------------------------ ranges
        for name, groups, bd in (("claw leg (front, tools parked)", b.GROUPS_C, body), ("stock leg (rear)", b.GROUPS_S, body_rear)):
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
        # ------------------------------------------------------------ tool in the claw, parking
        held = b.boxed({n: (tf(s[n], b.Rd(PHI_T)) if n in b.CLAW_MOVING else s[n]) for n in ("cshin", "cap", "shoe", "micro", "finger", "fpad")})
        N["held"] = b.hits(b.boxed({n: s[n] for n in ("duster", "cloth", "mop", "mpad")}), held)
        log(f"tool in the claw (finger {PHI_T:.0f} deg open): duster, cloth, mop_leg and its pad against shin, cap, shoe, finger servo, finger and pad: {N['held'] or 'no overlap'}; ledge {ZTIP - ZL:.1f} under the finger's tip; "
            f"handle {XM - XF(HT1):.1f} mm thick at the top, {XM - XF(ZL):.1f} at the ledge")
        pc = mv(M_L, np.array([[*at_ang((A_FACE + A_TIP) / 2), 0.0]]))[0]
        log(f"parking pose: hip {TH_H:.0f}, thigh {AL_H:.0f}, ankle {PSI_H:.0f} (shin leaning {LEAN:.0f} deg out; plumb would need {90 + AL_H:.0f}, past the claw's ankle stop); tongue level in that pose, {TZ0 - FLOOR:.1f} to {TZ1 - FLOOR:.1f} above the floor; tongue and slot on a {RT:.1f} mm radius round the hip axis, {TW:.0f} x {TT:.0f} mm, {TL:.0f} mm long = {math.degrees(TL / RT):.1f} deg of hip swing; "
            f"slot middle at X {pc[0]:.1f}, Y +-{pc[1]:.1f}; play {FIT} per side, {LEADIN} mm stepped lead-in")
        carry = [float(t) for t in np.arange(45.0, TH_H - math.degrees(TL / RT), 3.0)]
        last = [TH_H - math.degrees(i / RT) for i in range(int(TL), -1, -1)]
        PHI_A, GAPR = 40.0, 1.5
        qa = offset_pose(GAPR)
        N["park_hits"], N["park_vol"], N["approach"], N["work"], N["lift"], N["low"] = {}, {}, {}, {}, {}, {}
        for tool, grp, names, parked, lift in (("duster", GROUPS_CD, ("duster", "cloth"), PARKED_L, DREACH + 1.0), ("mop_leg", GROUPS_CM, ("mop", "mpad"), ("mop_pl", "mpad_pl"), MPGAP + MPT + MPADT - 1.0)):
            b.use(grp)
            hp, tv = [], []
            for t in carry + last:
                hp += [f"{h} at theta {t:.1f}" for h in b.pose_hits(s, body_nt, t, AL_H, PSI_H, phi=PHI_T)]
            for t in last:
                tv.append(b.vol(tf(s[names[0]], CL((t, AL_H, PSI_H))), s["holster"]))
            N["park_hits"][tool], N["park_vol"][tool] = hp, max(tv)
            low = min(b.bb(s[n])[0][2] for n in parked) - FLOOR
            N["low"][tool] = low
            log(f"PARKING CHECK, {tool} held: hip from 45 deg in 3 deg steps, then the last {TL:.0f} mm in 1 mm steps ({len(carry) + len(last)} poses; leg, claw, tool and its soft part against chassis, basket, holsters, the other parked tool): {hp or 'clear'}; "
                f"largest tongue-in-slot overlap {max(tv):.2f} mm3; parked, its lowest point is {low:.1f} mm above the floor")
            b.use(b.GROUPS_C)
            bp = dict(body_nt, **b.boxed({n: s[n] for n in parked}))
            ap = [f"{h} finger opened" for h in b.pose_hits(s, bp, TH_H, AL_H, PSI_H, phi=PHI_A)]
            ap += [f"{h} shut on the parked handle" for h in b.pose_hits(s, bp, TH_H, AL_H, PSI_H, phi=PHI_T)]
            ap += [f"{h} moved out" for h in b.pose_hits(s, bp, TH_H, qa[0], qa[1], phi=PHI_A)]
            for t in [float(v) for v in np.arange(TH_H - 3.0, 44.0, -3.0)]:
                ap += [f"{h} at theta {t:.0f}" for h in b.pose_hits(s, bp, t, qa[0], qa[1], phi=PHI_A)]
            N["approach"][tool] = ap
            log(f"    leaving the parked {tool} (fetching is the reverse): finger opened to {PHI_A:.0f} deg, claw moved {GAPR} mm out (thigh {qa[0]:.1f}, ankle {qa[1]:.1f}), hip swung back to 45 in 3 deg steps: {ap or 'clear'}")
            al_w = math.degrees(math.asin((FLOOR + TIB + lift - KZ) / FEM))              # sole `lift` above the floor, shin plumb: the soft part is pressed 1 mm
            b.use(grp)
            wk = []
            for t in (25.0, 35.0, 45.0, 55.0, 65.0):
                wk += [f"{h} at theta {t:.0f}" for h in b.pose_hits(s, body_nt, t, al_w, 90.0 + al_w, phi=PHI_T)]
            N["work"][tool], N["lift"][tool] = wk, (lift, al_w)
            log(f"    working stance with the {tool} (soft part pressed 1 mm on the floor: sole {lift:.1f} above it, shin plumb, thigh {al_w:.1f}, hip 25 to 65): {wk or 'clear'}")
        b.use(b.GROUPS_C)
        # ------------------------------------------------------------ nose tools
        N["nose"] = {}
        hull = b.boxed({n: s[n] for n in ("tub", "deck", "basket", "holster", "holster_R")})
        for tool, names in NOSE_SETS:
            T = b.boxed({n: s[n] for n in names})
            bad = sam(b.hits(T, T)) + b.hits(T, hull)
            bad += [f"{h} (drawn stance)" for h in b.pose_hits(s, T, SPLAY, A0, PSI0)]
            fwd = SPLAY
            Tm = b.boxed({n: s[n].mirror("XZ") for n in names})        # the RIGHT front leg, seen mirrored (the scoop is not symmetric)
            bad += [f"{h} (right leg, drawn stance)" for h in b.pose_hits(s, Tm, SPLAY, A0, PSI0)]
            while fwd > -6.0 and not b.pose_hits(s, T, fwd - 3.0, A0, PSI0) and not b.pose_hits(s, Tm, fwd - 3.0, A0, PSI0):
                fwd -= 3.0
            on = b.slide_check(s, names, I4, (0, 0, 1), dict(tub=s["tub"], deck=s["deck"]), steps=(2, 5, 9, 14, 20, 27))
            lo_, hi_ = np.min([b.bb(s[n])[0] for n in names], 0), np.max([b.bb(s[n])[1] for n in names], 0)
            N["nose"][tool] = (bad, fwd, on, hi_[0] - NX, hi_[1] - lo_[1], lo_[2] - FLOOR)
            log(f"NOSE TOOL {tool}, fitted, robot in the drawn stance: its parts against each other, tub, deck, basket, holsters and the front claw leg: {bad or 'clear'}; front hip free forward to theta {fwd:.0f} (3 deg steps; 45 is the drawn stance, -6 the leg's own stop); "
                f"slid down onto the rail from above: {on or 'clear'}; reaches {hi_[0] - NX:.0f} mm ahead of the nose, {hi_[1] - lo_[1]:.0f} wide, lowest point {lo_[2] - FLOOR:.1f} above the floor")
        G = b.boxed({n: s[n] for n in ("grip", "gmicro", "glead")})
        B = b.boxed({"brick": NOSE.brick_at()})
        g1 = b.hits(B, G) + b.hits(B, b.boxed({"gfinger": s["gfinger"]}))
        g2 = b.hits(b.boxed({"gfinger": s["gfinger_o"]}), G) + [f"{h} (leg)" for h in b.pose_hits(s, b.boxed({"gfinger": s["gfinger_o"]}), SPLAY, A0, PSI0)]
        g3 = b.slide_check(s, ("gmicro",), I4, (0, 0, -1), dict(grip=s["grip"]), steps=(2, 5, 9, 14, 20, 27, 35))
        g4 = b.slide_check(s, ("gfinger",), I4, (0, 0, -1), dict(grip=s["grip"], gmicro=s["gmicro"]), steps=(2, 5, 9))
        N["grip"] = (g1, g2, g3, g4, NOSE.opening(PHI_G), NOSE.opening(0.0))
        log(f"gripper_chassis: a 2x4 brick lying on the floor between the jaws (long side along X, drawn stance, jaws {NOSE.JZ0 - FLOOR:.0f} to {NOSE.JZ1 - FLOOR:.0f} mm above the floor) against body, servo, lead and the closed finger: {g1 or 'no overlap'}; "
            f"closed the jaw faces are {NOSE.opening(0.0):.1f} apart (brick 15.8); finger opened {PHI_G:.0f} deg: {NOSE.opening(PHI_G):.0f} mm between the jaw tips, against its own body, servo, lead and the front left leg: {g2 or 'clear'}; "
            f"micro servo up into the plate from below: {g3 or 'clear'}; finger with the horn up onto the shaft: {g4 or 'clear'}")
        N["sweep"] = scoop_sweep(s, hull, log)
        lip = b.bb(s["scoop"])[0][2] - FLOOR
        pad = b.bb(s["mpadc"])
        N["scoopmop"] = (lip, pad[1] - pad[0])
        log(f"scoop: lip {lip:.1f} mm above the floor in the drawn stance (on the floor with the knees {lip:.1f} mm lower); mop_chassis: pad {pad[1][0] - pad[0][0]:.0f} x {pad[1][1] - pad[0][1]:.0f} mm, its underside ON the floor line in the drawn stance (pad {NOSE.PADT:.0f} mm thick ASSUMED; the plate is rigid: the pad's pile takes up the body's bob)")
        # ------------------------------------------------------------ assembly
        asm = list(b.assembly_check(s))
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
        asm.append(("10 standoffs and second board down into the bay", b.slide_check(s, ("pillars", "board2"), I4, (0, 0, 1), dict(chassis, board=s["board"]), steps=up)))
        hips = {n: v for n, v in legs.items() if n.split()[1] in ("hip", "horn_hip")}
        asm.append(("11 deck down onto the tub and the four hip servos (brackets not yet on)", b.slide_check(s, ("deck",), I4, (0, 0, 1), dict(chassis, board2=s["board2"], pillars=s["pillars"], **hips), steps=up)))
        asm.append(("12 each holster down onto its boss", b.slide_check(s, ("holster", "holster_R"), I4, (0, 0, 1), dict(chassis, deck=s["deck"], **legs), steps=up)))
        fixed = dict(chassis, deck=s["deck"], board2=s["board2"], holster=s["holster"], holster_R=s["holster_R"], **{n: s[n] for n in PARKED_L + PARKED_R}, **legs)
        asm.append(("13 basket lowered onto the deck between the four legs (and lifted off), legs in the drawn stance, tools parked", b.slide_check(s, ("basket",), I4, (0, 0, 1), fixed, steps=up)))
        rot = []
        F = b.boxed(dict(chassis, deck=s["deck"], holster=s["holster"], basket=s["basket"]))
        for dth in (0.0, 2.0, 5.0, 9.0, 14.0, 20.0, 27.0, 35.0):
            M = Tr(XH, YH, 0) @ Rz(-dth) @ Tr(-XH, -YH, 0)
            rot += [f"{h} at {dth:.0f} deg" for h in b.hits(b.boxed({n: tf(s[n], M) for n in PARKED_L + ("mop_pl", "mpad_pl")}), F, skip=(frozenset(("duster_p", "mop_pl")), frozenset(("cloth_p", "mop_pl")), frozenset(("duster_p", "mpad_pl")), frozenset(("cloth_p", "mpad_pl"))))]
        asm.append(("14 duster, and mop_leg, turned round the hip axis into a holster (seen as turned out, to 35 deg)", rot))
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
        run("board screws, from below into the standoffs", [kit.rod((x, y, ZF0 + 2.2), (0, 0, -1)) for x, y in POSTS], dict(tub=s["tub"]))
        run("second board screws, from above (before the deck)", [kit.rod((x, y, B2Z + PCB), (0, 0, 1)) for x, y in POSTS], dict(tub=s["tub"], board2=s["board2"]))
        for tool, names in NOSE_SETS:
            run(f"rail lock screw of the {tool}, from the front", [kit.rod((NOSE.XB + 2.0, 0, NOSE.ZLOCK), (1, 0, 0), length=60.0)], {n: s[n] for n in names if n != "nlock"})
        run("gripper_chassis ear screws, from above", [kit.rod((NOSE.xp, y, NOSE.PT + 1.7), (0, 0, 1), length=40.0) for y in ((NOSE.yc0 + NOSE.yc1) / 2 - 14.0, (NOSE.yc0 + NOSE.yc1) / 2 + 14.0)], dict(grip=s["grip"], gmicro=s["gmicro"]))
        RS_ = NOSE._rs()
        run("scoop finger servo's ear screws, from above", [kit.rod(((RS_["xc0"] + RS_["xc1"]) / 2 + dx, RS_["yp"], RS_["PT"] + 1.7), (0, 0, 1), length=40.0) for dx in (-14.0, 14.0)], dict(scoop=s["scoop"], smicro=s["smicro"]))
        run("holster screws, from above (basket off; tools may stay parked; legs in the drawn stance)", [kit.rod((XB_, sy * YS, ZB1 - 1.6), (0, 0, 1), length=60.0) for sy in (1, -1)],
            dict(tub=s["tub"], deck=s["deck"], holster=s["holster"], holster_R=s["holster_R"], duster_p=s["duster_p"], mop_p=s["mop_p"], **legs))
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
    import sh_doc
    sh_doc.picture(sys.modules[__name__], s, files, info, N, spp)
    sh_doc.parts_md(sys.modules[__name__], rows, N, LOG)
