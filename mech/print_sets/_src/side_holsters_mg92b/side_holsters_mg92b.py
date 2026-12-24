"""PRINT SET side_holsters_mg92b (2026-12-24): r4_side_holsters built on the shared MG92B base (base_mg92b, imported, not edited).

WHICH COUPLING, AND WHY. The concept's quick-change foot has a spring latch that cannot release (pressing its pad drives the tooth
deeper). This set does NOT redesign that latch. It uses the base's claw legs: each front claw closes on a tool's WEDGE HANDLE, and
the tool parks in an ARC-SHAPED HOLSTER on the chassis side. Reasons: (1) the claw and its servo are already in the base, so the
coupling costs no part, spring or extra servo and nothing has to snap; (2) the holster's pocket and the tool's tongue are both
bodies of revolution about the front HIP axis, so the hip servo alone pushes the tool in and pulls it out along an exact circle,
with no alignment error to absorb (the concept needed a curved plug and a cam to get near that with knee and ankle);
(3) at 2.5 kg.cm the leg cannot afford a socket, plug and latch on every shin.

  holster  hangs from the lid on each side: flange under two M3 (one is the base's front lid screw, one new), a window frame, and
           an arc pocket low beside the tub, a magnet in its end wall. Left and right are mirror images.
  tools    two: wedge handle (LOW here, 18 mm, no horn and no lip: the claw crosses the handle sideways and the finger's root plate sweeps everything higher), a tab that the thumb pushes when the leg swings back into the holster, an arc tongue with a magnet
           in its tip, and a working end under the handle.
  TOOL SET of 2026-12-24 (owner): gripper_leg = the two front claws themselves; duster (left claw, left holster); mop_leg (right claw, right holster);
           gripper_chassis, scoop, mop_chassis on the nose rail (tool6.py, shared with the other side_holsters sets), one M3 into the nose's nut; basket on the lid.
  basket   stands alone on the base's lid inside its LIDFREE rectangle, located by a ring that drops into the lid's window.
  stance   the base's (thighs -10).

Frames, angles, joints, servo fits: see base_mg92b/README.md. Tools: toolkit.py.
Run: SHELL_TMP=<dir> uv run -q --with cadquery --with mitsuba --with numpy --with scipy --with pillow python side_holsters_mg92b.py [check | spp]"""
import sys, os, math, json, hashlib
import numpy as np
import cadquery as cq
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "base_mg92b"))
import base_mg92b as bm
import toolkit as tk
sys.path.insert(0, os.path.join(HERE, "..", "side_holsters_xl330"))
import tool6                         # the three nose tools and the picture labels, shared by the three side_holsters sets
from base_mg92b import box, rbox, zc, yc, xc, tf, Tr, Rz, hexz, boxed, hits, mv, MIRY
lc, TMP = bm.lc, bm.lc.TMP
SLUG, PRE = "side_holsters_mg92b", "shm"
OUT = os.path.abspath(os.path.join(HERE, "..", "..", SLUG))
XI, XO, YB, YW, XH, YH, XE, NX, DZ0, DZ1, M3 = bm.XI, bm.XO, bm.YB, bm.YW, bm.XH, bm.YH, bm.XE, bm.NX, bm.DZ0, bm.DZ1, bm.M3
I4 = np.eye(4)
A0, PSI0, SPLAY, FLOOR = bm.A0, bm.PSI0, bm.SPLAY, bm.FLOOR
WALK = (SPLAY, A0, PSI0, 0.0)
# ---- stow pose and the arc ----
THS = 131.0                          # hip angle with the tool seated in its holster
STOW = (THS, 8.0, 98.0)              # thigh +8, shin plumb (the ankle stops at 101)
R0 = bm.XK + bm.FEM * math.cos(math.radians(STOW[1]))     # ankle axis from the hip axis in that pose: the hip axis is at x = -R0 in the shin frame
RT0, RT1 = R0 - 15.5, R0 - 5.5       # tongue: radii from the hip axis
ZT0, ZT1 = -61.0, -48.0              #         heights in the shin frame (the finger's root plate comes down to -42.8)
PT = 44.0                            # tongue tip, degrees past the claw's centre line
PM = 23.5                            # holster mouth
WALL, ENDW = 3.3, 6.5                # holster wall round the pocket (mm); end wall (degrees, 4.4 mm at the middle radius)
RMAG, ZMAG = (RT0 + RT1) / 2, (ZT0 + ZT1) / 2
REL = tk.PHG + 13.0                  # finger opening that lets a seated tool go
BACK = 2.5                           # deg the shin leans out before the empty claw swings away
CL = lambda q: Tr(XH, YH, 0) @ Rz(q[0]) @ bm.M_shin(q[1], q[2])       # front left shin -> chassis
MS = CL(STOW)
MSR = MIRY @ MS
# ---- holster bracket, chassis frame ----
WX0, WX1 = 1.5, 35.5                 # flange and frame from .. to along the body
WY0, WY1 = YW + 7.3, YW + 10.3       # frame: 0.5 outside the lid screw bosses
FT = 2.5                             # flange thickness on the lid
SX2 = 6.0                            # the new lid screw (the other is the base's at +BX)
SY = YW + 3.3
# ---- basket ----
WT = 2.0
RIM = bm.KZ + bm.W / 2 + 8.0         # 8 mm above the knee servos' tops
BUX, BUY = bm.LIDFREE
# ---- tools ----
XC = (tk.fline(tk.ZB_H) + 0.5 + bm.XM - 0.3) / 2          # centre line of the working strip, which lies UNDER the handle (nothing trails behind the claw)
SX0, SX1 = tk.fline(tk.ZB_H) + 0.5, bm.XM - 0.3           # strip from .. to in x: between the finger's tip and the thumb's sole
SY0, SY1 = -bm.JW - 0.4, 11.0                             # and in y
ZHT = -44.0                          # handle top: the finger's root plate, which crosses the handle when the claw comes and goes, sweeps down to -42.6
CX, CY = 29.5, 12.5                  # basket corners cut off: the knee horn plates sweep 27.8 mm round each hip axis above the lid
MAGNET_G, EXTRA_FAST_G = 0.42, 4.0   # 6 x 2 N35 disc; ASSUMED mass of this set's extra screws and nuts beyond the base's 28 g
DREACH, DPT, DY0, CLT = 7.0, 3.0, -22.0, 1.5      # duster: paddle reaches this far below the sole, its thickness, its free end in y (11.6 mm beyond the claw's side), cloth thickness
MPT, MPADT, MPGAP, MPX1 = 2.5, 4.0, 0.4, 9.5      # leg mop: plate, pad (bought, ASSUMED 4 mm pressed), gap from the sole to the plate, plate's outer end (under the thumb's shoe)
CLOTH_G, MPAD_G, PADC_G = 1.5, 2.0, 5.0           # ASSUMED masses of the bought soft parts: cloth strip, leg pad, chassis pad
NOSE = tool6.Nose(NX, -2.0, bm.EZ0, 10.0, FLOOR, light=True)     # the base's nose rail (z -2 .. 20.5 with a stop under it, lock screw at z 10); floor of the drawn stance
PHI_G = 50.0                         # nose gripper: finger opening used in checks and pictures
NOSE_SETS = (("gripper_chassis", ("grip", "gfinger", "gmicro", "glead", "nlock")), ("scoop", ("scoop", "nlock")), ("mop_chassis", ("mopc", "mpadc", "nlock")))

def sector(r0, r1, z0, z1, a0, a1):
    """Part of a ring round the hip axis (shin frame of the stow pose): radii, heights, angles past the claw's centre line."""
    ring = zc(-R0, 0, r1, z0, z1).cut(zc(-R0, 0, r0, z0 - 1, z1 + 1))
    pts = [(-R0, 0.0)] + [(-R0 + 2 * r1 * math.cos(math.radians(a)), 2 * r1 * math.sin(math.radians(a))) for a in np.linspace(a0, a1, 12)]
    return ring.intersect(tk.plate(pts, z0 - 1, z1 + 1))

def magcut(ang, y0, y1):             # magnet pocket whose axis runs along the arc, in the radial face at `ang`
    return yc(-R0 + RMAG, ZMAG, tk.MAG_R + 0.1, y0, y1).rotate((-R0, 0, 0), (-R0, 0, 1), ang)

def magnet(ang, y0):
    return yc(-R0 + RMAG, ZMAG, tk.MAG_R, y0, y0 + tk.MAG_T).rotate((-R0, 0, 0), (-R0, 0, 1), ang)

# ---------------------------------------------------------------- tools (claw shin frame of the LEFT claw; the right-hand tool is mirrored)
def tool_body():
    t = tk.handle(y0=SY0, y1=12.5, tab=1, horn=False, zt=ZHT).union(box(SX0, SX1, SY0, SY1, tk.ZSTRIP, tk.ZB_H + 0.1))     # handle, tab on the +y side, strip under it
    tongue = sector(RT0, RT1, ZT0, ZT1, 5.0, PT).intersect(box(-60, 20, bm.JW + 0.4, 80, -70, -40))
    return t.union(tongue).cut(magcut(PT, -tk.MAG_T - 0.3, 0.5))

def duster():                        # LEFT claw. A paddle under the strip, across the claw, reaching DREACH below the sole and 11.6 mm past the claw's side; cloth through two slots
    z0 = -bm.TIB - DREACH
    t = tool_body().union(box(XC - DPT / 2, XC + DPT / 2, DY0, SY1, z0, tk.ZSTRIP + 0.1))
    for ya, yb in ((DY0 + 3.0, -7.5), (-4.5, SY1 - 3.0)):
        t = t.cut(box(XC - DPT, XC + DPT, ya, yb, z0 + 2.5, z0 + 5.0))
    return t

def cloth():                         # bought, soft: a strip of microfibre threaded through the slots and wrapped round the paddle's lower edge
    z0 = -bm.TIB - DREACH
    return box(XC - DPT / 2 - CLT, XC + DPT / 2 + CLT, DY0 + 1.0, SY1 - 1.0, z0 - CLT, z0 + 5.0).cut(box(XC - DPT / 2 - 0.05, XC + DPT / 2 + 0.05, DY0 - 1, SY1 + 1, z0 - 0.05, z0 + 6.0))

def mopleg():                        # RIGHT claw; drawn for the left claw, exported and placed mirrored. Pad plate UNDER the sole: the leg's push goes straight into the pad
    z1 = -bm.TIB - MPGAP
    return tool_body().union(box(SX0, SX1, SY0, SY1, z1 - MPT, tk.ZSTRIP + 0.1)).union(box(SX0, MPX1, SY0, SY1, z1 - MPT, z1))

def mpad():                          # bought, soft: microfibre pad on hook-and-loop under the plate
    z1 = -bm.TIB - MPGAP - MPT
    return box(SX0, MPX1, SY0, SY1, z1 - MPADT, z1 - 0.05)

def mags_tool():
    return magnet(PT, -tk.MAG_T - 0.3)

# ---------------------------------------------------------------- holster (left; chassis frame)
ZHB = None
def holster():
    blk = sector(RT0 - WALL, RT1 + WALL, ZT0 - WALL, ZT1 + WALL, PM, PT + 0.4 + ENDW)
    cutout = sector(RT0 - 0.3, RT1 + 0.3, ZT0 - 0.3, ZT1 + 0.3, PM - 1, PT + 0.4).union(sector(RT0 - 1.5, RT1 + 1.5, ZT0 - 1.5, ZT1 + 1.5, PM - 1, PM + 4.0))
    cutout = cutout.union(magcut(PT + 0.4, -0.1, tk.MAG_T + 0.3))
    zb, zt = (MS @ np.array([0, 0, ZT0 - WALL, 1.0]))[2], (MS @ np.array([0, 0, ZT1 + WALL, 1.0]))[2]
    h = box(WX0, WX1, SY - 2.8, WY1, DZ1, DZ1 + FT)                                       # flange on the lid's screw bosses
    h = h.union(box(WX0, WX1, WY0, WY1, zt - 2.0, DZ1 + FT)).union(box(12.0, WX1, WY0, WY1, zb, zt))   # frame down to the pocket
    h = h.cut(rbox(WX0 + 5.0, WX1 - 5.0, WY0 - 1, WY1 + 1, zt + 3.0, DZ0 - 3.5, 2.5, "|Y"))            # window: the boards' side connectors stay reachable
    h = h.union(tf(blk, MS)).cut(tf(cutout, MS))
    for x in (bm.BX, SX2):
        h = h.cut(zc(x, SY, M3, DZ1 - 1, DZ1 + FT + 1))
    return h

def mags_holster():
    return tf(magnet(PT + 0.4, 0.2), MS)

# ---------------------------------------------------------------- chassis parts
def tub():
    t = bm.tub()
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * YB, sy * YW))
        t = t.union(box(SX2 - 5.5, SX2 + 5.5, y0, y1, 11.5, DZ0))                         # wall made whole behind the new boss (the base has a connector window here)
        y0, y1 = sorted((sy * (YW - 0.5), sy * (YW + 6.8)))
        t = t.union(box(SX2 - 4.5, SX2 + 4.5, y0, y1, 12.0, DZ0))                         # boss as the base's lid screw bosses
        y0, y1 = sorted((sy * (SY - 3.35), sy * (SY + 6.0)))
        t = t.cut(zc(SX2, sy * SY, M3, 13.0, DZ0 + 1)).cut(box(SX2 - 2.9, SX2 + 2.9, y0, y1, 19.0, 21.7))      # 1.6 mm of boss beside the slot, as the base after its thin-wall pass
    return t

def deck():
    d = bm.deck()
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * (YW - 1.0), sy * (YW + 6.8)))
        d = d.union(rbox(SX2 - 4.5, SX2 + 4.5, y0, y1, DZ0, DZ1, 1.5)).cut(zc(SX2, sy * SY, M3, DZ0 - 1, DZ1 + 1))
    return d

def octagon(d, z0, z1):               # the basket's outline moved in by d
    P = [(BUX, CY), (CX, BUY), (-CX, BUY), (-BUX, CY), (-BUX, -CY), (-CX, -BUY), (CX, -BUY), (BUX, -CY)]
    n = len(P)
    lines = []
    for i in range(n):
        a_, b_ = np.array(P[i]), np.array(P[(i + 1) % n])
        t = (b_ - a_) / np.linalg.norm(b_ - a_)
        nn = np.array([-t[1], t[0]])                     # inward for a counter-clockwise outline
        lines.append((a_ + d * nn, t))
    Q = []
    for i in range(n):
        (p1, t1), (p2, t2) = lines[i - 1], lines[i]
        k = np.linalg.solve(np.column_stack([t1, -t2]), p2 - p1)
        Q.append(p1 + k[0] * t1)
    return tk.plate(Q, z0, z1)

def cavity(top=RIM):
    return octagon(WT, DZ1 + WT, top)

def basket():
    k = octagon(0.0, DZ1, RIM).cut(cavity(RIM + 1))
    k = k.union(rbox(-bm.WINX + 0.3, bm.WINX - 0.3, -bm.WINY + 0.3, bm.WINY - 0.3, DZ0, DZ1 + 0.1, 4.7).cut(rbox(-bm.WINX + 2.3, bm.WINX - 2.3, -bm.WINY + 2.3, bm.WINY - 2.3, DZ0 - 1, DZ1, 2.7)))
    z0, z1 = DZ1 + WT + 3.5, RIM - 4.5
    for x in np.arange(-20.25, 20.3, 6.75):
        k = k.cut(rbox(x - 2.2, x + 2.2, -60, 60, z0, z1, 2.0, "|Y"))
    for y in (-6.75, 0.0, 6.75):
        k = k.cut(rbox(-60, 60, y - 2.2, y + 2.2, z0, z1, 2.0, "|X"))
    return k

def hw():                            # lid and board screws (chassis frame)
    p = None
    for x, y in bm.TOPSCREWS + [(SX2, SY), (SX2, -SY)]:
        if x < 0:                    # rear: countersunk M3 x 10 as the base
            k = cq.Workplane("XY").circle(3.0).workplane(offset=-1.5).circle(1.5).loft().translate((x, y, DZ1)).union(zc(x, y, 1.5, DZ1 - 10.0, DZ1 - 1.4))
        else:                        # through a holster flange: M3 x 14 pan head
            k = zc(x, y, 2.8, DZ1 + FT, DZ1 + FT + 2.0).union(zc(x, y, 1.5, DZ1 + FT - 14.0, DZ1 + FT))
        k = k.union(hexz(x, y, 5.5, 19.15, 21.55, "x"))
        p = k if p is None else p.union(k)
    for x, y in bm.POSTS:
        p = p.union(zc(x, y, 2.4, bm.ZF0, bm.ZF0 + 1.6)).union(zc(x, y, 1.2, bm.ZF0 + 1.6, bm.ZF0 + 9.6)).union(zc(x, y, 1.2, bm.B2Z - 4.0, bm.B2Z + 1.6)).union(zc(x, y, 2.4, bm.B2Z + 1.6, bm.B2Z + 3.4))
    return p

# ---------------------------------------------------------------- everything
BODY = ("tub", "rail_nose", "deck", "board", "board2", "pillars", "hw", "basket", "holster_L", "holster_R", "mags_hol_L", "mags_hol_R")
TOOLS = (("tool_L", MS), ("cloth", MS), ("mags_L", MS), ("tool_R", MSR), ("mpad", MSR), ("mags_R", MSR))
LEFT = ("tool_L", "cloth", "mags_L")                     # duster
MOPS = ("tool_R", "mpad", "mags_R")                      # mop_leg (solids drawn for the left claw; placed with a mirroring matrix on the right)
LEGTOOLS = (("duster", LEFT, DREACH + CLT - 1.0), ("mop_leg", MOPS, MPGAP + MPT + MPADT - 1.0))      # name, solids, how far the sole is off the floor with the soft part pressed 1 mm
COL_TOOL, COL_HOL, COL_SOFT, COL_NOSE = "#7fb2e5", "#74b85a", "#f2a23a", "#e8795a"
def solids():
    s = bm.solids()
    hl, mh = holster(), mags_holster()
    s.update(tub=tub(), deck=deck(), hw=hw(), basket=basket(), holster_L=hl, holster_R=hl.mirror("XZ"), mags_hol_L=mh, mags_hol_R=mh.mirror("XZ"),
             tool_L=duster(), cloth=cloth(), mags_L=mags_tool(), tool_R=mopleg(), mpad=mpad(), mags_R=mags_tool())
    s.update(grip=NOSE.gripper(), gfinger=NOSE.gfinger(), gmicro=NOSE.gmicro(), glead=NOSE.glead(), scoop=NOSE.scoop(), mopc=NOSE.mop(), mpadc=NOSE.mop_pad(), nlock=NOSE.lock_screw())
    s["gfinger_o"] = NOSE.gopen(s["gfinger"], PHI_G)
    s["brick"] = tool6.brick()
    del s["hw_body"]
    return s

BASE_NOTE = dict(tub="open face up (as drawn)", deck="flat", coxa="platform down", link="back plate down", cshin="thumb's outer face down",
                 finger="root plate down", shin="rail up", bush="flange down", shoe="on its side (profile flat)", fpad="flat", boot="open end up")
EAR = "1.35 mm between each M2 ear hole and the servo's end face, 1.6 mm elsewhere (base, ray-measured 2026-12-24)"
BASE_THIN = dict(coxa=EAR, link=EAR, cshin=EAR, finger="1.54 mm at one slanted corner, 1.6 mm elsewhere (base, ray-measured)", shin="1.6 mm (base, ray-measured)", bush="1.6 mm (base, ray-measured)",
                 shoe="2.0 mm pad", fpad="2.0 mm thick", boot="2.0 mm wall")
def part_list(s):
    rows = []
    for n, k, mat, names, note in bm.PRINTED:
        sol = s[n].union(s["rail_shin"]) if n == "shin" else s[n].union(s["rail_nose"]) if n == "tub" else s[n]
        what = {"tub": "chassis tub with the nose rail; one more lid screw boss a side (this set)", "deck": "lid; one more screw ear a side (this set)"}.get(n, note + " (base)")
        thin = {"tub": EAR + "; this set's bosses: 1.6 mm beside each nut slot",
                "deck": "2.5 mm thick; 0.9 mm rim at each rear countersink, 1.0 mm land (base)"}.get(n, BASE_THIN.get(n, ""))
        rows.append((n, sol, k, mat, names, what, BASE_NOTE.get(n, ""), thin))
    rows += [("basket", s["basket"], 1, "nylon", ("basket",), "basket on the lid, lifts off", "rim down", "2.0 mm walls, floor and locating ring; 2.35 mm between slots"),
             ("holster_L", s["holster_L"], 2, "nylon", ("holster_L", "holster_R"), "arc holster with its lid flange", "outer face down", "2.5 mm flange; 3.0 mm frame; 1.8 mm lip at the flared mouth; 2.1 mm behind the magnet"),
             ("tool_L", s["tool_L"], 1, "nylon", ("duster_L",), "TOOL duster for the left claw: wedge handle, arc tongue, paddle with two cloth slots", "handle flat (jaw side face down)",
              "2.1 mm tab beside the thumb; 1.9 mm round the tongue's magnet; 3.0 mm paddle, 2.5 mm under its slots"),
             ("tool_R", s["tool_R"], 1, "nylon", ("mop_leg_R",), "TOOL mop_leg for the right claw: wedge handle, arc tongue, pad plate under the sole", "pad plate down", "2.5 mm pad plate; 2.1 mm tab; 1.9 mm round the tongue's magnet"),
             ("grip", s["grip"], 1, "nylon", ("gripper_chassis_body",), "TOOL gripper_chassis: rail block, neck, ear plate for a micro servo, fixed jaw, lead clip", "front face of the block down", "3.0 mm ear plate and jaw; 3.5 mm neck; 2.1 mm clip walls"),
             ("gfinger", s["gfinger"], 1, "nylon", ("gripper_chassis_finger",), "TOOL gripper_chassis: moving jaw on the micro servo's horn", "flat, horn recess up", "3.0 mm blade; 2.6 mm web under the horn recess"),
             ("scoop", s["scoop"], 1, "nylon", ("scoop",), "TOOL scoop: rail block, neck, dustpan with a blunt lip", "floor plate down", "2.0 mm floor and walls; 1.6 mm at the lip's blunt edge"),
             ("mopc", s["mopc"], 1, "nylon", ("mop_chassis",), "TOOL mop_chassis: rail block, neck, two ribs, pad plate with windows", "pad plate down", "2.5 mm pad plate; 2.4 mm ribs")]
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

OWN = tuple(frozenset(p) for p in (("tool_L", "mags_L"), ("tool_R", "mags_R"), ("tool_L", "cloth"), ("tool_R", "mpad"), ("holster_L", "mags_hol_L"),
                                   ("holster_R", "mags_hol_R"), ("hw", "pillars"), ("tub", "rail_nose"), ("grip", "glead"), ("mopc", "mpadc")))
def same(L):
    return sorted({"/".join(sorted(h.split("/"))) for h in L})

def others(s, pose=WALK):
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

def held_hits(s, body, oth, q, phi, tool=LEFT):
    """Front left claw at pose q with the left tool in its jaws: everything it and the tool touch."""
    out = bm.pose_hits(s, body, q[0], q[1], q[2], phi, others=oth)
    T = boxed({n: tf(s[n], CL(q)) for n in tool})
    for grp in bm.leg_placed(s, q[0], q[1], q[2], phi).values():
        out += hits(T, grp)
    return same(out + hits(T, body, skip=OWN) + hits(T, oth))

def drop_candidates(kr, ar):
    out = []
    for th in (10.0, 20.0, 30.0, 45.0):
        for al in np.arange(30.0, kr[1] + 0.1, 10.0):
            for ps in np.arange(ar[0], ar[1] + 0.1, 10.0):
                M = CL((th, al, ps))
                P = [M @ np.array(v + (1.0,)) for v in ((bm.XM - 4.0, 0.0, -52.0), (bm.XM - 2.0, 0.0, bm.ZTD), (bm.SOLE_X, 0.0, -bm.TIB))]
                if abs(P[0][0]) < BUX - WT - 9 and abs(P[0][1]) < BUY - WT - 9 and P[0][2] - 10.0 > RIM + 1 and min(P[1][2], P[2][2]) > RIM + 1:
                    out.append((float(P[0][2]), th, float(al), float(ps)))
    return sorted(out)

SWING = (2.0, 4.0, 6.0, 9.0, 12.0, 16.0, 20.0, 25.0, 30.0, 36.0, 42.0)      # degrees before the seat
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
    nt = placed_body(s, skip=LEFT)
    R["hip"] = bm.sweep(lambda t: bm.pose_hits(s, body, t, A0, PSI0, others=oth), SPLAY)
    R["hip_empty"] = bm.sweep(lambda t: bm.pose_hits(s, bare, t, A0, PSI0, others=oth), SPLAY)
    say("hip", R["hip"], R["hip_empty"])
    R["knee"] = bm.sweep(lambda x: bm.pose_hits(s, body, SPLAY, x, 90.0), A0)
    R["ankle"] = bm.sweep(lambda x: bm.pose_hits(s, body, SPLAY, 20.0, x, only=(("thigh", "shin"), ("thigh", "finger"), ("coxa", "shin"), ("coxa", "finger"))), 90.0, span=235)
    R["finger_stance"] = bm.sweep(lambda x: bm.pose_hits(s, body, *WALK[:3], phi=x, others=oth), 0.0, span=150)
    R["finger_stow"] = bm.sweep(lambda x: bm.pose_hits(s, nt, *STOW, phi=x, others=oth), tk.PHG, span=150)
    say("knee", R["knee"], "ankle", R["ankle"], "finger", R["finger_stance"], R["finger_stow"])
    # --- tool swap, once per leg tool (the mop_leg is run as a left-hand copy on the mirror-symmetric left side): carried from the stance to the holster,
    #     pushed in by the hip, released, claw leaves; fetching is the same backwards
    lift = [(SPLAY, A0 + f * (STOW[1] - A0), PSI0 + f * (STOW[2] - PSI0)) for f in (0.0, 0.5, 1.0)]
    cross = [(t, STOW[1], STOW[2]) for t in np.arange(SPLAY + 10.0, THS - SWING[-1], 8.0)]
    R["swap"] = {}
    for tool, names, up in LEGTOOLS:
        parked = dict(nt, **boxed({n + " (parked)": tf(s[n], MS) for n in names}))
        W = {}
        W["carry"] = {f"{q[0]:.0f}/{q[1]:.0f}": held_hits(s, nt, oth, q, tk.PHG, tool=names) for q in lift + cross}
        W["push"] = {f"{d:.0f}": held_hits(s, nt, oth, (THS - d, STOW[1], STOW[2]), tk.PHG, tool=names) for d in (0.0,) + SWING}
        W["release"] = same(bm.pose_hits(s, parked, *STOW, REL, others=oth) + bm.pose_hits(s, parked, STOW[0], STOW[1], STOW[2] - BACK, REL, others=oth))
        W["leave"] = {f"{d:.0f}": same(bm.pose_hits(s, parked, THS - d, STOW[1], STOW[2] - BACK, REL, others=oth)) for d in SWING}
        alw = math.degrees(math.asin(math.sin(math.radians(A0)) + up / bm.FEM))          # thigh angle that lifts the plumb shin by `up`
        W["alw"] = alw
        W["work"] = {f"{th:.0f}": held_hits(s, nt, oth, (th, alw, PSI0 + alw - A0), tk.PHG, tool=names) for th in (SPLAY - 20.0, SPLAY, SPLAY + 20.0)}
        W["low"] = min(float(bm.bb(tf(s[n], MS))[0][2]) for n in names) - FLOOR
        W["seat"] = sum(bm.vol(tf(s[n], MS), s["holster_L"]) for n in names)
        R["swap"][tool] = W
        say(tool, W)
    cand, R["drop"], R["drop_tried"] = drop_candidates(R["knee"], R["ankle"]), None, 0
    R["drop_n"] = len(cand)
    for z, th, al, ps in cand[:14]:
        R["drop_tried"] += 1
        if not bm.pose_hits(s, body, th, al, ps, tk.PHG, others=oth):
            R["drop"] = (th, al, ps, z)
            break
    R["way"] = []
    if R["drop"]:
        th, al, ps, _ = R["drop"]
        way = [(SPLAY, A0 + f * (al - A0), PSI0 + f * (ps - PSI0)) for f in (0.25, 0.5, 0.75, 1.0)] + [(SPLAY + f * (th - SPLAY), al, ps) for f in (0.33, 0.67)]
        R["way"] = [(q, same(bm.pose_hits(s, body, *q, tk.PHG, others=oth))) for q in way]
    say("drop", R["drop"], R["way"])
    R["nose"] = nose_checks(s, R["hip_empty"][0], say)
    json.dump(R, open(cp, "w"), default=float)
    return json.load(open(cp))

def nose_checks(s, hip_stop, say):
    """The three nose tools: fitted against the robot, the front hip's free swing beside each, sliding onto the rail, and the gripper's own moves."""
    N, up = {}, np.array([0, 0, 1.0])
    bm.use(bm.GROUPS_C)
    hull = boxed({n: s[n] for n in ("tub", "rail_nose", "deck", "basket", "holster_L", "holster_R", "hw")})
    tubd = dict(tub=s["tub"].union(s["rail_nose"]), deck=s["deck"])
    for tool, names in NOSE_SETS:
        T = boxed({n: s[n] for n in names})
        bad = same(hits(T, T, skip=OWN)) + hits(T, hull, skip=OWN, tol=0.2) + [f"{h} (front leg, drawn stance)" for h in bm.pose_hits(s, T, SPLAY, A0, PSI0)]
        fwd = SPLAY
        while fwd - 3.0 >= hip_stop and not bm.pose_hits(s, T, fwd - 3.0, A0, PSI0):
            fwd -= 3.0
        on = bm.path({n: s[n] for n in names if n != "nlock"}, tubd, up, 30)
        drv = hits(boxed(dict(driver=xc(0, NOSE.ZLOCK, 2.0, NOSE.XB + 2.1, NOSE.XB + 60.0))), boxed({n: s[n] for n in names if n != "nlock"}), tol=0.3)
        drv += [f"{h} (front leg)" for h in bm.pose_hits(s, boxed(dict(driver=xc(0, NOSE.ZLOCK, 2.0, NOSE.XB + 2.1, NOSE.XB + 60.0))), SPLAY, A0, PSI0)]
        lo = np.min([bm.bb(s[n])[0] for n in names], 0)
        hi = np.max([bm.bb(s[n])[1] for n in names], 0)
        N[tool] = dict(bad=bad, fwd=fwd, on=on, drv=drv, ahead=float(hi[0] - NX), wide=float(hi[1] - lo[1]), low=float(lo[2] - FLOOR))
        say(tool, N[tool])
    G = boxed({n: s[n] for n in ("grip", "gmicro", "glead")})
    B = boxed({"brick": NOSE.brick_at()})
    fo = boxed({"gfinger": s["gfinger_o"]})
    ym = (NOSE.yc0 + NOSE.yc1) / 2
    ears = boxed({f"driver{i}": zc(NOSE.xp, y, 1.5, NOSE.PT + 1.7, NOSE.PT + 40.0) for i, y in enumerate((ym - 14.0, ym + 14.0))})
    N["grip"] = dict(brick=hits(B, G, tol=0.2) + hits(B, boxed({"gfinger": s["gfinger"]}), tol=0.2),
                     open=hits(fo, G, skip=OWN) + hits(fo, hull) + [f"{h} (front leg)" for h in bm.pose_hits(s, fo, SPLAY, A0, PSI0)],
                     servo=bm.path(dict(gmicro=s["gmicro"]), dict(grip=s["grip"]), -up, 35), finger=bm.path(dict(gfinger=s["gfinger"]), dict(grip=s["grip"], gmicro=s["gmicro"]), -up, 9),
                     ears=hits(ears, boxed(dict(grip=s["grip"], gmicro=s["gmicro"], tub=s["tub"], deck=s["deck"])), tol=0.3),
                     tips=float(NOSE.opening(PHI_G)), shut=float(NOSE.opening(0.0)), jaw=(float(NOSE.JZ0 - FLOOR), float(NOSE.JZ1 - FLOOR)))
    pad = bm.bb(s["mpadc"])
    N["lip"], N["pad"] = float(bm.bb(s["scoop"])[0][2] - FLOOR), [float(v) for v in pad[1] - pad[0]]
    say("gripper", N["grip"], "lip", N["lip"], "pad", N["pad"])
    return N

def service_proof(s, say=print):
    oth = {k: v[0] for k, v in others(s).items()}
    bm.use(bm.GROUPS_C)
    fl = {f"FL {n}": v[0] for g in bm.leg_placed(s, *WALK).values() for n, v in g.items()}
    legs = dict(oth, **fl)
    up, fails = np.array([0, 0, 1.0]), 0
    def step(text, bad):
        nonlocal fails
        fails += bool(bad)
        say(f"    {'ok  ' if not bad else 'FAIL'} {text}" + (f": {', '.join(bad[:4])}" if bad else ""))
    tubd = s["tub"].union(s["rail_nose"])
    step("left holster slides 30 mm sideways off the lid's edge (its pocket sits under the tub's screw boss; robot standing, basket on)",
         bm.path(dict(holster_L=s["holster_L"], mags_hol_L=s["mags_hol_L"]), dict(tub=tubd, deck=s["deck"], basket=s["basket"], **legs), np.array([0, 1.0, 0]), 30))
    drv = zc(bm.BX, SY, 2.0, DZ1 + FT + 2.1, DZ1 + 60).union(zc(SX2, SY, 2.0, DZ1 + FT + 2.1, DZ1 + 60))
    step("  driver reaches both flange screws from above", hits(boxed(dict(driver=drv)), boxed(dict(basket=s["basket"], holster_L=s["holster_L"], **legs)), tol=0.3))
    step("basket lifts 30 mm straight up off the lid", bm.path(dict(basket=s["basket"]), dict(tub=tubd, deck=s["deck"], board2=s["board2"], hw=s["hw"], holster_L=s["holster_L"], holster_R=s["holster_R"], **legs), up, 30))
    return fails

if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 0
    s = solids()
    files, info, PTS = bm.meshes(s, pre=PRE)
    rows = part_list(s)
    g = grams(rows)
    prints = sum(g.values())
    n_mag = 4
    nose_g = {"gripper_chassis": g["grip"] + g["gfinger"] + bm.SERVO_G + 2.0, "scoop": g["scoop"] + 1.0, "mop_chassis": g["mopc"] + PADC_G + 1.0}     # ready to fit: + servo, screws and nuts, pad
    heavy = max(nose_g, key=nose_g.get)
    prints_on = prints - g["grip"] - g["gfinger"] - g["scoop"] - g["mopc"]                # the nose tools alternate: only the heaviest one is counted
    tot = prints_on + nose_g[heavy] + 14 * bm.SERVO_G + bm.BOARDS_G + bm.FAST_G + EXTRA_FAST_G + n_mag * MAGNET_G + CLOTH_G + MPAD_G
    bm.ROBOT_KG = tot / 1000.0
    ml = cavity().val().Volume() / 1000.0
    bricks = int(ml * 0.45 / 5.73)
    a = math.radians(SPLAY)
    reach = bm.XA0 + bm.SOLE_X
    fx, fy = XH + reach * math.cos(a), YH + reach * math.sin(a)
    P0 = Tr(0, 0, -FLOOR)
    def robot_items(fl=WALK, tools=TOOLS, body=BODY, held=None, fr=WALK, held_r=None):
        it = [(n, P0) for n in body] + [(n, P0 @ M) for n, M in tools]
        it += bm.leg_items(P0, fl, bm.GROUPS_C) + bm.leg_items(P0 @ MIRY, fr, bm.GROUPS_C)
        if held:
            it += [(n, P0 @ CL(fl)) for n in held]
        if held_r:
            it += [(n, P0 @ MIRY @ CL(fr)) for n in held_r]
        return it + bm.leg_items(P0 @ np.diag([-1.0, 1.0, 1.0, 1.0]), WALK[:3], bm.GROUPS_S) + bm.leg_items(P0 @ np.diag([-1.0, -1.0, 1.0, 1.0]), WALK[:3], bm.GROUPS_S)
    lo, hi = bm.extent(PTS, robot_items(body=BODY + dict(NOSE_SETS)[heavy]))
    tq, atq, cap = bm.torque(), bm.ankle_torque(), bm.carry_kg()
    spare = 1000 * cap - tot
    lever = abs(bm.foot_xz(A0, PSI0, bm.SOLE_X)[0] - bm.XK) / 10.0                        # cm, knee axis to the sole
    xn = NOSE.xp + 15.0                                                                   # about where the heaviest nose tool's mass sits ahead of the centre
    front = nose_g[heavy] / 1000.0 * xn / (2 * fx)                                        # kg moved onto the ONE front foot of a trot pair by that overhang
    tqf = tq + front * lever
    full = tot + bricks * 2.3
    tqff = bm.torque(kg=full / 1000.0) + front * lever
    hb = s["holster_L"].val().BoundingBox()
    L = []
    def say(t=""):
        print(t, flush=True)
        L.append(t)
    say(f"servo: MG92B, 14 (12 leg + 2 claw) + 1 in the gripper_chassis when that tool is fitted, all PWM; stall {bm.STALL} kg.cm used (ASSUMED in the base)")
    say(f"stance: the base's, thighs {A0:.0f}, shins plumb; feet {2 * fx:.0f} x {2 * fy:.0f} mm")
    say(f"overall standing: {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2]:.0f} mm (leg tools stowed, {heavy} on the nose); belly: {bm.ZF0 - FLOOR:.1f} mm under the pan, {hb.zmin - FLOOR:.1f} under the holsters; lid {DZ1 - FLOOR:.1f}; basket rim {RIM - FLOOR:.1f}; "
        f"width over the holsters {2 * hb.ymax:.0f} mm")
    say(f"basket: inside {2 * (BUX - WT):.0f} x {2 * (BUY - WT):.0f} x {RIM - DZ1 - WT:.1f} mm with the four corners cut off for the knee horns, {ml:.0f} ml, {bricks} LEGO 2x4 loose (volume x 0.45 / 5.73 ml) = {bricks * 2.3:.0f} g; emptied by lifting it off by hand; rim {RIM - FLOOR:.1f} mm above the floor")
    say(f"holster: arc pocket {RT1 - RT0 + 0.6:.1f} x {ZT1 - ZT0 + 0.6:.1f} mm in section at {RT0:.1f} to {RT1:.1f} mm from the front hip axis; the tongue goes in over {PT - PM:.1f} deg = {math.radians(PT - PM) * RMAG:.1f} mm of arc; "
        f"0.3 mm clear all round, 1.2 mm flare at the mouth; tool seated with the hip at theta {THS:.0f}")
    say(f"leg tools: duster in the left holster (left claw), mop_leg in the right holster (right claw); gripper_leg = the two front claws themselves. The duster's paddle reaches {DREACH:.0f} mm below the sole and {-DY0 - bm.JW:.0f} mm past the claw's side; "
        f"the mop_leg's pad plate lies {MPGAP} mm under the sole, pad {MPX1 - SX0:.0f} x {SY1 - SY0:.0f} mm")
    say("nose tools ready to fit (printed + servo, screws, pad): " + ", ".join(f"{k} {v:.0f} g" for k, v in nose_g.items()) + f"; duster {g['tool_L'] + CLOTH_G + MAGNET_G:.0f} g with cloth and magnet, mop_leg {g['tool_R'] + MPAD_G + MAGNET_G:.0f} g with pad and magnet")
    for n, sol, k, mat, names, what, orient, thin in rows:
        b = sol.val().BoundingBox()
        say(f"    {', '.join(names):28s} x{k:<2d} {mat:5s} {g[n] / k:5.1f} g each  {b.xlen:.0f} x {b.ylen:.0f} x {b.zlen:.0f} mm")
    say(f"mass: {tot:.0f} g estimated with the HEAVIEST tool load (duster and mop_leg on board, {heavy} on the nose) = prints {prints_on:.0f} (solid, without the nose tools) + {heavy} {nose_g[heavy]:.0f} + 14 servos {14 * bm.SERVO_G:.0f} "
        f"+ boards {bm.BOARDS_G:.0f} (ASSUMED) + fasteners {bm.FAST_G + EXTRA_FAST_G:.0f} (ASSUMED) + {n_mag} magnets {n_mag * MAGNET_G:.0f} + cloth and leg pad {CLOTH_G + MPAD_G:.1f} (ASSUMED); no battery, empty basket; {full:.0f} g with {bricks} bricks")
    say(f"knee torque: {tq:.2f} kg.cm standing in a trot at {tot:.0f} g = {100 * tq / bm.STALL:.0f} % of the {bm.STALL} kg.cm stall; a FRONT knee with the {heavy}'s overhang counted ({xn:.0f} mm ahead of the centre puts {1000 * front:.0f} g more on the front foot of a trot pair): "
        f"{tqf:.2f} kg.cm = {100 * tqf / bm.STALL:.0f} %; the same with the basket full: {tqff:.2f} kg.cm = {100 * tqff / bm.STALL:.0f} %. Ankle torque: {atq:.2f} kg.cm = {100 * atq / bm.STALL:.0f} %; hip: no standing load")
    say(f"load: half of stall at the knee is reached at {1000 * cap:.0f} g total, so with these tools on the robot can honestly carry {spare:.0f} g more (basket contents + battery), {spare - 1000 * front * 2:.0f} g counting the nose tool's overhang on a front knee; a full basket of bricks is {bricks * 2.3:.0f} g")
    body = placed_body(s)
    bad = same(hits(body, body, skip=OWN))
    for kind, G, S in (("claw leg", bm.GROUPS_C, I4), ("stock leg", bm.GROUPS_S, np.diag([-1.0, -1.0, 1.0, 1.0])), ("stock leg, left", bm.GROUPS_S, np.diag([-1.0, 1.0, 1.0, 1.0]))):
        bm.use(G)
        g0 = bm.leg_placed(s, *WALK[:3], S=S)
        fl = {n: v for grp in g0.values() for n, v in grp.items()}
        bad += [f"{kind}: {h}" for h in (same(hits(fl, fl)) if "left" not in kind else []) + hits(fl, body)]
    bm.use(bm.GROUPS_C)
    say(f"clashes standing (every pair inside a claw leg and a stock leg with servos, horns, screws, bushes, leads; legs against tub, lid, boards, basket, holsters, stowed tools, screws; body parts pair by pair): {bad if bad else 'none'}")
    say("assembly, front left leg on this set's tub and lid (the base's proof, solids moved in 1 mm steps):")
    nf = bm.assembly_proof(s, say=say)
    say("assembly, this set's parts:")
    nf += service_proof(s, say=say)
    say(f"assembly: {'all steps clear' if not nf else f'{nf} step(s) FAILED'}")
    cut = lambda p: open(p).read().split('if __name__ == "__main__":')[0]
    key = hashlib.md5((cut(os.path.abspath(__file__)) + cut(tk.__file__) + cut(bm.__file__) + cut(tool6.__file__)).encode()).hexdigest()
    R = analysis(s, key)
    st = lambda v: ", ".join(v) or "nothing"
    h0, h1, hs0, hs1 = R["hip"]
    e0, e1, es0, es1 = R["hip_empty"]
    k0, k1, ks0, ks1 = R["knee"]
    j0, j1, js0, js1 = R["ankle"]
    fst, fd = R["finger_stance"], R["finger_stow"]
    gap = lambda ph: (bm.XM - bm.PX) * (1 - math.cos(math.radians(ph))) + 30.0 * math.sin(math.radians(ph))
    say(f"hip swing (front claw leg at the stance, neighbours standing): theta {h0:+.0f} to {h1:+.0f} with both tools stowed ({SPLAY - h0:.0f} forward, {h1 - SPLAY:.0f} back of the stance); {e0:+.0f} to {e1:+.0f} with the holsters empty. Stops: {st(hs0)} | {st(hs1)}; empty: {st(es0)} | {st(es1)}")
    say(f"knee range: alpha {k0:+.0f} to {k1:+.0f} (shin square to the thigh). Stops: {st(ks0)} | {st(ks1)}")
    say(f"ankle range: psi {j0:+.0f} to {j1:+.0f} against thigh and hip bracket (thigh at +20). Stops: {st(js0)} | {st(js1)}")
    say(f"finger at the stance, every pair: phi {fst[0]:+.0f} to {fst[1]:+.0f} (stop: {st(fst[3])}), so a standing claw takes things up to {gap(fst[1]):.0f} mm across at the pads' middle; a handle is held at phi {tk.PHG:.0f}; "
        f"in the stow pose with the tool: {fd[0]:+.0f} to {fd[1]:+.0f} (stops: {st(fd[2])} | {st(fd[3])})")
    say(f"tool swap: by the robot itself, hip only for the push. Stow pose theta {THS:.0f}, alpha {STOW[1]:.0f}, psi {STOW[2]:.0f}; inside the hip range with the holster empty: {'yes' if e1 >= THS else 'NO (stance-height sweep stops at %.0f; the stow pose itself is checked below)' % e1}")
    say(f"    insertion: the path is a rotation about the hip axis and pocket and tongue are bodies of revolution about it, so the alignment error is 0 by construction; what is left is the servo's own accuracy against the 0.3 mm fit and 1.2 mm flare (NOT checked)")
    allh = lambda d: sorted({h for v in d.values() for h in v})
    park_ok = True
    for tool, names, up in LEGTOOLS:
        W = R["swap"][tool]
        ch, ph, lh, wh = allh(W["carry"]), allh(W["push"]), allh(W["leave"]), allh(W["work"])
        park_ok &= not (ch or ph or lh or W["release"])
        say(f"    PARKING CHECK, {tool}{' (run as a left-hand copy on the mirror-image left side)' if tool == 'mop_leg' else ''}: in the claw, lifted at the stance and carried round ({len(W['carry'])} poses): {ch or 'clear'}; "
            f"pushed in, {len(W['push'])} poses over the last {SWING[-1]:.0f} deg: {ph or 'clear'}; seated tool against its holster: {W['seat']:.2f} mm3; finger opened to {REL:.0f} at the seat, and with the shin leant out {BACK} deg: {W['release'] or 'clear'}; "
            f"empty claw swinging forward {SWING[0]:.0f} to {SWING[-1]:.0f} deg past the parked tool: {lh or 'clear'}. Parked, its lowest point is {W['low']:.1f} mm above the floor")
        say(f"    working stance with the {tool} (soft part pressed 1 mm on the floor: sole {up:.1f} mm up, shin plumb, thigh {W['alw']:.1f}, hip {SPLAY - 20:.0f} to {SPLAY + 20:.0f}): {wh or 'clear'}")
    say(f"    NOT checked: balance on three feet while a front leg is at the holster or dusting, magnet force (ASSUMED enough for a {max(g['tool_L'], g['tool_R']) + 2:.0f} g tool), grip friction against the magnet when fetching")
    NC = R["nose"]
    for tool, names in NOSE_SETS:
        n = NC[tool]
        say(f"NOSE TOOL {tool}, fitted, drawn stance: its parts against each other, tub, rail, lid, basket, holsters, screws and the front claw leg: {n['bad'] or 'clear'}; front hip free forward to theta {n['fwd']:.0f} (3 deg steps; {SPLAY:.0f} is the stance, {e0:.0f} the stop without a tool); "
            f"slid down onto the rail from 30 mm above: {n['on'] or 'clear'}; driver on the M3 lock screw from the front: {n['drv'] or 'clear'}; reaches {n['ahead']:.0f} mm ahead of the nose, {n['wide']:.0f} wide, lowest point {n['low']:.1f} above the floor")
    G = NC["grip"]
    say(f"gripper_chassis: a 2x4 brick lying on the floor between the jaws (long side along X, drawn stance, belly {bm.ZF0 - FLOOR:.1f} mm; jaws {G['jaw'][0]:.0f} to {G['jaw'][1]:.0f} mm above the floor) against body, servo, lead and the closed finger: {G['brick'] or 'no overlap'}; "
        f"closed the jaw faces are {G['shut']:.1f} apart (brick 15.8); finger opened {PHI_G:.0f} deg: {G['tips']:.0f} mm between the jaw tips, against its own body, servo, lead, the chassis and the front left leg: {G['open'] or 'clear'}; "
        f"micro servo up into the ear plate from below: {G['servo'] or 'clear'}; finger with the horn up onto the shaft: {G['finger'] or 'clear'}; driver on the two ear screws from above: {G['ears'] or 'clear'}")
    say(f"scoop: lip {NC['lip']:.1f} mm above the floor in the drawn stance; mop_chassis: pad {NC['pad'][0]:.0f} x {NC['pad'][1]:.0f} mm, underside on the floor line in the drawn stance (pad {NOSE.PADT:.0f} mm ASSUMED; the plate is rigid)")
    nose_ok = not any(NC[tl][k] for tl, _ in NOSE_SETS for k in ("bad", "on", "drv")) and not any(G[k] for k in ("brick", "open", "servo", "finger", "ears"))
    say(f"TOOLS: parking {'clear' if park_ok else 'NOT CLEAR'}; nose tools {'clear' if nose_ok else 'NOT CLEAR'}")
    if R["drop"]:
        th, al, ps, z = R["drop"]
        wh = sorted({h for _, v in R["way"] for h in v})
        say(f"pick to basket: drop pose theta {th:.0f}, alpha {al:.0f}, psi {ps:.0f} holds the pinch point {z - RIM:.0f} mm above the rim, clear ({R['drop_n']} candidate poses, {R['drop_tried']} tried); "
            f"6 poses between the stance and it in joint space: {wh or 'clear'}. Balance and body shift NOT checked")
    else:
        say(f"pick to basket: NO clear drop pose over the basket found ({R['drop_n']} candidates inside the joint ranges, {R['drop_tried']} tried with solids)")
    if "check" in sys.argv:
        raise SystemExit
    for f in os.listdir(OUT) if os.path.isdir(OUT) else ():
        if f.endswith(".step"):
            os.remove(os.path.join(OUT, f))
    res = export_all(rows, OUT)
    small = [f"{fn} {d[0]:.1f} x {d[1]:.1f} x {d[2]:.1f}" for fn, ok, ns, v, d in res if d[0] < 2.0 or d[2] < 10.0]
    say(f"STEP: {len(res)} files, {'all valid single solids' if all(r[1] for r in res) else 'SOME BAD: ' + str([r[0] for r in res if not r[1]])}; smaller than 2 x 2 x 10 mm: {small or 'none'}")
    import parts_md, picture
    COL = dict(bm.COLOURS, basket="#efebe2", holster_L=COL_HOL, holster_R=COL_HOL, tool_L=COL_TOOL, tool_R=COL_TOOL, cloth=COL_SOFT, mpad=COL_SOFT, mpadc=COL_SOFT, grip=COL_NOSE, scoop=COL_NOSE, mopc=COL_NOSE,
               gfinger="#e9e4d8", gfinger_o="#e9e4d8", gmicro="#2f5fc0", glead="#c8372d", nlock=bm.STEEL, brick="#c62828", hw=bm.STEEL, mags_hol_L="#b9bcc2", mags_hol_R="#b9bcc2", mags_L="#b9bcc2", mags_R="#b9bcc2")
    LEGEND = [("tub", COL["tub"]), ("lid", COL["deck"]), ("basket", COL["basket"]), ("holsters", COL_HOL), ("leg tools", COL_TOOL), ("nose tools", COL_NOSE), ("microfibre (bought)", COL_SOFT), ("hip bracket", COL["coxa"]), ("thigh", COL["link"]),
              ("shin / claw", COL["shin"]), ("finger", COL["finger"]), ("bush, rails", "#f2c230"), ("servos", "#2f5fc0"), ("leads", "#c8372d"), ("TPU", "#141416")]
    ok = lambda x: "clear" if not x else f"**NOT CLEAR: {x}**"
    SW = R["swap"]
    swp = lambda tool: ok(allh(SW[tool]["carry"]) + allh(SW[tool]["push"]) + SW[tool]["release"] + allh(SW[tool]["leave"]))
    INTRO = (f"`r4_side_holsters` redrawn for the MG92B / MG90S micro servo on the shared base `_src/base_mg92b` (stacked-knee chassis, claw legs in front, stock legs behind). "
             f"The concept's spring latch cannot release, so this set has no latch: each front claw closes on a tool's wedge handle and parks it in an arc-shaped holster on its own side of the chassis, "
             f"pushed in and pulled out by the hip servo alone. A {ml:.0f} ml basket stands on the lid. Tool set as the owner fixed it on 2026-12-24: gripper (leg and chassis), scoop, basket, duster, mop (leg and chassis); "
             f"the magnet wand and the wiper are removed. Generated by `_src/{SLUG}/{SLUG}.py` (nose tools and picture labels: `_src/side_holsters_xl330/tool6.py`); every number below was printed by that script. CAD only: nothing has been printed or fitted.")
    DOC = ["## Tools", "", "| Tool | Files | Where it mounts | How it is fitted | Self-swapped | Checked with solids |", "|---|---|---|---|---|---|",
           f"| gripper_leg | `cshin_L/_R`, `finger_L/_R`, `tpu_shoe`, `tpu_fpad` | both FRONT legs are the base's claw legs: thumb with sole + one finger on an MG92B in the shin | part of the leg (base assembly steps 10-11) | not a swapped tool: always on | finger {fst[0]:+.0f} to {fst[1]:+.0f} deg at the stance, takes things up to {gap(fst[1]):.0f} mm across; one drop pose over the basket |",
           f"| gripper_chassis | `gripper_chassis_body`, `gripper_chassis_finger` + 1 MG92B | nose rail | slid down over the rail onto its stop, 1 x M3 x 14 from the front into the nose's nut. Servo up into the ear plate from below, 2 x M2 x 8 from above + nuts under the ears; finger on the servo's horn, centre screw from below. Horn side ONLY, no second pivot | no (by hand, one screw) | "
           f"brick on the floor between the jaws: {ok(G['brick'])}; opened {PHI_G:.0f} deg = {G['tips']:.0f} mm between the tips: {ok(G['open'])}; fitted: {ok(NC['gripper_chassis']['bad'])}; servo in: {ok(G['servo'])}; finger on: {ok(G['finger'])} |",
           f"| scoop | `scoop` | nose rail | as above, 1 x M3 x 14 | no (by hand) | fitted: {ok(NC['scoop']['bad'])}; lip {NC['lip']:.1f} mm above the floor in the drawn stance |",
           f"| basket | `basket` | on the lid, ring in the lid's window | stands loose, lifts off | - | lifts 30 mm straight up (assembly) |",
           f"| duster | `duster_L` + a strip of microfibre cloth about 30 x 60 mm (bought) | LEFT claw, wedge handle; parks in the left holster | cloth threaded through the paddle's two slots and wrapped round its lower edge; the paddle reaches {DREACH:.0f} mm below the sole and {-DY0 - bm.JW:.0f} mm past the claw's side | YES: {swp('duster')} | working stance: {ok(allh(SW['duster']['work']))}; parked {SW['duster']['low']:.1f} mm above the floor |",
           f"| mop_leg | `mop_leg_R` + a hook-and-loop microfibre pad {MPX1 - SX0:.0f} x {SY1 - SY0:.0f} mm (bought) | RIGHT claw, wedge handle; parks in the right holster | pad plate lies {MPGAP} mm under the claw's sole, so the leg presses the pad directly | YES: {swp('mop_leg')} (run as a left-hand copy on the mirror-image left side) | working stance: {ok(allh(SW['mop_leg']['work']))}; parked {SW['mop_leg']['low']:.1f} mm above the floor |",
           f"| mop_chassis | `mop_chassis` + a hook-and-loop microfibre pad {NC['pad'][0]:.0f} x {NC['pad'][1]:.0f} mm (bought) | nose rail | as the gripper_chassis, 1 x M3 x 14 | no (by hand) | fitted: {ok(NC['mop_chassis']['bad'])}; pad underside on the floor line in the drawn stance |", "",
           f"Nose tools alternate on the one rail: {', '.join(f'{k} {v:.0f} g ready to fit' for k, v in nose_g.items())}. With one fitted the front hips are free forward to theta "
           f"{NC['gripper_chassis']['fwd']:.0f} (gripper_chassis), {NC['scoop']['fwd']:.0f} (scoop), {NC['mop_chassis']['fwd']:.0f} (mop_chassis) instead of {e0:.0f}: the foot must stay beside the tool.",
           f"The gripper_chassis works in the DRAWN standing stance (belly {bm.ZF0 - FLOOR:.1f} mm): its jaws are {G['jaw'][0]:.0f} to {G['jaw'][1]:.0f} mm above the floor, a 2x4 brick is 9.6 mm high. "
           "Its lead: out of the servo's far end, through the clip beside the rail block and up over the nose (clip and keep-out drawn); from there to the board it is NOT drawn, and the base has no lid hole for it: it must run over the lid's front edge into a side window. It needs a 15th PWM channel.",
           "The chassis tools cannot be self-swapped: each is locked by a screw. The two leg tools are; the claws themselves are the leg gripper, so nothing has to be fetched to grip. A claw that holds the duster cannot stand; a claw on the mop_leg stands on its pad plate.", "",
           "## Bought parts and fasteners", "",
           "| Item | Qty | Where |", "|---|---|---|",
           "| MG92B / MG90S servo with its single-arm horn and horn screw | 15 | 12 leg joints, 2 claws, 1 gripper_chassis |",
           "| M2 x 12 pan head + M2 nut | 28 + 28 | two per leg and claw servo through its ears into nut slots |",
           "| M2 x 8 pan head + M2 nut | 2 + 2 | gripper_chassis servo ears, from above, loose nut under each ear |",
           "| M2.5 x 8 screw | 1 | gripper_chassis finger onto the servo's shaft through the horn (ASSUMED thread; the servo's own screw is too short by the 2.6 mm web) |",
           "| M3 x 8 pan head + M3 nut | 12 + 12 | one per joint: the bush opposite the horn |",
           "| M3 x 14 pan head + M3 nut | 4 + 4 | holster flanges through the lid into the tub's bosses (two a side) |",
           "| M3 x 14 pan head + M3 nut | 1 + 1 | nose rail lock, shared by the three nose tools (nut in the nose's slot, from above) |",
           "| M3 x 10 countersunk + M3 nut | 2 + 2 | rear lid screws, as the base |",
           "| M2.5 x 22 standoff, M2.5 x 6 and x 10 screws | 4 + 4 + 4 | board stack, as the base |",
           "| 6 x 2 mm disc magnet (N35 or stronger), glued | 4 | 1 in each holster's end wall, 1 in each leg tool's tongue tip; mind the polarity of each pair |",
           "| Microfibre cloth strip, about 30 x 60 mm | 1 | duster |",
           f"| Microfibre pad with self-adhesive hook-and-loop | 2 | mop_leg ({MPX1 - SX0:.0f} x {SY1 - SY0:.0f} mm, about {MPADT:.0f} mm thick), mop_chassis ({NC['pad'][0]:.0f} x {NC['pad'][1]:.0f} mm, about {NOSE.PADT:.0f} mm thick): cut from a mop refill |",
           "", "Servo count: 15 x MG92B with the gripper_chassis fitted, 14 without (all PWM, one 3-wire lead each). No other servo type. No screw threads into a printed part.", "",
           "## Assembly order", "",
           "1. Legs, hips, boards and lid as the base (`_src/base_mg92b/README.md`, steps 1-13); this script re-ran the base's solid-by-solid proof on this set's tub and lid. Leave out the two FRONT lid screws.",
           "2. M3 nuts into the tub's four front side slots (two existing, two new), from outside.",
           "3. Each holster slides onto the lid's edge from the side (its pocket passes under the tub's screw boss), flange on the two bosses; two M3 x 14 from above. Glue a magnet into its end wall first.",
           "4. Basket onto the lid (its ring drops into the lid's window). Glue the tools' tongue magnets. Thread the cloth strip through the duster's slots; stick the pad under the mop_leg. Push each tool's tongue into its holster (duster left, mop_leg right).",
           "5. Gripper_chassis, on the bench: micro servo up into the ear plate from below (lead first), 2 x M2 x 8 from above with a nut under each ear; horn into the finger's recess, finger up onto the shaft, centre screw from below; press the lead into the clip.",
           "6. A nose tool: M3 nut into the nose's slot from above (once), tool down over the rail until it sits on the rail's stop, 1 x M3 x 14 from the front.",
           "7. Teach the stow pose: hip at the seat angle with the tool pushed home by hand, then store that angle.",
           "", "## Headline numbers", ""] + [f"- {t.strip()}" for t in L if t.split(":")[0].strip() in ("overall standing", "mass", "basket", "knee torque", "load", "hip swing (front claw leg at the stance, neighbours standing)", "knee range", "tool swap", "holster")] + [
           "", "## Assumed", "",
           "- Everything the base assumes: horn arm height above the case (7 mm), lead exit at the shaft end, 2.5 kg.cm stall, boards 60 g, fasteners 28 g (+4 g for this set).",
           "- The tools have a low handle with no horn and no lip (the finger's root plate must cross above it): a held tool is kept only by the two rubber pads on its 20 degree wedge (friction), with nothing positive against a pull down or a push up. Dusting and mopping push UP on the tool: the mop_leg's plate bears on the sole, the duster relies on the grip.",
           "- 6 x 2 magnets about 0.5 mm apart hold a stowed tool against the claw letting go and against walking: force not calculated. The claw's grip (0.63 kgf at stall in the base) pulls it out.",
           f"- Soft parts: cloth {CLOTH_G} g, leg pad {MPAD_G} g, chassis pad {PADC_G} g; pad thickness {MPADT:.0f} mm (leg) and {NOSE.PADT:.0f} mm (chassis) when pressed. The mop_chassis plate is rigid: a thicker or thinner pad changes how hard it presses.",
           "- The gripper_chassis servo's horn fits a 1.8 mm deep, 5.2 mm wide recess; its shaft screw; a free PWM channel on the board for it.",
           "- Print masses are solid volume at 1.01 g/cm3 (nylon) and 1.21 (TPU).",
           "", "## Checked by the script", "",
           "- Every STEP file re-imported: valid, one solid, volume > 0, at least 2 x 2 x 10 mm.",
           "- No two solids overlap standing (legs with servos, horns, screws, nuts, bushes, leads; tub, lid, boards, basket, both holsters, both stowed tools with their soft parts, magnets, screws).",
           "- The base's assembly proof for a leg, on this set's tub and lid; holster and basket removal; driver access to the flange screws.",
           "- Hip, knee, ankle and finger ranges of a front claw leg against this set's body with the other three legs standing.",
           "- PARKING CHECK for the duster and for the mop_leg with solids: tool lifted and carried round, pushed into the holster, finger opened, empty claw swinging away past the parked tool; each tool held in its working stance.",
           "- Each nose tool fitted against chassis and front leg, slid onto the rail, driver on its lock screw; the gripper_chassis on a brick, opened, its servo and finger going in, its ear screws.",
           "- One drop pose over the basket and six poses on the way to it.",
           "", "## Not checked", "",
           "- Balance on three feet while a front leg is at the holster, dusting or over the basket, and the body shift it needs. Nothing about walking.",
           "- Strength of any part, in particular the 3.5 mm necks of the nose tools, the nose gripper's finger on the horn alone and the duster's 3 mm paddle. Grip force and friction of the hard nylon jaws on a brick.",
           "- Wall thickness of this set's own parts was not measured by a tool (the thinnest sections in the table are the designed ones); the base parts were ray-measured by the base's own thin-wall pass.",
           "- How well the scoop's lip follows the floor while walking (rigid), and whether the rigid mop_chassis plate lifts the front feet on an uneven floor.",
           "- The free loops of the servo leads across the joints; the nose gripper's lead beyond its clip. No battery is drawn or counted.",
           "- The rear (stock) legs' ranges against the holsters; they were only checked standing. The front RIGHT leg is taken as the mirror image of the left.",
           "- Fetching a tool is the stowing path backwards and was not run separately."]
    parts_md.write(os.path.join(OUT, "PARTS.md"), rows, res, g, L, dict(SLUG=SLUG, INTRO=INTRO, DOC=DOC))
    if spp:
        title = "Side holsters, MG92B: gripper (leg + chassis), scoop, basket, duster, mop (leg + chassis)"
        sub = [f"Standing {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2]:.0f} mm, {tot:.0f} g with the heaviest tools on, no battery. Basket {ml:.0f} ml = {bricks} loose 2x4 bricks. Front knee {100 * tqf / bm.STALL:.0f} % of stall in a trot; {spare:.0f} g to spare at half of stall.",
               f"{len(res)} STEP files. Nose rail takes gripper_chassis, scoop or mop_chassis (one at a time, one M3). The claws park duster and mop_leg in the side holsters by themselves. CAD only."]
        wq = lambda tool: (SPLAY - 5.0, SW[tool]["alw"], PSI0 + SW[tool]["alw"] - A0, tk.PHG)
        LAYLAB = dict(tool_L=("duster", (0, -70)), tool_R=("mop_leg", (0, 75)), grip=("gripper_chassis (body, finger)", (0, -75)), scoop=("scoop", (0, 80)), mopc=("mop_chassis", (0, -75)), basket=("basket", (0, 80)),
                      cshin=("gripper_leg (claw shin, finger)", (0, -75)), holster_L=("holsters", (0, 75)))
        picture.render(os.path.join(OUT, "assembly.png"), s, rows, robot_items, spp,
                       dict(bm=bm, COL=COL, PRE=PRE, LEGEND=LEGEND, NOSE=NOSE, FLOOR=FLOOR, CL=CL, MIRY=MIRY, MS=MS, BODY=BODY, TOOLS=TOOLS, NOSE_SETS=NOSE_SETS, WALK=WALK, LEFT=LEFT, MOPS=MOPS,
                            QD=wq("duster"), QM=wq("mop_leg"), QP=(THS - 12.0, STOW[1], STOW[2], tk.PHG), LAYLAB=LAYLAB), title, sub)
        print("assembly.png written")
