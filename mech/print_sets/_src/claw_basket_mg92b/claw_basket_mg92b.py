"""Printable set "claw_basket_mg92b" (2026-12-24): the r4_claw_basket concept on the shared MG92B base.
The base (../base_mg92b, imported, not changed) gives the chassis, the two claw legs, the two stock legs and their checks.
This script adds, resized for the small robot:
  basket   lift-off, one piece, on the lid inside the rectangle no knee cradle sweeps; a spigot under its floor drops
           into the lid's window and locates it, gravity holds it. No screw.
  handle   folding bail on two M3 pivots (button head from outside, nyloc nut in a hex pocket of the handle's eye).
  tools    the six starting tools of 2026-12-24 (BRIEF_PRINT.md, "TOOL SET CHANGE"), drawn by tools6.py (the same file
           as in the xl330 and lx16a claw_basket sets, sized here by CFG):
             gripper_leg      the two claw front legs (the base's)
             gripper_chassis  nose rail: body + moving jaw, one more MG92B-size servo hanging shaft down
             scoop            nose rail            basket   as above
             mop_chassis      nose rail: pad plate
             duster, mop_leg  the two rear shin rails
           Nose tools share the nose rail one at a time. One M3 x 12 each into the nut already in the base's rail.
           TOOLS ARE SWAPPED BY HAND ONLY. The old tools (blade, lip, pod, hook, magnet foot) are gone.
Frames: the base's (chassis X forward, Y left, z from the underside of the hip servos; shin frame for shin tools).

Run: SHELL_TMP=<dir> uv run -q --with cadquery --with mitsuba --with numpy --with scipy --with pillow python claw_basket_mg92b.py [check | spp [pic]]
  check -> numbers, all checks, STEP files, PARTS.md;  a number -> the same, then assembly.png at that many samples
  spp pic -> only a draft assembly.png in the temp folder (no checks, no files)"""
import sys, os, math, json
import numpy as np
import cadquery as cq
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "base_mg92b"))
import base_mg92b as bm
from base_mg92b import box, rbox, zc, yc, xc, Tr, Rz, Ry_up, MIRY, tf, mv, boxed, hits, hexz
cc, lc = bm.cc, bm.lc
sys.path.insert(0, HERE)
import tools6 as T6
import kit
from types import SimpleNamespace as NS
NAME, PRE = "claw_basket_mg92b", "cbm"
OUT = os.path.abspath(os.path.join(HERE, "..", "..", NAME))
log = lambda *a: print(*a, flush=True)
XH, YH, NX, DZ1, KZ, TIB, FLOOR, COL = bm.XH, bm.YH, bm.NX, bm.DZ1, bm.KZ, bm.TIB, bm.FLOOR, bm.COL
M3 = bm.M3

# ---- basket (chassis frame) ----
HX, HW = 37.0, 38.0                  # half length (inside LIDFREE 39.6: no knee cradle passes over it), half width (5.9 over the lid's edge)
WT = 2.0                             # wall and floor (JLCPCB PA12: nothing under 2 mm)
RIM = KZ + 9.4                       # rim level with the knee lead clips: the standing robot gets no taller
SPIG = 2.3                           # spigot into the lid's window (lid 2.5 thick)
SX, SY = bm.WINX - 0.4, bm.WINY - 0.4
PIVZ = RIM - 5.5                     # handle pivots, at x = 0 in the side walls
BT, BH = 4.0, 5.0                    # handle bar: width, height
Y1 = HW - WT - 0.4                   # handle's outer face
BAILX = HX - WT - 0.6                # handle reach = grip height above the pivots when up
EYE_R, EYE_T, NUT_D = 5.0, 4.5, 2.4  # handle eye; hex pocket depth for the nyloc nut
SLOT_X = (-24.0, -16.0, -8.0, 8.0, 16.0, 24.0)       # slots in the side walls (none at the pivots)
SLOT_Y = (-24.0, -16.0, -8.0, 0.0, 8.0, 16.0, 24.0)  # slots in the end walls
SLOT_Z = (DZ1 + 6.5, RIM - 9.5)
BRICK_ML, BRICK_G, PACK = 5.73, 2.3, 0.45            # LEGO 2x4 with studs; loose packing rule of the round-4 brief
# ---- tools ----
TW, TB = 10.0, 2.25                  # half width of a tool's rail block; plastic beyond the rail's face
ZL_NOSE, ZL_SHIN = 10.0, (bm.RZ0 + bm.RZ1) / 2      # lock screw heights (the base's)
LEADS_G = 14.0                       # ASSUMED: 14 servo leads' loose length
GRIP_FIX_G, CLOTH_G, PAD_G, PADL_G = 4.0, 2.5, 3.0, 1.5   # ASSUMED: chassis gripper's horn, screws and lead; duster cloth; chassis pad; leg pad
LOCK_G = 1.4                         # M3 x 12 + nut
NOSE_Z1 = 15.0                       # top of a nose tool's rail block: 16.8 of the rail's 22.5 mm, to save weight on the nose (the knees are the limit)

# ---------------------------------------------------------------- basket and handle
def basket():
    b = rbox(-HX, HX, -HW, HW, DZ1 + 0.1, RIM, 5.0).union(rbox(-SX, SX, -SY, SY, DZ1 - SPIG, DZ1 + 0.2, 4.6))
    b = b.cut(rbox(-HX + WT, HX - WT, -HW + WT, HW - WT, DZ1 + 0.1 + WT, RIM + 1, 3.0))
    b = b.cut(rbox(-SX + WT, SX - WT, -SY + WT, SY - WT, DZ1 - SPIG + WT, DZ1 + WT + 0.2, 2.6))      # the floor's well inside the spigot
    for x in SLOT_X:
        b = b.cut(rbox(x - 2.0, x + 2.0, -HW - 1, HW + 1, SLOT_Z[0], SLOT_Z[1], 1.9, "|Y"))
    for y in SLOT_Y:
        b = b.cut(rbox(-HX - 1, HX + 1, y - 2.0, y + 2.0, SLOT_Z[0], SLOT_Z[1], 1.9, "|X"))
    return b.cut(yc(0, PIVZ, M3, -HW - 1, HW + 1))

def handle():                        # folded: lies inside the rim over the rear half
    z0, z1 = PIVZ - BH / 2, PIVZ + BH / 2
    h = rbox(-BAILX, BAILX, -Y1, Y1, z0, z1, 2.6).cut(rbox(-BAILX + BT, BAILX, -Y1 + BT, Y1 - BT, z0 - 1, z1 + 1, 1.0)).intersect(box(-BAILX - 1, 0, -HW, HW, z0 - 1, z1 + 1))
    for sy in (1, -1):
        ya, yb = sorted((sy * (Y1 - EYE_T), sy * Y1))
        h = h.union(yc(0, PIVZ, EYE_R, ya, yb))
    h = h.cut(yc(0, PIVZ, M3, -HW, HW))
    for sy in (1, -1):                                                     # hex pocket in each eye's inner face
        h = h.cut(_hexy(0, PIVZ, 5.7, *sorted((sy * (Y1 - EYE_T - 0.1), sy * (Y1 - EYE_T + NUT_D)))))
    return h

def _hexy(x, z, af, y0, y1):         # hexagonal prism along y, two flats facing +-z
    r = af / math.sqrt(3.0)
    pts = [(r * math.cos(math.radians(60 * k)), r * math.sin(math.radians(60 * k))) for k in range(6)]
    return cq.Workplane("XZ").polyline(pts).close().extrude(-(y1 - y0)).translate((x, y0, z))

def pivots():                        # 2 x (M3 x 10 button head from outside + nyloc nut, 4 thick, in the eye's pocket)
    p = None
    for sy in (1, -1):
        yn = Y1 - EYE_T + NUT_D                                            # nut's outer face
        q = yc(0, PIVZ, 2.8, *sorted((sy * HW, sy * (HW + 1.7)))).union(yc(0, PIVZ, 1.45, *sorted((sy * (HW - 10.0), sy * HW))))
        q = q.union(_hexy(0, PIVZ, 5.5, *sorted((sy * (yn - 4.0), sy * (yn - 0.05)))))
        p = q if p is None else p.union(q)
    return p

def M_handle(deg):                   # 0 folded back, 90 upright
    return Tr(0, 0, PIVZ) @ Ry_up(-deg) @ Tr(0, 0, -PIVZ)

# ---------------------------------------------------------------- tools
def rail_block(x0, z0, z1, xin=None):
    """Block that slides along z onto a standard dovetail standing on the face x = x0."""
    b = rbox(x0 + 0.2 if xin is None else xin, x0 + bm.RAIL_D + 0.25 + TB, -TW, TW, z0, z1, 1.5)
    return b.cut(cc.slot_x(x0, 0, z0 - 1, z1 + 1))

def lock(x0, zl):                    # M3 clearance through a tool's block, from its outer face
    return xc(0, zl, M3, x0 - 1, x0 + bm.RAIL_D + TB + 2)

def lock_screw(x0, zl):              # M3 x 12 pan head; its nut sits in the base's rail slot (not drawn)
    xf = x0 + bm.RAIL_D + 0.25 + TB
    return xc(0, zl, 2.8, xf, xf + 2.0).union(xc(0, zl, 1.5, xf - 12.0, xf))

def lock_driver(x0, zl):
    xf = x0 + bm.RAIL_D + 0.25 + TB
    return xc(0, zl, 2.0, xf + 2.1, xf + 45.0)

def nose_socket():                   # chassis frame: slides down the nose rail onto its stop, M3 x 12 from the front
    return rail_block(NX, -1.8, NOSE_Z1).cut(lock(NX, ZL_NOSE))

def shin_socket():                   # stock shin frame: slides onto the shin rail from the foot end, M3 x 12 from outside
    return rail_block(COL, bm.RZ0, bm.RZ1).cut(lock(COL, ZL_SHIN))

XF_NOSE = NX + bm.RAIL_D + 0.25 + TB
# Sizes of the six-tool set for this robot (see tools6.py). The strut starts 0.4 mm in front of the rail's stop and ends
# under the lock screw's head; the clip for the gripper's lead sits above the lead's level run.
CFG = NS(nose_socket=nose_socket, NX=NX, NXF=XF_NOSE, NY=TW, NZ0=-1.8, STX0=NX + 4.4, STX1=NX + 8.5, STZ1=5.0, FLOOR=FLOOR, DKZ=bm.EZ0,
         CLIP_Z=9.0, YCL=-13.0, LEAD_X=NX - 3.0, LEAD_END=[(NX - 3.0, 0.0), (XH + 0.5, 0.0)],   # over the nose top to the centre line, back to over the lead well between the front hips
         ARM_Z=bm.ARM_Z0,                                                            # 7.0 ASSUMED, as the base's joints
         shin_socket=shin_socket, SXR=COL + bm.RAIL_D, SXF=COL + bm.RAIL_D + 0.25 + TB, SZ0=bm.RZ0, SZ1=bm.RZ1, TIB=TIB, BOOT_R=5.6,
         JL=26.0, SCW=30.0, SCD=36.0, SCH=12.0, MW=32.0, MD=28.0, DL=40.0, MLX1=33.0, MLW=13.0, PAD=4.0)
G6 = T6.geo(CFG)

# ---------------------------------------------------------------- the set
#        name, pieces, material, STEP name, what, print orientation
MINE = (("basket", 1, "nylon", "basket", "BASKET, lift-off", "floor down"),
        ("handle", 1, "nylon", "handle", "BASKET: folding bail", "flat, as folded")) + tuple((n, 1, "nylon", fn, T6.WHAT[n][0], T6.WHAT[n][1]) for fn, n in T6.PRINTED)
BASE_ORIENT = dict(tub="hip pockets up", deck="flat", coxa="platform down", link="back plate down", cshin="head's bottom wall down", finger="root plate down",
                   shin="on its back, rail up", bush="flange down", shoe="as fitted", fpad="flat", boot="tip down")
BASE_WHAT = dict(cshin="LEG GRIPPER: ", finger="LEG GRIPPER: ", shoe="LEG GRIPPER: ", fpad="LEG GRIPPER: ")
COLOURS = dict(bm.COLOURS, basket="#f7f3e8", handle="#2c3644", pivots=bm.STEEL, scr_nose=bm.STEEL, scr_duster=bm.STEEL, scr_mopleg=bm.STEEL,
               b_red="#d0170f", b_yellow="#f5b50f", b_blue="#0f45c4", **T6.COLOURS)
G_FL = bm.GROUPS_C
G_RL = dict(bm.GROUPS_S, shin=bm.GROUPS_S["shin"] + ("duster", "soft_duster", "scr_duster"))
G_RR = dict(bm.GROUPS_S, shin=bm.GROUPS_S["shin"] + ("mop_leg", "pad_leg", "scr_mopleg"))
LEGS = (("FL", np.eye(4), G_FL), ("FR", MIRY, bm.GROUPS_C), ("RL", np.diag([-1.0, 1.0, 1.0, 1.0]), G_RL), ("RR", np.diag([-1.0, -1.0, 1.0, 1.0]), G_RR))
LEGS_BARE = (LEGS[0], LEGS[1], ("RL", LEGS[2][1], bm.GROUPS_S), ("RR", LEGS[3][1], bm.GROUPS_S))
SHIN_TOOLS = ("duster", "soft_duster", "scr_duster", "mop_leg", "pad_leg", "scr_mopleg")
BASKET = ("basket", "handle", "pivots")
NOSE = {t: names + ("scr_nose",) for t, names in T6.NOSE.items()}        # what is on the nose rail with each of the three nose tools
BODYX = BASKET + NOSE["gripper"]
SOFT = tuple(frozenset(p) for p in T6.SOFT_PAIRS)

def brick():
    b = box(-15.9, 15.9, -7.9, 7.9, 0, 9.6)
    for i in range(4):
        for j in range(2):
            b = b.union(zc(-12 + 8 * i, -4 + 8 * j, 2.4, 9.6, 11.4))
    return b

def solids():
    s = bm.solids()
    s.update(basket=basket(), handle=handle(), pivots=pivots(), scr_nose=lock_screw(NX, ZL_NOSE), scr_duster=lock_screw(COL, ZL_SHIN), scr_mopleg=lock_screw(COL, ZL_SHIN))
    s.update(T6.solids(CFG))
    return s

def placed(s, pose=bm.WALK, legs=LEGS, handle_deg=0.0, nose="gripper", jaw=0.0):
    """Every solid of the robot in chassis coordinates: {name: solid}; leg parts are prefixed with the leg."""
    d = {n: s[n] for n in bm.BODY + BASKET + (NOSE[nose] if nose else ()) if n != "handle"}
    d["handle"] = tf(s["handle"], M_handle(handle_deg))
    if nose == "gripper" and jaw:
        for n in T6.JAW_MOVING:
            d[n] = tf(s[n], T6.M_jaw(CFG, jaw))
    for k, S, G in legs:
        m = bm.leg_mats(*pose)
        for g, names in G.items():
            for n in names:
                d[f"{k} {n}"] = tf(s[n], S @ m[g])
    return d

def items(pose_fl=bm.WALK, handle_deg=0.0, dz=-FLOOR, basket_on=True, extra=(), nose="gripper", jaw=0.0, lift=0.0, legs=LEGS, nose_off=0.0, shin_off=0.0):
    """(name, matrix) list for the renderer. lift raises the basket, nose_off moves the nose tool forward off its rail,
    shin_off moves the rear shin tools outward off theirs (pictures only)."""
    P = Tr(0, 0, dz)
    it = [(n, P) for n in bm.BODY]
    if nose:
        it += [(n, P @ Tr(nose_off, 0, 0) @ (T6.M_jaw(CFG, jaw) if n in T6.JAW_MOVING else np.eye(4))) for n in NOSE[nose] if not (nose_off and n in ("glead", "scr_nose"))]
    if basket_on:
        U = P @ Tr(0, 0, lift)
        it += [("basket", U), ("pivots", U @ M_handle(handle_deg)), ("handle", U @ M_handle(handle_deg))]
    for k, S, G in legs:
        m = bm.leg_mats(*(pose_fl if k == "FL" else bm.WALK))
        it += [(n, P @ S @ m[g] @ (Tr(shin_off, 0, 0) if n in SHIN_TOOLS else np.eye(4))) for g, names in G.items() for n in names]
    return it + [(n, P @ M) for n, M in extra]

def clash(New, All, skip=()):
    sk = tuple(frozenset(p) for p in skip)
    return [h for h in hits(boxed(New), boxed(All), skip=sk, tol=0.3)]

def printed_solid(s, n):             # a base part as it is exported (rails are one piece with tub and shin)
    return s[n].union(s["rail_nose"]) if n == "tub" else s[n].union(s["rail_shin"]) if n == "shin" else s[n]

def export(s):
    os.makedirs(OUT, exist_ok=True)
    for f in os.listdir(OUT):                                              # the old tools' files must not stay in the folder
        if f.endswith(".step"):
            os.remove(os.path.join(OUT, f))
    res = list(bm.export_step(s, OUT))
    for n, k, mat, fn, *_ in MINE:
        p = os.path.join(OUT, f"{fn}.step")
        cq.exporters.export(s[n], p)
        back = cq.importers.importStep(p)
        res.append((fn, back.val().isValid() and len(back.solids().vals()) == 1 and back.val().Volume() > 0 and abs(back.val().Volume() - s[n].val().Volume()) < 1.0,
                    len(back.solids().vals()), back.val().Volume()))
    dims = {}
    for fn, ok, ns, v in res:
        bbx = cq.importers.importStep(os.path.join(OUT, f"{fn}.step")).val().BoundingBox()
        dims[fn] = sorted((bbx.xlen, bbx.ylen, bbx.zlen))
    return res, dims

def rod(p, d, M=None):               # a 3.2 mm driver shaft, 45 long, from point p along d
    r = cq.Workplane(cq.Plane(origin=tuple(float(v) for v in p), normal=tuple(float(v) for v in d))).circle(1.6).extrude(45.0)
    return r if M is None else tf(r, M)

if __name__ == "__main__":
    import time, hashlib
    T0 = time.time()
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 0
    PIC = "pic" in sys.argv and spp > 0
    s = solids()
    files, info, PTS = bm.meshes(s, PRE)
    OUTL, fails = [], []                                                   # lines that also go into PARTS.md; failed checks
    def say(t=""):
        OUTL.append(t)
        log(t)
    def verdict(label, bad):
        if bad:
            fails.append(label)
        say(f"    {'ok  ' if not bad else 'FAIL'} {label}" + (f": {', '.join(str(x) for x in bad[:6])}" if bad else ""))
    # ---- mass and torque
    w = {n: k * info[n][0] / 1000 * (bm.NYLON if mat == "nylon" else bm.TPU) for n, k, mat, *_ in MINE}
    basket_g = w["basket"] + w["handle"] + 2 * 1.3
    fit = dict(gripper_chassis=w["gripper_body"] + w["gripper_jaw"] + bm.SERVO_G + GRIP_FIX_G + LOCK_G, scoop=w["scoop"] + LOCK_G, mop_chassis=w["mop_chassis"] + PAD_G + LOCK_G,
               duster=w["duster"] + CLOTH_G + LOCK_G, mop_leg=w["mop_leg"] + PADL_G + LOCK_G)     # what each tool adds when fitted: printed + bought + its M3 and nut
    base_tot, base_g = bm.mass(info)
    bare = base_tot + basket_g + LEADS_G                                    # robot with its basket, no clip-on tool
    fxw = XH + bm.foot_xz(bm.A0, bm.PSI0, bm.SOLE_X)[0] * math.cos(math.radians(bm.SPLAY))      # a front foot's X
    gw = (w["gripper_body"], w["gripper_jaw"], bm.SERVO_G)
    xt = dict(gripper_chassis=sum(g * info[n][3][0] for g, n in zip(gw, ("gripper_body", "gripper_jaw", "gservo"))) / sum(gw), scoop=info["scoop"][3][0], mop_chassis=info["mop_chassis"][3][0])
    share = {t: (1 + x / fxw) / 2 for t, x in xt.items()}                   # part of a nose tool's weight on ONE front foot in a trot (lever rule about the diagonal foot)
    def knee(m_all, t=None):                                                # -> knee kg.cm, ankle kg.cm, g on a front foot
        mn = fit[t] if t else 0.0
        load = (m_all - mn) / 2 + mn * (share[t] if t else 0.0)
        return bm.torque(kg=2 * load / 1000), bm.ankle_torque(kg=2 * load / 1000), load
    nose_heavy = max(share, key=lambda t: knee(bare + fit[t], t)[0])
    tot = bare + fit[nose_heavy] + fit["duster"] + fit["mop_leg"]            # heaviest combination
    bm.ROBOT_KG = tot / 1000.0
    cap = 1000 * bm.carry_kg()
    inner = (2 * (HX - WT), 2 * (HW - WT), RIM - DZ1 - 0.1 - WT)
    ml = (rbox(-HX + WT, HX - WT, -HW + WT, HW - WT, DZ1 + 0.1 + WT, RIM, 3.0).val().Volume() + rbox(-SX + WT, SX - WT, -SY + WT, SY - WT, DZ1 - SPIG + WT, DZ1 + WT + 0.1, 2.6).val().Volume()) / 1000
    bricks = int(ml * PACK / BRICK_ML)
    full = tot + bricks * BRICK_G
    TQ = dict(bare=knee(bare), tools=knee(tot, nose_heavy), full=knee(full, nose_heavy))
    lo, hi = bm.extent(PTS, items())
    lo2, hi2 = bm.extent(PTS, items(nose=None, legs=LEGS_BARE))
    R6 = dict(open=T6.opening(CFG), jaw_z=(G6.JZ0 - FLOOR, G6.JZ1 - FLOOR), grip_len=G6.XS + CFG.JL - G6.XB0, grip_reach=G6.XS + CFG.JL - NX,
              scoop_ml=(CFG.SCD - T6.WALL_T) * 2 * (CFG.SCW - T6.WALL_T) * (CFG.SCH - T6.PAN_T) / 1000 * 0.75, duster_reach=CFG.SXF + CFG.DL + 6.0 - CFG.BOOT_R,
              duster_z=bm.extent(PTS, [(n, M) for n, M in items() if n in ("duster", "soft_duster")])[0][2], mopl_x=CFG.MLX1 - max(CFG.SXR + 0.5, CFG.BOOT_R + 1.5))
    say(f"overall standing: {hi2[0] - lo2[0]:.0f} x {hi2[1] - lo2[1]:.0f} x {hi2[2]:.0f} mm with the basket and no clip-on tool; {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2]:.0f} with chassis gripper, duster and leg mop "
        f"(basket rim {RIM - FLOOR:.1f} above the floor, lid {DZ1 - FLOOR:.1f})")
    say(f"basket: inside {inner[0]:.0f} x {inner[1]:.0f} x {inner[2]:.1f} mm plus a {2 * (SX - WT):.0f} x {2 * (SY - WT):.0f} x {SPIG:.1f} well, {ml:.0f} ml, {bricks} LEGO 2x4 loose "
        f"(volume x {PACK} / {BRICK_ML} ml) = {bricks * BRICK_G:.0f} g; emptied by hand (lift off by the handle); {w['basket']:.1f} g + handle {w['handle']:.1f} g")
    say(f"mass: {bare:.0f} g without clip-on tools = base {base_tot:.0f} (prints solid, 14 servos, boards 60 ASSUMED, fasteners 28 ASSUMED) + basket with handle and pivots {basket_g:.0f} "
        f"+ leads {LEADS_G:.0f} (ASSUMED); {tot:.0f} g with the heaviest tools on ({nose_heavy}, duster, mop_leg); {full:.0f} g with the basket full of bricks as well; no battery")
    say("fitted tools, g (printed + bought + M3 and nut): " + ", ".join(f"{n} {v:.1f}" for n, v in fit.items())
        + f" (ASSUMED in these: third servo {bm.SERVO_G}, its horn, screws and lead {GRIP_FIX_G}, cloth {CLOTH_G}, chassis pad {PAD_G}, leg pad {PADL_G})")
    for n, k, mat, fn, what, *_ in MINE:
        v, plo, phi = info[n][:3]
        say(f"    {fn:18s} x{k} {mat:5s} {w[n]:5.1f} g   {phi[0] - plo[0]:.0f} x {phi[1] - plo[1]:.0f} x {phi[2] - plo[2]:.0f} mm   {what}")
    say(f"knee torque, front knee, standing in a trot (two feet down), against the {bm.STALL} kg.cm stall (ASSUMED stall):")
    for lab, m_all, key in (("no clip-on tool", bare, "bare"), (f"{nose_heavy}, duster, mop_leg", tot, "tools"), ("the same and the basket full", full, "full")):
        tk, ta, load = TQ[key]
        say(f"    {lab}: {m_all:.0f} g, {load:.0f} g on a front foot, knee {tk:.2f} kg.cm = {100 * tk / bm.STALL:.0f} %; ankle {ta:.2f}")
    for t in share:
        tk, ta, load = knee(bare + fit[t] + fit["duster"] + fit["mop_leg"], t)
        say(f"    nose tool {t} ({fit[t]:.1f} g, centre {xt[t]:.0f} mm ahead of the robot's middle, front feet at {fxw:.0f}: {100 * share[t]:.0f} % of it on one front foot) with duster and mop_leg: knee {tk:.2f} = {100 * tk / bm.STALL:.0f} %")
    spare = 2 * (cap / 2 - TQ["full"][2])
    say(f"load: half of stall at the knee is {cap / 2:.0f} g on a front foot ({cap:.0f} g evenly spread). The tools cost {TQ['tools'][0] - TQ['bare'][0]:.2f} kg.cm ({2 * (TQ['tools'][2] - TQ['bare'][2]):.0f} g of evenly spread load "
        f"for {tot - bare:.0f} g of tools, because the nose tool hangs ahead of the front feet). With the heaviest tools and a full basket "
        + (f"{spare:.0f} g of evenly spread load is left for a battery, which is not drawn" if spare >= 0 else f"the knee is {-spare:.0f} g of evenly spread load OVER half of stall"))
    if TQ["full"][0] > bm.STALL / 2:
        fails.append("front knee over half of stall with the heaviest tools and a full basket")
    say(f"chassis gripper: jaws {R6['jaw_z'][0]:.1f} to {R6['jaw_z'][1]:.1f} mm above the floor in the standing stance, shut gap {T6.GAP} (brick 15.8), open {R6['open']:.1f} mm at the tips at {T6.PHI_OPEN:.0f} deg, "
        f"{R6['grip_len']:.1f} mm of the brick's length between the jaws, tips {R6['grip_reach']:.0f} mm ahead of the nose; servo case {G6.ZT - FLOOR:.1f} to {G6.ZT + 25 - FLOOR:.1f} above the floor")
    say(f"scoop: mouth {2 * (CFG.SCW - T6.WALL_T):.0f} mm wide, {CFG.SCD:.0f} deep, walls {CFG.SCH:.0f}; lip underside {T6.LIP_Z} mm above the floor, blunt edge {T6.LIP_F}; about {R6['scoop_ml']:.0f} ml")
    say(f"mops: chassis plate {2 * CFG.MW:.0f} x {CFG.MD:.0f} mm, leg plate {2 * CFG.MLW:.0f} x {R6['mopl_x']:.0f} mm, both {CFG.PAD:.0f} mm above the floor standing (pad + hook-and-loop ASSUMED {CFG.PAD:.0f} mm)")
    say(f"duster: reaches {R6['duster_reach']:.0f} mm beyond the foot, lowest point {R6['duster_z']:.1f} mm above the floor standing")
    if R6["open"] < 35.0:
        fails.append("chassis gripper opens less than 35 mm")

    def heavy():
        """Walls, clashes, fitting paths, drivers, joint ranges, STEP export. -> R (ranges), res, dims, TH (walls)."""
        # ---- walls, measured on the mesh
        TH = {}
        for n, k, mat, *_ in bm.PRINTED:
            TH[n] = kit.thinnest(printed_solid(s, n))
        for n, *_ in MINE:
            TH[n] = kit.thinnest(s[n])
        fmt = lambda t: f"{t[0]:.2f} at ({', '.join(f'{float(v):.0f}' for v in t[1])})" if t[1] is not None else "nothing under 2.6"
        say("thinnest section, mm, measured between opposite faces on each part's mesh (base parts: see the base README for the three known places under 1.6):")
        say("    " + "; ".join(f"{n} {fmt(TH[n])}" for n in TH))
        thin = [f"{n} {TH[n][0]:.2f}" for n, *_ in MINE if TH[n][0] < (1.2 if n in dict((b, a) for a, b in T6.PRINTED) else 1.6) - 0.02]
        verdict("walls of this set's parts: basket and handle at least 1.6 mm, tools at least 1.2 mm", thin)
        # ---- clashes, drawn stance
        bm.use(bm.GROUPS_C)
        A = placed(s)
        new = [n for n in A if n in BODYX or n.split(" ")[-1] in SHIN_TOOLS]
        SK = list(T6.SOFT_PAIRS) + [("RL duster", "RL soft_duster"), ("RR mop_leg", "RR pad_leg")]
        uniq = lambda L: sorted(set("/".join(sorted(h.split("/"))) for h in L))
        bad = clash({n: A[n] for n in new}, {n: v for n, v in A.items() if n not in new}) + uniq(clash({n: A[n] for n in new}, {n: A[n] for n in new}, SK))
        verdict("clash, drawn stance: basket, handle, pivots, chassis gripper (body, jaw, servo, horn, screws, lead), duster, leg mop, their pads and screws against every solid of the robot (servos, screws, nuts, leads) and each other", bad)
        rest = {n: v for n, v in A.items() if n not in NOSE["gripper"]}
        for t in ("scoop", "mop"):
            mine = {n: s[n] for n in NOSE[t]}
            verdict(f"clash, nose tool '{t}' fitted instead, against the whole standing robot", clash(mine, rest) + uniq(clash(mine, mine, SK)))
        notjaw = {n: v for n, v in A.items() if n not in T6.JAW_MOVING}
        jh = []
        for phi in range(0, int(T6.PHI_OPEN) + 1, 5):
            jh += [f"{h} at {phi}" for h in clash({n: tf(s[n], T6.M_jaw(CFG, phi)) for n in T6.JAW_MOVING}, notjaw, T6.SOFT_PAIRS)]
        verdict(f"chassis gripper: moving jaw and horn swung 0 to {T6.PHI_OPEN:.0f} deg against its body, servo and the standing robot", jh)
        verdict("chassis gripper: a 2x4 brick on the floor between the shut jaws, against jaws, body, servo and robot", clash({"gbrick": s["gbrick"]}, A))
        hb = []
        for deg in (0, 15, 30, 45, 60, 75, 90):
            hb += [f"{h} at {deg}" for h in clash(dict(handle=tf(s["handle"], M_handle(deg))), {n: v for n, v in A.items() if n not in ("handle", "pivots")})]
        verdict(f"handle swings 0 (folded) to 90 (up), grip {BAILX + BH / 2 + PIVZ - FLOOR:.0f} mm above the floor when up; 15 degree steps", hb)
        # ---- fitting paths (1 mm steps)
        up, down = np.array([0, 0, 1.0]), np.array([0, 0, -1.0])
        verdict("basket lifts straight off, 40 mm", bm.path({n: A[n] for n in BASKET}, {n: v for n, v in A.items() if n not in BASKET}, up, 40))
        for t in NOSE:
            mov = {n: s[n] for n in NOSE[t] if n not in ("glead", "scr_nose")}
            verdict(f"nose tool '{t}' (complete) slides down the nose rail from above, 30 mm, robot standing", bm.path(mov, rest, up, 30))
        verdict("chassis gripper: servo pushed up into the plate from below, 30 mm", bm.path(dict(gservo=s["gservo"]), dict(gripper_body=s["gripper_body"]), down, 30))
        verdict("chassis gripper: moving jaw pushed up onto the horn, 15 mm", bm.path(dict(gripper_jaw=s["gripper_jaw"]), dict(gripper_body=s["gripper_body"], gservo=s["gservo"]), down, 15))
        m = bm.leg_mats(*bm.WALK)
        for k, S, G, tool in (("RL", LEGS[2][1], G_RL, "duster"), ("RR", LEGS[3][1], G_RR, "mop_leg")):
            Ms = S @ m["shin"]
            fx = {n: v for n, v in A.items() if n.startswith(k) and n.split(" ")[1] in bm.GROUPS_S["shin"]}
            verdict(f"{tool} slides up its shin rail from the foot end, 25 mm (past the TPU boot)", bm.path({tool: A[f"{k} {tool}"]}, fx, -Ms[:3, 2], 25))
        for t in NOSE:
            verdict(f"driver: nose lock screw with '{t}' fitted, from the front, robot standing", clash({"driver": lock_driver(NX, ZL_NOSE)}, dict(rest, **{n: s[n] for n in NOSE[t]})))
        verdict("driver: duster lock screw, from outside the shin", clash({"driver": tf(lock_driver(COL, ZL_SHIN), LEGS[2][1] @ m["shin"])}, A))
        verdict("driver: leg mop lock screw, from outside the shin", clash({"driver": tf(lock_driver(COL, ZL_SHIN), LEGS[3][1] @ m["shin"])}, A))
        verdict("driver: both handle pivot screws, from the sides", clash({f"pivot {sy}": yc(0, PIVZ, 2.0, *sorted((sy * (HW + 1.8), sy * (HW + 45)))) for sy in (1, -1)}, A))
        verdict("driver: chassis gripper's two ear screws, from below (on the bench, jaw off)",
                clash({f"driver {i}": rod((G6.XS, y, G6.ZT + T6.mED - 1.5), down) for i, y in enumerate(G6.EARS)}, dict(gripper_body=s["gripper_body"], gservo=s["gservo"])))
        verdict("driver: chassis gripper's horn screw, from below", clash({"driver": rod((G6.XS, G6.YS, G6.JZ0 - 1.6), down)}, {n: s[n] for n in ("gripper_body", "gservo", "gripper_jaw")}))
        say("assembly of the base, front left leg (the base's own proof, re-run on these solids):")
        nf = bm.assembly_proof(s, say=say)
        if nf:
            fails.append(f"base assembly proof: {nf} step(s)")
        # ---- joint ranges with basket and tools on (cached on the text of this file, tools6.py and the base)
        key = hashlib.md5((open(os.path.abspath(__file__)).read().split("if __name__")[0] + open(T6.__file__).read() + open(bm.__file__).read()).encode()).hexdigest()
        cp = os.path.join(lc.TMP, f"{PRE}_ranges.json")
        R = json.load(open(cp)) if os.path.exists(cp) else {}
        if R.get("key") != key:
            R = dict(key=key)
            body = {t: boxed({n: s[n] for n in bm.BODY + BASKET + NOSE[t]}) for t in NOSE}
            oth = lambda ks: boxed({n: v for n, v in A.items() if n[:2] in ks})
            bm.use(G_FL)
            for t in NOSE:
                R[f"hip_{t}"] = bm.sweep(lambda th: bm.pose_hits(s, body[t], th, bm.A0, bm.PSI0, others=oth(("FR", "RL"))), bm.SPLAY)
                log(f"  front hip with {t} done, {time.time() - T0:.0f} s")
            R["knee_f"] = bm.sweep(lambda x: bm.pose_hits(s, body["gripper"], bm.SPLAY, x, 90.0), bm.A0)
            R["ankle_f"] = bm.sweep(lambda x: bm.pose_hits(s, body["gripper"], bm.SPLAY, 20.0, x), 90.0, span=235)
            log("  front knee, ankle done")
            bodyr = boxed({n: tf(s[n], Rz(180.0)) for n in bm.BODY + BASKET + NOSE["gripper"]})   # a rear leg seen as the front left one
            othr = boxed({n: tf(v, Rz(180.0)) for n, v in A.items() if n[:2] in ("RL", "FR")})
            for tag, G in (("bare", bm.GROUPS_S), ("duster", G_RL), ("mop_leg", G_RR)):
                bm.use(G)
                R[f"hip_{tag}"] = bm.sweep(lambda th: bm.pose_hits(s, bodyr, th, bm.A0, bm.PSI0, others=othr), bm.SPLAY)
                R[f"knee_{tag}"] = bm.sweep(lambda x: bm.pose_hits(s, bodyr, bm.SPLAY, x, 90.0), bm.A0)
                R[f"ankle_{tag}"] = bm.sweep(lambda x: bm.pose_hits(s, bodyr, bm.SPLAY, 20.0, x), 90.0, span=235)
                log(f"  rear {tag} done, {time.time() - T0:.0f} s")
            # ---- can the claw put a brick over the basket? search clash-free poses with the pad point above the inside of the rim
            bm.use(G_FL)
            cand = []
            for th in range(int(R["hip_gripper"][0]), int(R["hip_gripper"][1]) + 1, 10):
                for al in range(-30, 176, 5):
                    for ps in range(-100, 101, 10):                 # within the ankle servo's half turn about square
                        p = bm.leg_mats(th, al, ps)["shin"] @ np.array([bm.XM, 0, -TIB + 8.0, 1.0])
                        if abs(p[0]) < HX - WT - 8 and abs(p[1]) < HW - WT - 8 and p[2] > RIM + 4:
                            cand.append(((float(p[2]), th, al, ps), [float(v) for v in p[:3]]))
            cand.sort()
            R["drop"], R["drop_tried"] = None, [len(cand), 0]
            ot = oth(("FR", "RL"))
            for sc, p in cand[::max(1, len(cand) // 80)]:
                R["drop_tried"][1] += 1
                if not bm.pose_hits(s, body["gripper"], sc[1], sc[2], sc[3], 30.0, others=ot):
                    R["drop"] = (sc, p)
                    break
            bm.use(bm.GROUPS_C)
            json.dump(R, open(cp, "w"), default=float)
        st = lambda a: ", ".join(a) or "nothing"
        for t in NOSE:
            h0, h1, a0, a1 = R[f"hip_{t}"]
            say(f"hip swing, front (claw leg; basket on, nose tool '{t}'; neighbours standing): theta {h0:+.0f} to {h1:+.0f} ({bm.SPLAY - h0:.0f} forward, {h1 - bm.SPLAY:.0f} back of the drawn {bm.SPLAY:.0f}). Stops: {st(a0)} | {st(a1)}")
        k0, k1, a0, a1 = R["knee_f"]
        j0, j1, b0, b1 = R["ankle_f"]
        say(f"knee range (front, claw): alpha {k0:+.0f} to {k1:+.0f}, shin square. Stops: {st(a0)} | {st(a1)}")
        say(f"ankle range (front, claw): psi {j0:+.0f} to {j1:+.0f}, thigh at +20. Stops: {st(b0)} | {st(b1)}")
        for tag, nm in (("bare", "rear leg, no tool"), ("duster", "rear leg with the duster"), ("mop_leg", "rear leg with the leg mop")):
            h0, h1, c0, c1 = R[f"hip_{tag}"]
            k0, k1, a0, a1 = R[f"knee_{tag}"]
            j0, j1, b0, b1 = R[f"ankle_{tag}"]
            say(f"{nm}: hip {bm.SPLAY - h0:.0f} towards the tail, {h1 - bm.SPLAY:.0f} towards the middle; knee {k0:+.0f} to {k1:+.0f}; ankle {j0:+.0f} to {j1:+.0f} (thigh at +20). "
                f"Stops: {st(c0)} | {st(c1)}; {st(a0)} | {st(a1)}; {st(b0)} | {st(b1)}")
        if R["drop"]:
            (z, th, al, ps), p = R["drop"]
            say(f"pick to basket: a clash-free pose exists with the claw's pads over the inside of the basket: theta {th:.0f}, alpha {al:.0f}, psi {ps:.0f}, finger open 30; pad point at "
                f"({p[0]:.0f}, {p[1]:.0f}), {p[2] - RIM:.0f} mm above the rim. Only this end pose is checked: not the way there, not the balance on three feet, not the knee torque of the three standing legs")
        else:
            say(f"pick to basket: NO clash-free pose found with the claw's pads over the inside of the basket ({R['drop_tried'][0]} poses reach it on a 10 / 5 / 10 degree grid within the hip range, {R['drop_tried'][1]} of them tried with solids, all clash): not shown that this robot can load its own basket")
        # ---- STEP
        res, dims = export(s)
        verdict(f"STEP: {len(res)} files, each re-imported: valid single solid, volume as built", [r[0] for r in res if not r[1]])
        verdict("JLCPCB size rule (at least 2 x 2 x 10 mm, bounding box)", [f"{fn} {d[0]:.1f} x {d[1]:.1f} x {d[2]:.1f}" for fn, d in dims.items() if d[0] < 2.0 - 1e-6 or d[2] < 10.0 - 1e-6])
        old = [f for f in os.listdir(OUT) if any(o in f for o in ("blade", "pod", "hook", "magnet"))]
        verdict("no file of the old tools (blade, lip, pod, hook, magnet foot) left in the folder", old)
        return R, res, dims, TH

    nfiles = sum(len(names) for _, _, _, names, _ in bm.PRINTED) + len(MINE)
    npieces = sum(k for _, k, *_ in bm.PRINTED) + sum(k for _, k, *_ in MINE)
    if not PIC:
        R, res, dims, TH = heavy()
        say(f"checks: {'ALL PASSED' if not fails else 'FAILED: ' + '; '.join(fails)}")
        # ---- PARTS.md
        th = lambda n: f"{TH[n][0]:.2f} mm" if TH[n][1] is not None else "over 2.6 mm"
        rows = []
        for n, k, mat, names, note in bm.PRINTED:
            each = base_g[n] / k
            for fn in names:
                q = k if len(names) == 1 else k // len(names)
                d = dims[fn]
                rows.append(f"| `{fn}.step` | {q} | {'PA12 nylon' if mat == 'nylon' else 'TPU'} | {BASE_WHAT.get(n, '')}{note} ({n}) | {BASE_ORIENT[n]} | {d[2]:.0f} x {d[1]:.0f} x {d[0]:.0f} | {each:.1f} | {th(n)} |")
        for n, k, mat, fn, what, o in MINE:
            d = dims[fn]
            rows.append(f"| `{fn}.step` | {k} | {'PA12 nylon' if mat == 'nylon' else 'TPU'} | {what} | {o} | {d[2]:.0f} x {d[1]:.0f} x {d[0]:.0f} | {w[n]:.1f} | {th(n)} |")
        g_ny = sum(base_g[n] for n, k, mat, *_ in bm.PRINTED if mat == "nylon") + sum(w[n] for n, k, mat, *_ in MINE)
        g_tpu = sum(base_g[n] for n, k, mat, *_ in bm.PRINTED if mat != "nylon")
        hr = lambda t: f"{R[f'hip_{t}'][0]:+.0f} to {R[f'hip_{t}'][1]:+.0f}"
        same = lambda tag: all(R[f"{j}_{tag}"][:2] == R[f"{j}_bare"][:2] for j in ("hip", "knee", "ankle"))
        rng = lambda tag: ("rear leg ranges unchanged by it" if same(tag) else
                           f"rear leg with it: hip {R[f'hip_{tag}'][0]:+.0f} to {R[f'hip_{tag}'][1]:+.0f}, knee {R[f'knee_{tag}'][0]:+.0f} to {R[f'knee_{tag}'][1]:+.0f}, ankle {R[f'ankle_{tag}'][0]:+.0f} to {R[f'ankle_{tag}'][1]:+.0f} "
                           f"(bare {R['hip_bare'][0]:+.0f} to {R['hip_bare'][1]:+.0f}, {R['knee_bare'][0]:+.0f} to {R['knee_bare'][1]:+.0f}, {R['ankle_bare'][0]:+.0f} to {R['ankle_bare'][1]:+.0f})")
        md = f"""# claw_basket_mg92b: printable set (generated by `_src/claw_basket_mg92b/claw_basket_mg92b.py`, 2026-12-24)

The `r4_claw_basket` idea on the shared MG92B base (`_src/base_mg92b`): stacked-knee chassis, two claw front legs, two stock
rear legs, a lift-off basket with a folding handle, and the six starting tools of 2026-12-24.
**Tools are swapped by hand only.** {nfiles} STEP files, {npieces} printed pieces (nylon {g_ny:.0f} g, TPU {g_tpu:.0f} g, solid).
Checks: **{'all passed' if not fails else 'FAILED: ' + '; '.join(fails)}**. Every number below was printed by the script's last run. CAD only, nothing built.

## Printed parts
| file | qty | material | what | print orientation | size mm | g each | thinnest section, measured on the mesh |
|---|---|---|---|---|---|---|---|
{chr(10).join(rows)}

`_A` / `_B`, `_L` / `_R` are mirror hands. Rails are printed in one piece with the tub and the stock shins.
Base parts under 1.6 mm are the base's three known places (its README): 1.35 mm between each M2 ear hole and the servo's
end face, a slanted corner of the finger, and the lid's four countersinks. They cannot be changed from this set.
{"**Tub, " + th("tub") + ":** measured here at a board-pillar seat: the sunk M2.5 screw head under the belly leaves a neck of that size between the belly floor and the post. Not in the base README's list; base geometry, not changeable from this set." if TH["tub"][0] < 1.2 else ""}

## Tools
Exactly the six starting tools. All go on BY HAND; the robot cannot change any of them by itself. The three nose tools
share the one nose rail, one at a time: slide down from above onto the stop, one M3 x 12 from the front into the nut in the tub.

| tool | files | where it mounts | how fitted | what was checked |
|---|---|---|---|---|
| gripper_leg (x 2) | cshin, finger, tpu_shoe, tpu_fpad (L and R) | both front legs: the claw shin is the leg's shin | part of the leg, its own servo in the shin's head | the base's assembly proof and ranges (below) |
| gripper_chassis | tool_gripper_body, tool_gripper_jaw | nose rail | third claw-size servo pushed up into the plate (shaft down), two M2 x 8 from below with loose nuts on the plate; moving jaw on the stock single-arm horn (2 mm recess, horn screw from below); lead in the clip on the block's right side | jaws {R6['jaw_z'][0]:.1f} to {R6['jaw_z'][1]:.1f} mm above the floor with the robot STANDING as drawn (no crouch); open {R6['open']:.0f} mm at the tips at {T6.PHI_OPEN:.0f} deg; a 2x4 brick lying lengthwise on the floor ahead of the nose sits between the shut jaws ({T6.GAP} mm gap on 15.8, {R6['grip_len']:.0f} mm of its length held) with no clash; jaw swept; servo, jaw, slide-on and drivers; front hip then swings {hr('gripper')} deg |
| scoop | tool_scoop | nose rail | as above | lip underside {T6.LIP_Z:.0f} mm above the floor standing, blunt {T6.LIP_F} mm edge and a ramp behind it; mouth {2 * (CFG.SCW - T6.WALL_T):.0f} mm, about {R6['scoop_ml']:.0f} ml; no clash standing; slide-on, driver; front hip then swings {hr('scoop')} deg |
| basket | basket, handle | on the lid, spigot in the lid's window | lowered on, lifted off by its handle; no screw | handle swing, lift-off, drivers for the pivots |
| duster | tool_duster | a rear shin rail (drawn: rear left) | slides up the rail from the foot end, M3 x 12 from outside; bought microfibre strip woven through three slots | reaches {R6['duster_reach']:.0f} mm beyond the foot, lowest point {R6['duster_z']:.0f} mm above the floor standing; no clash; slide-on, driver; {rng('duster')} |
| mop_chassis | tool_mop_chassis | nose rail | as the scoop; bought pad on hook-and-loop | {2 * CFG.MW:.0f} x {CFG.MD:.0f} mm plate {CFG.PAD:.0f} mm above the floor standing, so a {CFG.PAD:.0f} mm pad lies on the floor; no clash; slide-on, driver; front hip then swings {hr('mop')} deg |
| mop_leg | tool_mop_leg | a rear shin rail (drawn: rear right) | as the duster; bought pad on hook-and-loop | {2 * CFG.MLW:.0f} x {R6['mopl_x']:.0f} mm plate beside the foot, pad face level with the sole when the shin is plumb; no clash; slide-on, driver; {rng('mop_leg')} |

Fitted weight (printed + bought + M3 and nut): {', '.join(f'{n} {v:.0f} g' for n, v in fit.items())}.
Lead of the chassis gripper's servo (drawn as a solid, in the clash check): out of the case end, back to the clip, up the
block's side, over the nose top to the centre line, back to over the lead well between the two front hips. Its drop into
the well and through the bay window with the hip leads is NOT drawn. It needs a 15th PWM output (ASSUMED free).
What it costs: with {nose_heavy}, duster and mop_leg the front knee goes from {100 * TQ['bare'][0] / bm.STALL:.0f} % to {100 * TQ['tools'][0] / bm.STALL:.0f} % of stall
({100 * TQ['full'][0] / bm.STALL:.0f} % with the basket full); see the load line below.

## Bought parts and fasteners
| item | qty | where |
|---|---|---|
| MG92B / MG90S servo with its stock single-arm horn and horn screw | 15 | 12 leg joints + 2 claws + 1 chassis gripper, all PWM, one 3-wire lead each |
| M2 x 12 pan head + M2 nut | 28 | two per leg and claw servo, through the ears into nut slots |
| M2 x 8 pan head + M2 nut | 2 | chassis gripper's servo: from below through the ears, loose nuts on top of the plate |
| M3 x 8 pan head + M3 nut | 12 | one per joint, clamps the printed bush (hip, knee, ankle of each leg) |
| M3 x 10 countersunk + M3 nut | 4 | lid to tub (nut slots open to the outside) |
| M2.5 x 22 hex standoff, M2.5 x 8 and M2.5 x 6 screws | 4 + 4 + 4 | board stack on the tub's posts |
| M3 x 10 button head + M3 nyloc nut | 2 | handle pivots; do not clamp, the handle turns with the nut and screw in the basket's wall |
| M3 x 12 pan head + M3 nut | 3 in use (5 to have one in every tool) + 2 nuts for the unused claw rails | one per fitted tool; nuts sit in the rail slots of the tub (from above), the stock shins and claw shins (from the side) |
| microfibre strip about 20 x 120 mm | 1 | duster: woven through the three slots, folded over the tip (shape drawn is a placeholder) |
| microfibre pad with hook-and-loop, {2 * CFG.MW:.0f} x {CFG.MD:.0f} and {2 * CFG.MLW:.0f} x {R6['mopl_x']:.0f} mm, about {CFG.PAD:.0f} mm thick with the hook strip on the plate | 1 + 1 | chassis mop, leg mop |
| main board + second board 100 x 60 mm | 1 + 1 | in the tub's bay |

Servo count: 15 x MG92B size (hips 4, knees 4, ankles 4, claws 2, chassis gripper 1). No other servo type.

## Assembly order
Base, per leg (proved with solids for the front left leg, see the check lines below):
1. M3 nut into the tongue's pocket, hip servo into the tub pocket, lead in the groove, two M2 from above.
2. Hip bracket slides on from outside. 3. Hip horn onto the spline, horn screw. 4. Hip bush + M3 from below.
5. M3 nut into the knee pad, knee servo into the cradle, two M2. 6. Foot servo into the thigh on the bench, two M2.
7. Thigh slides onto the knee. 8. Knee horn. 9. Knee bush + M3. 10. Claw servo into the shin's head, two M2.
11. Finger, claw horn. 12. Shin slides up onto the ankle. 13. Ankle horn, ankle bush + M3. Boards and lid last.
Joints: every hip, knee and ankle is held on BOTH sides: stock horn in a printed pocket on the shaft side, printed bush on an
M3 screw in line with the shaft on the far side. The claw finger and the chassis gripper's jaw are cantilevered on their horns only.

This set:
14. Handle: press a nyloc nut into each eye's pocket, spring the handle into the basket, M3 x 10 through each side wall.
15. Basket: drop it on the lid, spigot into the lid's window. Nothing holds it but gravity; it lifts off to be emptied.
16. Chassis gripper, on the bench: servo up into the plate from below, two M2 x 8 up through the ears, nuts on top; horn on
    the shaft pointing forward with the jaws shut, arm into the jaw's recess, horn screw from below; lead into the clip.
17. Nose tool (gripper, scoop or chassis mop): M3 nut into the tub's slot behind the rail, slide the tool down the rail onto
    the stop, M3 x 12 from the front. The gripper's lead goes over the nose into the lead well.
18. Duster and leg mop: M3 nut into the shin rail's slot, slide the tool up the rail from the foot end (over the TPU boot),
    M3 x 12 from outside. Cloth through the duster's slots; pads pressed onto the mop plates.
Leads: as the base (hip leads in the tub's grooves and wells; knee, foot and claw leads clipped on their parts, the free
loops down into the lead wells at the tub's ends are not drawn). The basket covers the lid window but not the lead wells.

## Headline numbers and checks (script output)
```
{chr(10).join(OUTL)}
```

## Assumed
- From the base: horn arm height above the case (`ARM_Z0` 7 mm, also used for the chassis gripper), lead exit at the shaft
  end, stall 2.5 kg.cm, boards 60 g, fasteners 28 g, nothing on the servo's top but the round gear casing. Print masses are solid volume.
- Leads {LEADS_G:.0f} g, LEGO packing rule (volume x {PACK}); cloth {CLOTH_G} g, pads {PAD_G} and {PADL_G} g, pad thickness {CFG.PAD:.0f} mm;
  gripper horn, screws and lead {GRIP_FIX_G} g; a 15th PWM output for the chassis gripper.
- Nose tool weight on the front feet: lever rule about the diagonal foot, static. No walking loads.

## Checked
- Every STEP re-imported: valid, one solid, volume as built; bounding box at least 2 x 2 x 10 mm; walls measured on the mesh.
- With solids in the standing stance: every added part against the whole robot; scoop and chassis mop fitted in turn;
  the gripper's jaw over its swing and shut on a brick on the floor; handle swing; basket lift-off; each tool's sliding
  path; a driver on every added screw; the base's 13-step assembly proof; joint ranges with basket and tools fitted.

## Not checked, and known weak points
- **Little load to spare.** This robot's knees are the limit (see the load line): the tools were kept small for that
  reason and the scoop and mop are narrower than the robot.
- No strength calculation: the nose tools hang on a 4.1 x 18 mm strut under the rail block; the chassis gripper's servo
  hangs from a 2.4 mm plate. Bare nylon jaws: grip on a smooth brick is not known. Jaw force not computed.
- Whether a claw can reach into the scoop, or hand a brick from the chassis gripper to the basket, was not checked.
- Pads and duster: whether they stay on the floor / reach anything useful while walking is not known; the leg mop only
  touches the floor while that foot is down and the shin is plumb.
- No walking, no balance on three feet, no dynamics. Battery not drawn or counted.
- Free lead loops across the joints: not drawn, slack not computed.
"""
        open(os.path.join(OUT, "PARTS.md"), "w").write(md)
        log(f"PARTS.md written, {time.time() - T0:.0f} s")
    if not spp:
        raise SystemExit
    # ---- picture: eight labelled panels, every tool fitted, all parts laid flat
    lc.ROUGH.update(pad_chassis=0.6, pad_leg=0.6, soft_duster=0.6)
    bk = brick()
    for c in ("b_red", "b_yellow", "b_blue"):
        vs, ts = bk.val().tessellate(0.03, 0.15)
        files[c] = os.path.join(lc.TMP, f"{PRE}_{c}.ply")
        lc.write_flat(files[c], np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts))
    zb = DZ1 + 0.1 + WT
    def load(lift=0.0):
        z = zb + lift
        return [("b_red", Tr(-14, -16, z) @ Rz(8)), ("b_yellow", Tr(16, 14, z) @ Rz(-12)), ("b_blue", Tr(14, -18, z) @ Rz(95)), ("b_yellow", Tr(-16, 12, z) @ Rz(80)),
                ("b_red", Tr(2, 2, z + 10.5) @ Rz(40) @ Ry_up(12)), ("b_blue", Tr(-10, -8, z + 11.6) @ Rz(-30) @ Ry_up(-8))]
    Pf = Tr(0, 0, -FLOOR)
    Wp = lambda p: tuple((Pf @ np.array([p[0], p[1], p[2], 1.0]))[:3])                         # chassis point -> picture
    SL = {k: S for k, S, G in LEGS}
    def Lg(key, p, off=0.0):                                                                    # shin-frame point of a standing leg -> picture
        return tuple((Pf @ SL[key] @ bm.leg_mats(*bm.WALK)["shin"] @ np.array([p[0] + off, p[1], p[2], 1.0]))[:3])
    p_claw = lambda key: Lg(key, (bm.XM, 0, bm.PZ))
    p_dust = lambda off=0.0: Lg("RL", (CFG.SXF + CFG.DL - 10, 0, CFG.SZ0 + 4), off)
    p_mopl = lambda off=0.0: Lg("RR", (CFG.MLX1 - 8, 0, -TIB + CFG.PAD + 2), off)
    p_grip = Wp((G6.XS, G6.YC, G6.ZE + 14))
    def shot(name, its_, t, d, dist, marks):
        cam = bm.at(t, d, dist)
        p = lc.shot(f"{PRE}_{name}.png", files, its_, cam=cam, target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
        return T6.label(p, cam, t, 24, marks)
    open_fl = (bm.SPLAY, bm.A0, bm.PSI0, 40.0)
    gb = [("gbrick", np.eye(4))]
    r1 = shot("a", items(pose_fl=open_fl, extra=load() + gb, jaw=T6.PHI_OPEN), (0, 10, 28), (0.80, 0.36, 0.48), 780,
              [("gripper_chassis", p_grip, "L"), ("gripper_leg", p_claw("FL"), "R"), ("gripper_leg", p_claw("FR"), "L"), ("basket", Wp((0, -HW, RIM)), "L"), ("duster", p_dust(), "R")])
    tg = (NX + 20 , 0, 20)
    r2 = shot("a2", items(extra=load() + gb, jaw=T6.PHI_OPEN), tg, (0.70, -0.52, 0.50), 400,
              [("gripper_chassis: body", Wp((G6.XS - 4, G6.YC, G6.ZE + 14)), "L"), ("moving jaw (open)", Wp(tuple((T6.M_jaw(CFG, T6.PHI_OPEN) @ np.array([G6.XS + 20, G6.YC + 10, G6.JZ1, 1.0]))[:3])), "R"),
               ("fixed jaw", Wp((G6.XS + 20, G6.YF0, G6.JZ1)), "L"), ("its servo", Wp((G6.XS + 6, G6.YS - 6, G6.ZT + 12)), "R"), ("gripper_leg", p_claw("FR"), "L")])
    r3 = shot("a3", items(extra=load() + gb, jaw=0.0), tg, (0.85, 0.30, 0.42), 380,
              [("gripper_chassis", p_grip, "L"), ("jaws shut on a 2x4 brick", Wp((G6.XS + 22, G6.YC + T6.GAP / 2 + 2, G6.JZ1)), "R"), ("gripper_leg", p_claw("FR"), "L"), ("gripper_leg", p_claw("FL"), "R")])
    r4 = shot("b", items(pose_fl=open_fl, nose="scoop", extra=load() + [("b_yellow", Tr(NX + 26, 5, FLOOR + T6.LIP_Z + T6.PAN_T) @ Rz(25)), ("b_blue", Tr(NX + 66, -12, FLOOR) @ Rz(-20))]), (55, 0, 22), (0.74, -0.50, 0.45), 650,
              [("scoop", Wp((NX + 26, -CFG.SCW, FLOOR + 9)), "L"), ("gripper_leg", p_claw("FR"), "L"), ("gripper_leg", p_claw("FL"), "R"), ("basket", Wp((25, -HW, RIM)), "L")])
    r5 = shot("c", items(nose="mop", extra=load()), (55, 0, 22), (0.74, 0.50, 0.45), 650,
              [("mop_chassis", Wp((NX + 20, CFG.MW - 5, FLOOR + CFG.PAD + 2)), "R"), ("its pad (bought)", Wp((NX + 26, CFG.MW, FLOOR + 2)), "R"), ("gripper_leg", p_claw("FL"), "R"), ("gripper_leg", p_claw("FR"), "L"),
               ("basket", Wp((25, HW, RIM)), "R")])
    r6 = shot("d", items(handle_deg=90.0, lift=40.0, extra=load(40.0), nose="scoop"), (-35, 0, 38), (-0.72, 0.52, 0.46), 820,
              [("duster", p_dust(), "R"), ("mop_leg", p_mopl(), "R"), ("basket (lifted off)", Wp((0, HW, RIM + 40)), "L"), ("gripper_leg", p_claw("FL"), "L"), ("scoop", Wp((NX + 26, 0, FLOOR + 12)), "L")])
    # every different printed part once, as printed pieces lie on a table
    NICE = dict(gripper_body="gripper_chassis: body", gripper_jaw="gripper_chassis: jaw", scoop="scoop", mop_chassis="mop_chassis", duster="duster", mop_leg="mop_leg", basket="basket",
                handle="basket handle", cshin="gripper_leg (claw shin)", finger="gripper_leg (finger)")
    order = [("tub", ("tub", "rail_nose")), ("deck", ("deck",)), ("basket", ("basket",)), ("handle", ("handle",)), ("scoop", ("scoop",)), ("mop_chassis", ("mop_chassis",)),
             ("gripper_body", ("gripper_body",)), ("gripper_jaw", ("gripper_jaw",)), ("coxa", ("coxa",)), ("coxa", ("coxa",)), ("link", ("link",)), ("link", ("link",)),
             ("cshin", ("cshin",)), ("cshin", ("cshin",)), ("finger", ("finger",)), ("finger", ("finger",)), ("shin", ("shin", "rail_shin")), ("shin", ("shin", "rail_shin")),
             ("duster", ("duster",)), ("mop_leg", ("mop_leg",)), ("shoe", ("shoe",)), ("fpad", ("fpad",)), ("boot", ("boot",)), ("bush", ("bush",))]
    lay, marks, x, y, rowh, seen, LW = [], [], 0.0, 0.0, 0.0, {}, 330.0
    for n, group in order:
        plo, phi = info[n][1], info[n][2]
        mir = seen.get(n, 0) % 2 == 1
        seen[n] = seen.get(n, 0) + 1
        dx, dy = phi[0] - plo[0], phi[1] - plo[1]
        if x + dx > LW:
            x, y, rowh = 0.0, y + rowh + 14, 0.0
        M = Tr(x - plo[0], y + (phi[1] if mir else -plo[1]), -plo[2]) @ (MIRY if mir else np.eye(4))
        lay += [(g, M) for g in group]
        if n in NICE and not mir:
            marks.append((NICE[n], (x + dx / 2, y + dy / 2, phi[2] - plo[2])))
        x, rowh = x + dx + 14, max(rowh, dy)
    D = y + rowh
    C = Tr(-LW / 2, -D / 2, 0)                                              # centred on the floor plane
    lay = [(n, C @ M) for n, M in lay]
    marks = [(tx, (p[0] - LW / 2, p[1] - D / 2, p[2])) for tx, p in marks]
    r7 = shot("e", lay, (0, 0, 0), (-0.12, 0.45, 0.88), 0.80 * max((LW + 60) / 0.37, (D + 60) / 0.235), marks)
    r8 = shot("f", items(handle_deg=90.0, lift=45.0, jaw=T6.PHI_OPEN, nose_off=34.0, shin_off=22.0), (5, 0, 40), (0.70, 0.50, 0.52), 900,
              [("gripper_chassis (off its rail)", Wp((G6.XS + 34, G6.YC, G6.ZE + 14)), "L"), ("basket", Wp((0, HW, RIM + 45)), "L"), ("gripper_leg", p_claw("FL"), "R"), ("gripper_leg", p_claw("FR"), "L"),
               ("duster (off its rail)", p_dust(22.0), "R")])
    lc.sheet(os.path.join(OUT if not PIC else lc.TMP, "assembly.png"), "Claw legs and a lift-off basket, MG92B size: the complete printed set with the six starting tools",
             [f"Standing {hi2[0] - lo2[0]:.0f} x {hi2[1] - lo2[1]:.0f} x {hi2[2]:.0f} mm without clip-on tools, {bare:.0f} g; {tot:.0f} g with chassis gripper, duster and leg mop (no battery). Basket {ml:.0f} ml, {bricks} loose 2x4 bricks.",
              f"{npieces} printed pieces from {nfiles} files. 15 x MG92B-size servos. Front knee {100 * TQ['full'][0] / bm.STALL:.0f} % of stall in a trot with the heaviest tools and the basket full. Tools go on by hand, one M3 each; nose tools one at a time. CAD only."],
             [(r1, "1. Whole robot: gripper_chassis on the nose, two gripper_leg, basket, duster, mop_leg\nLeft claw open 40 deg. mop_leg is behind (panel 6). Nose tools alternate: panels 4 and 5."),
              (r2, f"2. gripper_chassis: jaws open {R6['open']:.0f} mm, {R6['jaw_z'][0]:.1f} mm above the floor with the robot standing\nOne more servo hangs shaft down under the plate; the orange jaw sits on its horn."),
              (r3, "3. gripper_chassis shut on a 2x4 brick lying on the floor ahead of the nose\nStanding stance as drawn; no crouch is needed."),
              (r4, f"4. scoop on the nose rail instead: lip {T6.LIP_Z:.0f} mm above the floor, mouth {2 * (CFG.SCW - T6.WALL_T):.0f} mm\nThe walk pushes things in."),
              (r5, f"5. mop_chassis on the nose rail instead: {2 * CFG.MW:.0f} x {CFG.MD:.0f} mm pad (blue, bought) on the floor\nThe pad is dragged as the robot walks."),
              (r6, "6. From behind: duster (yellow cloth, bought) and mop_leg (blue pad, bought)\nOn the two rear shin rails. Basket lifted off by its handle."),
              (r7, "7. Every different printed part once (quantities in PARTS.md)\ngripper_leg = claw shin with finger, shoe and pad. Dark parts are TPU."),
              (r8, "8. Pulled apart: basket up, chassis gripper and rear tools off their rails\nOne M3 each; the rail's nut stays in the robot.")],
             [("tub", COLOURS["tub"]), ("lid", COLOURS["deck"]), ("basket", COLOURS["basket"]), ("hip bracket", COLOURS["coxa"]), ("thigh", COLOURS["link"]), ("shin / claw shin", COLOURS["shin"]),
              ("finger", COLOURS["finger"]), ("gripper_chassis", COLOURS["gripper_body"]), ("its jaw", COLOURS["gripper_jaw"]), ("scoop", COLOURS["scoop"]), ("mops", COLOURS["mop_chassis"]),
              ("pads (bought)", COLOURS["pad_chassis"]), ("duster", COLOURS["duster"]), ("cloth (bought)", COLOURS["soft_duster"]), ("servos", "#2f5fc0"), ("leads", "#c8372d"), ("TPU", "#141416")], cols=2)
    log(f"assembly.png written, {time.time() - T0:.0f} s; {'ALL PASSED' if not fails else 'FAILED: ' + '; '.join(fails)}")
