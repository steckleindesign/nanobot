"""Round-4 design "r4_trash_bin" (2026-12-23): trash pickup. A lidded bin on the back, closed by three spring flaps the claw pushes
through. CONCEPT FOR REVIEW ONLY. TOOLS ARE SWAPPED BY HAND ONLY; for the trash run both tools are on the robot, one per front leg.

Chassis, hips, thighs and rear legs: sprawl_stacked_knee, unchanged. Front shins: stack_leg_claw's claw body (micro servo lying in a head
under the ankle, thumb = walking sole) with a wider foot, no rail on the thumb (it would hit the bin's rim) and one of two moving jaws:
  grab   front left: a bowed, 38 mm wide, three-tined grabber finger lined with TPU. The bow keeps its lower end nearly upright when
         it is open 35-40 deg, so a 30-35 mm wide thing is squeezed square and not pushed out as by stack_leg_claw's straight finger.
  scoop  front right: a square bucket with side walls. It swings shut against the thumb close above the floor and carries small stuff
         by enclosing it, not by friction. It walks held open WALK_S deg, so the bucket's floor stays off the ground.
Bin (all on the stock lid, spigot in the lid's window as r4_claw_basket's basket):
  bin    one printed tub between the four hip stacks, scalloped round the circles they sweep, windows in its walls.
  bag    a small disposable bag as a liner, its cuff folded over the rim and clamped by the lid (PLACEHOLDER film).
  lid    frame that sits on the rim; round the rear flap a clear hood (room for the heap, and the owner sees when it is full).
  flaps  three, clear orange, meeting in the middle like the leaves of a double door. Front left and front right are hinged across the front hips'
         corners, square to the way that leg comes in, so the claw pushes the leaf down in front of itself and it turns into a chute
         under the claw; the rear one is hinged on the hood and gives way to the bulky end of what the claw holds.
  Hinged at their OUTER edges the flaps would hang open under gravity, so a light torsion spring on each pin shuts them: they
  SPRING shut, they do not fall shut. (A counterweight has no room: the hip stacks and the shin are where it would swing.)

ASSUMED: everything chassis_concept.py and stack_leg_claw.py assume (servo sizes, hole positions, TPU friction 0.5, 2 kg.cm micro servo);
boards 60 g (r4_common); 25 g screws, nuts, leads; crumpled tissue = 40 x 40 x 30 mm, 2 g, treated as rigid like the other objects (real trash squashes).
Leads, flap springs and latches are not drawn. Geometry and statics only.
Frames and angles: stack_leg_claw's (chassis X forward, Y left, z from the underside of the hip servos, floor at z = FLOOR).
Run: SHELL_TMP=<dir> uv run --with cadquery --with mitsuba --with numpy --with scipy --with pillow python r4_trash_bin.py [spp | check]"""
import sys, os, math, json, hashlib
import numpy as np
import cadquery as cq
HERE = os.path.dirname(os.path.abspath(__file__))
for p in ("..", "../stack_leg_claw", "../r4_claw_basket"):
    sys.path.insert(0, os.path.join(HERE, p))
import stack_leg_claw as d
import r4_claw_basket as b           # basket outline, sweep blade, body shift solver
import r4_common as r4
sk, cc, lc = d.sk, d.cc, d.lc
from stack_leg_claw import box, rbox, zc, yc, xc, Tr, Rz, Ry_up, mv, tf, boxed, hits, ext, clean, FLOOR, XH, YH, NX, DZ1, TIB, ZF0, SPLAY, A0, PSI0, FR_M, RL_M, RR_M, NYLON, TPU, PX, PZ, XM, XT1, RA, JW
b.BLH = 38.0                         # sweep blade a little narrower than r4_claw_basket's: the wide jaws swing past it
TMP, SLUG, PRE = lc.TMP, "r4_trash_bin", "r4tb"

# ---- jaws (shin frame) ----
JB = 19.0                            # half width of thumb foot and both jaws near the floor (round 3: 13)
SKIN = 1.2                           # TPU lining of the grabber finger
G_IN = [(-3.4, -40.7), (-7.0, -44.5), (-13.5, -51.0), (-16.0, -58.5), (-14.0, -66.5), (-8.0, -73.0), (-3.0, -75.5)]    # its inner face, shut
G_OUT = [(-4.6, -77.2), (-10.5, -76.0), (-17.2, -68.0), (-19.4, -58.5), (-16.6, -49.0), (-12.6, -42.3)]                 # its back
S_IN = [(-3.4, -40.7), (-9.0, -46.0), (-20.5, -55.0), (-22.0, -60.0), (-22.0, -73.5), (-18.5, -77.0), (-3.0, -77.6)]   # scoop, inside
S_OUT = [(-3.0, -78.8), (-19.5, -78.8), (-24.4, -74.0), (-24.4, -58.8), (-22.5, -53.0), (-12.6, -42.3)]
WALK_S = 20.0                        # the scoop is held this far open while walking
# ---- bin (chassis frame) ----
WT = b.WT
RIM = b.RIM                          # level of the knee servos' tops
ZR = RIM                             # top of the bin's wall
FOLD = 0.4                           # bag cuff's fold on the rim
ZL = ZR + 2.8                        # top of the lid frame and the flaps
ZH = ZR + 1.0                        # flap hinge
T0H, DH = 32.0, 37.4                 # flap hinge: direction from the hip axis (deg inward from straight back), distance from it
OA, OB, LF = 21.5, -24.0, 27.0       # hinge ends along the hinge, flap length
RISE = 32.0                          # shut, the flaps slope up this much towards the middle: a tent that covers trash held above the rim
LD = LF * math.cos(math.radians(RISE)) + 0.6     # their free edges, measured from the hinges
ZT = LF * math.sin(math.radians(RISE)) + 1.6     # height of the clear hood and the rear flap over the lid frame
HFX = 5.0                            # hood: front face beside the front flaps
RHX, RHY = -28.0, 34.0               # rear flap: hinge line across the hood, half width
FT = 1.4
FMAX = RISE + min(80.0, math.degrees(math.asin(min(1.0, (ZH - DZ1 - WT - 1.5) / LF))))      # free edge at least 1.5 mm off the bin's floor
N = -np.array([math.cos(math.radians(T0H)), math.sin(math.radians(T0H))])
TT = np.array([N[1], -N[0]])         # along the hinge, towards the bin's side wall
HC2 = np.array([XH, YH]) + DH * N
SP_K = 1.5                           # ASSUMED: each spring shuts its flap with this many times the flap's own weight moment
MARGIN = 15.0

def yz_mask(w0, w1, zt, zs, z_lo, r=5.0):     # width profile: w0 above zt, w1 below zs, rounded lower corners
    P = [(-w0, 0), (w0, 0), (w0, zt), (w1, zs)] + d.arcpts(w1 - r, z_lo + r, r, 0, -90, 7) + d.arcpts(-w1 + r, z_lo + r, r, 270, 180, 7) + [(-w1, zs), (-w0, zt)]
    return cq.Workplane("YZ").polyline([tuple(map(float, p)) for p in P]).close().extrude(80).translate((-50, 0, 0))
_cshin, _shoe = d.cshin, d.shoe
def cshin():
    s = _cshin().cut(box(XT1 + 0.01, XT1 + 6, -9, 9, d.RZ0 - 1, d.RZ1 + 1))
    wide = ext(d.poly_core(), -JB, JB).intersect(yz_mask(JW, JB, -47.0, -57.0, -76.6)).cut(box(-10, 20, -JW + 0.5, JW - 0.5, -90, 0))
    return s.union(wide)
def shoe():
    m = yz_mask(JW, JB, -47.0, -57.0, -TIB)
    return ext(d.poly_thumb(), -JB, JB).intersect(m).cut(cshin()).cut(ext(d.poly_core(), -JW, JW))
def skin_poly():
    I = np.array(G_IN)
    o = []
    for i, p in enumerate(I):
        t = I[min(i + 1, len(I) - 1)] - I[max(i - 1, 0)]
        t /= np.linalg.norm(t)
        o.append(p + SKIN * np.array([t[1], -t[0]]) * (1 if i else 0.2))
    return I, np.array(o)
def root():
    return ext(d.poly_root(), d.YR0, d.YR1).union(box(d.XB - 1.5, -5.5, JW - 0.5, d.YR0 + 0.5, -48.0, -44.0)).union(yc(PX, PZ, d.BOSS_R, d.YR1 - 0.5, d.PY1 - 0.3))
def grab():
    f = ext(clean(G_IN + G_OUT), -JB, JB).intersect(yz_mask(JW, JB, -47.0, -57.0, -77.3))
    for y in (-6.4, 6.4):
        f = f.cut(rbox(-30, 0, y - 2.0, y + 2.0, -79.9 + 5.4, -53.0, 1.9, "|X"))
    return f.union(root()).cut(grabpad()).cut(yc(PX, PZ, 1.6, d.YR0 - 1, d.PY1 + 1))
def grabpad():
    I, O = skin_poly()
    p = ext(clean(list(map(tuple, I[1:])) + list(map(tuple, O[1:][::-1]))), -JB, JB).intersect(yz_mask(JW, JB, -47.0, -57.0, -77.3))
    for y in (-6.4, 6.4):
        p = p.cut(rbox(-30, 0, y - 2.0, y + 2.0, -74.5, -53.0, 1.9, "|X"))
    return p
def scoop():
    m = yz_mask(JW, JB, -47.0, -57.0, -78.9, 2.0)
    f = ext(clean(S_IN + S_OUT), -JB, JB).intersect(m)
    side = ext(clean([(XM - 0.1, -78.8), (XM - 0.1, -56.0), (-9.0, -52.0), (-22.6, -53.6), (-24.4, -58.8), (-24.4, -74.0), (-19.5, -78.8)]), -JB, JB).intersect(m).cut(box(-60, 10, -JB + 1.8, JB - 1.8, -90, 0))
    return f.union(side).union(root()).cut(yc(PX, PZ, 1.6, d.YR0 - 1, d.PY1 + 1))
def scooplip():                      # TPU lip on the thumb side of the bucket's floor
    return box(XM - 0.05, XM, -JB + 3, JB - 3, -78.8, -77.6)
# --- the claw body with the grabber finger replaces round 3's claw in its own module, so its grasp search and range checks run on it
d.cshin, d.shoe, d.finger, d.fpad = cshin, shoe, grab, grabpad
d.poly_finger = lambda: clean(G_IN + G_OUT)
d.RP = 25.0                          # the whole inner face is rubber: only read by grasp()'s "both on rubber" test from here on
def tissue():
    return box(-20, 20, -20, 20, 0, 30).edges().fillet(14.0)
OBJ = ("wrapper", "o_cap", "tissue", "brick", "small brick")
NAME = {"o_cap": "cap"}
d.OBJ2D["tissue"], d.OBJ_H["tissue"] = d.rounded(40, 30, 14.0), 30.0
OB_G = dict(b.OB_G, tissue=2.0)

# ---------------------------------------------------------------- bin
def flap_poly(g=0.0):                # left flap in plan; g shrinks it all round for clearance
    P = lambda o, l: HC2 + o * TT + l * N    # (drawn flat; shut it is turned up by RISE)
    A, B, E = P(OA - g, 0), P(OB + g, 0), P(OA - g, LF - g)
    y0 = 0.3 + g
    b2 = B + N * (B[1] - y0) / -N[1]
    e2 = E - TT * (E[1] - y0) / TT[1]
    return [tuple(map(float, p)) for p in (A, B, b2, e2, E)]
def prism(P, z0, z1):
    return cq.Workplane("XY").workplane(offset=z0).polyline(P).close().extrude(z1 - z0)
def along(o0, o1, r, l=0.0, z=ZH):   # cylinder along the hinge line
    a = HC2 + o0 * TT + l * N
    return cq.Workplane(obj=cq.Solid.makeCylinder(r, o1 - o0, cq.Vector(a[0], a[1], z), cq.Vector(TT[0], TT[1], 0)))
def flap():
    f = prism(flap_poly(0.5), ZL - FT, ZL)
    P = lambda o, l: tuple(map(float, HC2 + o * TT + l * N))
    f = f.union(along(OB + 4.0, -8.0, 1.8)).union(along(8.0, OA - 4.0, 1.8))
    f = f.union(prism([P(-14, 9), P(-11.5, 9), P(-7, 23), P(-9.5, 23)], ZL - FT - 1.2, ZL - FT + 0.1)).union(prism([P(12, 9), P(14.5, 9), P(10.5, 23), P(8, 23)], ZL - FT - 1.2, ZL - FT + 0.1))    # stiffening ribs
    return f.cut(along(OB - 5, OB + 3.8, 2.3)).cut(along(OA - 3.8, OA + 5, 2.3)).cut(along(OB - 5, OA + 5, 0.85))
def pin():
    return along(OB, OA, 0.75)
ZH3 = ZL + ZT - FT / 2 - 1.2         # rear flap's hinge height
def rear_poly(g=0.0):                # plan between the front flaps' free edges and the rear hinge
    P = lambda o, q: HC2 + o * TT + q * N
    E = P(OA, LD)
    ax = HC2[0] - (LD + N[1] * HC2[1]) / -N[0]      # where the free edges cross the centre line
    h = [(RHX, RHY - g), (E[0] + (RHY - g - E[1]) * TT[0] / TT[1] - g, RHY - g), (E[0] - g, E[1] - g * 0.3), (ax - 1.6 * g, 0.0)]
    return [tuple(map(float, q)) for q in h + [(x, -y) for x, y in h[:3][::-1]]]
def flapb():                         # rear flap, drawn shut (level)
    f = prism(rear_poly(0.6), ZL + ZT - FT - 0.5, ZL + ZT - 0.5)
    k = yc(RHX, ZH3, 1.7, -RHY + 4.4, RHY - 4.4)
    return f.union(k).union(box(-20, -8, -10.6, -9, ZL + ZT - FT - 1.6, ZL + ZT - FT - 0.4)).union(box(-20, -8, 9, 10.6, ZL + ZT - FT - 1.6, ZL + ZT - FT - 0.4)).cut(yc(RHX, ZH3, 0.85, -40, 40)).cut(mirror_all(box(RHX - 3, RHX + 2.5, RHY - 4.2, RHY + 1, 0, 200)))
FMAXB = 68.0
def M_flapb(a):
    return Tr(RHX, 0, ZH3) @ Ry_up(-a) @ Tr(-RHX, 0, -ZH3)
def M_flap(a, side=1):               # a = degrees pushed down from shut; side -1 = right flap (mirror image)
    t, h = np.array([TT[0], TT[1], 0]), np.array([HC2[0], HC2[1], ZH])
    v = np.array([N[0], N[1], 0])
    for s in (1, -1):
        r = math.radians(abs(a - RISE)) * s
        K = np.array([[0, -t[2], t[1]], [t[2], 0, -t[0]], [-t[1], t[0], 0]])
        R = np.eye(3) + math.sin(r) * K + (1 - math.cos(r)) * K @ K
        if (R @ v)[2] * (a - RISE) <= 0:
            break
    M = np.eye(4)
    M[:3, :3], M[:3, 3] = R, h - R @ h
    return FR_M @ M if side < 0 else M
def mirror_all(w):
    return w.union(w.mirror("XZ"))
def cavity():
    return b.plan(WT, DZ1 + WT, ZR).union(rbox(-b.SX + WT, b.SX - WT, -b.SY + WT, b.SY - WT, DZ1 - b.SPIG + WT, DZ1 + WT + 0.1, 3.0))
def tubbin():
    w = b.plan(0, DZ1 + 0.1, ZR).union(rbox(-b.SX, b.SX, -b.SY, b.SY, DZ1 - b.SPIG, DZ1 + 0.2, 4.6)).cut(cavity().union(b.plan(WT, ZR - 0.1, ZR + 1)))
    z0, z1 = DZ1 + 4.0, ZR - 7.0
    for x0, x1 in ((-29.0, -10.5), (-8.0, 8.0), (10.5, 29.0)):
        w = w.cut(rbox(x0, x1, -b.HW - 1, b.HW + 1, z0, z1, 4.0, "|Y"))
    w = w.cut(rbox(-b.HX - 1, b.HX + 1, -5.5, 5.5, z0, z1, 3.0, "|X"))
    for sy in (1, -1):                                                       # grip lips to lift it off by
        y0, y1 = sorted((sy * (b.HW - 0.5), sy * (b.HW + 5.0)))
        w = w.union(rbox(-17, 17, y0, y1, ZR - 5.2, ZR - 2.6, 1.2))
    return w
def bag():
    o = b.plan(WT + 0.15, DZ1 + WT + 0.1, ZR + 0.1).cut(b.plan(WT + 0.65, DZ1 + WT + 0.6, ZR + 1))
    cuff = b.plan(-0.5, ZR - 2.4, ZR + FOLD).cut(b.plan(-0.02, ZR - 5, ZR)).cut(b.plan(WT + 0.65, ZR - 5, ZR + 1))
    return o.union(cuff)
def lid():
    l = b.plan(0, ZR + FOLD + 0.02, ZL)
    hole = prism(flap_poly(0.0), ZR - 5, ZL + 1).union(along(OB + 3.7, OA - 3.7, 2.2))
    l = l.cut(mirror_all(hole)).cut(box(-0.0, 47.0, -0.4, 0.4, ZR - 1, ZL + 1))
    l = l.cut(hood_plan(WT + 1.2, ZR - 1, ZL + 1, HFX - 1.4, 3.2)).cut(prism(rear_poly(-1.0), ZR - 1, ZL + 1))    # open under the hood
    for sy in (1,):                                                          # cheeks closing the gable between a raised flap and the frame
        P = lambda o, q: tuple(map(float, HC2 + o * TT + q * N))
        w = prism([P(OA + 0.5, 3), P(OA + 1.7, 3), P(OA + 1.7, LD - 0.3), P(OA + 0.5, LD - 0.3)], ZL - 0.5, ZL + 40)
        slope = cq.Workplane("XZ").polyline([(0, ZL - 2), (200, ZL - 2), (200, ZL + 200 * math.tan(math.radians(RISE))), (0, ZL + 0.3)]).close().extrude(120, both=True)
        ang = math.degrees(math.atan2(N[1], N[0]))
        w = w.intersect(slope.rotate((0, 0, 0), (0, 0, 1), ang).translate((float(HC2[0]), float(HC2[1]), 0))).intersect(b.plan(0.0, ZL - 1, ZL + 40))
        l = l.union(mirror_all(w))
    skirt = b.plan(WT + 1.0, ZR - 2.4, ZR + FOLD + 0.1).cut(b.plan(WT + 2.2, ZR - 3, ZR + 1)).intersect(box(-80, -34, -60, 60, 0, 200))
    lugs = along(OB, OB + 3.5, 1.8).union(along(OA - 3.5, OA, 1.8)).cut(along(OB - 5, OA + 5, 0.8))
    lugs = lugs.intersect(b.plan(0.3, ZR - 3, ZL + 3))
    return l.union(skirt).cut(mirror_all(along(OB - 1, OA + 1, 0.8))).union(mirror_all(lugs))
def hood_plan(t_, z0, z1, xf, off):  # plan of the hood: the bin's outline behind xf, less the strips of the two front flaps (off = room beside them)
    P = lambda o, q: tuple(map(float, HC2 + o * TT + q * N))
    s = prism([P(OB - 60, -40), P(OA + off, -40), P(OA + off, LD + 0.2), P(OB - 60, LD + 0.2)], z0 - 1, z1 + 1).intersect(box(-90, 90, 0, 90, z0 - 1, z1 + 1))
    return b.plan(t_, z0, z1).intersect(box(-80, xf, -60, 60, z0, z1)).cut(mirror_all(s))
def dome():                          # clear hood round the rear flap: walls outside, open below; the front flaps' cheeks belong to the lid
    o = hood_plan(1.0, ZL + 0.02, ZL + ZT, HFX, 1.9)
    for q in (3.5, 2.0, 1.0):
        try:
            w = o.edges("|X or |Y").edges(">Z").fillet(q)
            if w.val().isValid():
                o = w
                break
        except Exception:
            pass
    o = o.cut(hood_plan(2.4, ZL - 0.03, ZL + ZT - 1.4, HFX - 1.4, -5.0))
    o = o.cut(prism(rear_poly(0.0), ZL + 1, ZL + 60)).cut(yc(RHX, ZH3, 2.2, -RHY + 4.0, RHY - 4.0)).cut(box(RHX - 0.2, RHX + 5, -RHY, RHY, ZL + 1, ZL + 60))
    lug = yc(RHX, ZH3, 1.8, RHY - 3.8, RHY + 1.0).union(box(RHX - 1.8, RHX + 1.8, RHY - 0.2, RHY + 1.4, ZH3, ZL + ZT - 0.5))
    o = o.union(mirror_all(lug)).cut(yc(RHX, ZH3, 0.8, -40, 40))
    return cq.Workplane(obj=max(o.solids().vals(), key=lambda q: q.Volume()))

BIN = ("tubbin", "bag", "lid", "dome", "pins")
TOOLS = dict(grab=("grab", "grabpad"), scoop=("scoop", "scooplip"))
COL = dict(b.COL, tubbin="#f7f3e8", bag="#bfe0ee", lid="#2f9e6e", dome="#dfeef5", flap="#f28c28", flapb="#f28c28", pins="#8d9095", grab="#e9e4d8", grabpad="#141416", scoop="#f5c542", scooplip="#141416",
           wrapper="#d0170f", w_blue="#1f4fd0", w_silver="#d9dde4", w_yellow="#f5b50f", tissue="#fbfbfa", o_cap="#0f7ad0", c_red="#d0170f", c_yellow="#f5b50f")

def legitems(S, pose, tool, held=None):       # claw leg with a chosen moving jaw
    th, al, ps, ph = pose
    m = d.leg_mats(th, al, ps, ph)
    it = [(n, S @ m[g]) for g in ("fixed", "coxa", "thigh") for n in d.GROUPS_C[g]] + [(n, S @ m["shin"]) for n in d.CLAW_FIXED] + [(n, S @ m["finger"]) for n in TOOLS[tool]]
    return it + ([(held[0], S @ m["shin"] @ held[1])] if held else [])
WALK = dict(grab=(SPLAY, A0, PSI0, 0.0), scoop=(SPLAY, A0, PSI0, WALK_S))
def robot(q=None, fl=None, held=None, tool="grab", T=None, fr=None, flaps=(0.0, 0.0, 0.0), bin_on=True, blade=True, extra=()):
    """tool = what the front left leg wears; the front right wears the other one."""
    other = "scoop" if tool == "grab" else "grab"
    q = q or dict(FR=(SPLAY, A0, PSI0), RL=(SPLAY, A0, PSI0), RR=(SPLAY, A0, PSI0))
    P = Tr(0, 0, -FLOOR) if T is None else T
    it = [(n, P) for n in d.BODY] + [(n, P @ M) for n, M in extra]
    if bin_on:
        it += [(n, P) for n in BIN] + [("flap", P @ M_flap(flaps[0])), ("flap", P @ M_flap(flaps[1], -1)), ("flapb", P @ M_flapb(flaps[2]))]
    if blade:
        it += [("blade", P), ("lip", P)]
    it += legitems(P, fl or WALK[tool], tool, held) + legitems(P @ FR_M, tuple(q["FR"]) + (WALK[other][3],), other)
    return it + d.stock_items(P @ RL_M, q["RL"]) + d.stock_items(P @ RR_M, q["RR"])

def grams(n, info):
    if n == "pins":
        return info[n][0] / 1000 * 7.85
    if n in ("grabpad", "scooplip", "tissue") or n in OB_G:
        return OB_G[n] if n in OB_G else info[n][0] / 1000 * TPU
    if n in ("w_blue", "w_silver", "w_yellow"):
        return 3.0
    if n in ("c_red", "c_yellow"):
        return 2.0
    if n == "bag":
        return 2.0                                                           # ASSUMED
    return b.grams(n, info)
def centre(info, items, load=0.0):
    L = [(grams(n, info), mv(M, info[n][3][None])[0]) for n, M in items] + [(b.FIX_G, (0, 0, 15.0))]
    return r4.com(L + ([(load, (0, 0, 55.0))] if load else []))

# ---------------------------------------------------------------- rigid trash in the bin: straight drops, boxes against boxes
HALF = {"wrapper": (25, 17.5, 10), "o_cap": (15, 15, 6), "brick": (15.9, 7.9, 5.7), "small brick": (7.9, 7.9, 5.7)}
def apart2(c, R, h, q, Q, hq, g=0.1):
    A = [R[:, :, i] for i in range(3)] + [np.broadcast_to(Q[:, i], c.shape) for i in range(3)] + [np.cross(R[:, :, i], Q[:, j]) for i in range(3) for j in range(3)]
    A = np.stack(A, 1)
    n = np.linalg.norm(A, axis=2)
    ra = np.abs(np.einsum("kax,kxi->kai", A, R)) @ np.array(h) + np.abs(A @ Q) @ np.array(hq)
    return ((np.abs(np.einsum("kax,kx->ka", A, q - c)) > ra + g * n) & (n > 1e-6)).any(1)
def roof_over(Q):                    # height of the free room over plan points Q: under the shut flaps, the hood or the flat lid frame
    Qa = np.column_stack([Q[:, 0], np.abs(Q[:, 1])])
    l, o = (Qa - HC2) @ N, (Qa - HC2) @ TT
    back = d.pip(Q, np.array(rear_poly(0.0))) | ((Q[:, 0] < HFX - 1.4) & ~((l < LD) & (o < OA + 1.9)))
    return ZL + np.where(back, ZT - FT - 1.8, np.where((l > 0) & (o < OA) & (o > OB), np.clip(l, 0, LD) * math.tan(math.radians(RISE)) - 3.0, -3.0))
def pack(seq, seed=3, batch=4000):
    """seq: kinds in the order they go in. Each keeps the lowest of the batch. All corners inside the bag and under the shut flaps
    and hood (corners only: a long thing could still touch between two of them)."""
    rng = np.random.default_rng(seed)
    P1 = b.poly_in(WT + 0.8)
    out = []
    for kind in seq:
        h = np.array(HALF[kind], float)
        rr = 0.8 if kind == "wrapper" else 1.0                               # the wrapper's corners are rounded 6 mm: its box corners count at 0.8
        def free(c, R):
            K = c[:, None] + np.einsum("kij,nj->kni", R, b.CORN * h * [rr, rr, 1])
            ok = d.pip(K[:, :, :2].reshape(-1, 2), P1).reshape(len(c), 8).all(1) & (K[:, :, 2] <= roof_over(K[:, :, :2].reshape(-1, 2)).reshape(len(c), 8)).all(1) & (K[:, :, 2].min(1) >= DZ1 + WT + 0.7)
            for k2, q, Q in out:
                if ok.any():
                    ok[ok] = apart2(c[ok], R[ok], h, q, Q, HALF[k2])
            return ok
        yaw, az, tilt = rng.uniform(0, 360, batch), rng.uniform(0, 360, batch), np.abs(rng.normal(0, 14, batch)) * (len(out) > 1)
        R = np.array([(Rz(a) @ Ry_up(t) @ Rz(y))[:3, :3] for a, t, y in zip(az, tilt, yaw)])
        c = np.column_stack([rng.uniform(-b.HX, b.HX, batch), rng.uniform(-b.HW, b.HW, batch), ZL + ZT - 3.5 - np.abs(R[:, 2]) @ h])
        for _ in range(30):                                                  # start as high as the roof lets it
            k = free(c, R)
            if k.all():
                break
            c[~k, 2] -= 0.7
        c, R = c[k], R[k]
        if not len(c):
            break
        for dz in (0.6, 0.1):
            live = np.ones(len(c), bool)
            while live.any():
                t = c[live] - [0, 0, dz]
                f = free(t, R[live])
                i = np.nonzero(live)[0]
                c[i[f]] = t[f]
                live[i[~f]] = False
        j = np.argmin(np.round(c[:, 2]) - 0.03 * np.hypot(c[:, 0], c[:, 1]))
        out.append((kind, c[j].copy(), R[j].copy()))
    res = []
    for kind, c, R in out:
        M = np.eye(4)
        M[:3, :3], M[:3, 3] = R, c
        res.append((kind, (M @ Tr(0, 0, -HALF[kind][2])).tolist()))
    return res

# ---------------------------------------------------------------- pick through the flap
def claw_parts(s, tool):             # solids with the chosen jaw under the names the round-3 checks use
    return s if tool == "grab" else dict(s, finger=s["scoop"], fpad=s["scooplip"])
def moving(s2, pose, held):          # claw + object placed at a pose
    m = d.leg_mats(*pose)
    o = {n: tf(s2[n], m["shin"]) for n in ("cshin", "cap", "shoe")}
    o.update({n: tf(s2[n], m["finger"]) for n in d.CLAW_MOVING})
    if held:
        o["held"] = tf(s2[held[0]], m["shin"] @ held[1])
    return boxed(o)
def flap_at(s, i, a):                # solid of flap i (0 left, 1 right, 2 rear) pushed down a deg
    if i == 2:
        return tf(s["flapb"], M_flapb(a))
    w = tf(s["flap"], M_flap(a))
    return w if i == 0 else w.mirror("XZ")
def push(s, G):
    """How far each flap has to swing down to be clear of the placed solids G. None = one would have to go past its stop."""
    out = []
    for i in range(3):
        top = FMAXB if i == 2 else FMAX
        test = lambda a: hits(boxed({"flap": flap_at(s, i, a)}), G)
        a = 0.0
        while a < top and test(a):
            a = min(a + 5.0, top)
        if a == top and test(top):
            return None
        while a >= 1.0 and not test(a - 1.0):
            a -= 1.0
        out.append(a)
    return tuple(out)
def dense_pts(sol):
    vs, _ = sol.val().tessellate(0.1, 0.3)
    return np.array([[v.x, v.y, v.z] for v in vs])

def drop_pose(s, tool, held, phi, fixed_body, others, R, hr=(5.0, 70.0), opens=(25.0, 18.0, 12.0)):
    s2 = claw_parts(s, tool)
    Pc = np.vstack([dense_pts(s2[n]) for n in ("cshin", "shoe", "cap")] + [mv(d.Rd(phi), dense_pts(s2["finger"]))])
    Po = mv(held[1], dense_pts(s2[held[0]]))
    Pc = np.vstack([Pc, Po])
    F = np.array(flap_poly(0.0))
    F2 = F * [1, -1]
    slot, F3 = np.array([(46, -1.6), (46, 1.6), (-4, 1.6), (-4, -1.6)]), np.array(rear_poly(0.0))
    c = []
    for th in np.arange(hr[0], hr[1] + 0.1, 2.5):
        for al in np.append(np.arange(80.0, R["knee"][1], 2.0), R["knee"][1]):
            for ps in np.concatenate([np.arange(0, 8, 1.0), np.arange(8, 30, 3.0)]) + R["ankle"][0]:
                M = Tr(XH, YH, 0) @ Rz(th) @ d.M_shin(al, ps)
                po = mv(M, Po)
                co = (po.max(0) + po.min(0)) / 2
                if co[2] > ZL + 14.0 or abs(co[0]) > 48 or abs(co[1]) > 36:
                    continue
                P = mv(M, Pc)
                if P[:, 2].min() < DZ1 + WT + 2.5:
                    continue
                Q = P[(P[:, 2] < ZL - 0.3) & (P[:, 2] > ZR - 1)][:, :2]
                bad = 0 if not len(Q) else int((~(d.pip(Q, F) | d.pip(Q, F2) | d.pip(Q, F3) | d.pip(Q, slot))).sum())
                if bad > 25:
                    continue
                c.append((bad > 0, round(co[2]), abs(co[1]) + abs(co[0] - 8), float(th), float(al), float(ps), co.tolist(), float(po[:, 2].min())))
    c.sort()
    why = {}
    for n, (_, _, _, th, al, ps, co, zlo) in enumerate(c[:260]):
        bad = d.claw_hits(s2, fixed_body, (th, al, ps, phi), None, held=held)
        if bad:
            for h in bad:
                why[h] = why.get(h, 0) + 1
            continue
        G = moving(s2, (th, al, ps, phi), held)
        f = push(s, G)
        if f is None:
            why["flap past its stop"] = why.get("flap past its stop", 0) + 1
            continue
        for op in opens:
            if [h for h in d.claw_hits(s2, fixed_body, (th, al, ps, phi + op), None) if "finger" in h or "fpad" in h]:
                continue
            f2 = push(s, moving(s2, (th, al, ps, phi + op), None))
            if f2 is None:
                continue
            if d.claw_hits(s2, fixed_body, (th, al, ps, phi), others, held=held):
                break
            return dict(q=(th, al, ps), flaps=f, open=op, flaps_open=f2, centre=co, low=zlo, n=len(c), tried=n + 1)
        why["jaw cannot open"] = why.get("jaw cannot open", 0) + 1
    return dict(q=None, n=len(c), why=why)
HOV = 32.0
def path_of(pick, dp, phi):          # floor -> over the flaps -> straight down through them on the knee alone
    a, c = np.array(pick), np.array(dp["q"])
    h = c - [0, HOV, 0]
    return [tuple(float(v) for v in a + (h - a) * t) + (phi,) for t in np.linspace(0, 1, 9)] + [tuple(float(v) for v in h + (c - h) * t) + (phi,) for t in np.linspace(0, 1, 7)[1:]]

def leg_solids(s, k, q, tool="scoop"):        # stance legs; FR wears `tool`
    if k == "FR":
        it, ax = legitems(np.eye(4), tuple(q) + (WALK[tool][3],), tool), ["XZ"]
    else:
        it, ax = [(n, m) for n, m in d.stock_items(np.eye(4), q)], {"RL": ["YZ"], "RR": ["XZ", "YZ"]}[k]
    out = {}
    for n, M in it:
        w = tf(s[n], M)
        for a in ax:
            w = w.mirror(a)
        out[f"{k} {n}"] = w
    return out

def scoop_hold():                    # small brick lying in the shut bucket: object frame -> shin frame
    return Tr(-11.0, 0, -76.4)

def stage1(s, chassis):              # what does not depend on the bin: ranges and grasps (slow, cached apart)
    R, G = {}, {}
    R["knee"] = d.sweep(lambda x: d.claw_hits(s, chassis, (SPLAY, x, PSI0, 0.0)), A0)
    R["ankle"] = d.sweep(lambda x: d.claw_hits(s, {}, (SPLAY, 20.0, x, 0.0), pairs=(("thigh", "shin"), ("thigh", "finger"))), PSI0, span=235)
    s2 = claw_parts(s, "scoop")
    R["ankle_s"] = d.sweep(lambda x: d.claw_hits(s2, {}, (SPLAY, 20.0, x, 0.0), pairs=(("thigh", "shin"), ("thigh", "finger"))), PSI0, span=235)
    R["finger_own"] = d.finger_limit(s, {}, WALK["grab"], own=True)
    R["scoop_own"] = d.finger_limit(s2, {}, WALK["grab"], own=True)
    R["lean"] = d.lean_range()
    print(R, flush=True)
    kr, ar = R["knee"][:2], (max(R["ankle"][0], -120.0), min(R["ankle"][1], 120.0))
    for o in OBJ:
        g, n_ok = d.best_grasp(o, min(R["finger_own"][0], 150.0), kr, ar)
        if g:
            g["n_ok"] = n_ok
            g["alpha"], g["psi"], g["in_range"] = d.leg_for(g, kr, ar)
            g["M"] = d.obj_matrix(g).tolist()
        G[o] = g
        print("grasp", o, g and {k: g.get(k) for k in ("sig", "hz", "phi", "margin", "F", "rubber", "alpha", "psi", "in_range", "n_ok")}, flush=True)
    return dict(R=R, G=G)

def analysis(s, info, pts):
    R = {}
    chassis = boxed({n: s[n] for n in d.BODY})
    binb = boxed({n: s[n] for n in BIN})
    w0 = tf(s["flap"], M_flap(0.0))
    fl0 = boxed({"flap L": w0, "flap R": w0.mirror("XZ"), "flap B": s["flapb"]})
    blade = boxed({n: s[n] for n in ("blade", "lip")})
    fixb = dict(chassis, **binb, **blade)
    allb = dict(fixb, **fl0)
    R["bin_static"] = hits(binb, chassis) + hits(fl0, binb) + hits({"flap B": fl0["flap B"]}, {k: fl0[k] for k in ("flap L", "flap R")}) + [h for i, a in enumerate(BIN) for h in hits({a: binb[a]}, {k: binb[k] for k in BIN[i + 1:]})]
    sw = []
    for a in np.append(np.arange(5, FMAX, 5), FMAX):
        w = tf(s["flap"], M_flap(a))
        sw += [f"{h} at {a:.0f}" for h in hits(boxed({"flap L": w, "flap R": w.mirror("XZ")}), binb)]
    for a in range(5, int(FMAXB) + 1, 10):
        sw += [f"{h} at {a}" for h in hits(boxed({"flap B": flap_at(s, 2, a)}), binb)]
    R["flap_swing"] = sw
    print("bin", R, flush=True)
    if "bin" in sys.argv:
        raise SystemExit
    st0 = {k: leg_solids(s, k, (SPLAY, A0, PSI0)) for k in b.MIRR}
    others = boxed({n: v for L in st0.values() for n, v in L.items()})
    R["stand"] = d.claw_hits(s, allb, WALK["grab"], others) + hits(others, allb)
    R["claw_self"] = hits(boxed({n: s[n] for n in ("grab", "grabpad")}), boxed({n: s[n] for n in d.CLAW_FIXED})) + ["scoop " + h for h in hits(boxed({n: s[n] for n in ("scoop",)}), boxed({n: s[n] for n in d.CLAW_FIXED}))]
    print("stand", R["stand"], R["claw_self"], flush=True)
    import inspect
    k1 = hashlib.md5(("".join(inspect.getsource(f) for f in (cshin, shoe, grab, grabpad, scoop, scooplip, root, skin_poly, yz_mask, tissue)) + repr((JB, SKIN, G_IN, G_OUT, S_IN, S_OUT, OBJ, d.OBJ2D["tissue"].tolist()))).encode()).hexdigest()
    c1 = os.path.join(TMP, f"{PRE}_stage1.json")
    S1 = json.load(open(c1)) if os.path.exists(c1) else {}
    if S1.get("key") != k1:
        S1 = dict(stage1(s, chassis), key=k1)
        json.dump(S1, open(c1, "w"), default=lambda o: o.tolist() if hasattr(o, "tolist") else float(o))
        S1 = json.load(open(c1))
    R.update(S1["R"])
    kr, ar = R["knee"][:2], (max(R["ankle"][0], -120.0), min(R["ankle"][1], 120.0))
    G = S1["G"]
    if "drop" not in sys.argv:
        R["hip"] = d.sweep(lambda t: d.claw_hits(s, allb, (t, A0, PSI0, 0.0), others), SPLAY)
        R["hip_up"] = d.sweep(lambda t: d.claw_hits(s, allb, (t, A0 + 25, PSI0, 0.0), others), SPLAY)
        print({k: R[k] for k in ("hip", "hip_up")}, flush=True)
    for o in OBJ:
        g = G[o]
        if g and g["in_range"]:
            g["drop"] = drop_pose(s, "grab", (o, np.array(g["M"])), g["phi"], fixb, others, R)
            print("drop", o, g["drop"], flush=True)
    Ms = scoop_hold()
    R["scoop_in"] = hits(boxed({"small brick": tf(s["small brick"], Ms)}), boxed({n: s[n] for n in d.CLAW_FIXED + ("scoop", "scooplip")}))
    G["scoop"] = dict(phi=0.0, alpha=A0, psi=PSI0, M=Ms.tolist(), margin=None, in_range=True, drop=drop_pose(s, "scoop", ("small brick", Ms), 0.0, fixb, others, R, opens=(60.0, 45.0, 35.0, 25.0)))
    print("scoop", R["scoop_in"], G["scoop"]["drop"], flush=True)
    # body shift
    _, F0 = b.stance((0, 0), pts)
    e = F0["RL"] - F0["FR"]
    nrm = np.array([e[1], -e[0]]) / np.hypot(*e)
    nrm *= np.sign(nrm @ (F0["RR"] - F0["FR"]))
    good = [k for k, g in G.items() if g and g.get("drop") and g["drop"]["q"]]
    def held_of(k):
        return ("small brick" if k == "scoop" else k, np.array(G[k]["M"]))
    def margins(sh):
        q, F = b.stance(sh * nrm, pts)
        return {f"{k}|{int(load)}": [r4.balance_margin(centre(info, robot(q, fl, held_of(k), "scoop" if k == "scoop" else "grab", T=np.eye(4)), load)[1][:2], list(F.values()))
                                     for fl in path_of((SPLAY, G[k]["alpha"], G[k]["psi"]), G[k]["drop"], G[k]["phi"])] for k in good for load in (0.0, 40.0)}
    if good:
        m0 = min(min(v) for v in margins(0.0).values())
        sh = max(0.0, MARGIN - m0)
        for _ in range(3):
            sh += MARGIN - min(min(v) for v in margins(sh).values())
        sh = math.ceil(sh)
        q, F = b.stance(sh * nrm, pts)
        R.update(shift=sh, m0=m0, nrm=nrm.tolist(), q=q, margins=margins(sh))
        print("shift", sh, m0, q, flush=True)
        R["path"], R["stance_hits"] = {}, []
        for tool in ("grab", "scoop"):
            ks = [k for k in good if (k == "scoop") == (tool == "scoop")]
            if not ks:
                continue
            st = {k: leg_solids(s, k, q[k], "scoop" if tool == "grab" else "grab") for k in b.MIRR}
            oth = boxed({n: v for L in st.values() for n, v in L.items()})
            R["stance_hits"] += hits(oth, allb) + [h for x, y in (("FR", "RL"), ("FR", "RR"), ("RL", "RR")) for h in hits(boxed(st[x]), boxed(st[y]))]
            sx = claw_parts(s, tool)
            for k in ks:
                g, held, rows = G[k], held_of(k), []
                P = path_of((SPLAY, g["alpha"], g["psi"]), g["drop"], g["phi"])
                for fl in P:
                    gm = moving(sx, fl, held)
                    f = push(s, gm) if min(v[1][2] for v in gm.values()) < ZL + ZT + 1 else (0.0, 0.0, 0.0)
                    h = d.claw_hits(sx, fixb, fl, oth, held=held)
                    low = min(v[1][2] for v in gm.values()) - FLOOR
                    rows.append(dict(pose=fl, hits=h + (["flap past its stop"] if f is None else []), flaps=f or (FMAX, FMAX, FMAXB), low=float(low)))
                R["path"][k] = rows
                op = g["phi"] + g["drop"]["open"]                            # back out with the jaw still open: flaps must be able to follow
                back = []
                for fl in P[8:][::-1]:
                    gm = moving(sx, fl[:3] + (op,), None)
                    f = push(s, gm) if min(v[1][2] for v in gm.values()) < ZL + ZT + 1 else (0.0, 0.0, 0.0)
                    back.append(dict(flaps=f, hits=[h for h in d.claw_hits(sx, fixb, fl[:3] + (op,), oth)]))
                g["back"] = back
                gate = [h for h in d.claw_hits(sx, fixb, P[0][:3] + (g["phi"] + (15.0 if k != "scoop" else 45.0),), oth) if "finger" in h or "fpad" in h]
                g["open_hits"] = gate
                print("path", k, [(r["hits"], np.round(r["flaps"]).tolist(), round(r["low"], 1)) for r in rows], "back", [(x["hits"], x["flaps"]) for x in back], gate, flush=True)
        for i, k in (("RL", "RL"), ("RR", "RR")):
            d.use(d.GROUPS_S)
            R["stance_hits"] += sk.pose_hits(s, chassis, *q[k])
            d.use(d.GROUPS_C)
    R["G"] = G
    if "quick" in sys.argv:
        return R
    KG = centre(info, robot(T=np.eye(4)))[0] / 1000
    body = allb
    R["crouch"] = d.stance_search(s, body, pts, info, kr, ar, "crouch", KG)
    R["tall"] = d.stance_search(s, body, pts, info, kr, ar, "tall", KG)
    print("crouch", R["crouch"], R["tall"], flush=True)
    d.use(d.GROUPS_C)
    f = sk.fold_search(s, chassis, pts, kr, ar)
    R["fold"] = f
    R["fold_bin"] = [sorted(set(d.claw_hits(s, dict(binb, **fl0), (x["theta"], x["alpha"], x["psi"], 0.0)))) for x in f]
    best = None
    oth = others
    for mz, al, ps in sorted((-mv(d.M_shin(al, ps), np.array([[d.SOLE_X, 0, -TIB]]))[0, 2], float(al), float(ps)) for al in np.arange(kr[0], kr[1], 2.0) for ps in np.arange(ar[0], ar[1], 3.0))[:60]:
        if not d.claw_hits(s, body, (SPLAY, al, ps, 0.0), oth):
            best = -mz - FLOOR
            break
    R["high"] = best
    return R

def build():
    s, files, info, pts = d.build()
    fp = s["flap"] = flap()
    new = dict(tubbin=tubbin(), bag=bag(), lid=lid(), dome=dome(), pins=mirror_all(pin()).union(yc(RHX, ZH3, 0.75, -RHY - 1, RHY + 1)), flapb=flapb(), flap=fp, grab=s["finger"], grabpad=s["fpad"], scoop=scoop(), scooplip=scooplip(), blade=b.blade(), lip=b.lip(),
               tissue=tissue(), **{k: v for k, v in b.obj_solids().items() if k in OBJ})
    for n, sol in new.items():
        s[n] = sol
        b.reg(files, info, pts, n, sol)
        if n in ("tubbin", "bag", "lid", "dome", "flap", "flapb", "grab", "grabpad", "scoop"):
            print(f"    part {n}: {len(sol.solids().vals())} solid(s), valid {sol.val().isValid()}, {sol.val().Volume()/1000:.2f} cm3", flush=True)
    return s, files, info, pts

if __name__ == "__main__":
    d.use(d.GROUPS_C)
    s, files, info, pts = build()
    key = hashlib.md5((open(os.path.abspath(__file__)).read().split('if __name__ == "__main__":')[0]).encode()).hexdigest()
    cache = os.path.join(TMP, f"{PRE}_analysis.json")
    R = json.load(open(cache)) if os.path.exists(cache) else {}
    if R.get("key") != key:
        R = analysis(s, info, pts)
        R["key"] = key
        json.dump(R, open(cache, "w"), default=lambda o: o.tolist() if hasattr(o, "tolist") else float(o))
        R = json.load(open(cache))
    if "quick" in sys.argv:
        raise SystemExit
    # ---------------------------------------------------------------- capacity
    ck = os.path.join(TMP, f"{PRE}_pack.json")
    K = json.load(open(ck)) if os.path.exists(ck) else {}
    if K.get("key") != key:
        most = lambda kind: max((pack([kind] * 40, seed=q, batch=1500) for q in range(1, 5)), key=len)
        K = dict(key=key, wrapper=most("wrapper"), cap=most("o_cap"), brick=most("brick"), scoop_open=d.finger_limit(claw_parts(s, "scoop"), boxed({n: s[n] for n in d.BODY}), WALK["grab"])[0], mix=pack(["wrapper"] * 3 + ["o_cap"] * 5 + ["small brick"] * 3 + ["o_cap"] * 4))
        json.dump(K, open(ck, "w"))
    cnt = {k: sum(x[0] == {"cap": "o_cap"}.get(k, k) for x in K[k]) for k in ("wrapper", "cap", "brick")}
    ml = cavity().val().Volume() / 1000                                      # to the rim
    gx, gy = np.meshgrid(np.arange(-56, 56, 0.5), np.arange(-44, 44, 0.5))
    Q = np.column_stack([gx.ravel(), gy.ravel()])
    ins = d.pip(Q, b.poly_in(WT))
    h = roof_over(Q) - ZR
    ml_roof = float((h * ins).sum() * 0.25 / 1000)
    bn, bt = r4.basket_numbers(0, 0, 0, ml), r4.basket_numbers(0, 0, 0, ml + ml_roof)
    VW, VC = r4.wrapper().val().Volume() / 1000, r4.cap().val().Volume() / 1000
    G = R["G"]
    SC = hits(boxed({"small brick": tf(s["small brick"], scoop_hold())}), boxed({n: s[n] for n in d.CLAW_FIXED + ("scoop", "scooplip")}))
    NM = lambda k: "small brick in the scoop" if k == "scoop" else NAME.get(k, k)
    ok = {k: bool(g and g.get("drop") and g["drop"]["q"] and (k == "scoop" and not SC or k != "scoop" and g["margin"] >= 0) and not any(r["hits"] for r in R["path"][k]) and min(r["low"] for r in R["path"][k]) >= -0.05) for k, g in G.items()}
    # ---------------------------------------------------------------- numbers
    ext_ = lambda it: d.extent(pts, it)
    lo, hi = ext_(robot(blade=False))
    lot, hit = ext_(robot())
    blo, bhi = ext_([(n, Tr(0, 0, -FLOOR)) for n in d.BODY])
    legtop = max(info[n][2][2] for n in d.GROUPS_C["coxa"]) - FLOOR
    W = lambda n: grams(n, info)
    PR = (("tub", 1), ("deck", 1), ("coxa", 4), ("link", 4), ("shin", 2), ("cshin", 2), ("cap", 2), ("grab", 1), ("scoop", 1), ("tubbin", 1), ("lid", 1), ("dome", 1), ("flap", 2), ("flapb", 1), ("blade", 1))
    rail = lambda n: info["rail_shin"][0] if n == "shin" else info["rail_nose"][0] if n == "tub" else 0.0
    gp = sum(k * (info[n][0] + rail(n)) / 1000 * NYLON for n, k in PR)
    gbin = sum(k * W(n) for n, k in (("tubbin", 1), ("lid", 1), ("dome", 1), ("flap", 2), ("flapb", 1), ("pins", 1), ("bag", 1)))
    tpu = sum(k * W(n) for n, k in (("shoe", 2), ("grabpad", 1), ("scooplip", 1), ("boot", 2), ("lip", 1)))
    MT, C0 = centre(info, robot())
    KG = MT / 1000
    sp, a = d.sole_pt(A0, PSI0), math.radians(SPLAY)
    fx, fy, rx, ry = XH + sp[0] * math.cos(a), YH + sp[0] * math.sin(a), XH + sk.XA0 * math.cos(a), YH + sk.XA0 * math.sin(a)
    cr, tl, (fm, fo) = R["crouch"], R["tall"], R["fold"]
    front = lambda t: sum(W(n) for n in ("coxa", "link", "cshin", "cap", t))
    rear = W("coxa") + W("link") + (info["shin"][0] + info["rail_shin"][0]) / 1000 * NYLON
    h0, h1 = R["hip"][:2]
    zf = -FLOOR
    print("TOOL SWAP IS BY HAND ONLY. For the trash run nothing needs swapping: grabber on the front left leg, scoop on the front right.")
    print(f"overall standing: {hi[0]-lo[0]:.0f} x {hi[1]-lo[1]:.0f} x {hi[2]:.0f} mm with the bin on, no sweep blade (stock 279 x 229 x 102); with the blade {hit[0]-lot[0]:.0f} x {hit[1]-lot[1]:.0f}")
    print(f"chassis: {bhi[0]-blo[0]:.0f} x {2*(YH+sk.OFF):.0f} x {DZ1-ZF0:.1f} mm, stock, unchanged")
    print(f"stance: {fx+rx:.0f} x {2*fy:.0f} mm at the claws ({2*ry:.0f} wide at the rear tips)")
    print(f"belly: {ZF0+zf:.1f} mm")
    print(f"body top: {bhi[2]:.1f} mm lid of the chassis; {ZR+zf:.1f} bin rim; {ZL+ZT+zf:.1f} top of the hood")
    print(f"leg top: {legtop:.1f} mm; the hood is now the highest point, {ZL+ZT+zf-legtop:.0f} mm above it")
    print(f"leg height: {legtop:.1f} mm")
    print(f"lowest crouch: " + (f"{max(cr['h'], ZL+ZT-cr['floor']):.1f} mm to the top of the hood ({cr['h']:.1f} to the top of the legs, bin off), thigh {cr['alpha']:+.0f}, shin {cr['psi']:.1f}; grid search, solid check with the bin on; the sweep blade must come off first and the scoop be shut" if cr else "none found"))
    print(f"tallest stand: belly {tl['belly']:.1f} mm" if tl else "tallest stand: none found")
    print(f"folded: {fo['length']:.0f} x {fo['width']:.0f} x {fo['h']:.0f} mm with the bin off; with it on: {R['fold_bin'][1] or 'also clear'}")
    print(f"printed: {gp:.0f} g solid nylon (hood: clear PETG, counted as nylon) in {sum(k for _, k in PR)} pieces, sweep blade {W('blade'):.0f} g included; stock 309 g in 14. TPU / rubber {tpu:.0f} g in 7. Bin complete with lid, hood, flaps, pins, bag {gbin:.0f} g")
    print(f"hip swing: {SPLAY-h0:.0f} deg forward and {h1-SPLAY:.0f} backward, bin and blade on, thigh as drawn; stops {R['hip'][2]} / {R['hip'][3]}. Leg lifted 25 deg: {SPLAY-R['hip_up'][0]:.0f} / {R['hip_up'][1]-SPLAY:.0f}, stops {R['hip_up'][2]} / {R['hip_up'][3]} (stock 51 / 115)")
    print(f"knee range: {R['knee'][0]:+.0f} to {R['knee'][1]:+.0f} deg")
    print(f"ankle range: {R['ankle'][0]:+.0f} to {R['ankle'][1]:+.0f} deg with the grabber, {R['ankle_s'][0]:+.0f} to {R['ankle_s'][1]:+.0f} with the scoop; rear stock -119 to +119")
    print(f"knee torque: {d.torque(A0, PSI0, KG):.1f} kg.cm in a trot at {KG:.2f} kg, of 17")
    print(f"reach: 148 mm from the hip axis (leg lengths unchanged); highest touch {R['high'] or float('nan'):.0f} mm")
    lever = (d.sole_pt(0, 0)[0] - d.XK) / 10
    own = sum(W(n) / 1000 * (mv(M, info[n][3][None])[0, 0] - d.XK) / 10 for n, M in [(n, d.M_thigh(0)) for n in ("link", "foot")] + [(n, d.M_shin(0, 0)) for n in d.CLAW_FIXED + TOOLS["grab"]])
    print(f"payload: {(d.RATED/2-own)/lever*1000:.0f} g at the sole, leg level, knee at half rating")
    print("tool mount: nose rail 38 mm and one 22 mm rail on each REAR shin (stock dovetails, one M3 each). The front shins have NO rail: it would hit the bin's rim. Their jaw (grabber or scoop) sits on the micro servo's horn and a journal")
    print(f"per leg: front left (grabber) {front('grab'):.0f} g nylon, front right (scoop) {front('scoop'):.0f} g, 5 pieces each + 2 TPU, 1 micro servo each; rear {rear:.0f} g in 3 (stock)")
    print("gripper: the grabber is the gripper; the baseline finger gripper fits the rear rails as stock")
    print("lid space: used up by the bin; take it off and stock's 74 x 52 mm is back")
    print(f"basket: lidded bin, inside {2*(b.HX-WT):.0f} x {2*(b.HW-WT):.0f} mm at its widest (scalloped round the hips) x {ZR-DZ1-WT:.1f} deep to the rim; {ml:.0f} ml to the rim, {ml+ml_roof:.0f} ml with the room under the raised flaps and hood; "
          f"loose (volume x 0.45) to the rim: {bn['bricks']} bricks, {int(ml*0.45/VW)} wrappers, {int(ml*0.45/VC)} caps; with the roof space {bt['bricks']} / {int((ml+ml_roof)*0.45/VW)} / {int((ml+ml_roof)*0.45/VC)}. "
          f"Placed as RIGID things by straight random drops, best of 4 tries, flaps and hood shut over them: {cnt['wrapper']} wrappers, or {cnt['cap']} caps, or {cnt['brick']} bricks. The flaps swing through the front half, so the bin stops taking trash before it is full. "
          f"Emptied by hand: lift it off by the two side lips, pull the lid, lift the bag out by its cuff. Rim {ZR+zf:.1f} mm above the floor")
    PF = np.array(flap_poly(0.0))
    FBL = max(x for x, _ in rear_poly()) - RHX
    cf, cb = info['flap'][3], info['flapb'][3]
    wm = (W('flap') * 0.00981 * float((cf[:2] - HC2) @ N) * math.cos(math.radians(RISE)), W('flapb') * 0.00981 * float(cb[0] - RHX))
    print(f"flaps: three. Front left and front right, {LF:.0f} mm long on {OA-OB:.1f} mm hinges, {W('flap'):.1f} g each, shut {RISE:.0f} deg up, stop at {FMAX:.0f} deg of swing; rear one {2*RHY:.0f} mm wide, hinged on the hood, {W('flapb'):.1f} g. Opening seen from above {max(PF[:,0])-RHX:.0f} x {2*max(PF[:,1]):.0f} mm. "
          f"Weight pulls a front one open with {wm[0]:.2f} N.mm and the rear one with {wm[1]:.2f}, so each needs a spring (ASSUMED {SP_K} times that): they SPRING shut, they do not fall shut. "
          f"What is left to shut them, {(SP_K-1)*wm[0]:.2f} and {(SP_K-1)*wm[1]:.2f} N.mm, is less than a 2 g cap brings at mid flap ({0.0196*LF/2:.2f} and {0.0196*FBL/2:.2f}), so trash can push through by itself; pin friction must stay below that")
    print(f"bin checks: parts of the bin against each other and the chassis {R['bin_static'] or 'clear'}; all flaps swung to their stops {R['flap_swing'] or 'clear'}; robot standing {R['stand'] or 'clear'}; jaws against their claw bodies {R['claw_self'] or 'clear'}")
    allm = [m for v in R.get("margins", {}).values() for m in v]
    print("pick to basket: grabber on the front left leg: " + ", ".join(f"{NM(k)} {'YES' if ok[k] else 'NO'}" for k in OBJ) + f"; scoop on the front right leg: small brick {'YES' if ok['scoop'] else 'NO'}")
    if allm:
        print(f"    body shift {R['shift']} mm towards the opposite rear foot (world X {R['shift']*R['nrm'][0]:+.1f}, Y {abs(R['shift']*R['nrm'][1]):.1f}), feet stay, stance legs re-solved: clashes {R['stance_hits'] or 'none'}; margin on three feet {min(allm):.1f} mm at worst, bin empty or 40 g of trash ({R['m0']:+.1f} without the shift)")
    for k, g in G.items():
        if not g:
            print(f"    {NM(k)}: NO grasp found")
            continue
        r = f"    {NM(k)}: " + (f"friction margin {g['margin']:+.0f} deg, pinch {g['F']:.1f} N at stall, jaw {g['phi']:.0f} deg open, both on rubber {g['rubber']}" if k != "scoop" else f"enclosed in the shut bucket, clash {SC or 'none'}")
        dp = g.get("drop") or {}
        if dp.get("q"):
            P = R["path"][k]
            r += (f"; floor 45/{g['alpha']:.0f}/{g['psi']:.0f} to drop {dp['q'][0]:.0f}/{dp['q'][1]:.0f}/{dp['q'][2]:.0f}; {len(P)} poses, clashes {sorted({h for x in P for h in x['hits']}) or 'none'}; flaps pushed {dp['flaps'][0]:.0f} (left) and {dp['flaps'][1]:.0f} (right) and {dp['flaps'][2]:.0f} deg (rear); "
                  f"object's middle {dp['centre'][2]-ZR:+.0f} mm from the rim, its lowest point {dp['low']-ZR:+.0f}; jaw opens {dp['open']:.0f} deg more in there; way back out {sorted({h for x in g['back'] for h in x['hits']} | {'flap jams' for x in g['back'] if x['flaps'] is None}) or 'clear'}; opening {'45' if k == 'scoop' else '15'} deg wider at the floor {g['open_hits'] or 'clear'}")
        else:
            r += f"; NO drop pose: {dp.get('n')} candidates, stopped by {dp.get('why')}"
        print(r)
    print(f"scoop: bucket {-S_IN[4][0]+XM:.0f} x {2*(JB-1.8):.0f} x 20 mm inside; its floor passes 1.2 mm above the ground when shut, so a flat coin or paper slips under it; it walks {WALK_S:.0f} deg open. Standing as drawn it opens {K['scoop_open']:.0f} deg before it meets its own hip bracket; the leg has to reach out for more. Not checked: what sweeping does to loose trash")
    print(f"grabber: opens {R['finger_own'][0]:.0f} deg against its own leg; walking with it shut the sole is the only contact for shin lean {-R['lean'][0]:.0f} to {R['lean'][1]:+.0f} deg, tip {R['lean'][2]:.1f} mm up")
    print("tool swap: by itself NO. By hand: cap (2 x M2), two ear screws, horn screw, slide the micro servo out, change the jaw: about 5 minutes (a guess). No docking, so no docking time and no insertion error to give")
    print("tools carried: 3: grabber (front left), scoop (front right), sweep blade (nose rail). Both rear rails are free")
    print("servos: 14: 12 Hiwonder bus servos + 2 micro servos (MG92B size), one per front claw, each on its own 3-wire PWM lead to the main board")
    print(f"mass: {MT:.0f} g with an empty bin, both jaws and the blade (12 servos {12*r4.SERVO_G:.0f}, 2 micro {2*r4.MICRO_G:.0f}, boards {r4.BOARDS_G:.0f} ASSUMED, prints {gp:.0f}, rubber {tpu:.0f}, fixings {b.FIX_G:.0f} ASSUMED; no battery)")
    if "check" in sys.argv:
        raise SystemExit
    # ---------------------------------------------------------------- pictures
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 48
    from PIL import Image, ImageDraw
    os.makedirs(os.path.join(HERE, "step"), exist_ok=True)
    for n in ("cshin", "shoe", "grab", "grabpad", "scoop", "scooplip", "tubbin", "bag", "lid", "dome", "flap", "flapb", "pins", "blade"):
        cq.exporters.export(s[n], os.path.join(HERE, "step", f"{SLUG}_{n}.step"))
    def crumple(name, half, seed, turn=False, amp=0.16):                     # picture only: a crumpled skin just inside the test block
        rng = np.random.default_rng(seed)
        P = rng.normal(size=(900, 3))
        P /= np.linalg.norm(P, axis=1, keepdims=True)
        for _ in range(12):                                                  # spread the points
            D = P[:, None] - P[None]
            r2 = (D ** 2).sum(2) + np.eye(len(P))
            P += 0.0012 * (D / r2[:, :, None] ** 1.5).sum(1) / 10
            P /= np.linalg.norm(P, axis=1, keepdims=True)
        from scipy.spatial import ConvexHull
        F = ConvexHull(P).simplices
        F = np.array([f if np.dot(np.cross(P[f[1]] - P[f[0]], P[f[2]] - P[f[0]]), P[f].mean(0)) > 0 else f[::-1] for f in F])
        q = (np.abs(P) ** 4.5).sum(1) ** (-1 / 4.5)
        k = rng.normal(size=(7, 3)) * 5
        n = sum(np.abs(np.sin(P @ v + rng.uniform(0, 6))) for v in k) / 7
        V = P * (q * (1 - amp * 1.6 * n - amp * 0.5 * rng.random(len(P))))[:, None] * 1.03
        V = np.clip(V, -1, 1) * half + [0, 0, half[2]]
        if turn:
            V = V[:, [1, 0, 2]] * [-1, 1, 1]
        files[name] = os.path.join(TMP, f"{PRE}_c_{name}.ply")
        lc.write_flat(files[name], V, F)
    crumple("wrapper", np.array([25, 17.5, 10.0]), 1, True)
    for i, n in enumerate(("w_red", "w_blue", "w_silver", "w_yellow")):
        crumple(n, np.array([25, 17.5, 10.0]), 2 + i)
    crumple("tissue", np.array([20, 20, 15.0]), 9, amp=0.2)
    COL["w_red"] = COL["wrapper"]
    for n in ("c_red", "c_yellow"):
        files[n] = files["o_cap"]
    lc.ROUGH.update({n: 0.2 for n in ("wrapper", "w_red", "w_blue", "w_silver", "w_yellow", "o_cap", "c_red", "c_yellow", "small brick")}, tissue=0.6, tubbin=0.3, lid=0.3, flap=0.3, flapb=0.3, bag=0.4, scoop=0.3, grab=0.3)
    wr, cp = ["w_blue", "w_yellow", "w_red", "w_silver"], ["o_cap", "c_yellow", "c_red"]
    load, c_ = [], dict(wrapper=0, o_cap=0)
    for kind, M in K["mix"]:
        nm = kind
        if kind in c_:
            nm = (wr if kind == "wrapper" else cp)[c_[kind] % (4 if kind == "wrapper" else 3)]
            c_[kind] += 1
        load.append((nm, np.array(M)))
    CLEAR = ("dome", "bag", "flap", "flapb")
    def tint(items):                                                          # flaps drawn twice: less see-through than the hood
        return items + [x for x in items if x[0] in ("flap", "flapb")]
    def cam(t, v, dist, fov=24):
        return dict(cam=d.at(t, v, dist), target=t, fov=fov)
    def px(c, p, size):
        o_, t_ = np.array(c["cam"], float), np.array(c["target"], float)
        f = (t_ - o_) / np.linalg.norm(t_ - o_)
        r_ = np.cross(f, [0, 0, 1])
        r_ /= np.linalg.norm(r_)
        u, v = np.cross(r_, f), np.asarray(p, float) - o_
        k = size[0] / 2 / math.tan(math.radians(c["fov"] / 2))
        return size[0] / 2 + k * (v @ r_) / (v @ f), size[1] / 2 - k * (v @ u) / (v @ f)
    def label(dr, xy, txt, size=17, fill="#1a1a1a"):
        f = lc.font(size, True)
        w = dr.textlength(txt, font=f)
        x, y = xy[0] - w / 2, xy[1]
        dr.rounded_rectangle((x - 6, y - 3, x + w + 6, y + size + 5), 5, fill="#ffffffe8")
        dr.text((x, y), txt, fill=fill, font=f)
    def arrow(dr, p, q_, col="#d0170f", w=6):
        p, q_ = np.array(p, float), np.array(q_, float)
        u = (q_ - p) / np.linalg.norm(q_ - p)
        v = np.array([-u[1], u[0]])
        dr.line([tuple(p), tuple(q_ - 14 * u)], fill=col, width=w)
        dr.polygon([tuple(q_), tuple(q_ - 20 * u + 11 * v), tuple(q_ - 20 * u - 11 * v)], fill=col)
    def snap(name, items, c, size=(1040, 780), ghost=CLEAR, twice=True):
        return Image.open(lc.shot(f"{PRE}_{name}.png", files, tint(items) if twice else items, **c, colours=COL, ghost=ghost, floor=0.0, spp=spp, size=size)).convert("RGB")
    only = [a_ for a_ in sys.argv[2:] if a_ in ("1", "2", "3", "4")]
    want = lambda k: not only or k in only
    out = {k: os.path.join(TMP, f"{PRE}_p{k}.png") for k in "1234"}
    Z0 = Tr(0, 0, -FLOOR)
    # 1 hero
    litter = [("w_red", Tr(172, 62, 0) @ Rz(35)), ("o_cap", Tr(166, 14, 0)), ("tissue", Tr(128, 138, 0)), ("c_yellow", Tr(150, -20, 0)), ("small brick", Tr(178, -30, 0) @ Rz(20))]
    if want("1"):
        snap("r1", robot(extra=load) + litter, cam((34, 10, 44), (0.70, 0.46, 0.80), 1010), twice=False).save(out["1"])
    # 2 pick
    key_o = "wrapper" if ok.get("wrapper") else next(k for k in OBJ if ok.get(k))
    g = G[key_o]
    held = (key_o, np.array(g["M"]))
    sv = R["shift"] * np.array(R["nrm"])
    TS = Tr(sv[0], sv[1], -FLOOR)
    q = {k: tuple(v) for k, v in R["q"].items()}
    P = [tuple(r["pose"]) for r in R["path"][key_o]]
    Fl = [tuple(r["flaps"]) for r in R["path"][key_o]]
    half_ = load[:1] + load[3:6]
    if want("2"):
        gn = {}
        for n in d.CLAW_FIXED + TOOLS["grab"] + (key_o,):
            gn[n] = "g_" + n
            files["g_" + n], COL["g_" + n] = files[n], COL[n]
        S2 = (1040, 480)
        c2 = cam((30, 22, 104), (0.80, -0.72, 0.66), 1130)
        ghosts = []
        for i in (0, 4, 7):
            ghosts += [(gn[n], M) for n, M in legitems(TS, P[i], "grab", held) if n in gn]
        big = snap("r2a", robot(q, P[-1], held, T=TS, flaps=Fl[-1], extra=half_) + ghosts, c2, S2, CLEAR + tuple(gn.values()))
        dr = ImageDraw.Draw(big, "RGBA")
        M_ob = lambda fl: TS @ Tr(XH, YH, 0) @ Rz(fl[0]) @ d.M_shin(fl[1], fl[2]) @ held[1]
        fine = [np.array(P[i]) + (np.array(P[i + 1]) - np.array(P[i])) * u for i in range(len(P) - 1) for u in (0, .25, .5, .75)]
        dr.line([px(c2, mv(M_ob(fl), np.array([[0, 0, 10.0]]))[0], S2) for fl in fine[:-6]], fill="#d0170fc0", width=4)
        label(dr, (215, 446), "3  claw pushes in through the flaps", 17)
        S3 = (520, 420)
        a1 = snap("r2b", robot(q, P[0], held, T=TS, extra=half_), cam((92, 62, 42), (0.92, -0.80, 0.34), 520), (520, 540))
        a2 = snap("r2c", robot(q, P[8], held, T=TS, extra=half_), cam((38, 20, 96), (0.92, -0.62, 0.70), 640), (520, 540))
        # cutaway: bin cut along a line through the claw, near half gone; the two right legs left out
        cut = box(-200, 200, -200, -9.0, DZ1 - 5, 200)
        cn = []
        for n in ("tubbin", "bag", "lid", "dome", "pins"):
            b.reg(files, info, pts, "cut_" + n, s[n].cut(cut))
            COL["cut_" + n] = COL[n]
            cn.append(("cut_" + n, TS))
        MR = np.linalg.inv(np.eye(4))
        b.reg(files, info, pts, "cut_flapb", flap_at(s, 2, Fl[-1][2]).cut(cut))
        COL["cut_flapb"] = COL["flapb"]
        fo_ = R["path"][key_o][-1]["pose"]
        op = tuple(fo_[:3]) + (g["phi"] + g["drop"]["open"],)
        Mt = M_ob(fo_)
        tip = Mt @ np.array([0, 0, 10, 1.0])
        fall = np.array([[1, 0, 0, tip[0] - 7], [0, 1, 0, tip[1] - 3], [0, 0, 1, DZ1 + WT + 1.2 - FLOOR], [0, 0, 0, 1.0]]) @ Rz(120)
        COL["g2"], files["g2"] = COL[key_o], files[key_o]
        cutscene = [(n, TS) for n in d.BODY] + cn + [("cut_flapb", TS), ("flap", TS @ M_flap(g["drop"]["flaps_open"][0]))] + legitems(TS, op, "grab") + [("g2", Mt), (key_o, fall)] + d.stock_items(TS @ RL_M, q["RL"])
        a3 = snap("r2d", cutscene, cam((20, 6, 97), (0.30, -1.0, 0.34), 570), (1000, 540), ("cut_bag", "cut_dome", "g2"))
        im = Image.new("RGB", (1040, 780), "#f6f4f0")
        im.paste(big, (0, 0))
        X_ = ((0, 260, "1  grabber shuts on it"), (267, 260, "2  over the shut flaps"), (534, 506, "4  cut open: jaw opens, it drops in"))
        for p, (x, w, _) in zip((a1, a2, a3), X_):
            im.paste(p.resize((w, 280), Image.LANCZOS), (x, 490))
        dr = ImageDraw.Draw(im, "RGBA")
        for x, w, txt in X_:
            label(dr, (x + w / 2, 743), txt, 15)
        im.save(out["2"])
    # 3 emptying, and the tool set
    if want("3"):
        up = Z0 @ Tr(-95, 60, 62)
        A = [(n, Z0 @ Tr(-95, 60, 0)) for n in d.BODY]
        S_ = Tr(-95, 60, 0)
        A = robot(T=Z0 @ S_, bin_on=False)
        whole = lambda T, with_lid=True, with_bag=True: [("tubbin", T)] + ([("bag", T)] if with_bag else []) + ([("lid", T), ("dome", T), ("pins", T), ("flap", T @ M_flap(0)), ("flap", T @ M_flap(0, -1)), ("flapb", T)] if with_lid else [])
        zb = -(DZ1 - b.SPIG)
        A += whole(up) + [(n, up @ M) for n, M in load]
        B2 = Tr(70, -150, zb) @ Rz(0)
        A += [("tubbin", B2)] + [(n, B2 @ Tr(0, 0, 45)) for n in ("bag",)] + [(n, B2 @ Tr(0, 0, 45) @ M) for n, M in load] + [x for x in whole(B2 @ Tr(0, 0, 100)) if x[0] not in ("tubbin", "bag")]
        S4 = (1040, 470)
        c3 = cam((-20, -28, 92), (0.95, -0.42, 0.42), 1560)
        i1 = snap("r3a", A, c3, S4)
        dr = ImageDraw.Draw(i1, "RGBA")
        pa, pb = px(c3, (-95 + 0, 60 - 62, 105), S4), px(c3, (-95 + 0, 60 - 62, 165), S4)
        arrow(dr, pa, pb)
        pa, pb = px(c3, (70, -150 - 60, 40), S4), px(c3, (70, -150 - 60, 105), S4)
        arrow(dr, pa, pb)
        T_ = []
        def shin_at(y, tool, ph, sig=0.0, A=(0.0, TIB)):
            W_ = Tr(0, y, 0) @ Rz(-62)
            M = W_ @ Tr(A[0], 0, A[1]) @ Ry_up(sig)
            return [(n, M) for n in d.CLAW_FIXED] + [(n, M @ d.Rd(ph)) for n in TOOLS[tool]], W_, M
        gw = G["wrapper"]
        a_, W_, _ = shin_at(-112, "grab", gw["phi"], gw["sig"], (gw["AX"], gw["AZ"]))
        T_ += a_ + [("wrapper", W_)]
        a_, _, M_ = shin_at(92, "scoop", 38)
        T_ += a_ + [("small brick", M_ @ Tr(-16, 0, -TIB))]
        Mb = Tr(20 - NX, 0, -FLOOR)
        T_ += [("blade", Mb), ("lip", Mb)]
        S5 = (1040, 300)
        c4 = cam((10, 0, 42), (0.95, 0.0, 0.34), 1000)
        i2 = snap("r3b", T_, c4, S5)
        im = Image.new("RGB", (1040, 780), "#f6f4f0")
        im.paste(i1, (0, 0)); im.paste(i2, (0, 480))
        dr = ImageDraw.Draw(im, "RGBA")
        label(dr, (770, 438), "1  lift the bin off by its side lips", 17)
        label(dr, (250, 438), "2  lid off, bag out by its cuff", 17)
        for y, txt in ((-108, "grabber (front left leg)"), (0, "sweep blade (nose rail)"), (108, "scoop (front right leg)")):
            u = px(c4, (0, y, 0), S5)
            label(dr, (u[0], 752), txt, 15)
        im.save(out["3"])
    # 4 pulled apart
    if want("4"):
        H = Tr(XH, YH, 0) @ Rz(SPLAY)
        T0 = Z0
        U = lambda z, x=0.0: T0 @ Tr(x, 0, z)
        ap = [(n, T0) for n in d.BODY] + [("blade", T0 @ Tr(32, 0, 0)), ("lip", T0 @ Tr(32, 0, 0))]
        ap += [("tubbin", U(34)), ("bag", U(78)), ("lid", U(104)), ("flap", U(122) @ M_flap(0)), ("flap", U(122) @ M_flap(0, -1)), ("flapb", U(128)), ("dome", U(118, -34)), ("pins", U(113))]
        ap += [(n, U(78) @ M) for n, M in load]
        ap += [(n, T0 @ H @ Tr(35, 0, 0) @ Rz(45)) for n in ("hip", "horn_hip")] + [("coxa", T0 @ H @ Tr(42, 0, 30))] + [(n, T0 @ H @ Tr(50, 0, 72)) for n in ("knee", "horn_knee")]
        Mt = T0 @ H @ Tr(100, 0, 38) @ d.M_thigh(A0)
        ap += [("link", Mt), ("foot", Mt @ Tr(0, 0, 38)), ("horn_foot", Mt @ Tr(0, 0, 38))]
        Mc = T0 @ H @ Tr(130, 0, 10) @ d.M_shin(A0, PSI0)
        ap += [("cshin", Mc), ("shoe", Mc @ Tr(0, 0, 0)), ("cap", Mc @ Tr(0, -40, 0)), ("micro", Mc @ Tr(0, -26, 0)), ("grab", Mc @ Tr(-16, 34, 0)), ("grabpad", Mc @ Tr(-2, 34, 0))]
        t = (80, 64, 90)
        snap("r4", ap, cam(t, (0.80, -0.42, 0.42), 1170)).save(out["4"])
    yes, no = [NM(k) for k in OBJ if ok[k]], [NM(k) for k in OBJ if not ok[k]]
    p_ = lc.sheet(os.path.join(HERE, f"{SLUG}.png"), "Trash pickup: a lidded bin on the back, and a claw that pushes in through its spring flaps",
             [f"Bin with bag: {ml:.0f} ml to the rim ({ml+ml_roof:.0f} with the roof space). Holds {cnt['wrapper']} wrappers or {cnt['cap']} caps or {cnt['brick']} LEGO 2x4, placed as rigid things. Top {ZL+ZT+zf:.0f} mm above the floor. Mass {KG:.2f} kg, 14 servos, {gp:.0f} g printed.",
              f"Into the bin through the flaps, checked: grabber {', '.join(yes) or 'nothing'}{'; NOT ' + ', '.join(no) if no else ''}{'; scoop: small brick' if ok['scoop'] else '; NOT the scoop'}. Body shifts {R['shift']} mm first; balance margin {min(allm):.0f} mm on three feet.",
              "Tools change by hand only, but grabber and scoop are both on the robot, one per front leg. The flaps need light springs. Servo holes assumed, leads and springs not drawn."],
             [(out["1"], "Hero: bin with bag and trash, grabber on the front left leg, yellow scoop on the front right\nClear orange: the three spring flaps, shut; clear hood round them. Sweep blade on the nose"),
              (out["2"], f"Pick: {NM(key_o)} from the floor through the flaps\nSee-through: the claw earlier on its way. In frame 4 the near side of the bin and the right legs are left out"),
              (out["3"], "Above: emptying by hand. Below: the tools laid out (no swap by the robot itself)\nThe bag goes to the trash, a new one folds over the rim and the lid clamps it"),
              (out["4"], "Pulled apart: chassis, bin, bag, lid, flaps, hood, and the grabber leg\nEach front leg stores its own tool; the blade lives on the nose rail")],
             [("chassis", COL["tub"]), ("bin", COL["tubbin"]), ("lid", COL["lid"]), ("flaps", COL["flap"]), ("hood, bag", COL["bag"]), ("hip bracket", COL["coxa"]), ("thigh", COL["link"]), ("shin", COL["cshin"]),
              ("grabber", COL["grab"]), ("scoop", COL["scoop"]), ("rubber", COL["shoe"]), ("blade", COL["blade"]), ("servos", COL["hip"])], cols=2)
    im = Image.open(p_).convert("RGB")
    im.resize((1100, int(1100 * im.height / im.width)), Image.LANCZOS).save(os.path.join(TMP, f"{PRE}_small.png"))
    print("sheet written")
