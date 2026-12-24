"""Print set "claw_basket_xl330" (2026-12-24): the r4_claw_basket concept (two claw front legs, a lift-off basket with a
folding handle, screw-on tools on the five rails) as a complete set of printable parts for the Dynamixel XL330 size.

Built on the shared base `_src/base_xl330/base_xl330.py` (chassis, stock legs, claw legs; not edited). This script adds
  basket      lift-off basket between the four knee cradles, spigot into the deck's window, gravity holds it
  handle      bail on two M3 pivots (button head outside, nyloc nut in a hex pocket in the handle's eye)
  the starting tool set of 2026-12-24 (tools6.py; the earlier blade, pod, hook and magnet foot are gone):
  gripper_leg      = the two claw front legs (base parts)
  gripper_chassis  tool_gripper_body + tool_gripper_jaw on the nose rail, one MG92B-size micro servo
  scoop            tool_scoop_tray + tool_scoop_finger (raking finger on its own micro servo) on the nose rail          mop_chassis  tool_mop_chassis on the nose rail
  basket           as above
  duster           tool_duster on a rear shin rail      mop_leg      tool_mop_leg on the other rear shin rail
and corrects base parts where the mesh measurement found sections under 1.6 mm (fixes.py lists every one; base_xl330.py is not edited).
Tools are swapped BY HAND (one M3 each); the robot cannot change them itself, as in the concept.

Run: SHELL_TMP=<temp> uv run -q --with cadquery --with mitsuba --with numpy --with scipy --with pillow python claw_basket_xl330.py [check | <samples>]
  check      numbers and every check, no files
  <samples>  the same, then STEP files, PARTS.md and assembly.png in ../../claw_basket_xl330/
  <samples> pic   a draft assembly.png in the temp folder only, no checks (the numbers in its captions are then not valid)"""
import sys, os, math, time
import numpy as np
import cadquery as cq
HERE = os.path.dirname(os.path.abspath(__file__))
SETS = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(SETS, "_src", "base_xl330"))
sys.path.insert(0, os.path.join(os.path.dirname(SETS), "variants_2026-12-22"))
sys.path.insert(0, HERE)
import base_xl330 as b
import r4_common as r4               # bricks for the picture, the brick-count rule
import kit
import fixes
import tools6 as T6
from types import SimpleNamespace as NS
from base_xl330 import box, rbox, zc, yc, xc, Tr, Rz, Ry_up, mv, tf, slot_x, dovetail_x
lc = b.lc
NAME, PRE = "claw_basket_xl330", "cbx"
OUT = os.path.join(SETS, NAME)
T0 = time.time()
log = lambda *a: print(*a, flush=True)

# ================================================================= parameters (chassis frame unless said)
RSW = 26.5                           # basket scallop round each hip axis: the knee cradle's corner sweeps 24.8
HX, HW = 53.0, 40.0                  # basket half length (the deck's knee-lead holes start at X = 56), half width
WT = 2.0                             # basket wall and floor (print service: 2 mm minimum)
RIM = b.KZ + b.W / 2 + 3.0           # rim level with the top of the knee servos' lead keep-outs: the robot gets no taller
SPIG = 2.3                           # spigot into the deck's window (the deck is 2.5 thick)
SX, SY = b.WINX - 0.4, b.WINY - 0.4
SLOTS = (-28.0, -21.0, -14.0, -7.0, 7.0, 14.0, 21.0, 28.0)   # side wall slots, 4 mm wide, 3 mm ribs
PIVZ = RIM - 5.5                     # handle pivots, at X = 0 in the side walls
BAILX, BT, BH2 = 42.0, 4.5, 3.0      # handle reach, bar thickness, half height
EYE_R = 5.0                          # handle eye: holds an M3 nyloc nut in a 2.4 mm deep hex pocket, 1.7 mm round its corners
NUT_AF, NUT_T = 5.7, 2.4             # M3 nut pocket across flats, depth
BL_SEAT = 8.5                        # nose tool lock: head seat this far in front of the nose face (M3 x 14 reaches the nut slot)
NOSE_T, NOSE_HW = 11.5, 11.0         # nose tool block: thickness in front of the nose face, half width
TOOL_T = 8.0                         # shin tools: body thickness over the rail face
GRIP_FIX_G, CLOTH_G, PAD_G, PADL_G = 4.0, 3.0, 4.0, 2.0   # ASSUMED: gripper horn, screws and lead; duster cloth; chassis pad; leg pad
BOARDS_G, FIX_G = 60.0, 35.0         # ASSUMED: both boards with parts; screws, nuts, standoffs, idlers and leads
BRICK_G, BRICK_ML = 2.3, 5.73
ZL_NOSE = b.HC / 2 + 1
ZL_SHIN = (b.RZ0 + b.RZ1) / 2
ZL_CLAW = (b.CRZ0 + b.CRZ1) / 2
COLR = b.cc.COL                      # half width of the stock shin's column (its rail stands on x = COLR)

# ================================================================= basket and handle
def hexy(x, z, af, y0, y1):          # hexagon prism along y
    return cq.Workplane("XZ").polygon(6, af / math.cos(math.radians(30))).extrude(-(y1 - y0)).translate((x, y0, z))

def outline():
    o = box(-HX, HX, -HW, HW, 0, 1)
    for sx in (1, -1):
        for sy in (1, -1):
            o = o.cut(zc(sx * b.XH, sy * b.YH, RSW, -1, 2))
    return o.edges("|Z").fillet(4.0)

_O = None
def plan(t, z0, z1):                 # the basket's outline moved in by t, extruded
    global _O
    _O = _O or outline()
    w = _O.faces(">Z").val().outerWire()
    if t:
        w = w.offset2D(-t)[0]
    zf = w.Center().z
    return cq.Workplane(obj=cq.Solid.extrudeLinear(w, [], cq.Vector(0, 0, z1 - z0))).translate((0, 0, z0 - zf))

Z_SEAT = b.DZ1 + 0.05                # the basket's underside (lies on the deck)
def cavity():
    return plan(WT, Z_SEAT + WT, RIM).union(rbox(-SX + WT, SX - WT, -SY + WT, SY - WT, b.DZ1 - SPIG + WT, Z_SEAT + WT + 0.1, 2.6))

def basket():
    k = plan(0, Z_SEAT, RIM).union(rbox(-SX, SX, -SY, SY, b.DZ1 - SPIG, Z_SEAT + 0.1, 4.6)).cut(cavity())
    z0, z1 = Z_SEAT + WT + 4.0, RIM - 9.5
    for x in SLOTS:
        k = k.cut(rbox(x - 2.0, x + 2.0, -HW - 1, HW + 1, z0, z1, 1.9, "|Y"))
    for y in (-5.0, 5.0):
        k = k.cut(rbox(-HX - 1, HX + 1, y - 2.0, y + 2.0, z0, z1, 1.9, "|X"))
    return k.cut(yc(0, PIVZ, b.M3, -HW - 1, HW + 1))

def handle():                        # folded: lies inside the rim, over the rear half
    z0, z1 = PIVZ - BH2, PIVZ + BH2
    a = plan(WT + 0.4, z0, z1)
    ring = a.cut(plan(WT + 0.4 + BT, z0 - 1, z1 + 1)).intersect(box(-BAILX, 0, -HW, HW, z0 - 1, z1 + 1)).union(a.intersect(box(-BAILX, -BAILX + 6.5, -HW, HW, z0 - 1, z1 + 1)))
    y1 = HW - WT - 0.4
    for sy in (1, -1):
        ya, yb = sorted((sy * (y1 - BT), sy * y1))
        ring = ring.union(yc(0, PIVZ, EYE_R, ya, yb))
    ring = ring.cut(yc(0, PIVZ, b.M3, -HW, HW))
    for sy in (1, -1):                                                      # nyloc nut pocket on the eye's inner face
        ya, yb = sorted((sy * (y1 - BT - 0.1), sy * (y1 - BT + NUT_T)))
        ring = ring.cut(hexy(0, PIVZ, NUT_AF, ya, yb))
    return ring

def pivots():                        # BOUGHT: 2 x M3 x 10 button head from outside, M3 nyloc nut in the eye's pocket
    p = None
    y1 = HW - WT - 0.4
    for sy in (1, -1):
        a, c = sorted((sy * HW, sy * (HW + 1.7)))
        q = yc(0, PIVZ, 2.8, a, c)
        a, c = sorted((sy * (HW - 10.0), sy * HW))
        q = q.union(yc(0, PIVZ, 1.45, a, c))
        a, c = sorted((sy * (y1 - BT + NUT_T - 4.0), sy * (y1 - BT + NUT_T)))
        q = q.union(hexy(0, PIVZ, 5.5, a, c))
        p = q if p is None else p.union(q)
    return p

def M_handle(deg):                   # 0 folded back, 90 upright
    return Tr(0, 0, PIVZ) @ Ry_up(-deg) @ Tr(0, 0, -PIVZ)

# ================================================================= tools (tools6.py draws them; the blocks that fit this robot's rails are here)
def nose_socket():                   # chassis frame; slides down the nose rail onto its stop, one M3 x 14 from the front
    k = rbox(b.NX + 0.2, b.NX + NOSE_T, -NOSE_HW, NOSE_HW, 0.55, b.DZ1, 2.0).cut(slot_x(b.NX, 0, 0, b.DZ1 + 1))
    return k.cut(xc(0, ZL_NOSE, b.M3, b.NX, b.NX + 13)).cut(xc(0, ZL_NOSE, 3.2, b.NX + BL_SEAT, b.NX + 13))

def shin_socket():                   # stock shin frame; tool body on the rail that stands on x = COLR, lock screw M3 x 12 with a sunk head
    x0, t = COLR, TOOL_T
    k = rbox(x0 + 0.2, x0 + t, -10, 10, b.RZ0, b.RZ1, 1.5).cut(slot_x(x0, 0, b.RZ0 - 1, b.RZ1 + 1))
    return k.cut(xc(0, ZL_SHIN, b.M3, x0, x0 + t + 1)).cut(xc(0, ZL_SHIN, 3.1, x0 + t - 1.8, x0 + t + 1))

CFG = NS(nose_socket=nose_socket, NX=b.NX, NXF=b.NX + NOSE_T, NY=NOSE_HW, NZ0=0.55, STX0=b.NX + 7.0, STX1=b.NX + NOSE_T, STZ1=2.0, FLOOR=b.FLOOR, DKZ=b.DZ1,
         LEAD_END=[(b.NX - 4.0, 0.0), (b.LEADX + 2.0, 0.0)],     # over the nose to the centre line, back along the deck to the front lead hole
         ARM_Z=b.YR0 - b.YT,                                    # 4.3, as the base's claw assumes
         shin_socket=shin_socket, SXR=COLR + b.cc.RAIL_D, SXF=COLR + TOOL_T, SZ0=b.RZ0, SZ1=b.RZ1, TIB=b.TIB, BOOT_R=8.5,
         JL=30.0, SCW=35.0, SCD=34.0, SCH=14.0, SPX=60.0, SPY=7.5, SFL=72.0, MW=40.0, MD=34.0, DL=55.0, MLX1=44.0, MLW=18.0, PAD=4.0)
G6 = T6.geo(CFG)
TOOLN = tuple(n for _, n in T6.PRINTED)
b.SKIP = tuple(b.SKIP) + tuple(frozenset(p) for p in T6.SOFT_PAIRS)

# ================================================================= the set
def solids():
    s = fixes.apply(b.solids())
    s.update(basket=basket(), handle=handle(), pivots=pivots())
    s.update(T6.solids(CFG))
    return s

EXTRA = (("basket", "basket", None, 1, "nylon"), ("handle", "handle", None, 1, "nylon")) + tuple((f, n, None, 1, "nylon") for f, n in T6.PRINTED)
PRINTED = tuple(b.PRINTED) + EXTRA
WHAT = dict(tub=("chassis lower half: four hip pockets, bay for both boards, nose with the tool rail", "as it stands, belly on the bed"),
            deck=("lid: lies on the hip servos, closes the bay, window over the second board (takes the basket's spigot)", "flat"),
            coxa=("hip bracket with the knee servo's cradle", "as drawn, bottom arm on the bed"), link=("thigh: plates on the knee's horn and idler, clamps the foot servo", "on the horn-side plate"),
            shin=("rear shin with a tool rail", "on its back (rail up)"), cshin=("LEG GRIPPER: claw shin (fork, micro servo housing, thumb, cheek, rail)", "open pocket side up"),
            cap=("LEG GRIPPER: closes the micro servo's pocket", "flat"), finger=("LEG GRIPPER: moving jaw on the micro servo's horn; pad recess 2.0 mm deep, open at the tip", "on the jaw's side face, journal up"),
            shoe=("LEG GRIPPER: sole and thumb pad, pushed onto the thumb", "on its side"), fpad=("LEG GRIPPER: finger pad, 2.0 mm thick, glued into the finger's recess", "flat"), boot=("rear foot tip, pushed on", "open end up"),
            basket=("BASKET, lifts off, spigot into the deck's window", "floor on the bed"), handle=("BASKET bail, two M3 pivots, nut pockets in its eyes", "flat"), **T6.WHAT)
LEGDEF = (("FL", 1, 1, "claw", ()), ("FR", 1, -1, "claw", ()), ("RL", -1, 1, "stock", ("duster", "soft_duster")), ("RR", -1, -1, "stock", ("mop_leg", "pad_leg")))
BODY0 = b.BODY + ("basket", "handle", "pivots")
BODY = BODY0 + T6.NOSE["gripper"]
STAND = (b.SPLAY, b.A0, b.PSI0, 0.0)

def groups_of(kind, tools=()):
    g = dict(b.GROUPS_C if kind == "claw" else b.GROUPS_S)
    g["shin"] = g["shin"] + tuple(tools)
    return g

def place_leg(s, key, sx, sy, kind, tools, pose):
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

def place_robot(s, poses=None, body=BODY, handle_deg=0.0):
    P = {n: (tf(s[n], M_handle(handle_deg)) if n == "handle" and handle_deg else s[n]) for n in body}
    for key, sx, sy, kind, tools in LEGDEF:
        P.update(place_leg(s, key, sx, sy, kind, tools, (poses or {}).get(key, STAND)))
    return P

def skip(a, c):
    la, na = a.split(":") if ":" in a else ("", a)
    lb, nb = c.split(":") if ":" in c else ("", c)
    return la == lb and frozenset((na, nb)) in b.SKIP

def items(poses=None, body=BODY, handle_deg=0.0, lift=0.0, extra=(), jaw=0.0, legdef=LEGDEF, rake=T6.S_CLOSE):
    P = Tr(0, 0, -b.FLOOR)
    up = ("basket", "handle", "pivots")
    it = [(n, P @ Tr(0, 0, lift if n in up else 0) @ (M_handle(handle_deg) if n == "handle" else T6.M_jaw(CFG, jaw) if n in T6.JAW_MOVING else T6.M_rake(CFG, rake) if n in T6.SCOOP_MOVING else np.eye(4))) for n in body]
    it += [(n, P @ Tr(0, 0, lift) @ M) for n, M in extra]
    for key, sx, sy, kind, tools in legdef:
        it += b.leg_items(P @ np.diag([float(sx), float(sy), 1.0, 1.0]), (poses or {}).get(key, STAND), groups_of(kind, tools))
    return it

def bricks_in():                     # a few bricks lying in the basket, for the picture only
    z = Z_SEAT + WT
    return [("b_red", Tr(-18, 14, z) @ Rz(8)), ("b_yellow", Tr(16, 16, z) @ Rz(-5)), ("b_blue", Tr(20, -14, z) @ Rz(92)), ("b_red", Tr(-16, -12, z) @ Rz(-20)),
            ("b_yellow", Tr(-4, 2, z + 11.6) @ Rz(40)), ("b_blue", Tr(-30, 0, z + 11.6) @ Rz(85))]

# ================================================================= main
if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 0
    R, fails = {}, []
    PIC = "pic" in sys.argv                                                 # picture draft only: no checks, no files but a draft assembly.png in the temp folder
    if PIC:
        b.sweep = lambda *a, **k: [0.0, 0.0, [], []]
        b.hits = lambda *a, **k: []
        kit.all_hits = lambda *a, **k: []
        kit.thinnest = lambda *a, **k: (2.6, None)
        b.slide_check = lambda *a, **k: []
        b.assembly_check = b.driver_check = lambda *a, **k: []
        b.finger_hits = lambda *a, **k: []
        b.pose_hits = lambda *a, **k: []
    def verdict(label, bad):
        if bad:
            fails.append(label)
        log(f"{label}: {'clear' if not bad else bad}")
        return not bad
    s = solids()
    s.update(b_red=r4.brick(), b_yellow=r4.brick(), b_blue=r4.brick(), sbrick=T6.brick_at(0, 0, 0, True))
    files, info, PTS = b.meshes(s, PRE)
    log(f"built {len(s)} solids, {time.time() - T0:.0f} s")
    # ---- one solid each, size rule, thinnest section
    rows = []
    for fname, n, hand, k, mat in PRINTED:
        sol = s[n]
        ns = len(sol.solids().vals())
        if ns != 1 or not sol.val().isValid():
            fails.append(f"{fname}: {ns} solids")
        d = sorted(kit.bbdims(sol))
        g = sol.val().Volume() / 1000 * (b.TPU if mat == "TPU" else b.NYLON)
        if hand != "R":
            R.setdefault("thin", {})[n] = kit.thinnest(sol)
        t, where = R["thin"][n]
        size_ok = d[0] >= 2.0 - 1e-6 and d[2] >= 10.0
        if not size_ok:
            fails.append(f"{fname}: smaller than 2 x 2 x 10")
        if t < (1.2 if fname.startswith("tool_") else 1.6) - 0.02:
            fails.append(f"{fname}: section {t:.2f} mm")
        rows.append((fname, n, hand, k, mat, g, kit.bbdims(sol), t, where))
        log(f"    {fname:18s} x{k} {mat:5s} {g:6.1f} g  {kit.bbdims(sol)[0]:5.1f} x {kit.bbdims(sol)[1]:5.1f} x {kit.bbdims(sol)[2]:5.1f}  thinnest section {('%.2f at %s' % (t, where)) if where else '> 2.6'}")
    log(f"thickness measured, {time.time() - T0:.0f} s")
    gof = {r[1]: r[5] for r in rows}
    g_nylon = sum(r[3] * r[5] for r in rows if r[4] != "TPU")
    g_tpu = sum(r[3] * r[5] for r in rows if r[4] == "TPU")
    pieces = sum(r[3] for r in rows)
    g_tools = sum(gof[n] for n in TOOLN)
    # what each tool adds to the robot when fitted (printed + bought)
    fit = dict(gripper_chassis=gof["gripper_body"] + gof["gripper_jaw"] + b.MICRO_G + GRIP_FIX_G, scoop=gof["scoop"] + gof["scoop_finger"] + b.MICRO_G + GRIP_FIX_G, mop_chassis=gof["mop_chassis"] + PAD_G,
               duster=gof["duster"] + CLOTH_G, mop_leg=gof["mop_leg"] + PADL_G)
    fxw = b.XH + (b.foot_xz(b.A0, b.PSI0, b.SOLE_X)[0]) * math.cos(math.radians(b.SPLAY))       # a front foot's X
    cgx = lambda parts: sum(g * info[n][3][0] for n, g in parts) / sum(g for n, g in parts)
    xts = dict(gripper_chassis=cgx([("gripper_body", gof["gripper_body"]), ("gripper_jaw", gof["gripper_jaw"]), ("gservo", b.MICRO_G)]),
               scoop=cgx([("scoop", gof["scoop"]), ("scoop_finger", gof["scoop_finger"]), ("sservo", b.MICRO_G)]), mop_chassis=float(info["mop_chassis"][3][0]))
    shares = {t: (1 + x / fxw) / 2 for t, x in xts.items()}                 # part of a nose tool's weight on ONE front foot (lever rule about the diagonal foot)
    nose_heavy = max(shares, key=lambda n: fit[n] * (shares[n] - 0.5))     # the nose tool that loads a front knee most
    bare = g_nylon + g_tpu - g_tools + 12 * b.SERVO_G + 2 * b.MICRO_G + BOARDS_G + FIX_G        # no clip-on tools
    mass = bare + fit[nose_heavy] + fit["duster"] + fit["mop_leg"]                              # heaviest combination
    cav = cavity().val().Volume() / 1000
    nbr = int(cav * 0.45 / BRICK_ML)
    full = mass + nbr * BRICK_G
    # ---- sizes
    P0 = place_robot(s)
    its = items()
    lo, hi = b.extent(PTS, its)
    lo2, hi2 = b.extent(PTS, items(body=BODY0, legdef=tuple(l[:4] + ((),) for l in LEGDEF)))
    log(f"overall standing with gripper, duster and leg mop {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2]:.0f} mm; without clip-on tools {hi2[0] - lo2[0]:.0f} x {hi2[1] - lo2[1]:.0f} x {hi2[2]:.0f}; belly {b.ZF0 - b.FLOOR:.1f}; rim {RIM - b.FLOOR:.1f} above the floor")
    log(f"basket: outside {2 * HX:.0f} x {2 * HW:.0f} x {RIM - Z_SEAT:.1f}, inside {2 * (HX - WT):.0f} x {2 * (HW - WT):.0f} x {RIM - Z_SEAT - WT:.1f} mm (scalloped), {cav:.0f} ml, {nbr} bricks loose (volume x 0.45 / 5.73 ml)")
    log(f"printed: nylon {g_nylon:.0f} g, TPU {g_tpu:.0f} g, {pieces} pieces from {len(PRINTED)} files (the six tool files {g_tools:.0f} g of it)")
    log("fitted tools, g (printed + bought): " + ", ".join(f"{n} {v:.1f}" for n, v in fit.items()) + f"; heaviest nose tool: {nose_heavy}")
    log(f"mass: bare {bare:.0f} g without battery = prints {g_nylon + g_tpu - g_tools:.0f} + 12 servos {12 * b.SERVO_G:.0f} + 2 micro {2 * b.MICRO_G:.0f} + boards {BOARDS_G:.0f} (ASSUMED) + screws, standoffs, idlers, leads {FIX_G:.0f} (ASSUMED); "
        f"with {nose_heavy}, duster and leg mop {mass:.0f} g; and the basket full {full:.0f} g")
    # torque: static trot; the nose tool's weight goes to the front foot of the standing pair by the lever rule about the other foot
    xt, share = xts[nose_heavy], shares[nose_heavy]
    log("nose tools on the front feet: " + "; ".join(f"{t} {fit[t]:.1f} g, centre {xts[t]:.0f} mm ahead of the middle, {100 * shares[t]:.0f} % of it on one front foot" for t in xts) + f" (front feet at {fxw:.0f})")
    tq = {}
    for label, m_all in (("bare", bare), ("tools", mass), ("full", full)):
        mn = 0.0 if label == "bare" else fit[nose_heavy]
        load = (m_all - mn) / 2 + mn * share                                # g on the front knee's foot
        tk, ta = b.torque(b.A0, b.PSI0, 2 * load / 1000, x=b.SOLE_X)
        tq[label] = (tk, ta, load)
        log(f"torque, trot, {label} ({m_all:.0f} g, {load:.0f} g on a front foot): knee {tk:.2f} kg.cm = {100 * tk / b.RATED_KNEE:.0f} % of {b.RATED_KNEE}; ankle {ta:.2f} = {100 * ta / b.RATED_M077:.0f} % of {b.RATED_M077} (claw sole)")
    R["share"], R["xt"], R["fxw"] = share, xt, fxw
    if max(tq["full"][0] / b.RATED_KNEE, tq["full"][1] / b.RATED_M077) > 0.5:
        fails.append("torque over half of stall")
    # ---- clashes: the whole robot, everything against everything (nose: gripper), then the other two nose tools against the rest
    verdict("clash, whole robot standing with chassis gripper, duster, leg mop: every solid against every other (servos, lead keep-outs, screw heads, boards, tools, basket)", kit.all_hits(P0, skip))
    rest = b.boxed({n: w for n, w in P0.items() if n not in T6.NOSE["gripper"]})
    for tool in ("scoop", "mop"):
        verdict(f"clash, nose tool '{tool}' fitted, against the whole standing robot", b.hits(b.boxed({n: s[n] for n in T6.NOSE[tool]}), rest))
    # ---- chassis gripper
    notjaw = b.boxed({n: w for n, w in P0.items() if n not in T6.JAW_MOVING})
    jh = []
    for phi in range(0, int(T6.PHI_OPEN) + 1, 5):
        jh += [f"{h} at {phi}" for h in b.hits(b.boxed({n: tf(s[n], T6.M_jaw(CFG, phi)) for n in T6.JAW_MOVING}), notjaw)]
    verdict(f"chassis gripper: moving jaw and horn swung 0..{T6.PHI_OPEN:.0f} deg against its body, servo and the standing robot", jh)
    verdict("chassis gripper: a 2x4 brick on the floor between the shut jaws, against jaws, body, servo and robot", b.hits(b.boxed({"gbrick": s["gbrick"]}), b.boxed(P0)))
    R["open"] = T6.opening(CFG)
    R["jaw_z"] = (G6.JZ0 - b.FLOOR, G6.JZ1 - b.FLOOR)
    R["grip_len"] = G6.XS + CFG.JL - G6.XB0
    R["grip_reach"] = G6.XS + CFG.JL - b.NX
    if R["open"] < 35.0:
        fails.append("chassis gripper opens less than 35 mm")
    log(f"chassis gripper: jaws {R['jaw_z'][0]:.1f}..{R['jaw_z'][1]:.1f} mm above the floor in the standing stance, shut gap {T6.GAP} (brick 15.8), open {R['open']:.1f} mm at the tips at {T6.PHI_OPEN:.0f} deg, "
        f"{R['grip_len']:.1f} mm of the brick's length between the jaws, tips {R['grip_reach']:.0f} mm ahead of the nose; servo case {G6.ZT - b.FLOOR:.1f}..{G6.ZT + 25 - b.FLOOR:.1f} above the floor")
    # ---- scoop, mops, duster: numbers
    S6 = T6.sgeo(CFG)
    R["scoop_ml"] = (CFG.SCD - T6.WALL_T) * (2 * CFG.SCW - T6.WALL_T - T6.RAIL_W) * (CFG.SCH - T6.PAN_T) / 1000 * 0.75
    R["scoop_reach"] = S6.XP + T6.mOFF + T6.mEO - b.NX
    log(f"scoop tray: mouth {2 * CFG.SCW - T6.WALL_T - T6.RAIL_W:.0f} mm wide, {CFG.SCD:.0f} deep, walls {CFG.SCH:.0f} (left wall {S6.ZE + T6.PLT - S6.Z0:.0f}); lip underside {T6.LIP_Z} mm above the floor standing, blunt edge {T6.LIP_F}; about {R['scoop_ml']:.0f} ml")
    log(f"scoop finger: axis {CFG.SPX:.0f} mm ahead of the lip and {CFG.SPY} mm left of the tray, blade {CFG.SFL:.0f} long, {T6.FZ} to {T6.FZ + T6.FH} mm above the floor; stroke 0 (open, straight ahead) to {T6.S_CLOSE:.0f} deg; "
        f"the tool ends {R['scoop_reach']:.0f} mm ahead of the nose, the open finger {S6.XP + CFG.SFL - b.NX:.0f}")
    scoop_fix = {n: s[n] for n in T6.NOSE["scoop"] if n not in T6.SCOOP_MOVING}
    verdict("scoop: tray, servo, screws and lead against each other", kit.all_hits(scoop_fix, skip))
    slab = box(b.NX - 40, S6.XP + CFG.SFL + 20, -90, 130, b.FLOOR - 6.0, b.FLOOR)
    restS = b.boxed(dict({n: w for n, w in P0.items() if n not in T6.NOSE["gripper"]}, floor=slab, **scoop_fix))
    sh = []
    for th in range(0, int(T6.S_CLOSE) + 1, 5):
        sh += [f"{h} at {th}" for h in b.hits(b.boxed({n: tf(s[n], T6.M_rake(CFG, th)) for n in T6.SCOOP_MOVING}), restS)]
    verdict(f"scoop: finger and horn swung 0 to {T6.S_CLOSE:.0f} deg in 5 deg steps against tray, its servo, lead, the floor, nose, chassis, basket and all four standing legs", sh)
    R["rake"] = {}
    ztray = S6.Z0 + T6.PAN_T + 0.05
    for across, d0 in ((True, 20.0), (True, 30.0), (True, 40.0), (False, 20.0), (False, 40.0)):
        path, jam = T6.rake_sim(CFG, d0, across)
        hx = (T6.BRICK[1] if across else T6.BRICK[0]) / 2
        tag = f"{'across' if across else 'lengthwise'}, near edge {d0:.0f} mm ahead of the lip"
        bad = []
        if jam is None:
            for th in (0.0, 60.0, 90.0, 110.0, 125.0, 140.0, T6.S_CLOSE):
                bx, by = path[th]
                bk = T6.brick_at(bx, by, ztray if bx - hx < S6.X1 else b.FLOOR, across)
                bad += [f"{h} at {th:.0f}" for h in b.hits(b.boxed({"brick": bk}), b.boxed(dict({n: tf(s[n], T6.M_rake(CFG, th)) for n in T6.SCOOP_MOVING}, **scoop_fix)))]
            bx, by = path[T6.S_CLOSE]
            inside = bx + hx <= S6.X1 + 1e-6
        else:
            bx, by, inside = float("nan"), float("nan"), False
        R["rake"][tag] = dict(path={k: v for k, v in path.items() if k in (0.0, 90.0, 110.0, 125.0, 140.0, T6.S_CLOSE)}, jam=jam, inside=inside, bad=bad, across=across, d0=d0)
        log(f"scoop sweep, brick {tag}: " + (f"JAMMED at {jam:.0f} deg" if jam is not None else f"ends with its front edge {S6.X1 - bx - hx:.1f} mm behind the lip, centre {by:+.1f} mm off the middle: {'SWEPT IN' if inside else 'NOT in the tray'}; "
            f"solids at 0, 60, 90, 110, 125, 140, {T6.S_CLOSE:.0f} deg: {'no clash' if not bad else bad}"))
        if across and (jam is not None or not inside or bad):
            fails.append(f"scoop does not sweep in a brick {tag}")
    lo_d, hi_d = b.extent(PTS, [(n, M) for n, M in its if n in ("duster", "soft_duster")])
    R["duster_z"], R["duster_reach"] = lo_d[2], CFG.SXF + CFG.DL + 6.0 - CFG.BOOT_R
    log(f"mops: chassis pad {2 * CFG.MW:.0f} x {CFG.MD:.0f} mm, leg pad {2 * CFG.MLW:.0f} x {CFG.MLX1 - max(CFG.SXR + 0.5, CFG.BOOT_R + 1.5):.0f} mm, pad + hook-and-loop taken as {CFG.PAD} mm: pad faces are level with the soles in the standing stance")
    log(f"duster: reaches {R['duster_reach']:.0f} mm beyond the foot, lowest point {R['duster_z']:.1f} mm above the floor standing")
    # ---- basket: lead holes, cradle sweep, handle swing, lift-off
    keep = {f"lead{sx}": box(sx * b.LEADX - 5.0, sx * b.LEADX + 5.0, -7.0, 7.0, b.DZ1, RIM + 5).val() for sx in (1, -1)}
    v = sum(s["basket"].val().intersect(k).Volume() for k in keep.values())
    verdict(f"basket against the columns over the deck's two knee-lead holes (basket end {b.LEADX - 4.0 - HX:.1f} mm short of the hole)", [] if v < 0.01 else [f"{v:.1f} mm3"])
    bk = b.boxed({n: s[n] for n in ("basket", "handle", "pivots", "glead")})
    b.use(b.GROUPS_C)
    cs = sorted({h for t in range(-10, 161, 5) for al in (b.A0,) for h in b.hits(b.leg_placed(s, t, al, b.PSI0, groups=("coxa",))["coxa"], bk)})
    verdict("knee cradle (bracket, knee servo, lead keep-out, screw heads) swept -10..160 deg against basket, handle, pivots and the chassis gripper's lead", cs)
    legs = {n: w for n, w in P0.items() if ":" in n}
    legsb = b.boxed(legs)
    hh = []
    for a in range(0, 91, 10):
        h = b.boxed({n: tf(s[n], M_handle(a)) for n in ("handle", "pivots")})                 # screw and nut turn with the handle
        hh += b.hits(h, {"basket": bk["basket"]}) + b.hits(h, legsb)
    verdict("handle with its pivot screws swung 0..90 deg in 10 deg steps against basket and the four legs", sorted(set(hh)))
    chassis = b.boxed({n: s[n] for n in b.BODY})
    lf = []
    for z in (0.5, 1, 2, 3, 5, 10, 20, 30, 45, 60):
        up = b.boxed({n: tf(s[n], Tr(0, 0, z) @ (M_handle(90) if n == "handle" else np.eye(4))) for n in ("basket", "handle", "pivots")})
        lf += b.hits(up, legsb) + b.hits(up, chassis)
    verdict("basket lifted straight off, handle up, 0.5..60 mm, against chassis and legs", sorted(set(lf)))
    # ---- ranges with basket and tools on
    body_of = {t: b.boxed({n: s[n] for n in BODY0 + T6.NOSE[t]}) for t in T6.NOSE}
    body_rear = b.boxed({n: s[n] for n in BODY0})
    others = b.boxed({n: w for n, w in legs.items() if n.startswith(("FR:", "RL:"))})
    say = lambda r: f"{r[0]:+.0f}..{r[1]:+.0f} (stops {', '.join(r[2]) or 'none'} | {', '.join(r[3]) or 'none'})"
    b.use(groups_of("claw"))
    for t in T6.NOSE:                                                       # the claw leg's hip with each nose tool
        R[f"hip {t}"] = b.sweep(lambda x: b.pose_hits(s, body_of[t], x, b.A0, b.PSI0, others), b.SPLAY)
        th = R[f"hip {t}"][0]
        r = b.foot_xz(b.A0, b.PSI0, b.SOLE_X)[0]
        R[f"foot {t}"] = (b.XH + r * math.cos(math.radians(th)), b.YH + r * math.sin(math.radians(th)))
        log(f"claw leg, nose tool '{t}': hip {say(R[f'hip {t}'])}; sole at the forward stop X {R[f'foot {t}'][0]:.0f}, Y {R[f'foot {t}'][1]:.0f}")
    k = b.sweep(lambda x: b.pose_hits(s, body_of["gripper"], b.SPLAY, x, 90.0), b.A0)
    j = b.sweep(lambda x: b.pose_hits(s, body_of["gripper"], b.SPLAY, b.A0, x), b.PSI0, span=235)
    R["claw leg"] = (R["hip gripper"], k, j)
    log(f"claw leg: knee {say(k)}; ankle {say(j)} with the thigh as drawn")
    for label, tools in (("rear leg with the duster", ("duster", "soft_duster")), ("rear leg with the leg mop", ("mop_leg", "pad_leg"))):
        b.use(groups_of("stock", tools))
        h = b.sweep(lambda t: b.pose_hits(s, body_rear, t, b.A0, b.PSI0, None), b.SPLAY)
        k = b.sweep(lambda x: b.pose_hits(s, body_rear, b.SPLAY, x, 90.0), b.A0)
        j = b.sweep(lambda x: b.pose_hits(s, body_rear, b.SPLAY, b.A0, x), b.PSI0, span=235)
        R[label] = (h, k, j)
        log(f"{label}: hip {say(h)}; knee {say(k)}; ankle {say(j)} with the thigh as drawn")
    b.use(b.GROUPS_C)
    fo = 0.0
    while fo < 150.0 and not b.finger_hits(s, fo + 5.0):
        fo += 5.0
    fs = 0.0
    while fs < fo and not b.pose_hits(s, body_of["gripper"], b.SPLAY, b.A0, b.PSI0, phi=fs + 5.0):
        fs += 5.0
    R["finger"] = (fo, fs)
    verdict("finger (2 mm pad) shut on the thumb's pad", b.finger_hits(s, 0.0))
    log(f"finger opens {fo:.0f} deg against its own claw, {fs:.0f} deg in the drawn stance")
    # ---- assembly: the base's proofs with this set's solids, then this set's own parts
    for label, bad in b.assembly_check(s):
        verdict(f"assembly {label}", bad)
    I = np.eye(4)
    verdict("assembly: handle lowered into the basket's rim", b.slide_check(s, ("handle",), I, (0, 0, 1), dict(basket=s["basket"])))
    verdict("assembly: basket (handle folded) lowered onto the deck, robot standing", b.slide_check(s, ("basket", "handle", "pivots"), I, (0, 0, 1), dict({n: s[n] for n in b.BODY}, **legs)))
    verdict("assembly: micro servo pushed up into the chassis gripper's plate", b.slide_check(s, ("gservo",), I, (0, 0, -1), dict(gripper_body=s["gripper_body"])))
    verdict("assembly: moving jaw pushed up onto the horn", b.slide_check(s, ("gripper_jaw",), I, (0, 0, -1), dict(gripper_body=s["gripper_body"], gservo=s["gservo"])))
    verdict("assembly: micro servo pushed up into the scoop's plate", b.slide_check(s, ("sservo",), I, (0, 0, -1), dict(scoop=s["scoop"])))
    verdict("assembly: scoop finger pushed up onto the horn", b.slide_check(s, ("scoop_finger",), I, (0, 0, -1), dict(scoop=s["scoop"], sservo=s["sservo"])))
    fixed = dict({n: s[n] for n in b.BODY}, **legs)
    for t, names in T6.NOSE.items():
        verdict(f"assembly: nose tool '{t}' (complete) slid down the nose rail, robot standing", b.slide_check(s, tuple(n for n in names if n not in T6.LEADS), I, (0, 0, 1), fixed))
    for n in ("duster", "mop_leg"):
        for way, d in (("from below", (0, 0, -1)), ("from above", (0, 0, 1))):
            bad = b.slide_check(s, (n,), I, d, dict(shin=s["shin"]))
            bad2 = b.slide_check(s, (n,), I, d, dict(boot=s["boot"]))
            R[f"slide {n} {way}"] = (bad, bad2)
            log(f"tool {n} slid onto its rail {way}: printed shin {'clear' if not bad else 'BLOCKED ' + str(bad[:2])}; TPU boot {'clear' if not bad2 else 'in the way ' + str(bad2[:2])}")
        if R[f"slide {n} from below"][0] and R[f"slide {n} from above"][0]:
            fails.append(f"{n} cannot be slid onto its rail")
    for label, bad in b.driver_check(s):
        verdict(f"driver {label}", bad)
    def rod(p, d, M=np.eye(4)):
        return tf(cq.Workplane(cq.Plane(origin=tuple(p), normal=tuple(np.asarray(d, float)))).circle(1.6).extrude(45.0), M)
    def drv(label, rods, fixed):
        F = b.boxed(fixed)
        verdict(f"driver {label}", [f"{h} (screw {i + 1})" for i, r in enumerate(rods) for h in b.hits(b.boxed({"driver": r}), F)])
    drv("handle pivots, from outside (basket off the robot)", [rod((0, sy * (HW + 1.7), PIVZ), (0, sy, 0)) for sy in (1, -1)], dict(basket=s["basket"], handle=s["handle"]))
    for t, names in T6.NOSE.items():
        drv(f"nose tool '{t}' lock, from the front (robot standing)", [rod((b.NX + BL_SEAT, 0, ZL_NOSE), (1, 0, 0))], dict({n: w for n, w in P0.items() if n not in T6.NOSE["gripper"]}, **{n: s[n] for n in names}))
    drv("chassis gripper ear screws, from below (on the bench, jaw off)", [rod((G6.XS, y, G6.ZT + T6.mED - 1.5), (0, 0, -1)) for y in G6.EARS], dict(gripper_body=s["gripper_body"], gservo=s["gservo"]))
    drv("scoop servo ear screws, from below (on the bench, finger off)", [rod((x, S6.YP, S6.ZT + T6.mED - 1.5), (0, 0, -1)) for x in S6.EARS], dict(scoop=s["scoop"], sservo=s["sservo"]))
    drv("scoop finger horn screw, from below (on the bench)", [rod((S6.XP, S6.YP, S6.FZ0 - 1.6), (0, 0, -1))], dict(scoop=s["scoop"], sservo=s["sservo"], scoop_finger=s["scoop_finger"]))
    drv("chassis gripper horn screw, from below (on the bench)", [rod((G6.XS, G6.YS, G6.JZ0 - 1.6), (0, 0, -1))], dict(gripper_body=s["gripper_body"], gservo=s["gservo"], gripper_jaw=s["gripper_jaw"]))
    Ms = b.leg_mats(*STAND)["shin"]
    for n, key in (("duster", "RL"), ("mop_leg", "RR")):
        r = rod((COLR + TOOL_T - 1.8, 0, ZL_SHIN), (1, 0, 0), Ms)           # drawn in the front left frame, then mirrored like its leg
        sx, sy = {"RL": (-1, 1), "RR": (-1, -1)}[key]
        if sy < 0:
            r = r.mirror("XZ")
        if sx < 0:
            r = r.mirror("YZ")
        drv(f"{n} lock, from outside the shin (robot standing)", [r], dict(P0))
    log(f"checks done, {time.time() - T0:.0f} s; {'ALL PASSED' if not fails else 'FAILED: ' + str(fails)}")
    if not spp:
        raise SystemExit
    # ================================================================= files
    os.makedirs(OUT, exist_ok=True)
    for f in ([] if PIC else os.listdir(OUT)):
        if f.endswith(".step"):
            os.remove(os.path.join(OUT, f))
    okall = True
    for fname, n, hand, k, mat in ([] if PIC else PRINTED):
        sol = b.mirror_y(s[n]) if hand == "R" else s[n]
        ok, ns, v = b.export_step(sol, os.path.join(OUT, f"{fname}.step"))
        okall &= ok and abs(v - s[n].val().Volume()) < 1.0
        if not ok:
            log(f"STEP FAILED: {fname}: {ns} solids, {v:.0f} mm3")
    if not okall:
        fails.append("STEP export")
    log(f"STEP: {len(PRINTED)} files written and read back: {'each one valid solid, volume as built' if okall else 'SOME FAILED'}")
    import parts_md
    (parts_md.write if not PIC else (lambda *a: None))(sys.modules[__name__], dict(rows=rows, R=R, fails=fails, okall=okall, bare=bare, mass=mass, full=full, cav=cav, nbr=nbr, tq=tq, size=hi - lo, size2=hi2 - lo2, top=hi[2], g_nylon=g_nylon, g_tpu=g_tpu,
                                               pieces=pieces, g_tools=g_tools, fit=fit, nose_heavy=nose_heavy))
    # ================================================================= picture
    at = b.at
    COL = dict(b.COLOURS, sbrick="#d0170f", basket="#f7f3e8", handle="#2c3644", pivots="#8d9095", b_red="#d0170f", b_yellow="#f5b50f", b_blue="#0f45c4", **T6.COLOURS)
    lc.ROUGH.update(pad_chassis=0.6, pad_leg=0.6, soft_duster=0.6)
    Pf = Tr(0, 0, -b.FLOOR)
    W = lambda p: tuple((Pf @ np.array([p[0], p[1], p[2], 1.0]))[:3])                           # chassis point -> picture
    def Lg(key, p):                                                                             # shin-frame point of a leg -> picture
        sx, sy = {l[0]: l[1:3] for l in LEGDEF}[key]
        return tuple((Pf @ np.diag([float(sx), float(sy), 1.0, 1.0]) @ b.leg_mats(*STAND)["shin"] @ np.array([p[0], p[1], p[2], 1.0]))[:3])
    p_grip = W((G6.XS + 12, G6.YC, G6.ZE))
    p_claw = lambda key: Lg(key, (b.PX, 0, b.PZ))
    p_dust = Lg("RL", (CFG.SXF + CFG.DL - 10, 0, CFG.SZ0 + 4))
    p_mopl = Lg("RR", (CFG.MLX1 - 8, 0, -CFG.TIB + CFG.PAD + 2))
    p_bask = W((0, -HW, RIM))
    def shot(name, its_, t, d, dist, marks):
        cam = at(t, d, dist)
        p = lc.shot(f"{PRE}_{name}.png", files, its_, cam=cam, target=t, fov=24, colours=COL, floor=0.0, spp=spp)
        return T6.label(p, cam, t, 24, marks)
    poses = dict(FL=(b.SPLAY, b.A0, b.PSI0, 40.0))
    body_s, body_m = BODY0 + T6.NOSE["scoop"], BODY0 + T6.NOSE["mop"]
    gb = [("gbrick", np.eye(4))]
    r1 = shot("a", items(poses, extra=bricks_in() + gb, jaw=T6.PHI_OPEN), (0, 12, 30), (0.80, 0.36, 0.48), 840,
              [("gripper_chassis", p_grip, "L"), ("gripper_leg", p_claw("FL"), "R"), ("gripper_leg", p_claw("FR"), "L"), ("basket", p_bask, "L"), ("duster", p_dust, "R")])
    tg = (b.NX + 22, 0, 22)
    r1b = shot("a2", items(extra=bricks_in() + gb, jaw=T6.PHI_OPEN), tg, (0.70, -0.52, 0.50), 430,
               [("gripper_chassis: body", W((G6.XS, G6.YC, G6.ZE + 14)), "L"), ("moving jaw (open)", W(tuple((T6.M_jaw(CFG, T6.PHI_OPEN) @ np.array([G6.XS + 22, G6.YC + 10, G6.JZ1, 1.0]))[:3])), "R"),
                ("fixed jaw", W((G6.XS + 24, G6.YF0, G6.JZ1)), "L"), ("micro servo", W((G6.XS + 6, G6.YS - 6, G6.ZT + 12)), "R"), ("gripper_leg", p_claw("FR"), "L")])
    r1c = shot("a3", items(extra=bricks_in() + gb, jaw=0.0), tg, (0.85, 0.30, 0.42), 400,
               [("gripper_chassis", W((G6.XS, G6.YC, G6.ZE + 14)), "L"), ("jaws shut on a 2x4 brick", W((G6.XS + 26, G6.YC + T6.GAP / 2 + 2, G6.JZ1)), "R"), ("gripper_leg", p_claw("FR"), "L"), ("gripper_leg", p_claw("FL"), "R")])
    S6 = T6.sgeo(CFG)
    TH_PIC = 125.0
    rp, _ = T6.rake_sim(CFG, 30.0, True)
    bxp, byp = rp[TH_PIC]
    fin_pt = tuple((T6.M_rake(CFG, TH_PIC) @ np.array([S6.XP + 0.6 * CFG.SFL, S6.YP, S6.FZ0 + T6.FH, 1.0]))[:3])
    ts = (b.NX + 55, 12, 16)
    r2 = shot("b", items(body=body_s, rake=TH_PIC, extra=bricks_in() + [("sbrick", Tr(bxp, byp, b.FLOOR)), ("b_yellow", Tr(b.NX + 22, -12, b.FLOOR + T6.LIP_Z + T6.PAN_T) @ Rz(80))]), ts, (0.80, -0.42, 0.55), 520,
              [("scoop: tray", W((b.NX + 24, -CFG.SCW, b.FLOOR + 10)), "L"), ("scoop: finger", W(fin_pt), "R"), ("its micro servo", W((S6.XP - 6, S6.YP, S6.ZT + 25)), "R"), ("2x4 brick being raked in", W((bxp, byp - 8, b.FLOOR + 11)), "L"),
               ("gripper_leg", p_claw("FL"), "R")])
    r3 = shot("c", items(body=body_m, extra=bricks_in()), (60, 0, 25), (0.74, 0.50, 0.45), 700,
              [("mop_chassis", W((b.NX + 25, CFG.MW - 6, b.FLOOR + CFG.PAD + 2)), "R"), ("its pad (bought)", W((b.NX + 30, CFG.MW, b.FLOOR + 2)), "R"), ("gripper_leg", p_claw("FL"), "R"), ("gripper_leg", p_claw("FR"), "L"), ("basket", W((30, HW, RIM)), "R")])
    r4_ = shot("d", items(handle_deg=90.0, lift=40.0, extra=bricks_in(), body=body_s), (-40, 0, 40), (-0.72, 0.52, 0.46), 880,
               [("duster", p_dust, "R"), ("mop_leg", p_mopl, "R"), ("basket (lifted off)", W((0, HW, RIM + 40)), "L"), ("gripper_leg", p_claw("FL"), "L"), ("scoop: tray", W((b.NX + 30, 0, b.FLOOR + 14)), "L")])
    lay, sizes, rot = [], {}, {}
    down = Ry_up(90.0)                                                      # shin-frame parts laid on their backs
    for fname, n, hand, k, mat in PRINTED:
        Rm = down if n in ("shin", "cshin", "finger", "shoe", "cap", "fpad", "boot") else np.eye(4)
        if hand == "R":
            Rm = Rm @ np.diag([1.0, -1.0, 1.0, 1.0])
        Q = mv(Rm, np.array([[x, y, z] for x in (info[n][1][0], info[n][2][0]) for y in (info[n][1][1], info[n][2][1]) for z in (info[n][1][2], info[n][2][2])]))
        rot[fname] = (n, Rm, Q.min(0), Q.max(0))
        sizes[fname] = tuple((Q.max(0) - Q.min(0))[:2])
    order = sorted(sizes, key=lambda f: -sizes[f][1])
    LW = 430.0
    pos, depth = kit.shelf({f: sizes[f] for f in order}, LW, gap=14.0)
    marks = []
    NICE = dict(tool_gripper_body="gripper_chassis: body", tool_gripper_jaw="gripper_chassis: jaw", tool_scoop_tray="scoop: tray", tool_scoop_finger="scoop: finger", tool_mop_chassis="mop_chassis", tool_duster="duster", tool_mop_leg="mop_leg",
                basket="basket", handle="basket handle", cshin_L="gripper_leg L", cshin_R="gripper_leg R")
    for f, (cx, cy) in pos.items():
        n, Rm, qlo, qhi = rot[f]
        M = Tr(cx - (qlo[0] + qhi[0]) / 2 - LW / 2, depth / 2 - cy - (qlo[1] + qhi[1]) / 2, -qlo[2]) @ Rm
        lay.append((n, M))
        if f in NICE:
            marks.append((NICE[f], (cx - LW / 2, depth / 2 - cy, qhi[2] - qlo[2])))
    t = (0, 0, 0)
    r5 = shot("e", lay, t, (-0.12, 0.45, 0.88), 0.76 * max((LW + 70) / 0.37, (depth + 70) / 0.235), marks)
    b.use(b.GROUPS_C)                                                       # one claw leg and the body pulled apart
    Md = dict(coxa=np.eye(4), thigh=b.M_thigh(b.A0), shin=b.M_shin(b.A0, b.PSI0))
    P = Pf
    H = P @ Tr(b.XH, b.YH, 0) @ Rz(90.0)
    out = lambda g, dx, dz: H @ Tr(dx, 0, dz) @ Md[g]
    apart = [("tub", P), ("board", P), ("pillars", P), ("board2", P), ("deck", P @ Tr(0, 0, 30)), ("basket", P @ Tr(0, 0, 70)), ("pivots", P @ Tr(0, 0, 70)), ("handle", P @ Tr(0, 0, 70) @ M_handle(90.0)),
             ("gripper_body", P @ Tr(30, 0, 0)), ("gservo", P @ Tr(30, 0, 0)), ("gscrews", P @ Tr(30, 0, 0)), ("ghorn", P @ Tr(72, 0, 0)), ("gripper_jaw", P @ Tr(72, 0, 0)),
             ("hip", H @ Tr(0, 0, 28)), ("horn_hip", H @ Tr(0, 0, 28)), ("plug_hip", H @ Tr(0, 0, 28)),
             ("coxa", out("coxa", 34, 28)), ("screws_coxa", out("coxa", 34, 28)), ("knee", out("coxa", 34, 62)), ("horn_knee", out("coxa", 34, 62)), ("plug_knee", out("coxa", 34, 62)),
             ("link", out("thigh", 74, 62)), ("screws_link", out("thigh", 74, 62)), ("foot", out("thigh", 74, 94)), ("horn_foot", out("thigh", 74, 94)), ("plug_foot", out("thigh", 74, 94)),
             ("cshin", out("shin", 110, 48)), ("screws_shin", out("shin", 110, 48)), ("shoe", out("shin", 110, 30)), ("micro", out("shin", 110, 48) @ Tr(0, -34, 0)), ("cap", out("shin", 110, 48) @ Tr(0, -60, 0)),
             ("finger", out("shin", 110, 48) @ Tr(-30, -10, 0)), ("fpad", out("shin", 110, 48) @ Tr(-38, -10, 0))]
    for key, sx, sy, kind, tools in LEGDEF[2:]:
        apart += b.leg_items(P @ np.diag([float(sx), float(sy), 1.0, 1.0]), STAND, groups_of(kind, ()))
    Mr = b.leg_mats(*STAND)["shin"]
    ML, MR_ = P @ np.diag([-1.0, 1.0, 1.0, 1.0]) @ Mr @ Tr(24, 0, 0), P @ np.diag([-1.0, -1.0, 1.0, 1.0]) @ Mr @ Tr(24, 0, 0)
    apart += [("duster", ML), ("soft_duster", ML @ Tr(14, 0, 14)), ("mop_leg", MR_), ("pad_leg", MR_ @ Tr(0, 0, -0.0) @ Tr(40, 0, 0))]
    t = (20, 60, 55)
    r6 = shot("f", apart, t, (0.62, 0.52, 0.58), 1080,
              [("gripper_chassis (off its rail)", W((G6.XS + 40, G6.YC, G6.ZE)), "L"), ("gripper_leg (apart)", tuple((out("shin", 110, 48) @ np.array([0, 0, -30, 1.0]))[:3]), "R"),
               ("basket", W((0, HW, RIM + 70)), "L"), ("duster", tuple((ML @ np.array([CFG.SXF + 30, 0, CFG.SZ0, 1.0]))[:3]), "R")])
    lc.sheet(os.path.join(OUT if not PIC else lc.TMP, "assembly.png"), "Claw legs and a lift-off basket, XL330 size: the complete printed set with the six starting tools",
             [f"Standing {(hi2 - lo2)[0]:.0f} x {(hi2 - lo2)[1]:.0f} x {hi[2]:.0f} mm without tools, {bare:.0f} g bare, {mass:.0f} g with the heaviest tools ({nose_heavy}, duster, leg mop; no battery). Basket {cav:.0f} ml, {nbr} loose 2x4 bricks.",
              f"{pieces} printed pieces from {len(PRINTED)} files. 12 x XL330 size + 4 micro servos (3 fitted at a time). Knee {100 * tq['full'][0] / b.RATED_KNEE:.0f} % of stall in a trot, heaviest tools, basket full. Tools go on by hand, one M3 each; nose tools one at a time. CAD only, nothing built."],
             [(r1, "1. Whole robot: gripper_chassis on the nose, two gripper_leg, basket, duster, mop_leg\nLeft claw open 40 deg. mop_leg is behind (panel 6). Nose tools alternate: panels 4 and 5."),
              (r1b, f"2. gripper_chassis: jaws open {R['open']:.0f} mm, {R['jaw_z'][0]:.1f} mm above the floor with the robot standing\nOne micro servo hangs shaft down under the plate; the orange jaw sits on its horn."),
              (r1c, "3. gripper_chassis shut on a 2x4 brick lying on the floor ahead of the nose\nStanding stance as drawn; no crouch is needed."),
              (r2, f"4. scoop on the nose rail instead: tray + raking finger, shown mid-stroke ({TH_PIC:.0f} of {T6.S_CLOSE:.0f} deg) with a brick\nThe finger swings out ahead, across behind the brick, and drags it over the lip. Tray lip {T6.LIP_Z:.0f} mm above the floor."),
              (r3, f"5. mop_chassis on the nose rail instead: {2 * CFG.MW:.0f} x {CFG.MD:.0f} mm pad (blue, bought) on the floor\nThe pad is dragged as the robot walks."),
              (r4_, "6. From behind: duster (yellow cloth, bought) and mop_leg (blue pad, bought)\nOn the two rear shin rails. Basket lifted off by its handle."),
              (r5, f"7. Every printed file, one of each ({len(PRINTED)} files; quantities in PARTS.md)\ngripper_leg = claw shin with finger, cap, shoe and pad."),
              (r6, "8. Pulled apart: deck, basket, one claw leg, tools off their rails\nEach servo drops or slides into its place.")],
             [("tub", COL["tub"]), ("deck", COL["deck"]), ("basket", COL["basket"]), ("hip bracket", COL["coxa"]), ("thigh", COL["link"]), ("shin / claw shin", COL["shin"]),
              ("finger", COL["finger"]), ("gripper_chassis", COL["gripper_body"]), ("its jaw", COL["gripper_jaw"]), ("scoop tray", COL["scoop"]), ("scoop finger", COL["scoop_finger"]), ("mops", COL["mop_chassis"]), ("pads (bought)", COL["pad_chassis"]),
              ("duster", COL["duster"]), ("cloth (bought)", COL["soft_duster"]), ("servos", COL["hip"]), ("micro servo", COL["micro"]), ("TPU", COL["shoe"])], cols=2)
    log(f"assembly.png written, {time.time() - T0:.0f} s; {'ALL PASSED' if not fails else 'FAILED: ' + str(fails)}")
