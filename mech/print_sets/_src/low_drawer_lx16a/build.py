"""Printable set "low_drawer_lx16a" (2026-12-24): the r4_low_drawer concept (flat-lying servos, boards behind, a drawer in
front whose door is a sweeper blade that the front left leg picks up) as a COMPLETE set of printed parts for the Hiwonder
LX-16A. Imports the concept scripts (r4_low_drawer, sprawl_flat_leg, chassis_inline_low, chassis_concept), rebuilds every
part, adds screws, nut slots and lead ways, writes one STEP per part, checks them, writes PARTS.md and assembly.png.

Run:  SHELL_TMP=<temp> uv run -q --with cadquery --with mitsuba --with numpy --with scipy --with pillow python build.py [check | <samples>]"""
import sys, os, math, json, time
import numpy as np
import cadquery as cq
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
V22 = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(HERE))), "variants_2026-12-22")
sys.path.insert(0, V22)
sys.path.insert(0, os.path.join(V22, "r4_low_drawer"))
import types
import lxkit as K
import tools6 as t6                  # the six tools of 2026-12-24 (same file in the three low_drawer sets)
from lxkit import Scr
import r4_low_drawer as ld
fl, cc, cil, lc, r4 = ld.fl, ld.cc, ld.cil, ld.lc, ld.r4
from sprawl_flat_leg import box, rbox, zc, yc, xc, Rz, Tr, chain, W, L, HC, OFF, c, COXA, FEM, TIB, KZ, PY1
NAME = "low_drawer_lx16a"
OUT = os.path.join(os.path.dirname(os.path.dirname(HERE)), NAME)
TMP = lc.TMP
T0 = time.time()
log = lambda *a: print(*a, flush=True)

# ---- Hiwonder LX-16A: everything but the three catalogue sizes is ASSUMED (see chassis_concept.py for case height, shaft offset, discs) ----
DISC_PCD_R, DISC_N, DISC_A0 = 7.0, 4, 45.0         # ASSUMED: four M2 threads in each disc
SHAFT_R_LOW = 3.2                                  # shaft access hole in the hip bracket's lower arm, where the heads are sunk (was 4)
LEAD_EXIT = "tail end face, both sockets"          # ASSUMED; the roof windows below also serve sockets on the long sides
LEAD_W = 8.5                                       # lead slot width: plug 7.5 mm ASSUMED
SERVO_G, RATED = 53.0, 17.0
# ---- added for printing ----
CB_LOW = 1.2                         # hip bracket lower arm: heads sunk this much (they stood 0.1 mm below the belly)
CB_SLEEVE = 1.4                      # knee case screws sunk in the 3 mm sleeve wall
CB_CASE = 2.0                        # foot case screws sunk in the thigh plates
ROOF_WIN = 8.5                       # the lead slot runs this far along a servo's top from its tail
RIB_Y = (6.0, 11.0)                  # the hip bracket's rib, now one each side of the lead slot (was one in the middle)
POST_R = 4.8                         # board posts (were 3.5)
BOARD_CB = 2.4                       # board screws: heads sunk flush under the belly
LID_SLOT = (9.0, 23.0, 4.0)          # lead slots in the lid over the rails' lead pockets: from, to along the body; half width
LIDY = 55.2                          # rear lid screws: from the centre line (were at 40, inside the boards' outline: boss, nut and screw met board, standoff and post)
PAD = (1.0, 5.0)                     # thigh pads round the foot case screws: from, to along the thigh from the concept's 4 mm pad's start
SOCK_TOP = 0.8                       # socket made this much taller above its upper screw heads (0.85 mm was left)
DRAW_IN = 0.2                        # drawer side walls made this much thicker inwards (were 1.4)
LIP_Z = 1.0                          # drawer floor's front edge (the dustpan bevel ran out to 0.3)
LIP_T = 1.2                          # rubber lip of the blade (was 0.7)
LEADS_G = 20.0                       # ASSUMED
XH, YH, ZBEL, ZD1, YO1, BZ1, BZ2 = ld.XH, ld.YH, ld.ZBEL, ld.ZD1, ld.YO1, ld.BZ1, ld.BZ2
PY0, YS, VS, XW0, XW1, XS1, UC0, XA0, ZA0 = fl.PY0, fl.YS, fl.VS, fl.XW0, fl.XW1, fl.XS1, fl.UC0, fl.XA0, fl.ZA0
HY = cc.HY
ld.LIDSCR = [(0.0, YH), (0.0, -YH), (ld.XR + 6.5, LIDY), (ld.XR + 6.5, -LIDY)]
STAND = (45.0, 15.0, 29.0)           # the concept's drawn stand: hip, thigh above level, shin leaning out
PARK = (ld.TH_P, ld.AL_P, ld.BE_W)
LEGS = {"FL": "front left", "FR": "front right", "RL": "rear left", "RR": "rear right"}
# ---- the six tools (tools6.py). Leg tools are drawn in the parked leg frame, like the concept's tongue() and socket().
MOPB = 8.0                           # belly height of the mop stance (a low crouch, found in Host below)
CFG = types.SimpleNamespace(name=NAME, tongue=ld.tongue(), XS0=ld.UA - 11.5, XS1=ld.UA + 11.5, SK1=ld.SK1, SK0=ld.SK0, ZST=ld.ZT_TOP + 5.0 + SOCK_TOP, ZT0=ld.ZT_TOP - ld.TNG, ZT1=ld.ZT_TOP,
                            ZFL=ZBEL, TIP=ld.UA + TIB, TPT=3.0, YE1=ld.SK0 - 0.6, XG=ld.UA + TIB - 18.0, XA=ld.UA,
                            XF=ld.XF, HDZ=ld.HDZ, HTOP=ld.RIM, YL=0.0, XLK=ld.XF - 11.0, ZF=ZBEL, ZB=ZBEL, LIPX=0.0, LIPZ=0.0, MOPB=MOPB, MY=ld.DYI - 2.4,
                            BOSS=(ld.XF - 16.0, ld.XF - 5.9, ld.HDZ - 4.0), TZ=ld.HDZ - 4.0, LOCKLEN=10.0)   # the header is only 3.9 mm high: the lock sits in a boss behind it, 4 mm deeper
NEWNAMES = tuple(n for n, _ in t6.NEW)


def disc_pts():
    return [(DISC_PCD_R * math.cos(math.radians(DISC_A0 + 360.0 * k / DISC_N)), DISC_PCD_R * math.sin(math.radians(DISC_A0 + 360.0 * k / DISC_N))) for k in range(DISC_N)]


# ================================================================ screws (leg frame as modelled: thigh level, shin plumb)
AFTER_COXA = ("link", "foot", "horn_foot", "shin", "tpu_boot", "socket")
AFTER_LINK = ("shin", "tpu_boot", "socket")


def scr_coxa():
    s = []
    for x, y in disc_pts():
        s.append(Scr("hip disc, top", 2.0, (x, y, fl.ZT1), (0, 0, -1), 5, ("coxa",), shown=fl.TH, hole=fl.TH, into="servo disc", later=AFTER_COXA + ("knee", "horn_knee")))
        s.append(Scr("hip disc, bottom", 2.0, (x, y, fl.ZB0 + CB_LOW), (0, 0, 1), 4, ("coxa",), cb=CB_LOW, shown=fl.TH - CB_LOW, hole=fl.TH - CB_LOW, into="servo disc", later=AFTER_COXA + ("knee", "horn_knee")))
    for x in (XW1 + 7.0, XW1 + 17.0):                                      # ASSUMED positions (the concept's)
        for z in (KZ - 6.0, KZ + 6.0):
            for sy in (1.0, -1.0):
                s.append(Scr("knee case", 2.0, (x, sy * (YS - CB_SLEEVE), z), (0, -sy, 0), 5, ("coxa",), cb=CB_SLEEVE, shown=YS - CB_SLEEVE - HY - 0.05, hole=YS - CB_SLEEVE - HY, into="servo case", later=AFTER_COXA))
    return s


def scr_link():
    s = []
    for x, z in disc_pts():
        for sy in (1.0, -1.0):
            s.append(Scr("knee disc", 2.0, (COXA + x, sy * PY1, KZ + z), (0, -sy, 0), 6, ("link",), shown=cc.T, hole=cc.T, into="servo disc", later=AFTER_LINK))
    for u in (UC0 + 7.3, UC0 + 16.3):                                      # ASSUMED positions (the concept's)
        for sy in (1.0, -1.0):
            s.append(Scr("foot case", 2.0, (COXA + u, sy * (PY1 - CB_CASE), KZ), (0, -sy, 0), 10, ("link",), cb=CB_CASE, shown=PY1 - CB_CASE - HY - 0.05, hole=PY1 - CB_CASE - HY, into="servo case", later=AFTER_LINK))
    return s


def scr_shin(sides=(1.0, -1.0)):
    return [Scr("foot disc", 2.0, (XA0 + x, sy * PY1, ZA0 + z), (0, -sy, 0), 6, ("shin",), shown=cc.T, hole=cc.T, into="servo disc") for x, z in disc_pts() for sy in sides]


def scr_sock():                      # the socket's four screws take the place of the four disc screws on that side of the front left shin
    y = -(PY1 + 2.0)
    return [Scr("socket and foot disc", 2.0, (XA0 + x, y, ZA0 + z), (0, 1, 0), 8, ("socket", "shin"), cb=5.6, shown=6.0, hole=6.0, into="servo disc") for x, z in disc_pts()]


# ================================================================ screws, chassis frame
def scr_chassis():
    s = []
    for sx in (1.0, -1.0):
        for sy in (1.0, -1.0):
            for dx, z in cil.HIPSCREWS:                                    # ASSUMED positions (chassis_inline_low's)
                s.append(Scr("hip case", 2.0, (sx * (XH - dx), sy * (YO1 - 1.3), z), (0, -sy, 0), 6, ("pan",), cb=1.3, shown=ld.WALL - 1.3 + c - 0.05, hole=ld.WALL - 1.3 + c, into="servo case"))
    return s


def scr_lid():
    s = []
    for (x, y), u in zip(ld.LIDSCR, ((0, 1, 0), (0, -1, 0), (1, 0, 0), (1, 0, 0))):
        s.append(Scr("lid", 3.0, (x, y, ZD1), (0, 0, -1), 12, ("lid", "pan"), nut=("slot", ZD1 - 26.7, u, 12.0), nut_in="pan", hole=12.6))
    return s


def scr_boards():
    s = []
    for x, y in ld.POSTS:
        z0 = ZBEL + BOARD_CB
        s.append(Scr("main board", 3.0, (x, y, z0), (0, 0, 1), 14, ("pan",), cb=BOARD_CB, shown=BZ1 + 1.6 - z0, hole=BZ1 - z0 + 0.2, into="M3 standoff"))
        s.append(Scr("second board", 3.0, (x, y, BZ2 + 1.6), (0, 0, -1), 6, (), shown=1.6, into="M3 standoff", later=("lid", "camera")))
    return s


# ================================================================ printed parts
def coxa():
    p = fl.coxa()
    zs1 = KZ + VS
    p = p.cut(box(XW1 + 0.01, XS1 + 1, -2.6, 2.6, zs1 + 0.01, fl.ZT1 + 1))                   # the middle rib stood where the lead comes out
    for sy in (1.0, -1.0):
        rib = cq.Workplane("XZ").polyline([(XW1 - 0.5, fl.ZT1), (XS1, zs1 - 0.5), (XW1 - 0.5, zs1 - 0.5)]).close().extrude(-(RIB_Y[1] - RIB_Y[0]))
        p = p.union(rib.translate((0, RIB_Y[0] if sy > 0 else -RIB_Y[1], 0)))
    p = p.cut(box(XW0 - 1, XW1 + c + ROOF_WIN, -LEAD_W / 2, LEAD_W / 2, KZ - LEAD_W / 2, zs1 + 1))   # lead: up the back wall and out through the sleeve's roof
    p = p.union(zc(0, 0, 4.3, fl.ZB0, fl.ZB1)).cut(zc(0, 0, SHAFT_R_LOW, fl.ZB0 - 1, fl.ZB1 + 1))
    return p


def link():
    p = fl.thigh()
    for sy in (1.0, -1.0):                                                 # wider pads: the 4 mm ones left 0.8 mm beside the screw holes
        y0, y1 = sorted((sy * (HY + c), sy * (PY0 + 0.1)))
        for u in (UC0 + 5.3, UC0 + 14.3):
            p = p.union(box(COXA + u - PAD[0], COXA + u + PAD[1], y0, y1, KZ - W / 2 - c, KZ + W / 2 + c))
    return p.cut(box(COXA + UC0 - 1, COXA + UC0 + 3.3 + c + ROOF_WIN, -LEAD_W / 2, LEAD_W / 2, KZ, KZ + VS + 1))   # lead: up the cradle's back wall into the top window


def shin():
    return fl.shin().union(cc.rail_shin().translate(fl.DG))


def pan():
    p = ld.pan().union(ld.rail_tail())
    for sy in (1.0, -1.0):                                                 # side lid screw blocks 8 -> 9.2 mm wide: 1.1 mm was left beside the nut slot
        p = p.union(box(-4.6, 4.6, *sorted((sy * (YH - 4.0), sy * (ld.YO0 + 0.5))), -0.5, HC)).cut(zc(0, sy * YH, 1.7, 18.0, HC + 1))
    for sy in (1.0, -1.0):                                                 # rear lid bosses moved into the bay's corners, beside the boards
        p = p.cut(box(ld.XR + ld.WALL + 0.01, ld.XR + 10.6, *sorted((sy * 35.9, sy * 44.1)), 13.9, HC + 0.1))
        p = p.union(box(ld.XR + 2.5, ld.XR + 10.5, *sorted((sy * (LIDY - 4.9), sy * (ld.YI0 + 0.1))), 14.0, HC))
    for x, y in ld.POSTS:
        p = p.union(zc(x, y, POST_R, ZBEL, BZ1))
    return p


def lid():
    f = ld.lid()
    for sx in (1.0, -1.0):
        for sy in (1.0, -1.0):
            a, e = sorted((sx * LID_SLOT[0], sx * LID_SLOT[1]))
            f = f.cut(rbox(a, e, *sorted((sy * (YH - LID_SLOT[2]), sy * (YH + LID_SLOT[2]))), ld.ZD0 - 1, ZD1 + 1, 2.0))
    return f


def socket():                        # parked leg frame, as the concept draws it
    s = ld.socket()
    return s.union(box(ld.UA - 11.5, ld.UA + 11.5, ld.SK1, ld.SK0, ld.ZT_TOP + 3.0, ld.ZT_TOP + 5.0 + SOCK_TOP))


def drawer():
    k = ld.drawer()
    for sy in (1.0, -1.0):
        k = k.union(box(ld.DXI - 0.1, ld.XF, *sorted((sy * (ld.DYI - DRAW_IN), sy * (ld.DYI + 0.1))), ld.ZDF - 0.1, ld.ZLEDGE + 0.4))
    lip = cq.Workplane("XZ").polyline([(ld.XF - 7.0, ld.ZDF), (ld.XF, ZBEL + LIP_Z), (ld.XF, ZBEL + 0.2), (ld.XF - 7.0, ZBEL + 0.2)]).close().extrude(-2 * ld.DYI).translate((0, -ld.DYI, 0))
    return t6.nose_lock(k.union(lip), CFG)                                 # nose mount: boss behind the header, M3 hole, nut pocket


def lipstrip():
    return box(ld.BX0 - LIP_T, ld.BX0, ld.BY0 + 4, ld.BY1 - 4, ld.BZB + 0.05, ld.BZB + 4.0)


def parts(z, h):                     # PLACEHOLDER: room kept free over a board
    return box(ld.XBD - 24, ld.XBD + 24, -44, 44, z + 1.6, z + 1.6 + h)


GROUPS = dict(fix=("hip", "horn_hip"), coxa=("coxa", "knee", "horn_knee", "scr_coxa"), link=("link", "foot", "horn_foot", "scr_link"), foot=("shin", "tpu_boot", "scr_shin"))
GROUPS_FL = dict(GROUPS, foot=("shin", "tpu_boot", "scr_shin_fl", "socket", "scr_sock"))
ALLOW = {frozenset(p) for p in (("shin", "tpu_boot"), ("hip", "horn_hip"), ("knee", "horn_knee"), ("foot", "horn_foot"), ("tool_sweeper", "tpu_lipstrip"))}
BODY = ("pan", "lid", "drawer", "board", "board2", "pillars", "camera", "tool_sweeper", "tpu_lipstrip", "scr_chassis", "scr_lid", "scr_boards")


def build():
    S = dict(coxa=scr_coxa(), link=scr_link(), shin=scr_shin(), shin_fl=scr_shin((1.0,)), sock=scr_sock(), chassis=scr_chassis(), lid=scr_lid(), boards=scr_boards())
    G = dict(hip=cc.servo_hip(), horn_hip=zc(0, 0, cc.HR, HC + cc.HG, HC + cc.ARM0).union(zc(0, 0, cc.HR, -cc.ARM0, -cc.HG)), knee=fl.servo_flat(COXA, KZ), horn_knee=fl.discs(COXA, KZ),
             foot=fl.servo_flat(XA0, ZA0), horn_foot=fl.discs(XA0, ZA0), coxa=coxa(), link=link(), shin=shin(), tpu_boot=cc.boot().translate(fl.DG), socket=K.tf(socket(), ld.S_SOCK),
             pan=pan(), lid=lid(), drawer=drawer(), tool_sweeper=ld.sweeper(), tpu_lipstrip=lipstrip(), camera=ld.camera(), board=ld.board(BZ1), board2=ld.board(BZ2), pillars=ld.pillars())
    for k in ("coxa", "link", "shin", "sock", "chassis", "lid", "boards"):
        K.apply_screws(G, S[k])
    for k in S:
        G["scr_" + k] = K.screw_solid(S[k])
    global TOOLS
    TOOLS = t6.build(CFG, r4.brick())
    G.update({n: TOOLS[n] for n in NEWNAMES})
    return G, S


def place(G, leg, pose, groups=None, only=None):
    """Solids of one leg on the chassis. pose = (hip, thigh above level, shin leaning out)."""
    th, al, be = pose
    Kn, FB = chain(al, be)
    M = Tr(XH, YH, 0) @ Rz(th)
    mm = dict(fix=Tr(XH, YH, 0), coxa=M, link=M @ Kn, foot=M @ FB)
    out = {}
    for g, names in (groups or (GROUPS_FL if leg == "FL" else GROUPS)).items():
        if only and g not in only:
            continue
        for n in names:
            t = K.tf(G[n], mm[g])
            if leg[0] == "R":
                t = t.mirror("YZ")
            if leg[1] == "R":
                t = t.mirror("XZ")
            out[f"{leg}:{n}"] = t
    return out


def scan(clash, start, step, limit):
    a, stop = start, []
    while abs(a - start) < limit:
        stop = clash(a + 5 * step)
        if stop:
            break
        a += 5 * step
    if stop:
        for _ in range(4):
            h = clash(a + step)
            if h:
                stop = h
                break
            a += step
    return a, [f"{x.split(':')[-1]}/{y.split(':')[-1]}" for x, y, v in stop[:2]]


def ranges(G, static):
    """Front left leg: each joint moved alone from the drawn stand until something meets (0.5 mm3). static: boxed body and other legs."""
    def clash(pose):
        P = K.boxed(place(G, "FL", pose))
        mov = {n: v for n, v in P.items() if n.split(":")[1] not in GROUPS["fix"]}
        return K.hits(mov, static, tol=0.5) + K.self_hits(P, ALLOW, tol=0.5)
    th, al, be = STAND
    R = {}
    for nm, f, lim in (("hip", lambda a: (a, al, be), 140), ("knee", lambda a: (th, a, be + a - al), 150), ("ankle", lambda a: (th, al, al + 90.0 - a), 200)):
        s0 = dict(hip=th, knee=al, ankle=90.0 - be + al)[nm]
        lo, w0 = scan(lambda a: clash(f(a)), s0, -1.0, lim)
        hi, w1 = scan(lambda a: clash(f(a)), s0, 1.0, lim)
        R[nm] = [lo, hi, w0, w1]
        log(f"  {nm} {lo:+.0f}..{hi:+.0f}  {w0} {w1}")
    return R


PARTS = [
    ("pan", 1, "nylon", "chassis: board bay, drawer bay, the two side rails for the hip servos, tail tool rail", "belly on the bed", (), "pan"),
    ("lid", 1, "nylon", "lid: clamps the hip servos, covers the boards, open over the drawer; lead slots", "flat", (), "lid"),
    ("drawer", 1, "nylon", "drawer: slides in from the front, hangs on the pan's ledges", "floor on the bed", (), "drawer"),
    ("coxa", 4, "nylon", "hip bracket: two arms on the hip discs, sleeve for the knee servo (all four legs)", "on one side, supports in the sleeve", (("x", 90),), "coxa"),
    ("link", 4, "nylon", "thigh: plates on the knee discs, cradle for the foot servo (all four legs)", "on one side plate, supports in the cradle", (("x", 90),), "link"),
    ("shin", 4, "nylon", "shin: fork on the foot discs, stick, tool rail (all four legs)", "on one fork plate", (("x", 90),), "shin"),
    ("socket", 1, "nylon", "dovetail socket on the front left ankle: picks up the door and takes the leg tools", "inner face on the bed", (("x", -90),), "socket"),
    ("drawer_door", 1, "nylon", "the drawer's door (the old sweeper blade, kept only as the door): shuts the basket, pushes things over the scoop lip; tongue for the socket", "blade's front face on the bed, supports under the arm", (("y", 90),), "tool_sweeper"),
    ("tpu_door_lip", 1, "TPU", "soft lower edge of the door, glued on", "flat", (("y", 90),), "tpu_lipstrip"),
    ("tpu_boot", 4, "TPU", "foot tip, pushed on", "open end up", (), "tpu_boot"),
] + [(n, q, "nylon", t6.WHAT[n][0], t6.WHAT[n][1], (), n) for n, q in t6.NEW]
PARTS[2] = ("drawer", 1, "nylon", "drawer = the `basket`: slides in from the front, hangs on the pan's ledges; its dustpan lip is the `scoop`; boss with M3 hole and nut pocket for the nose tools", "floor on the bed", (), "drawer")


def colour(name):
    n = name.split(":")[-1]
    if n.startswith("scr_"):
        return "#9a9da3"
    if n in t6.COL:
        return t6.COL[n]
    C = dict(tool_sweeper="#f0609a", tpu_lipstrip="#1a1a1c", tpu_boot="#1a1a1c", socket="#f2c230", drawer="#93c572", camera="#16181c", lid=cc.COLOURS.get("deck", "#c9c5bb"))
    return C.get(n) or ld.COL.get(n) or "#c9c5bb"


def main():
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 0
    G, S = build()
    log(f"built {len(G)} solids in {time.time() - T0:.0f} s")
    os.makedirs(OUT, exist_ok=True)
    for f in os.listdir(OUT):
        if f.endswith(".step"):
            os.remove(os.path.join(OUT, f))
    rows, bad_step, grams, pieces, wall = [], [], {}, 0, []
    for n, q, mat, what, orient, rot, key in PARTS:
        lim = 1.2 if n in NEWNAMES + ("drawer_door",) or n.startswith("tpu_") else 1.6
        wall.append((n, lim, K.wall_probe(G[key])))
        path, ok, v, size, ns = K.export_step(OUT, n, G[key])
        gm = v / 1000 * (K.TPU if mat == "TPU" else K.NYLON)
        grams[n] = (gm, q, mat)
        pieces += q
        if not ok:
            bad_step.append((n, ns))
        rows.append((n + ".step", q, mat, what, orient, f"{size[0]:.0f} x {size[1]:.0f} x {size[2]:.0f}", f"{gm:.1f}"))
    nfiles = len(PARTS)
    log(f"STEP: {nfiles} files, {pieces} pieces; failed re-import check: {bad_step or 'none'}")
    if "thin" in sys.argv:
        for n in sys.argv[sys.argv.index("thin") + 1:]:
            for sd in range(2, 7):
                w = K.wall_probe(G[n], seed=sd)
                log("   thin", n, round(w["wall"], 2), w["at"])
    # ---- whole robot standing, door closed
    P = {n: G[n] for n in BODY}
    for leg in LEGS:
        P.update(place(G, leg, STAND))
    PB = K.boxed(P)
    stance = K.self_hits(PB, ALLOW)
    log(f"stance: {len(P)} solids, clashes: {stance or 'none'}")
    lo = np.min([v[1] for v in PB.values()], axis=0)
    hi = np.max([v[2] for v in PB.values()], axis=0)
    floor = float(lo[2])
    # ---- insertions
    ML = Tr(XH, YH, 0) @ Rz(STAND[0])
    inv = np.linalg.inv(ML)
    hip_c = {n: K.tf(G[n], Tr(XH, YH, 0)) for n in ("hip", "horn_hip")}
    hipsol = hip_c["hip"].union(hip_c["horn_hip"])
    allhips = {k: v for k, v in P.items() if k.endswith(":hip") or k.endswith(":horn_hip")}
    chl = {n: K.tf(G[n], inv) for n in ("pan", "lid")}
    chl.update(hip=K.tf(hip_c["hip"], inv), horn_hip=K.tf(hip_c["horn_hip"], inv))
    ins = [("hip servo with its discs lowered into its rail in the pan", "-z", 45, K.insertion(hipsol, {"pan": G["pan"]}, (0, 0, -1), 45)),
           ("main board lowered onto its posts", "-z", 25, K.insertion(G["board"], {"pan": G["pan"]}, (0, 0, -1), 25)),
           ("lid lowered onto the pan over the four hip servos and the boards", "-z", 20, K.insertion(G["lid"], dict(allhips, pan=G["pan"], board2=G["board2"], scr_boards=G["scr_boards"]), (0, 0, -1), 20)),
           ("hip bracket slid onto the hip servo's two discs from outside", "-x", 30, K.insertion(G["coxa"], chl, (-1, 0, 0), 30)),
           ("knee servo with its discs pushed into the sleeve", "-x", 40, K.insertion(G["knee"].union(G["horn_knee"]), {"coxa": G["coxa"]}, (-1, 0, 0), 40)),
           ("thigh slid over the knee servo's discs", "-x", 30, K.insertion(G["link"], {n: G[n] for n in ("coxa", "knee", "horn_knee", "scr_coxa")}, (-1, 0, 0), 30)),
           ("foot servo with its discs pushed into the thigh's cradle", "-x", 30, K.insertion(G["foot"].union(G["horn_foot"]), {"link": G["link"]}, (-1, 0, 0), 30)),
           ("shin's fork pushed up over the foot servo's discs", "+z", 30, K.insertion(G["shin"], {n: G[n] for n in ("link", "foot", "horn_foot", "scr_link")}, (0, 0, 1), 30)),
           ("socket onto the front left shin's fork plate", "+y", 15, K.insertion(G["socket"], {n: G[n] for n in ("shin", "foot", "horn_foot")}, (0, 1, 0), 15))]
    legs = {n: v for n, v in P.items() if ":" in n}
    ins.append(("drawer pushed in from the front, door off, robot standing", "-x", 75, K.insertion(G["drawer"], dict(legs, pan=G["pan"], lid=G["lid"], camera=G["camera"]), (-1, 0, 0), 75, steps=15)))
    park = place(G, "FL", PARK, only=("foot",))
    sock = park["FL:socket"].union(park["FL:shin"])
    ins.append((f"socket (leg parked at hip {PARK[0]:.0f}, thigh {PARK[1]:.0f}, shin level) lowered onto the sweeper's tongue", "-z", ld.LIFT, K.insertion(sock, {"tool_sweeper": G["tool_sweeper"], "drawer": G["drawer"], "pan": G["pan"], "lid": G["lid"]}, (0, 0, -1), ld.LIFT)))
    pk = K.boxed(place(G, "FL", PARK))                                     # the concept turns the front right leg to hip 90 before the front left one reaches across
    rest = {n: v for n, v in P.items() if not n.startswith("FL:") and not n.startswith("FR:")}
    rest.update(place(G, "FR", (90.0, STAND[1], STAND[2])))
    pk_hits = K.hits(pk, K.boxed(rest), tol=0.5) + K.self_hits(pk, ALLOW, tol=0.5)
    for r in ins:
        log(f"  insert: {r[0]} ({r[1]}, {r[2]} mm): {'free' if not r[3] else 'BLOCKED by ' + str(r[3][:3])}")
    log(f"  front left leg parked on the tongue, front right at hip 90, rear legs standing: {pk_hits or 'no clash'}")
    # ---- drivers
    drv = []
    th, al, be = STAND
    Kn, FB = chain(al, be)
    mats = dict(coxa=ML, link=ML @ Kn, shin_fl=ML @ FB, sock=ML @ FB)
    front = {n: v for n, v in PB.items() if n.startswith("FL:") or ":" not in n}
    for k, M in mats.items():
        for s in S[k]:
            dr = K.boxed({"driver": K.tf(s.driver(), M)})
            A = {n: v for n, v in front.items() if n.split(":")[-1] not in s.later and not n.split(":")[-1].startswith("scr_")}
            drv += [(s.name, b, v) for a, b, v in K.hits(dr, A, tol=0.5)]
    body = {n: v for n, v in PB.items() if ":" not in n}
    for k in ("chassis", "lid", "boards"):
        for s in S[k]:
            dr = K.boxed({"driver": s.driver()})
            A = {n: v for n, v in body.items() if n not in s.later and not n.startswith("scr_")}
            drv += [(s.name, b, v) for a, b, v in K.hits(dr, A, tol=0.5)]
    log(f"driver paths blocked: {sorted(set((a, b) for a, b, v in drv)) or 'none'}")
    for n, lim, w in wall:
        log(f"  wall {n:12s} thinnest {w['wall']:5.2f} at {w['at']}, under {lim}: {100 * (w['under16'] if lim == 1.6 else w['under12']):.1f} %; wedges {100 * w['wedge']:.1f} %")
    # ---- ranges
    key = f"{sum(round(G[n].val().Volume(), 2) for n in G):.2f}"
    cache = os.path.join(TMP, "ranges.json")
    R = json.load(open(cache)) if os.path.exists(cache) else {}
    if R.get("key") != key:
        log("ranges ...")
        R = ranges(G, {n: v for n, v in PB.items() if not n.startswith("FL:") and not n.startswith("RR:")})
        R["key"] = key
        json.dump(R, open(cache, "w"), default=float)
    # ---- numbers
    scr, nuts = K.screw_list([(S["coxa"], 4), (S["link"], 4), (S["shin"], 3), (S["shin_fl"], 1), (S["sock"], 1), (S["chassis"], 1), (S["lid"], 1), (S["boards"], 1)])
    nscr = sum(scr.values())
    fix_g = sum(v * (0.25 if k.startswith("M2") else 1.0) for k, v in scr.items()) + sum(v * 0.35 for v in nuts.values()) + 4 * 3.0
    nyl = sum(gm * k for n, (gm, k, m) in grams.items() if m == "nylon" and n not in NEWNAMES)      # the robot without the six new tool pieces
    tools_g = sum(gm * k for n, (gm, k, m) in grams.items() if n in NEWNAMES)
    tpu = sum(gm * k for gm, k, m in grams.values() if m == "TPU")
    mass = 12 * SERVO_G + r4.BOARDS_G + nyl + tpu + fix_g + LEADS_G
    kg = mass / 1000
    bt = K.bb(K.tf(G["tpu_boot"], FB))
    fx = float((bt[0][0] + bt[1][0]) / 2)
    ax = COXA + FEM * math.cos(math.radians(al))
    room = box(ld.DXI, ld.XF, -ld.DYI, ld.DYI, ld.ZDF, ld.RIM).cut(G["drawer"]).cut(G["tool_sweeper"])
    ml = room.val().Volume() / 1000
    bricks = r4.basket_numbers(0, 0, 0, ml)["bricks"]
    kgf = kg + 2.3 * bricks / 1000
    num = dict(size=(hi - lo).round(0).tolist(), height=float(hi[2] - floor), belly=float(ZBEL - floor), mass=mass, nyl=nyl, tpu=tpu, ml=ml, bricks=bricks, fix=fix_g, nscr=nscr,
               tk=kg / 2 * abs(fx - COXA) / 10, tkf=kgf / 2 * abs(fx - COXA) / 10, ta=kg / 2 * abs(fx - ax) / 10, taf=kgf / 2 * abs(fx - ax) / 10, body=float(ZD1 - ZBEL), pk=pk_hits)
    log(f"standing {num['size'][0]:.0f} x {num['size'][1]:.0f} x {num['height']:.0f} mm; belly {num['belly']:.0f}; body {num['body']:.0f} thick")
    log(f"mass {mass:.0f} g: servos {12 * SERVO_G:.0f}, boards {r4.BOARDS_G:.0f} ASSUMED, nylon {nyl:.0f}, TPU {tpu:.0f}, {nscr} screws + nuts + standoffs {fix_g:.0f}, leads {LEADS_G:.0f} ASSUMED")
    log(f"drawer {ml:.0f} ml, {bricks} bricks; knee {num['tk']:.1f} ({num['tkf']:.1f} full) kg.cm of {RATED:.0f}; ankle {num['ta']:.1f} ({num['taf']:.1f})")
    log("ranges: " + "; ".join(f"{k} {R[k][0]:+.0f}..{R[k][1]:+.0f} {R[k][2]} {R[k][3]}" for k in ("hip", "knee", "ankle")))
    num["tools_g"] = tools_g
    H = Host(G, num, kg, bricks, fx, ax)
    L2 = []
    def P2(*a):
        t = " ".join(str(x) for x in a)
        L2.append(t)
        log(t)
    NT = t6.check(H, TOOLS, P2)
    ok_all = not bad_step and not stance and not drv and not any(r[3] for r in ins) and not pk_hits and num["tkf"] < RATED / 2 and num["taf"] < RATED / 2 and NT["nb"] == 0 and not H.mop_bad
    log("ALL CHECKS PASSED" if ok_all else "SOME CHECKS FAILED")
    write_parts(rows, scr, nuts, num, R, ins, drv, stance, wall, bad_step, nfiles, pieces, ok_all, H, NT, L2)
    if spp:
        t = NT["torque"]
        t6.render(H, TOOLS, NT, os.path.join(OUT, "assembly.png"), "low_drawer_lx16a with the six tools: basket, scoop, two grippers, two mops, duster",
                  [f"{nfiles} STEP files, {pieces} printed pieces. Sits and works {H.work_h:.0f} mm high; standing {num['size'][0]:.0f} x {num['size'][1]:.0f} x {num['height']:.0f} mm. {mass:.0f} g without tools or battery, "
                   f"{t['kg']*1000:.0f} g with both grippers (knee {100*t['knee']/t['stall_knee']:.0f} % of stall in a trot). Drawer {ml:.0f} ml.",
                   "Nose tools hang on the drawer's header (one M3); leg tools go on the front left ankle socket (tongue + one M3); only the door is changed by the robot itself. Servo hole positions and lead sockets are ASSUMED. CAD only."],
                  spp, lc, TMP, "ldl")
    log(f"done in {time.time() - T0:.0f} s")


class Host:
    """What tools6 needs to know about this robot. The concept's sit and crouch searches are not part of this script, so the two poses
    needed here are found from the parts' mesh points."""
    FL = "FL"; FEM = FEM; AL_P = ld.AL_P; XM = ld.XF; DIST = 1000; C_DRAWER = "#93c572"

    def __init__(self, G, num, kg, bricks, fx, ax):
        self.G, self.cfg, self.kg, self.bricks = G, CFG, kg, bricks
        pts = lambda names: np.vstack([np.array([[v.x, v.y, v.z] for v in G[n].val().tessellate(0.3, 0.3)[0]]) for n in names])
        Pl, Ps, Pb = pts(("link", "foot", "horn_foot")), pts(("shin", "socket")), pts(("tpu_boot",))
        mvp = lambda M, Q: Q @ M[:3, :3].T + M[:3, 3]

        def at(al, be):
            Kn, FB = chain(al, be)
            zl, zs, B = mvp(Kn, Pl)[:, 2], mvp(FB, Ps)[:, 2], mvp(FB, Pb)
            f = B[:, 2].min()
            return dict(al=al, be=be, floor=f, belly=ZBEL - f, link=zl.min(), shin=zs.min(), top=max(zl.max(), zs.max(), B[:, 2].max()), fx=B[B[:, 2] < f + 0.05, 0].mean(),
                        ax=(Kn @ np.array([XA0, 0, ZA0, 1.0]))[0])
        grid = [at(al, be) for al in np.arange(-20, 41, 1.0) for be in np.arange(0, 111, 1.0)]
        se = min((r for r in grid if r["floor"] >= ZBEL + 0.3 and r["link"] >= ZBEL + 1.0 and r["shin"] >= ZBEL + 1.0), key=lambda r: (round(r["top"], 1), r["floor"]))
        cand = sorted((r for r in grid if abs(r["belly"] - MOPB) <= 0.5 and r["link"] - r["floor"] >= 3.0 and r["shin"] - r["floor"] >= 1.5), key=lambda r: abs(r["fx"] - COXA))
        mo = next(r for r in cand[::3] if not K.self_hits(K.boxed(place(G, "FL", (45.0, r["al"], r["be"]))), ALLOW))      # first one whose own leg parts do not touch
        self.se, self.mo = se, mo
        self.SIT = {k: (45.0, se["al"], se["be"]) for k in LEGS}
        self.SIT["FR"] = (90.0, se["al"], se["be"])
        self.MOP = {k: (45.0, mo["al"], mo["be"]) for k in LEGS}
        self.STAND = {k: STAND for k in LEGS}
        bodytop = max(K.bb(G[n])[1][2] for n in BODY if n != "camera")
        legtop = max(K.bb(v)[1][2] for v in place(G, "FL", self.SIT["FL"]).values())
        self.work_h = max(bodytop, legtop) - ZBEL
        self.mop_h = max(bodytop, max(K.bb(v)[1][2] for v in place(G, "FL", self.MOP["FL"]).values())) - mo["floor"]
        self.arm = (abs(fx - COXA), abs(fx - ax))
        self.arm_mop = (abs(mo["fx"] - COXA), abs(mo["fx"] - mo["ax"]))
        Pm = {n: G[n] for n in BODY}
        for leg in LEGS:
            Pm.update(place(G, leg, self.MOP[leg]))
        Psit = {n: G[n] for n in BODY}
        for leg in LEGS:
            Psit.update(place(G, leg, self.SIT[leg]))
        self.mop_bad = K.self_hits(K.boxed(Pm), ALLOW)
        self.sit_bad = K.self_hits(K.boxed(Psit), ALLOW)
        log(f"sit pose (belly on the floor): thigh {se['al']:+.0f}, shin {se['be']:+.0f}, feet {se['floor'] - ZBEL:.1f} mm above the floor; working height {self.work_h:.1f} mm (body {bodytop - ZBEL:.1f}, legs {legtop - ZBEL:.1f}; "
            f"the camera placeholder stands {K.bb(G['camera'])[1][2] - ZBEL:.1f}); clashes, door closed, front right leg at hip 90: {self.sit_bad or 'none'}")
        log(f"mop stance: belly {mo['belly']:.1f} mm, thigh {mo['al']:+.0f}, shin {mo['be']:+.0f}, {self.mop_h:.1f} mm overall; clashes, door closed: {self.mop_bad or 'none'}")
        self.mop_note = f"belly {mo['belly']:.1f} mm up (thigh {mo['al']:+.0f}, shin {mo['be']:+.0f}), {self.mop_h:.1f} mm overall; found from the parts' mesh points, clash-checked standing still, not walked."
        self.P_BASKET = (ld.XF - 30.0, -20.0, ld.RIM)
        self.P_LIP = (ld.XF, -30.0, ZBEL + 2.0)

    def work(self, th, al):
        return dict(self.SIT, FL=(th, al, ld.BE_W))

    def body(self):
        return [(n, self.G[n]) for n in BODY if n not in ("tool_sweeper", "tpu_lipstrip")]

    def door(self):
        return [(n, self.G[n]) for n in ("tool_sweeper", "tpu_lipstrip")]

    def legs(self, poses):
        return [(n, v) for leg, p in poses.items() for n, v in place(self.G, leg, p).items()]

    def al_lift(self, d):
        return ld.al_lift(d)

    def tool_M(self, th, al):
        return Tr(XH, YH, 0) @ Rz(th) @ chain(al, ld.BE_W)[1] @ ld.S_SOCK

    def _tq(self, arm, extra):
        kg = self.kg + extra / 1000
        return dict(kg=kg, knee=kg / 2 * arm[0] / 10, ankle=kg / 2 * arm[1] / 10, knee_full=(kg + 0.0023 * self.bricks) / 2 * arm[0] / 10, stall_knee=RATED, stall_ankle=RATED)

    def torque(self, extra):
        return self._tq(self.arm, extra)

    def mop_torque(self, extra):
        return self._tq(self.arm_mop, extra)

    def scene(self, legs, door=None):
        its = [(n, s_, None, colour(n)) for n, s_ in self.body() + (self.door() if door else []) + self.legs(legs) if not n.split(":")[-1].startswith("scr_")]
        return its

    def scene_sweep(self):
        th = -22.0
        al = ld.al_sweep(th)
        T = ld.tool_M(th, al)
        its = self.scene(self.work(th, al)) + [(n, self.G[n], T, colour(n)) for n in ("tool_sweeper", "tpu_lipstrip")]
        b = r4.brick()
        cols = ("#cc140f", "#f2b80d", "#0f40bf")
        for i, (x, y, a) in enumerate(((ld.DXI + 12, -25, 95), (ld.DXI + 14, 22, 84), (ld.DXI + 34, -5, 92))):
            its.append(("brick", b, Tr(x, y, ld.ZDF + 0.1) @ Rz(a), cols[i]))
        for i, (y, a) in enumerate(((0.0, 90), (28.0, 82))):
            q = T @ np.array([ld.BX0 - 10.5, y, 0, 1.0])
            its.append(("brick", b, Tr(q[0], q[1], ZBEL + 0.02) @ Rz(th - ld.TH_P + a), cols[i]))
        its += [("brick", b, Tr(175, 30, ZBEL + 0.02) @ Rz(35), cols[2]), ("brick", b, Tr(160, -80, ZBEL + 0.02) @ Rz(-20), cols[1])]
        dc = (T @ np.array([ld.BX0, 0.0, ld.BZT, 1.0]))[:3]
        return its, [("basket (drawer)", self.P_BASKET, (-250, -60)), ("scoop (drawer lip)", self.P_LIP, (-270, 110)), ("drawer door", dc, (150, -140))]

    FLAT_CAP = "One of each STEP file, laid flat\nFront row: the new tool files. Behind: pan, lid, drawer (basket + scoop lip), hip bracket, thigh, shin, socket, door, door lip, foot tip."

    def scene_flat(self, T):
        lay, lab, x, y, rowh = [], [], 0.0, 0.0, 0.0
        for n, q, mat, what, orient, rot, key in PARTS:
            if n in NEWNAMES:
                continue
            sol = K.turn(self.G[key], rot)
            lo, hi = K.bb(sol)
            w, h = hi[0] - lo[0], hi[1] - lo[1]
            if x + w > 480:
                x, y, rowh = 0.0, y - rowh - 16, 0.0
            lay.append((n, sol, Tr(x - lo[0], y - hi[1], -lo[2]), colour(key)))
            if n in ("drawer", "drawer_door"):
                lab.append(("basket + scoop" if n == "drawer" else "drawer door", (x + w / 2, y - h / 2, hi[2] - lo[2]), (0, -110)))
            x += w + 16
            rowh = max(rowh, h)
        its, lab2 = t6.flat_tools(T, 10.0, y - rowh - 80.0, 24.0)
        self.FLAT_T = (240, (y - rowh - 80.0) / 2, 0)
        self.FLAT_D = 1750
        return lay + its, lab + lab2


def write_parts(rows, scr, nuts, num, R, ins, drv, stance, wall, bad_step, nfiles, pieces, ok_all, H, NT, L2):
    hr, kr, ar = R["hip"], R["knee"], R["ankle"]
    L_ = [f"# {NAME}: printed parts for the low robot with a drawer, Hiwonder LX-16A servos", "",
          "Written by `_src/low_drawer_lx16a/build.py`; every number below was computed by that script. Nothing here has been printed or fitted.",
          f"Checks: **{'all passed' if ok_all else 'NOT all passed, see the end'}**.", "",
          "## Printed parts", "",
          K.md_table(["file", "qty", "material", "what it is", "print orientation", "size mm", "g each"], rows), "",
          f"{nfiles} STEP files, {pieces} printed pieces. On the robot: nylon {num['nyl']:.0f} g, TPU {num['tpu']:.0f} g (solid); the six new tool pieces are {num['tools_g']:.0f} g more (`gripper_finger` is printed twice).",
          f"The `tpu_` files are soft TPU (about 95A) and must NOT be ordered in PA12 nylon; tpu_door_lip is a {LIP_T} mm strip (a cut strip of rubber sheet does the same job).",
          "No left and right versions: hip bracket, thigh and shin are the same part on all four legs (the shin's nut slot then opens forward on two legs and backward on two).",
          f"The pan is {rows[0][5]} mm: check the printer's bed.", "",
          t6.md_tools(H, NT),
          "## Screws, nuts and bought parts", "",
          K.md_table(["screw", "qty"], sorted(scr.items())), "", K.md_table(["nut", "qty"], sorted(nuts.items())), "",
          "- 4 x M3 female-female hex standoff, 22 mm (between the two boards)",
          "- camera: PLACEHOLDER block on the lid's front bridge, no mount drawn",
          "- about 12 small cable ties; the shin rails and the tail rail carry nothing in this set",
          K.md_table(["for the tools", "qty", "where"], t6.FASTEN), "",
          "## Servos", "",
          "- 12 x Hiwonder LX-16A / HX-20L (4 hips, 4 knees, 4 ankles), one bus: board -> hip -> knee -> ankle on each leg",
          "- plus 2 x MG92B micro servo (PWM, own 3-wire lead to the board), one in each gripper", "",
          "## Lead ways", "",
          "- Hip servo: tail into the lead pocket in the middle of its rail, then through the window in the rail's inner wall into the board bay (concept).",
          f"- Knee servo: its tail stands 0.3 mm from the bracket's back wall. A {LEAD_W} mm slot runs up that wall from the servo's middle and {ROOF_WIN} mm along the sleeve's roof; the lead turns up in the slot and leaves through the roof. "
          f"From there a free loop to the slot in the lid ({LID_SLOT[1] - LID_SLOT[0]:.0f} x {2 * LID_SLOT[2]:.0f} mm, one per leg) over the rail's lead pocket.",
          "- Ankle servo: the same slot in the thigh cradle's back wall, joined to the cradle's top window; then along the knee lead.",
          f"- The slot is the weak point: between the servo's tail face and the hip servo's corner there are only {XW1 + c - 16.5:.1f} mm, so a plug that leaves the tail face straight must bend inside the slot. If the LX-16A's sockets are on its long sides the roof window is over them.", "",
          "## Assembly order", "",
          "1. Pan: four hip servos into the rails, tails to the middle, four M2 each through the outer wall. Leads through the windows into the board bay.",
          "2. Main board on its posts, four M3 x 14 from under the belly into the 22 mm standoffs; second board, four M3 x 6. Plug the hip leads.",
          "3. Four M3 nuts into the pan's slots; lid on, four M3 x 12.",
          "4. Each leg: hip bracket slid onto the hip servo's discs from outside, eight M2. Knee servo into the sleeve, lead up through the slot first, eight M2 into its case. Thigh over the knee discs, eight M2. "
          "Foot servo into the cradle, lead up through the slot, four M2 x 10. Shin up over the foot discs, eight M2; on the front left shin the socket goes on with four M2 x 8 in place of the outer four. Boots on.",
          "5. Knee and ankle leads down through the lid's slots to the boards. Lip glued on the door. Drawer in, door down in front of it.",
          "6. Nose tool (gripper_chassis or mop_chassis): drawer out, drop an M3 nut into the pocket in the boss behind the header, hook the tool's tab under the boss, M3 x 10 from below, drawer back in. Gripper: push the MG92B up into the ring from below, 2 x M2 x 6 up through the ears into nuts on the ring; finger over the output, horn into the finger's pocket, horn screw.",
          "7. Leg tool (gripper_leg, duster or mop_leg): door off; push the tool's tongue up into the ankle socket from below, drop an M3 nut into the ear's slot, M3 x 12 along the shin from the foot end until its shank lies over the socket.", "",
          "## Headline numbers", "",
          f"- Standing size: {num['size'][0]:.0f} x {num['size'][1]:.0f} x {num['height']:.0f} mm, door closed; belly {num['belly']:.0f} mm above the floor; body {num['body']:.0f} mm thick. Stand: hips {STAND[0]:.0f}, thighs {STAND[1]:.0f} deg up, shins {STAND[2]:.0f} deg out.",
          f"- Mass: {num['mass']:.0f} g, no battery or camera (12 servos {12 * SERVO_G:.0f}, boards {r4.BOARDS_G:.0f} ASSUMED, prints {num['nyl'] + num['tpu']:.0f} solid, {num['nscr']} screws with nuts and standoffs {num['fix']:.0f}, leads {LEADS_G:.0f} ASSUMED).",
          f"- Drawer: {num['ml']:.0f} ml behind the closed door, {num['bricks']} LEGO 2x4 bricks loose (volume x 0.45 / 5.73 ml).",
          f"- Knee torque standing in a trot (two feet carry the robot): {num['tk']:.1f} kg.cm, {num['tkf']:.1f} with the drawer full, against {RATED:.0f} kg.cm stall: {'under' if num['tkf'] < RATED / 2 else 'OVER'} half. "
          f"Ankle {num['ta']:.1f} kg.cm ({num['taf']:.1f} full): {'under' if num['taf'] < RATED / 2 else 'OVER'} half.",
          f"- Clear joint ranges of the front left leg, solids with screws, door closed, other legs standing, each joint moved alone: hip {hr[0]:+.0f} to {hr[1]:+.0f} deg (drawn {STAND[0]:.0f}; stops {hr[2][:1]} / {hr[3][:1]}), "
          f"thigh {kr[0]:+.0f} to {kr[1]:+.0f} above level with the ankle held (stops {kr[2][:1]} / {kr[3][:1]}), ankle bend {ar[0]:+.0f} to {ar[1]:+.0f} (0 = shin in line with the thigh, drawn {90 - STAND[2] + STAND[1]:.0f}; stops {ar[2][:1]} / {ar[3][:1]}). "
          "An empty stop means the sweep reached its limit without meeting anything. The rear legs were not swept separately.", "",
          "## Changes from the concept drawings", "",
          "- All M2 holes 2.4 mm (were 2.3), M3 3.4.",
          f"- Hip bracket: one middle rib replaced by two beside the lead slot; lead slot up the back wall and through the sleeve's roof (the concept had a 10 mm PLACEHOLDER hole that led into the hip servo's sweep); lower arm's heads sunk {CB_LOW} mm and its shaft hole 8 -> {2 * SHAFT_R_LOW:.1f} mm; knee case heads sunk {CB_SLEEVE} mm.",
          f"- Thigh: lead slot up the cradle's back wall into the top window; foot case heads sunk {CB_CASE} mm. Shin: the tool rail is part of it (one solid).",
          f"- Pan: tail tool rail made part of it (it was drawn but not in the concept's print list); board posts 7 -> {2 * POST_R:.1f} mm and the board screws come up from below with sunk heads (the hex pockets under the belly are filled); lid nut slots 0.4 mm longer at the closed end.",
          f"- Rear lid screws moved from y = +-40 to +-{LIDY} (pan bosses, nut slots, lid holes): as drawn, boss, nut and screw passed through the boards, a standoff and a post.",
          "- Pan: the blocks for the side lid screws 8 -> 9.2 mm wide (1.1 mm was left beside the nut slot).",
          f"- Lid: four lead slots. Lip strip {LIP_T} mm thick (was 0.7). Drawer: side walls 1.4 -> 1.6 mm, the floor's front edge {LIP_Z} mm (was 0.3; still under 1.6, it is the dustpan's lip). "
          f"Socket: {SOCK_TOP} mm taller. Thigh: pads round the foot case screws 4 -> {PAD[0] + PAD[1]:.0f} mm. Sweeper: as drawn.", "",
          "## Assumed, checked, not checked", "",
          "ASSUMED (parameters at the top of `build.py` and in chassis_concept.py): all LX-16A details but its three catalogue sizes (case height, shaft offset, discs, every screw hole, sockets on the tail face); boards 60 g with 8 and 22 mm of room; leads 20 g; "
          "the sweeper's tongue stays in the socket by its taper and weight (the concept's, no latch).", "",
          "CHECKED by the script:",
          f"- every STEP re-imported: one valid solid, volume as exported ({nfiles} files): {'all good' if not bad_step else bad_step}",
          f"- whole robot standing with the door closed, every solid against every other (prints, servos, discs, boards, standoffs, camera block, screws, nuts): {'no clash' if not stance else stance}",
          f"- front left leg parked with its socket on the sweeper's tongue (front right leg turned to hip 90 as in the concept, rear legs standing), against everything else: {'no clash' if not num['pk'] else num['pk']}",
          f"- driver path (30 mm straight behind every screw head) against the parts fitted before it, front left leg and chassis: {'all clear' if not drv else sorted(set((a, b) for a, b, v in drv))}",
          "- insertion paths, solids moved along the path in steps:"]
    L_ += [f"  - {r[0]} ({r[1]}, {r[2]} mm): {'free' if not r[3] else 'BLOCKED: ' + str(r[3][:3])}" for r in ins]
    L_ += ["- wall probe (2500 rays per part; a wall is where the ray leaves by a face within 35 deg of parallel; limit 1.6 mm, 1.2 for tools and TPU):"]
    L_ += [f"  - {n}: thinnest wall {w['wall']:.2f} mm at {w['at']}, {100 * (w['under16'] if lim == 1.6 else w['under12']):.1f} % of the surface under {lim}; wedge readings near sharp outside edges {100 * w['wedge']:.1f} %" for n, lim, w in wall]
    L_ += ["", "The tool checks' printout:", "", "```"] + L2 + ["```"]
    L_ += ["", "NOT checked: print warping and supports; strength (the slotted back walls above all); the fit of real servos; lead lengths and snagging; the concept's crouch, sit, sweep and door-opening moves (not re-run with screws and the changed parts); "
           "whether the tongue stays seated while sweeping; TPU fits.", ""]
    open(os.path.join(OUT, "PARTS.md"), "w").write("\n".join(L_))


if __name__ == "__main__":
    main()
