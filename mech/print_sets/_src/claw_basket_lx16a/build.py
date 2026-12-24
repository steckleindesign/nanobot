"""Printable set "claw_basket_lx16a" (2026-12-23): the r4_claw_basket concept as a COMPLETE set of printed parts for the
Hiwonder LX-16A. Imports the concept scripts (r4_claw_basket, stack_leg_claw, sprawl_stacked_knee), rebuilds every part,
adds screws, nut pockets, lead ways and the claw's horn joint (lxleg.py), writes one STEP per part, checks them and
writes PARTS.md and assembly.png next to them.
2026-12-24: the concept's blade, pod, hook and magnet foot are replaced by the six starting tools (tools6.py, the same
file as in the xl330 and mg92b claw_basket sets): gripper_leg = the two claws, gripper_chassis / scoop / mop_chassis on
the nose rail (one at a time), basket, duster and mop_leg on the two rear shin rails. All fitted by hand, one M3 each.

Run:  SHELL_TMP=<temp> uv run -q --with cadquery --with mitsuba --with numpy --with scipy --with pillow python build.py [check | <samples>]
  check      build, export, all checks, PARTS.md; no picture
  <samples>  the same, then assembly.png at that many samples per pixel"""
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
import r4_claw_basket as b
import r4_common as r4
d, sk, cc, lc = X.d, X.sk, X.cc, X.lc
from stack_leg_claw import box, rbox, zc, yc, xc, Tr, Rz, mv
NAME = "claw_basket_lx16a"
OUT = os.path.join(os.path.dirname(os.path.dirname(HERE)), NAME)
TMP = lc.TMP
T0 = time.time()
log = lambda *a: print(*a, flush=True)

# ---- chassis parameters added for printing (the concept's own are in sprawl_stacked_knee.py and r4_claw_basket.py) ----
LEAD_SLOT = (57.0, 70.0, 4.0)        # deck slot over the gap between two hip servos' tails: x from, x to, half width. Knee and claw leads come up here
HIP_SCREW_LEN, BOARD_SCREW_LEN = 8, 12
HIP_CB = 1.8                         # heads of the bay-side hip screws are sunk: proud, the upper ones stood in the second board's edge
LEADS_G = 20.0                       # ASSUMED: all leads
XH, YH, XE, XI, XO, NX, DZ0, DZ1, ZF0, HC = sk.XH, sk.YH, sk.XE, sk.XI, sk.XO, sk.NX, sk.DZ0, sk.DZ1, sk.ZF0, cc.HC
FLOOR, WALK, REAR = sk.FLOOR, d.WALK, (sk.SPLAY, sk.A0, sk.PSI0)
ZL_NOSE = HC / 2 + 1
ZL_SHIN = (sk.RZ0 + sk.RZ1) / 2
GRIP_FIX_G, CLOTH_G, PAD_G, PADL_G = 4.0, 3.0, 5.0, 2.5   # ASSUMED: chassis gripper's horn, screws and lead; duster cloth; chassis pad; leg pad
NOSE = dict(gripper=("tool_gripper_body", "tool_gripper_jaw", "gservo", "ghorn", "scr_grip", "glead"), scoop=("tool_scoop",), mop=("tool_mop_chassis", "pad_chassis"))
NOSE_ALL = tuple(n for v in NOSE.values() for n in v)
JAW_MOVING = ("tool_gripper_jaw", "ghorn")


# ---------------------------------------------------------------- the six tools (tools6.py draws them; the rail blocks of this robot are here)
def nose_socket():                   # the concept blade's block: slides down the nose rail onto its stop, M3 x 16 from the front
    k = rbox(NX + 0.2, NX + 11.5, -11, 11, 0.8, 30, 2.0).cut(cc.slot_x(NX, 0, 0, 31))
    return k.cut(xc(0, ZL_NOSE, 1.7, NX, NX + 13)).cut(xc(0, ZL_NOSE, 3.2, NX + 9.0, NX + 13))


def shin_socket():                   # the concept hook's block on a rear shin rail; its lock hole is cut by scr_tool
    x0 = cc.COL
    return rbox(x0 + 0.2, x0 + 8.0, -10, 10, sk.RZ0, sk.RZ1, 1.5).cut(cc.slot_x(x0, 0, sk.RZ0 - 1, sk.RZ1 + 1))


CFG = NS(nose_socket=nose_socket, NX=NX, NXF=NX + 11.5, NY=11.0, NZ0=0.8, STX0=NX + 7.0, STX1=NX + 11.5, STZ1=2.0, FLOOR=FLOOR, DKZ=DZ1,
         LEAD_END=[(NX - 4.0, 0.0), (LEAD_SLOT[1] - 1.0, 0.0)],   # over the nose to the centre line, back along the lid to the front lead slot
         ARM_Z=4.0 + 0.3 + X.HORN_BOSS_H - 2.0,                   # horn arm's far face 8.3 above the case top (as the claw assumes); tools6 gives it a 2 mm recess
         shin_socket=shin_socket, SXR=cc.COL + cc.RAIL_D, SXF=cc.COL + 8.0, SZ0=sk.RZ0, SZ1=sk.RZ1, TIB=sk.TIB, BOOT_R=8.5,
         JL=32.0, SCW=42.0, SCD=50.0, SCH=16.0, MW=48.0, MD=40.0, DL=62.0, MLX1=50.0, MLW=21.0, PAD=4.0)
G6 = T6.geo(CFG)
d.RP = 2.0                           # finger pad 1.5 -> 2.0 mm (print service minimum 2 mm); the recess in the finger is cut 0.5 deeper, the pad's face does not move
X.ALLOW |= {frozenset(p) for p in (("tool_duster", "soft_duster"), ("tool_mop_chassis", "pad_chassis"), ("tool_mop_leg", "pad_leg"), ("tool_gripper_jaw", "ghorn"), ("gservo", "ghorn"),
                                   ("gservo", "scr_grip"), ("gservo", "glead"))}


def scr_grip():                      # chassis gripper: the micro servo's ears, M2 x 8 from below, loose nut on top of the plate
    return [Scr("chassis gripper servo ear", 2.0, (G6.XS, y, G6.ZT + T6.mED), (0, 0, 1), 8, (), nut=("free", T6.mET + T6.PLT)) for y in G6.EARS]


# ---------------------------------------------------------------- chassis screws (chassis frame)
def scr_chassis():
    s = []
    for sx in (1.0, -1.0):
        for sy in (1.0, -1.0):
            for z in (8.0, 24.0):                                          # ASSUMED positions (the concept's): two M2 per wall into each hip servo's case
                y = sy * (sk.YIN + 12.0)
                s.append(Scr("hip case, bay side", 2.0, (sx * (XI + HIP_CB), y, z), (sx, 0, 0), HIP_SCREW_LEN, ("tub",), cb=HIP_CB, shown=XO - XI - HIP_CB + cc.c - 0.05, hole=XO - XI - HIP_CB, into="servo case",
                             later=("board", "board2", "pillars", "deck", "basket", "handle", "scr_boards")))
                s.append(Scr("hip case, outside", 2.0, (sx * XE, y, z), (-sx, 0, 0), HIP_SCREW_LEN, ("tub",), shown=4.0 + cc.c - 0.05, hole=4.0, into="servo case", later=NOSE_ALL))
    return s


def scr_deck():                      # four countersunk M3 into the nut slots the concept tub already has
    return [Scr("deck", 3.0, (x, y, DZ1), (0, 0, -1), 12, (), nut=("slot", DZ1 - 25.7, (-np.sign(x), 0, 0) if x else (0, np.sign(y), 0), 5.0), nut_in="tub", csk=True,
                later=("basket", "handle", "scr_basket")) for x, y in sk.TOPSCREWS]


def scr_boards():
    s = []
    for x, y in sk.POSTS:                                                  # from under the belly through post and main board into a 22 mm M3 standoff
        s.append(Scr("main board", 3.0, (x, y, ZF0), (0, 0, 1), BOARD_SCREW_LEN, ("tub",), shown=sk.BZ + 1.6 - ZF0, hole=sk.BZ - ZF0 + 0.2, into="M3 standoff"))
        s.append(Scr("second board", 3.0, (x, y, sk.B2Z + 1.6), (0, 0, -1), 6, (), shown=1.6, into="M3 standoff", later=("deck", "basket", "handle", "scr_deck")))
    return s


def scr_basket():                    # handle pivots: M3 button head from outside, nyloc nut inside the handle's eye
    return [Scr("handle pivot", 3.0, (0, sy * b.HW, b.PIVZ), (0, -sy, 0), 12, (), nut=("free", b.WT + 0.4 + b.BT + 0.1)) for sy in (1.0, -1.0)]


def scr_nose():                      # the one lock of the nose rail, shared by the three nose tools (the concept's blade lock)
    return [Scr("nose tool lock", 3.0, (NX + 9.0, 0, ZL_NOSE), (-1, 0, 0), 16, ("tub",), nut=("slot", 9.0 + 2.0, (0, 0, 1), HC + 4.0 - ZL_NOSE), nut_in="tub", hole=17.0)]


# ---------------------------------------------------------------- chassis parts
def tub():
    t = sk.tub().union(sk.rail_nose())
    for x, y in sk.POSTS:                                                  # the nut pockets under the belly are filled: the board screws come up from below instead
        t = t.union(zc(x, y, 3.4, ZF0, ZF0 + 2.05))
    for sx in (1, -1):                                                     # lead windows: each hip servo's tail stood 0.3 mm from a closed 3 mm wall
        for sy in (1, -1):
            t = t.cut(box(sx * XH - X.LEAD_W / 2, sx * XH + X.LEAD_W / 2, *sorted((sy * (sk.YIN - cc.c - 3.1), sy * (sk.YIN - cc.c + 0.1))), HC / 2 - X.LEAD_H / 2, HC / 2 + X.LEAD_H / 2))
    return t


def deck():
    k = sk.deck()
    for sy in (1.0, -1.0):                                                 # wider screw tabs: the countersink stood 0.3 mm from the tab's end
        y0, y1 = sorted((sy * (sk.YW - 3.0), sy * (sk.YW + 8.5)))
        k = k.union(rbox(-6.0, 6.0, y0, y1, DZ0, DZ1, 2.0))
    for x, y in sk.TOPSCREWS:
        k = k.cut(zc(x, y, 1.7, DZ0 - 1, DZ1 + 1)).cut(cq.Workplane("XY").circle(3.3).workplane(offset=-1.65).circle(1.7).loft().translate((x, y, DZ1 + 0.01)))
    x0, x1, hw = LEAD_SLOT
    for sx in (1.0, -1.0):
        a, e = sorted((sx * x0, sx * x1))
        k = k.cut(rbox(a, e, -hw, hw, DZ0 - 1, DZ1 + 1, 2.0))
    return k


def basket():                        # floor 1.5 -> 1.6 mm (0.1 added inside, not over the spigot's well)
    lay = b.plan(b.WT, DZ1 + b.WT - 0.02, DZ1 + b.WT + 0.1).cut(rbox(-b.SX + b.WT, b.SX - b.WT, -b.SY + b.WT, b.SY - b.WT, DZ1, DZ1 + b.WT + 1, 3.0))
    return b.basket().union(lay)


def build():
    G, S = X.build_leg()
    S.update(chassis=scr_chassis(), deck=scr_deck(), boards=scr_boards(), basket=scr_basket(), nose=scr_nose(), grip=scr_grip())
    S["duster"] = X.scr_tool("tool_duster", cc.COL + 6.0, ZL_SHIN, 12, nut_x1=4.2)
    S["mop_leg"] = X.scr_tool("tool_mop_leg", cc.COL + 6.0, ZL_SHIN, 12, nut_x1=4.2)
    T = T6.solids(CFG)
    G.update(tub=tub(), deck=deck(), basket=basket(), handle=b.handle(), board=sk.board(sk.BZ), board2=sk.board(sk.B2Z), pillars=sk.pillars())
    G.update({"tool_" + n: T[n] for _, n in T6.PRINTED})
    G.update({n: T[n] for n in ("gservo", "ghorn", "glead", "gbrick", "pad_chassis", "soft_duster", "pad_leg")})
    for k in ("chassis", "deck", "boards", "nose", "duster", "mop_leg"):
        K.apply_screws(G, S[k])
    for k in ("chassis", "deck", "boards", "basket", "nose", "grip", "duster", "mop_leg"):
        G["scr_" + k] = K.screw_solid(S[k])
    return G, S


BODY0 = ("tub", "deck", "board", "board2", "pillars", "basket", "handle", "scr_chassis", "scr_deck", "scr_boards", "scr_basket", "scr_nose")
BODY = BODY0 + NOSE["gripper"]
TOOLS = dict(RL={"shin": ("tool_duster", "scr_duster", "soft_duster")}, RR={"shin": ("tool_mop_leg", "scr_mop_leg", "pad_leg")})
# name, file, quantity, material, what it is, print orientation, turn to that orientation, mirror for the other hand
PARTS = [
    ("tub", 1, "nylon", "chassis lower half: four hip pockets, bay for both boards, nose with the tool rail", "as it stands, belly on the bed; supports in the connector windows", (), None),
    ("deck", 1, "nylon", "lid: clamps the hip servos, closes the bay, lead slots at both ends", "flat, top face up", (), None),
    ("basket", 1, "nylon", "BASKET, lifts off, spigot into the lid's window", "floor on the bed", (), None),
    ("handle", 1, "nylon", "BASKET bail on two M3 pivots", "flat", (), None),
    ("coxa", 4, "nylon", "hip bracket with the knee servo's cradle (same part on all four legs)", "on one side (a cradle wall on the bed)", (("x", 90),), None),
    ("link", 4, "nylon", "thigh: plates on the knee discs, clamps the foot servo (all four legs)", "on one side plate", (("x", 90),), None),
    ("shin", 2, "nylon", "rear shin with the tool rail", "on one fork plate", (("x", 90),), None),
    ("cshin", 2, "nylon", "LEG GRIPPER: claw shin, fork, claw servo housing, thumb, cheek, tool rail", "cap side down, supports in the pocket", (("x", -90),), "LR"),
    ("cap", 2, "nylon", "LEG GRIPPER: closes the claw servo's pocket; four prongs hold the servo's ears", "outer face down, prongs up", (("x", -90),), "LR"),
    ("finger", 2, "nylon", "LEG GRIPPER: moving jaw on the claw servo's horn", "on the jaw's side face, journal up", (("x", 90),), "LR"),
    ("tpu_shoe", 2, "TPU", "sole and thumb pad, pushed onto the thumb (glue if loose)", "on its side", (("x", 90),), None),
    ("tpu_fpad", 2, "TPU", "finger pad, glued into the finger's recess", "flat", (("y", 90),), None),
    ("tpu_boot", 2, "TPU", "rear foot tip, pushed on", "open end up", (), None),
    ("tool_gripper_body", 1, "nylon", T6.WHAT["gripper_body"][0], T6.WHAT["gripper_body"][1], (("x", 180),), None),
    ("tool_gripper_jaw", 1, "nylon", T6.WHAT["gripper_jaw"][0], T6.WHAT["gripper_jaw"][1], (), None),
    ("tool_scoop", 1, "nylon", T6.WHAT["scoop"][0], T6.WHAT["scoop"][1], (), None),
    ("tool_mop_chassis", 1, "nylon", T6.WHAT["mop_chassis"][0], T6.WHAT["mop_chassis"][1], (), None),
    ("tool_duster", 1, "nylon", T6.WHAT["duster"][0], T6.WHAT["duster"][1], (), None),
    ("tool_mop_leg", 1, "nylon", T6.WHAT["mop_leg"][0], T6.WHAT["mop_leg"][1], (), None),
]
HANDED = {n for n, *_r, h in PARTS if h}


def files_of(n, q, hand):
    return [(f"{n}_L", q // 2), (f"{n}_R", q // 2)] if hand else [(n, q)]


def dens(mat):
    return K.TPU if mat == "TPU" else K.NYLON


def main():
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 0
    PIC = "pic" in sys.argv                                                # picture draft only (temp folder), no checks, no files
    G, S = build()
    log(f"built {len(G)} solids in {time.time() - T0:.0f} s")
    P = {n: G[n] for n in BODY}
    P.update(X.legs_placed(G, WALK, REAR, TOOLS))
    if PIC:
        picture(G, P, spp, None, os.path.join(TMP, "assembly.png"))
        return
    rep = {}
    # ---- 1, 2: STEP files, re-imported
    for f in os.listdir(OUT) if os.path.isdir(OUT) else []:
        if f.endswith(".step"):
            os.remove(os.path.join(OUT, f))
    rows, bad_step, grams, pieces, nfiles, wall = [], [], {}, 0, 0, []
    for n, q, mat, what, orient, rot, hand in PARTS:
        lim = 1.2 if n.startswith("tool_") or n.startswith("tpu_") else 1.6
        w = K.wall_probe(G[n])
        wall.append((n, lim, w))
        for fn, k in files_of(n, q, hand):
            sol = G[n].mirror("XZ") if fn.endswith("_R") else G[n]
            path, ok, v, size, ns = K.export_step(OUT, fn, sol)
            g = v / 1000 * dens(mat)
            grams[fn] = (g, k, mat)
            pieces += k
            nfiles += 1
            if not ok:
                bad_step.append((fn, ns))
            if min(size) < 2.0 - 1e-6 or max(size) < 10.0:
                bad_step.append((fn, "smaller than 2 x 2 x 10"))
            rows.append((fn + ".step", k, mat, what + (" (left)" if fn.endswith("_L") else " (right, mirror image)" if fn.endswith("_R") else ""), orient, f"{size[0]:.0f} x {size[1]:.0f} x {size[2]:.0f}", f"{g:.1f}", f"{w['wall']:.2f}"))
    log(f"STEP: {nfiles} files, {pieces} pieces; failed re-import or size check: {bad_step or 'none'}")
    # ---- 6: the whole robot in the drawn stance (chassis gripper, duster, leg mop on), every solid against every other
    PB = K.boxed(P)
    stance = K.self_hits(PB, X.ALLOW)
    rest = {n: v for n, v in PB.items() if n not in NOSE["gripper"]}
    for t in ("scoop", "mop"):
        stance += K.hits(K.boxed({n: G[n] for n in NOSE[t]}), rest, X.ALLOW)
    log(f"stance: {len(P)} solids (prints, servos, discs, boards, screws, nuts, chassis gripper, duster, leg mop), then scoop and chassis mop in the gripper's place; clashes: {stance or 'none'}")
    lo = np.min([v[1] for v in PB.values()], axis=0)
    hi = np.max([v[2] for v in PB.values()], axis=0)
    istool = lambda n: n.split(":")[-1] in NOSE_ALL + ("tool_duster", "scr_duster", "soft_duster", "tool_mop_leg", "scr_mop_leg", "pad_leg")
    notool = {n: v for n, v in PB.items() if not istool(n)}
    lo0 = np.min([v[1] for v in notool.values()], axis=0)
    hi0 = np.max([v[2] for v in notool.values()], axis=0)
    # ---- chassis gripper: jaw swing, brick, opening
    TG = {}
    notjaw = {n: v for n, v in PB.items() if n not in JAW_MOVING}
    jh = []
    for phi in range(0, int(T6.PHI_OPEN) + 1, 5):
        jh += [(a, c, phi) for a, c, v in K.hits(K.boxed({n: K.tf(G[n], T6.M_jaw(CFG, phi)) for n in JAW_MOVING}), notjaw, X.ALLOW)]
    TG["jaw"] = jh
    TG["brick"] = K.hits(K.boxed({"gbrick": G["gbrick"]}), PB)
    TG["open"] = T6.opening(CFG)
    TG["jaw_z"] = (G6.JZ0 - FLOOR, G6.JZ1 - FLOOR)
    TG["grip_len"] = G6.XS + CFG.JL - G6.XB0
    log(f"chassis gripper: jaw swung 0..{T6.PHI_OPEN:.0f} deg: {jh or 'clear'}; brick on the floor between the shut jaws: {TG['brick'] or 'clear'}; jaws {TG['jaw_z'][0]:.1f}..{TG['jaw_z'][1]:.1f} mm above the floor standing, "
        f"open {TG['open']:.1f} mm at the tips, {TG['grip_len']:.1f} mm of the brick held; servo case {G6.ZT - FLOOR:.1f}..{G6.ZT + 25 - FLOOR:.1f} above the floor")
    wl = lambda names: (np.min([PB[n][1] for n in names], axis=0), np.max([PB[n][2] for n in names], axis=0))
    TG["duster_z"] = float(wl(["RL:tool_duster", "RL:soft_duster"])[0][2] - FLOOR)
    TG["duster_reach"] = CFG.SXF + CFG.DL + 6.0 - CFG.BOOT_R
    TG["scoop_ml"] = (CFG.SCD - T6.WALL_T) * 2 * (CFG.SCW - T6.WALL_T) * (CFG.SCH - T6.PAN_T) / 1000 * 0.75
    TG["mopl"] = CFG.MLX1 - max(CFG.SXR + 0.5, CFG.BOOT_R + 1.5)
    log(f"scoop: mouth {2 * (CFG.SCW - T6.WALL_T):.0f} wide, {CFG.SCD:.0f} deep, lip {T6.LIP_Z} above the floor, about {TG['scoop_ml']:.0f} ml; duster reaches {TG['duster_reach']:.0f} beyond the foot, {TG['duster_z']:.1f} above the floor; "
        f"mop plates {2 * CFG.MW:.0f} x {CFG.MD:.0f} and {2 * CFG.MLW:.0f} x {TG['mopl']:.0f}, {CFG.PAD} above the floor")
    # ---- 4: can it be put together
    H = Tr(XH, YH, 0) @ Rz(90.0)
    ch = {n: K.tf(G[n], np.linalg.inv(H)) for n in ("tub", "deck")}
    ins = X.leg_insertions(G, ch)
    hipsol = K.tf(G["hip"].union(G["horn_hip"]), H)
    ins.insert(0, ("hip servo with its discs lowered into its pocket in the tub", "-z", 45, K.insertion(hipsol, {"tub": G["tub"]}, (0, 0, -1), 45)))
    under = {n: P[n] for n in P if n.endswith(":hip") or n.endswith(":horn_hip")}
    under.update({n: G[n] for n in ("tub", "board", "board2", "pillars", "scr_boards", "scr_chassis")})
    ins.append(("lid lowered onto the tub over servos and boards", "-z", 30, K.insertion(G["deck"], under, (0, 0, -1), 30)))
    legs = {n: v for n, v in P.items() if ":" in n}
    legs.update({n: G[n] for n in ("tub", "deck", "scr_deck")})
    bk = G["basket"].union(G["handle"])
    ins.append(("basket with its handle lowered between the four hip stacks onto the lid (and lifted off)", "-z", 60, K.insertion(bk, legs, (0, 0, -1), 60, steps=12)))
    for tool in ("tool_duster", "tool_mop_leg"):
        ins.append((f"{tool[5:]} slid up the rear shin's rail from below", "+z", 30, K.insertion(G[tool], {"shin": G["shin"], "tpu_boot": G["tpu_boot"]}, (0, 0, 1), 30)))
    ins.append(("micro servo pushed up into the chassis gripper's plate", "+z", 30, K.insertion(G["gservo"], {"tool_gripper_body": G["tool_gripper_body"]}, (0, 0, 1), 30)))
    ins.append(("moving jaw pushed up onto the horn under the chassis gripper", "+z", 12, K.insertion(G["tool_gripper_jaw"], {"tool_gripper_body": G["tool_gripper_body"], "gservo": G["gservo"]}, (0, 0, 1), 12)))
    for t, names in NOSE.items():
        sol = None
        for n in names:
            if n != "glead":
                sol = G[n] if sol is None else sol.union(G[n])
        ins.append((f"nose tool '{t}', complete, slid down the nose rail with the robot standing", "-z", 40, K.insertion(sol, legs, (0, 0, -1), 40)))
    for r in ins:
        log(f"  insert: {r[0]} ({r[1]}, {r[2]} mm): {'free' if not r[3] else 'BLOCKED by ' + str(r[3][:3])}")
    # ---- 3: driver paths
    drv = X.leg_drivers(G, S)
    for k in ("chassis", "deck", "boards", "basket"):
        drv += X.driver_report(G, S[k], list(BODY0))
    for t, names in NOSE.items():
        drv += [(f"{a} with '{t}'", c, v) for a, c, v in X.driver_report(G, S["nose"], list(BODY0) + list(names))]
    drv += X.driver_report(G, S["grip"], ("tool_gripper_body", "gservo"))
    drv += X.driver_report(G, S["duster"], ("shin", "tool_duster", "tpu_boot", "soft_duster"))
    drv += X.driver_report(G, S["mop_leg"], ("shin", "tool_mop_leg", "tpu_boot", "pad_leg"))
    log(f"driver paths blocked: {drv or 'none'}")
    # ---- 5: walls
    for n, lim, w in wall:
        log(f"  wall {n:18s} thinnest {w['wall']:5.2f} at {w['at']}, under {lim}: {100 * (w['under16'] if lim == 1.6 else w['under12']):.1f} % of the surface; sharp-edge wedges {100 * w['wedge']:.1f} %")
    # ---- 6: joint ranges with solids (cached on the geometry: slow)
    key = f"{sum(round(G[n].val().Volume(), 2) for n in G):.2f}"
    cache = os.path.join(TMP, "ranges.json")
    R = json.load(open(cache)) if os.path.exists(cache) else {}
    if R.get("key") != key:
        bodyb = K.boxed({n: G[n] for n in BODY})
        rearb = K.boxed({n: G[n].mirror("YZ") for n in BODY0})
        others = K.boxed({n: v for n, v in P.items() if n.startswith("FR:") or n.startswith("RL:")})
        log("ranges ...")
        R = X.ranges(G, bodyb, rearb, others, WALK, REAR, log=log)
        th, al, ps, ph = WALK
        for t in ("scoop", "mop"):                                         # the claw leg's hip with the other two nose tools
            bt = K.boxed({n: G[n] for n in BODY0 + NOSE[t]})
            R["hip_" + t] = X.d.sweep(lambda x: X.leg_test(G, bt, others, (x, al, ps, 0.0), X.CLAW), th)
            log("  hip with", t, R["hip_" + t][:2])
        for t in ("RL", "RR"):                                             # a rear leg with its tool
            ex = TOOLS[t]
            R["rear_" + t] = [X.d.sweep(lambda x: X.leg_test(G, rearb, None, (x,) + tuple(REAR[1:]), X.STOCK, ex), REAR[0]),
                              X.d.sweep(lambda x: X.leg_test(G, rearb, None, (REAR[0], x, REAR[2]), X.STOCK, ex), REAR[1]),
                              X.d.sweep(lambda x: X.leg_test(G, rearb, None, (REAR[0], REAR[1], x), X.STOCK, ex), REAR[2], span=235)]
            log("  rear with tool", t, [r[:2] for r in R["rear_" + t]])
        R["key"] = key
        json.dump(R, open(cache, "w"), default=float)
    # ---- numbers
    servo_g = 12 * X.SERVO_G + 2 * r4.MICRO_G
    scr, nuts = K.screw_list([(S["coxa"], 4), (S["link"], 4), (S["shin"], 2), (S["claw"], 2), (S["horn"], 2), (S["chassis"], 1), (S["deck"], 1), (S["boards"], 1),
                              (S["basket"], 1), (S["nose"], 1), (S["grip"], 1), (S["duster"], 1), (S["mop_leg"], 1)])
    nscr = sum(scr.values())
    fix_g = sum(v * (0.25 if k.startswith("M2") else 0.9) for k, v in scr.items()) + sum(v * (0.1 if k.startswith("M2") else 0.35) for k, v in nuts.items()) + 4 * 3.0
    nyl = sum(g * k for g, k, m in grams.values() if m == "nylon")
    tpu = sum(g * k for g, k, m in grams.values() if m == "TPU")
    tools_g = sum(g * k for f, (g, k, m) in grams.items() if f.startswith("tool_"))
    gg = lambda f: grams[f][0]
    fit = dict(gripper_chassis=gg("tool_gripper_body") + gg("tool_gripper_jaw") + r4.MICRO_G + GRIP_FIX_G, scoop=gg("tool_scoop"), mop_chassis=gg("tool_mop_chassis") + PAD_G,
               duster=gg("tool_duster") + CLOTH_G, mop_leg=gg("tool_mop_leg") + PADL_G)
    heavy = max(("gripper_chassis", "scoop", "mop_chassis"), key=lambda n: fit[n])
    bare = servo_g + r4.BOARDS_G + nyl + tpu - tools_g + fix_g + LEADS_G
    mass = bare + fit[heavy] + fit["duster"] + fit["mop_leg"]
    sole = d.sole_pt(sk.A0, sk.PSI0)
    ml = b.cavity().val().Volume() / 1000
    bn = r4.basket_numbers(0, 0, 0, ml)
    full = mass + 2.3 * bn["bricks"]
    a = math.radians(sk.SPLAY)
    fxw = XH + sole[0] * math.cos(a)                                        # a front foot's X
    hn = dict(gripper_chassis=("tool_gripper_body", "gservo"), scoop=("tool_scoop",), mop_chassis=("tool_mop_chassis",))[heavy]
    xt = float(np.mean([(PB[n][1][0] + PB[n][2][0]) / 2 if n in PB else (K.bb(G[n])[0][0] + K.bb(G[n])[1][0]) / 2 for n in hn]))
    share = (1 + xt / fxw) / 2                                             # lever rule about the diagonal foot: share of the nose tool on one front foot
    tq = {}
    for label, m_all in (("bare", bare), ("tools", mass), ("full", full)):
        mn = 0.0 if label == "bare" else fit[heavy]
        load = (m_all - mn) / 2 + mn * share
        tq[label] = (X.torque_knee(2 * load / 1000, sole[0]), 2 * load / 1000 / 2 * abs(d.SOLE_X) / 10, load)
    num = dict(size=(hi0 - lo0).round(0).tolist(), height=float(hi0[2] - FLOOR), size_tools=(hi - lo).round(0).tolist(), belly=float(ZF0 - FLOOR), bare=bare, mass=mass, full=full, nyl=nyl, tpu=tpu, tools=tools_g,
               ml=ml, bricks=bn["bricks"], tq=tq, rim=float(b.RIM - FLOOR), fit=fit, heavy=heavy, share=share, xt=xt, fxw=fxw, fix=fix_g, nscr=nscr)
    log(f"standing {num['size'][0]:.0f} x {num['size'][1]:.0f} x {num['height']:.0f} mm without clip-on tools ({num['size_tools'][0]:.0f} x {num['size_tools'][1]:.0f} with chassis gripper, duster, leg mop), belly {num['belly']:.0f}")
    log("fitted tools, g (printed + bought): " + ", ".join(f"{n} {v:.1f}" for n, v in fit.items()))
    log(f"mass bare {bare:.0f} g: 12 LX-16A {12 * X.SERVO_G:.0f}, 2 micro {2 * r4.MICRO_G:.0f}, boards {r4.BOARDS_G:.0f} ASSUMED, nylon {nyl - tools_g:.0f}, TPU {tpu:.0f}, {nscr} screws + nuts + standoffs {fix_g:.0f}, leads {LEADS_G:.0f} ASSUMED; "
        f"with {heavy}, duster, leg mop {mass:.0f}; and basket full {full:.0f}")
    log(f"basket {ml:.0f} ml, {bn['bricks']} bricks loose (volume x 0.45 / 5.73 ml); rim {num['rim']:.0f} mm above the floor")
    for label in tq:
        log(f"knee torque, trot, {label}: {tq[label][0]:.2f} kg.cm = {100 * tq[label][0] / X.RATED:.0f} % of {X.RATED:.0f} ({tq[label][2]:.0f} g on a front foot); ankle {tq[label][1]:.2f}")
    hr, kr, ar, fr = R["hip"], R["knee"], R["ankle"], R["finger"]
    log(f"ranges front (claw) leg, chassis gripper on: hip {hr[0]:+.0f}..{hr[1]:+.0f} (drawn {WALK[0]:.0f}), knee {kr[0]:+.0f}..{kr[1]:+.0f}, ankle {ar[0]:+.0f}..{ar[1]:+.0f}, finger opens to {fr[1]:.0f} in the drawn stance, {R['finger_own'][1]:.0f} against its own shin")
    log(f"    stops: hip {hr[2][:2]} / {hr[3][:2]}; knee {kr[2][:2]} / {kr[3][:2]}; ankle {ar[2][:2]} / {ar[3][:2]}; finger {fr[3][:2]}")
    log(f"    hip with the scoop {R['hip_scoop'][0]:+.0f}..{R['hip_scoop'][1]:+.0f} (stop {R['hip_scoop'][2][:2]}); with the chassis mop {R['hip_mop'][0]:+.0f}..{R['hip_mop'][1]:+.0f} (stop {R['hip_mop'][2][:2]})")
    log(f"ranges rear leg bare: hip {R['hip_rear'][0]:+.0f}..{R['hip_rear'][1]:+.0f}, knee {R['knee_rear'][0]:+.0f}..{R['knee_rear'][1]:+.0f}, ankle {R['ankle_rear'][0]:+.0f}..{R['ankle_rear'][1]:+.0f}; "
        + "; ".join(f"with {n}: hip {R[k][0][0]:+.0f}..{R[k][0][1]:+.0f}, knee {R[k][1][0]:+.0f}..{R[k][1][1]:+.0f}, ankle {R[k][2][0]:+.0f}..{R[k][2][1]:+.0f}" for n, k in (("the duster", "rear_RL"), ("the leg mop", "rear_RR"))))
    ok_all = not bad_step and not stance and not drv and not any(r[3] for r in ins) and not TG["jaw"] and not TG["brick"] and TG["open"] >= 35.0 and tq["full"][0] < X.RATED / 2
    log("ALL CHECKS PASSED" if ok_all else "SOME CHECKS FAILED")
    write_parts(rows, scr, nuts, num, R, ins, drv, stance, wall, bad_step, nfiles, pieces, ok_all, TG)
    if spp:
        picture(G, P, spp, dict(num=num, TG=TG, nfiles=nfiles, pieces=pieces), os.path.join(OUT, "assembly.png"))
        log("assembly.png written")
    log(f"done in {time.time() - T0:.0f} s")


def picture(G, P, spp, N, out_png):
    """Eight labelled panels: every one of the six tools fitted (nose tools alternate), all files laid flat."""
    COLT = {"tool_" + n: c for n, c in T6.COLOURS.items()}
    COLT.update(T6.COLOURS)
    col = lambda n: COLT.get(n.split(":")[-1]) or {"b_red": "#d0170f", "b_yellow": "#f5b50f", "b_blue": "#0f45c4"}.get(n.split(":")[-1]) or X.colour(n)
    lc.ROUGH.update(pad_chassis=0.6, soft_duster=0.6)
    up = lambda sol, dz=0.0: sol.translate((0, 0, -FLOOR + dz))
    seq = [0]
    def shot(name, placed, t, dvec, dist, marks):
        files, cols, items = {}, {}, []
        for n, sol in placed.items():
            k = f"{name}_{seq[0]}"
            seq[0] += 1
            files[k] = os.path.join(TMP, f"cb_{k}.ply")
            K.mesh(lc, files[k], sol)
            cols[k] = col(n)
            lc.ROUGH[k] = 0.6 if n.split(":")[-1] in ("pad_chassis", "pad_leg", "soft_duster") or "tpu_" in n else 0.15 if n.split(":")[-1].startswith("scr_") else 0.26
            items.append((k, None))
        cam = K.at(t, dvec, dist)
        pth = lc.shot(f"cb_{name}.png", files, items, cam=cam, target=t, fov=24, colours=cols, floor=0.0, spp=spp)
        return T6.label(pth, cam, t, 24, marks)
    W_ = lambda p: (p[0], p[1], p[2] - FLOOR)
    def Lg(leg, p, front=False):
        m = (d.leg_mats(*WALK) if front else sk.leg_mats(*REAR))["shin"]
        q = X.MIRR[leg] @ m @ np.array([p[0], p[1], p[2], 1.0])
        return (q[0], q[1], q[2] - FLOOR)
    world = {n: up(sol) for n, sol in P.items()}
    zb = DZ1 + b.WT
    bricks = {f"b{i}:{c}": up(K.tf(r4.brick(), Tr(x, y, zb + dz) @ Rz(rz))) for i, (c, x, y, dz, rz) in enumerate(
        (("b_red", -18, 14, 0, 8), ("b_yellow", 16, 16, 0, -5), ("b_blue", 20, -14, 0, 92), ("b_red", -16, -12, 0, -20), ("b_yellow", -4, 2, 11.6, 40), ("b_blue", -30, 0, 11.6, 85)))}
    def robot(nose, jaw=0.0, brick=False, fl_open=0.0, lift=0.0):
        out = {n: s_ for n, s_ in world.items() if n not in NOSE["gripper"] and not (fl_open and n.startswith("FL:")) and not (lift and n in ("basket", "handle", "scr_basket"))}
        for n in NOSE[nose]:
            out[n] = up(K.tf(G[n], T6.M_jaw(CFG, jaw)) if n in JAW_MOVING and jaw else G[n])
        if brick:
            out["gbrick"] = up(G["gbrick"])
        if fl_open:
            out.update({n: up(s_) for n, s_ in X.place_leg(G, "FL", WALK[:3] + (fl_open,), X.CLAW).items()})
        bb_ = dict(bricks)
        if lift:
            out["basket"], out["scr_basket"] = up(G["basket"], lift), up(G["scr_basket"], lift)
            out["handle"] = up(K.tf(G["handle"], b.M_handle(90.0)), lift)
            bb_ = {n: s_.translate((0, 0, lift)) for n, s_ in bricks.items()}
        out.update(bb_)
        return out
    p_grip = W_((G6.XS + 12, G6.YC, G6.ZE))
    p_claw = lambda leg: Lg(leg, (d.PX, 0, d.PZ), True)
    p_dust = Lg("RL", (CFG.SXF + CFG.DL - 10, 0, CFG.SZ0 + 4))
    p_mopl = Lg("RR", (CFG.MLX1 - 8, 0, -CFG.TIB + CFG.PAD + 2))
    HWb, RIMb = b.HW, b.RIM
    tg = (NX + 22, 0, 22)
    jawp = T6.M_jaw(CFG, T6.PHI_OPEN) @ np.array([G6.XS + 22, G6.YC + 10, G6.JZ1, 1.0])
    r1 = shot("a", robot("gripper", T6.PHI_OPEN, True, 40.0), (0, 12, 34), (0.80, 0.36, 0.48), 930,
              [("gripper_chassis", p_grip, "L"), ("gripper_leg", p_claw("FL"), "R"), ("gripper_leg", p_claw("FR"), "L"), ("basket", W_((0, -HWb, RIMb)), "L"), ("duster", p_dust, "R")])
    r2 = shot("a2", robot("gripper", T6.PHI_OPEN, True), tg, (0.70, -0.52, 0.50), 470,
              [("gripper_chassis: body", W_((G6.XS, G6.YC, G6.ZE + 14)), "L"), ("moving jaw (open)", W_(jawp[:3]), "R"), ("fixed jaw", W_((G6.XS + 24, G6.YF0, G6.JZ1)), "L"),
               ("micro servo", W_((G6.XS + 6, G6.YS - 6, G6.ZT + 12)), "R"), ("gripper_leg", p_claw("FR"), "L")])
    r3 = shot("a3", robot("gripper", 0.0, True), tg, (0.85, 0.30, 0.42), 440,
              [("gripper_chassis", W_((G6.XS, G6.YC, G6.ZE + 14)), "L"), ("jaws shut on a 2x4 brick", W_((G6.XS + 26, G6.YC + T6.GAP / 2 + 2, G6.JZ1)), "R"), ("gripper_leg", p_claw("FR"), "L"), ("gripper_leg", p_claw("FL"), "R")])
    sc = robot("scoop", fl_open=40.0)
    sc["x:b_yellow"] = up(K.tf(r4.brick(), Tr(NX + 36, 6, FLOOR + T6.LIP_Z + T6.PAN_T) @ Rz(25)))
    sc["y:b_blue"] = up(K.tf(r4.brick(), Tr(NX + 85, -12, FLOOR) @ Rz(-20)))
    r4_ = shot("b", sc, (64, 0, 28), (0.74, -0.50, 0.45), 770,
               [("scoop", W_((NX + 30, -CFG.SCW, FLOOR + 10)), "L"), ("gripper_leg", p_claw("FR"), "L"), ("gripper_leg", p_claw("FL"), "R"), ("basket", W_((30, -HWb, RIMb)), "L")])
    r5 = shot("c", robot("mop"), (64, 0, 28), (0.74, 0.50, 0.45), 770,
              [("mop_chassis", W_((NX + 25, CFG.MW - 6, FLOOR + CFG.PAD + 2)), "R"), ("its pad (bought)", W_((NX + 30, CFG.MW, FLOOR + 2)), "R"), ("gripper_leg", p_claw("FL"), "R"), ("gripper_leg", p_claw("FR"), "L"),
               ("basket", W_((30, HWb, RIMb)), "R")])
    r6 = shot("d", robot("scoop", lift=40.0), (-44, 0, 44), (-0.72, 0.52, 0.46), 970,
              [("duster", p_dust, "R"), ("mop_leg", p_mopl, "R"), ("basket (lifted off)", W_((0, HWb, RIMb + 40)), "L"), ("gripper_leg", p_claw("FL"), "L"), ("scoop", W_((NX + 30, 0, FLOOR + 14)), "L")])
    flat = [(n, K.turn(G[n], rot)) for n, q, mat, what, orient, rot, hand in PARTS]
    laid, (w, dpt) = K.lay_flat(flat, gap=12.0, row=440.0)
    NICE = dict(tool_gripper_body="gripper_chassis: body", tool_gripper_jaw="gripper_chassis: jaw", tool_scoop="scoop", tool_mop_chassis="mop_chassis", tool_duster="duster", tool_mop_leg="mop_leg",
                basket="basket", handle="basket handle", cshin="gripper_leg (claw shin)", finger="gripper_leg (finger)")
    marks, fl = [], {}
    for n, sol in laid:
        sol = sol.translate((-w / 2, -dpt / 2, 0))
        fl[n] = sol
        if n in NICE:
            lo_, hi_ = K.bb(sol)
            marks.append((NICE[n], ((lo_[0] + hi_[0]) / 2, (lo_[1] + hi_[1]) / 2, hi_[2])))
    r7 = shot("e", fl, (0, 0, 0), (-0.12, 0.45, 0.88), 1.03 * max((w + 70) / 0.37, (dpt + 70) / 0.235), marks)
    ap = {n: s_ for n, s_ in world.items() if n not in NOSE["gripper"] and n.split(":")[-1] not in ("tool_duster", "scr_duster", "soft_duster", "tool_mop_leg", "scr_mop_leg", "pad_leg", "basket", "handle", "scr_basket")}
    for n in NOSE["gripper"]:
        if n != "glead":
            ap[n] = up(G[n]).translate((75 if n in JAW_MOVING else 32, 0, 0))
    ap["basket"], ap["handle"] = up(G["basket"], 70), up(K.tf(G["handle"], b.M_handle(90.0)), 70)
    for leg, names, off in (("RL", ("tool_duster", "soft_duster"), 26.0), ("RR", ("tool_mop_leg", "pad_leg"), 26.0)):
        M = X.MIRR[leg] @ sk.leg_mats(*REAR)["shin"]
        for i, n in enumerate(names):
            ap[f"{leg}:{n}"] = up(K.tf(G[n], M @ Tr(off + 16 * i, 0, 14 * i if n == "soft_duster" else 0)))
    r8 = shot("f", ap, (10, 20, 45), (0.62, 0.52, 0.58), 1050,
              [("gripper_chassis (off its rail)", W_((G6.XS + 44, G6.YC, G6.ZE)), "L"), ("basket", W_((0, HWb, RIMb + 70)), "L"), ("duster (off its rail)", Lg("RL", (CFG.SXF + 56, 0, CFG.SZ0)), "R"),
               ("gripper_leg", p_claw("FL"), "R"), ("gripper_leg", p_claw("FR"), "L")])
    nn = N or dict(num=dict(size=[0, 0], height=0, bare=0, mass=0, ml=0, bricks=0, tq=dict(full=(0, 0, 0))), TG=dict(open=T6.opening(CFG), jaw_z=(G6.JZ0 - FLOOR, G6.JZ1 - FLOOR)), nfiles=0, pieces=0)
    num, TG = nn["num"], nn["TG"]
    lc.sheet(out_png, "Claw legs and a lift-off basket, LX-16A size: the complete printed set with the six starting tools",
             [f"Standing {num['size'][0]:.0f} x {num['size'][1]:.0f} x {num['height']:.0f} mm without tools, {num['bare']:.0f} g bare, {num['mass']:.0f} g with chassis gripper, duster and leg mop (no battery). Basket {num['ml']:.0f} ml, {num['bricks']} loose 2x4 bricks.",
              f"{nn['pieces']} printed pieces from {nn['nfiles']} files. 12 x LX-16A + 3 micro servos. Knee {100 * num['tq']['full'][0] / X.RATED:.0f} % of stall in a trot, heaviest tools, basket full. Tools go on by hand, one M3 each; nose tools one at a time. Servo hole positions ASSUMED. CAD only."],
             [(r1, "1. Whole robot: gripper_chassis on the nose, two gripper_leg, basket, duster, mop_leg\nLeft claw open 40 deg. mop_leg is behind (panel 6). Nose tools alternate: panels 4 and 5."),
              (r2, f"2. gripper_chassis: jaws open {TG['open']:.0f} mm, {TG['jaw_z'][0]:.1f} mm above the floor with the robot standing\nOne micro servo hangs shaft down under the plate; the orange jaw sits on its horn."),
              (r3, "3. gripper_chassis shut on a 2x4 brick lying on the floor ahead of the nose\nStanding stance as drawn; no crouch is needed."),
              (r4_, f"4. scoop on the nose rail instead: lip {T6.LIP_Z:.0f} mm above the floor, mouth {2 * (CFG.SCW - T6.WALL_T):.0f} mm\nThe walk pushes things in."),
              (r5, f"5. mop_chassis on the nose rail instead: {2 * CFG.MW:.0f} x {CFG.MD:.0f} mm pad (blue, bought) on the floor\nThe pad is dragged as the robot walks."),
              (r6, "6. From behind: duster (yellow cloth, bought) and mop_leg (blue pad, bought)\nOn the two rear shin rails. Basket lifted off by its handle."),
              (r7, "7. Every different printed part once, in its print orientation (quantities in PARTS.md)\ngripper_leg = claw shin with finger, cap, shoe and pad. Dark parts are TPU."),
              (r8, "8. Pulled apart: basket up, chassis gripper and rear tools off their rails\nOne M3 each; the nose rail's nut stays in the nose.")],
             [("tub", col("tub")), ("deck", col("deck")), ("basket", col("basket")), ("hip bracket", col("coxa")), ("thigh", col("link")), ("shin / claw shin", col("shin")), ("finger", col("finger")),
              ("gripper_chassis", T6.COLOURS["gripper_body"]), ("its jaw", T6.COLOURS["gripper_jaw"]), ("scoop", T6.COLOURS["scoop"]), ("mops", T6.COLOURS["mop_chassis"]), ("pads (bought)", T6.COLOURS["pad_chassis"]),
              ("duster", T6.COLOURS["duster"]), ("cloth (bought)", T6.COLOURS["soft_duster"]), ("servos", col("hip")), ("micro servo", col("micro")), ("TPU", col("tpu_boot"))], cols=2)


def write_parts(rows, scr, nuts, num, R, ins, drv, stance, wall, bad_step, nfiles, pieces, ok_all, TG):
    hr, kr, ar, fr = R["hip"], R["knee"], R["ankle"], R["finger"]
    C, tq, fit = CFG, num["tq"], num["fit"]
    rr = lambda k: f"hip {R[k][0][0]:+.0f} to {R[k][0][1]:+.0f}, knee {R[k][1][0]:+.0f} to {R[k][1][1]:+.0f}, ankle {R[k][2][0]:+.0f} to {R[k][2][1]:+.0f}"
    tools_tab = K.md_table(["tool", "files", "where it mounts", "how fitted", "what was checked"], [
        ["gripper_leg (x 2)", "cshin, cap, finger (L and R), tpu_shoe, tpu_fpad", "both front legs: the claw shin is the leg's shin", "part of the leg; its own micro servo in the shin's head",
         f"finger opens {R['finger_own'][1]:.0f} deg against its own shin, {fr[1]:.0f} deg in the drawn stance; insertions and drivers below"],
        ["gripper_chassis", "tool_gripper_body, tool_gripper_jaw", "nose rail", "slides down the rail, M3 x 16 from the front; micro servo hangs shaft down under the plate (2 x M2 x 8, loose nuts), lead in the clip",
         f"jaws {TG['jaw_z'][0]:.1f} to {TG['jaw_z'][1]:.1f} mm above the floor with the robot STANDING as drawn (no crouch needed); open {TG['open']:.0f} mm at the tips at {T6.PHI_OPEN:.0f} deg; a 2x4 brick lying on the floor lengthwise ahead of the nose "
         f"fits between the shut jaws ({T6.GAP} mm gap on its 15.8 mm width, {TG['grip_len']:.0f} mm of its length held): {'no clash' if not TG['brick'] else TG['brick']}; jaw swept 0 to {T6.PHI_OPEN:.0f} deg: {'clear' if not TG['jaw'] else TG['jaw'][:3]}"],
        ["scoop", "tool_scoop", "nose rail", "slides down the rail, M3 x 16 from the front",
         f"lip underside {T6.LIP_Z:.0f} mm above the floor standing, blunt {T6.LIP_F} mm edge with a ramp behind it; mouth {2 * (C.SCW - T6.WALL_T):.0f} mm, {C.SCD:.0f} deep, about {TG['scoop_ml']:.0f} ml; front hip then swings {R['hip_scoop'][0]:+.0f} to {R['hip_scoop'][1]:+.0f} deg"],
        ["basket", "basket, handle", "on the lid, spigot in the lid's window", "lowered on, lifted off by its handle; no screw", "lowering and lift-off path below"],
        ["duster", "tool_duster", "a rear shin rail (drawn: rear left)", "slides up the rail, M3 x 12 from outside; bought cloth strip through three slots",
         f"reaches {TG['duster_reach']:.0f} mm beyond the foot, {TG['duster_z']:.0f} mm above the floor standing; rear leg with it: {rr('rear_RL')}"],
        ["mop_chassis", "tool_mop_chassis", "nose rail", "slides down the rail, M3 x 16 from the front; bought pad on hook-and-loop",
         f"{2 * C.MW:.0f} x {C.MD:.0f} mm plate {C.PAD:.0f} mm above the floor standing, so a {C.PAD:.0f} mm pad lies on the floor; front hip then swings {R['hip_mop'][0]:+.0f} to {R['hip_mop'][1]:+.0f} deg"],
        ["mop_leg", "tool_mop_leg", "a rear shin rail (drawn: rear right)", "slides up the rail, M3 x 12 from outside; bought pad on hook-and-loop",
         f"{2 * C.MLW:.0f} x {TG['mopl']:.0f} mm plate beside the foot, pad face level with the sole when the shin is plumb; rear leg with it: {rr('rear_RR')}"]])
    L = [f"# {NAME}: printed parts for the claw + lift-off basket robot, Hiwonder LX-16A servos", "",
         "Written by `_src/claw_basket_lx16a/build.py`; every number below was computed by that script (tools changed 2026-12-24). Nothing here has been printed or fitted.",
         f"Checks: **{'all passed' if ok_all else 'NOT all passed, see the end'}**.", "",
         "## Printed parts", "",
         K.md_table(["file", "qty", "material", "what it is", "print orientation", "size mm", "g each", "thinnest wall mm"], rows), "",
         f"{nfiles} STEP files, {pieces} printed pieces. Nylon {num['nyl']:.0f} g, TPU {num['tpu']:.0f} g (solid; the six tool files are {num['tools']:.0f} g of that).",
         "The `tpu_` files are soft TPU (about 95A) and must NOT be ordered in PA12 nylon; tpu_fpad is a 2.0 mm sheet (the concept's was 1.5). Everything else is drawn for nylon (PA12 or printed PA).",
         "`_L` is the robot's left front leg, `_R` the right; the `_R` files are mirror images. The claw servo fits a mirrored pocket turned over (it is taken to be symmetric about its mid-plane).",
         "coxa, link and shin are the same part on the left and right: they are symmetric about the leg's plane, apart from the shin's nut slot, which may open to either side.", "",
         "## Screws, nuts and bought parts", "",
         K.md_table(["screw", "qty"], sorted(scr.items())), "", K.md_table(["nut", "qty"], sorted(nuts.items())), "",
         "- 4 x M3 female-female hex standoff, 22 mm (between the two boards)",
         "- glue for the TPU pads",
         f"- microfibre cloth strip about 22 x 150 mm (duster); hook-and-loop tape and microfibre pads {2 * C.MW:.0f} x {C.MD:.0f} mm (chassis mop) and {2 * C.MLW:.0f} x {TG['mopl']:.0f} mm (leg mop), pad and tape together taken as {C.PAD:.0f} mm thick",
         "- the three micro servos' own single-arm horns and horn screws; the LX-16A's own disc (horn) screws if they are not M2 x 5 / 6",
         "- about 8 small cable ties", "",
         "## Servos", "",
         "- 12 x Hiwonder LX-16A / HX-20L (4 hips, 4 knees, 4 ankles), one bus: board -> hip -> knee -> ankle on each leg",
         "- 3 x MG92B / MG90S micro servo (one per front claw, one in the chassis gripper), PWM, one 3-wire lead each to the board (a third PWM output is ASSUMED free)", "",
         "## Lead ways", "",
         f"- Hip servo: a {X.LEAD_W:.0f} x {X.LEAD_H:.1f} mm window in the 3 mm wall behind its tail (the concept's wall was closed) opens into the 9 mm gap between the two hip servos of one end; the tub has a window from that gap into the board bay (concept). The two plugs of one end face each other across that gap.",
         f"- Knee servo: from the same gap up through the lid's lead slot ({LEAD_SLOT[1] - LEAD_SLOT[0]:.0f} x {2 * LEAD_SLOT[2]:.0f} mm, on the centre line, outside both cradles' 33 mm sweep) in a free loop to the notch in the cradle's end wall. Leave about 60 mm of slack for the hip swing.",
         f"- Ankle servo: from the knee servo's second socket over the knee to the {X.LEAD_W:.0f} x {X.LEAD_H:.1f} mm window in the thigh's cross bar, which faces the ankle servo's tail. Tie it to the bar above the window.",
         "- Claw servo: flat lead out through a notch at either end of the pocket (closed by the cap), up the outside of the cap, tied at the two slots in the fork plate, then along the bus lead: thigh cross bar, cradle notch, lid slot, board.",
         "- Chassis gripper servo (drawn as a solid, in the stance clash check): out of the case end, back to the clip on the right side of the rail block, up, over the nose to the centre line, back along the lid to the front lead slot and down to the board. Unplug it at the board to change the nose tool.", "",
         "## Assembly order", "",
         "1. Tub: drop the four hip servos into their pockets, tails inward. Eight M2 through the bay-side walls (from inside the empty bay), eight through the outer walls. Plug the hip leads and pass them into the bay.",
         "2. Main board on its four posts: M3 x 12 from under the belly through post and board into the 22 mm standoffs. Second board on the standoffs, four M3 x 6.",
         "3. Knee leads up from the gap; lid on (leads through its two slots); nuts into the tub's four slots; four countersunk M3 x 12.",
         "4. Each leg: push the hip bracket onto the hip servo's two discs from outside (leg straight out). Four M2 from above (heads sunk in the platform), four from below. Do this BEFORE the knee servo goes in: it covers the top four.",
         "5. Knee servo down into the cradle, tail to the end wall, lead through the notch; four M2 through the cradle walls.",
         "6. Thigh onto the knee servo's discs from outside (eight M2). Ankle servo into the thigh from its outer end, tail first, lead through the cross bar's window; four M2 x 12 through plate and pad.",
         "7. Rear legs: shin onto the ankle discs with the shin in line with the thigh (eight M2), TPU tip on.",
         f"8. Front legs, claw first on the bench: horn into the finger's slot; slide the finger in between housing and cheek, {X.FSLIDE} mm towards the housing, then sideways so the ring journal enters the cheek. Push the claw servo in from the open side, turn the horn until the spline goes in, fit the horn screw through the journal. Lead out through a notch, cap on (prongs up the ear slots), nuts into their two slots, two M2 x 8. Shoe and pad on. Then the claw shin onto the ankle discs (eight M2).",
         "9. Basket: handle on two M3 x 12 with nyloc nuts, not tight. Lower the basket onto the lid.",
         "10. Chassis gripper, on the bench: micro servo pushed up into the plate from below (shaft down), 2 x M2 x 8 from below through the ears, nuts on top; horn on the spline, arm forward; moving jaw up onto the horn, horn screw from below.",
         "11. Tools, by hand: ONE nose tool (chassis gripper, scoop or chassis mop) down the nose rail onto its stop, M3 x 16 from the front, nut in the nose's slot; duster and leg mop up the two rear shin rails, M3 x 12 each. Cloth through the duster's slots; hook-and-loop on both pad plates.", "",
         "## Tools", "",
         "Exactly the six starting tools of 2026-12-24. All are fitted BY HAND with one M3 each; the robot cannot change a tool by itself (none of the five clip-on tools can be self-swapped; the claws are part of the legs). Nose tools share the one nose rail, one at a time.", "",
         tools_tab, "",
         "Fitted weight (printed + bought): " + ", ".join(f"{n} {v:.0f} g" for n, v in fit.items()) + ".", "",
         "## Headline numbers", "",
         f"- Standing size: {num['size'][0]:.0f} x {num['size'][1]:.0f} x {num['height']:.0f} mm (length x width x height) without clip-on tools; {num['size_tools'][0]:.0f} x {num['size_tools'][1]:.0f} mm in plan with chassis gripper, duster and leg mop. Belly {num['belly']:.0f} mm above the floor.",
         f"- Mass, no battery: {num['bare']:.0f} g bare (12 servos {12 * X.SERVO_G:.0f}, 2 micro servos {2 * r4.MICRO_G:.0f}, boards {r4.BOARDS_G:.0f} ASSUMED, prints {num['nyl'] + num['tpu'] - num['tools']:.0f} solid, leads {LEADS_G:.0f} ASSUMED, screws, nuts, standoffs {num['fix']:.0f}); "
         f"{num['mass']:.0f} g with the heaviest tools on ({num['heavy']}, duster, leg mop); {num['full']:.0f} g with the basket full as well.",
         f"- Basket: {num['ml']:.0f} ml, {num['bricks']} LEGO 2x4 bricks loose (volume x 0.45 / 5.73 ml); rim {num['rim']:.0f} mm above the floor; lifts straight off.",
         f"- Knee torque standing in a trot (two feet down), front knee: {tq['bare'][0]:.1f} kg.cm bare, {tq['tools'][0]:.1f} with the heaviest tools, {tq['full'][0]:.1f} with the basket full as well, against 17 kg.cm stall: {100 * tq['full'][0] / X.RATED:.0f} %, {'under' if tq['full'][0] < 8.5 else 'OVER'} half of stall. "
         f"The nose tool hangs {num['xt']:.0f} mm ahead of the centre, the front feet are at {num['fxw']:.0f}: {100 * num['share']:.0f} % of its weight is put on one front foot (lever rule about the diagonal foot), the rest of the robot is halved.",
         f"- Ankle torque in the same stance: {tq['bare'][1]:.2f} kg.cm ({tq['full'][1]:.2f} loaded): the shin is plumb, the sole's centre is {abs(d.SOLE_X):.1f} mm from the ankle axis.",
         f"- Clear joint ranges, solids with screws: front (claw) leg with the chassis gripper on the nose: hip {hr[0]:+.0f} to {hr[1]:+.0f} deg (drawn {WALK[0]:.0f}), knee {kr[0]:+.0f} to {kr[1]:+.0f} (thigh above level, ankle as drawn), ankle {ar[0]:+.0f} to {ar[1]:+.0f} (from straight); the finger opens {R['finger_own'][1]:.0f} deg against its own shin, {fr[1]:.0f} deg in the drawn stance, where it meets {fr[3][0].split('/')[0].split(':')[-1] if fr[3] else 'nothing'}. "
         f"Rear leg hip {R['hip_rear'][0]:+.0f} to {R['hip_rear'][1]:+.0f}, knee {R['knee_rear'][0]:+.0f} to {R['knee_rear'][1]:+.0f}, ankle {R['ankle_rear'][0]:+.0f} to {R['ankle_rear'][1]:+.0f} (bare; with a tool: see Tools).", "",
         "## Changes from the concept drawings", "",
         "- All M2 holes 2.3 -> 2.4 mm. Hip bracket: disc screw heads sunk 2 mm top and bottom (the knee servo lies on the top ones), shaft access hole 8 -> 6.4 mm so 1.6 mm stays beside the sunk heads.",
         f"- Thigh: {X.LEAD_W:.0f} x {X.LEAD_H:.1f} mm lead window through the cross bar (it stood 0.3 mm from the ankle servo's tail, covering the sockets).",
         "- Claw shin: the claw servo could not be pushed in (cross bar and fork plate stood 1 mm in its way): entry cut under them; tower hole deepened for the tower's overhang; bigger cheek boss (17.4 mm) and 13.5 mm bore for a ring journal; pad under the cap's tab; lug on the housing for a second cap screw; two lead notches; two tie slots.",
         "- Cap: second screw, four prongs that hold the servo's ears. The concept's M2 screws through the ears are gone: a nut beside the inner ear stands 0.15 mm inside the servo's tower.",
         "- Finger to horn (was assumed): through slot in the finger's root arm for the servo's single-arm horn, form fit; ring journal round it, 1.7 mm into the cheek (the concept's 3.7 mm pin journal could not be assembled into a one-piece shin). The 1 mm lip under the finger pad (knife edge) is cut off.",
         f"- Lid: two {LEAD_SLOT[1] - LEAD_SLOT[0]:.0f} x {2 * LEAD_SLOT[2]:.0f} mm lead slots. Tub: a lead window in the wall behind each hip servo's tail (it was closed); board screws come up from under the belly into standoffs (the nut pockets there are filled), blade lock hole 1.5 mm deeper for an M3 x 16.",
         "- Tools (2026-12-24): the concept's blade, pod, hook and magnet foot are replaced by the six starting tools (`tools6.py`); the nose and rear shin rails and their locks are the concept's. The claw rails stay on the claw shins, unused. Basket, handle, shoe, pads: as drawn.", "",
         "## Assumed, checked, not checked", "",
         "ASSUMED (parameters at the top of `lxleg.py`): LX-16A case height 32, shaft 11 from the end, 20 x 3 mm discs with four M2 holes on a 14 mm circle at 45 deg, every case screw position (the concept's), "
         "both bus sockets on the tail end face, plug 8 x 5 mm. Micro servo: tower 4 mm, spline 3.2 mm, horn boss 7 x 4 mm, arm 14.5 mm long, 6 -> 4.2 mm wide, 1.6 thick; lead leaves at one end of the case bottom. "
         "Boards 60 g, leads 20 g. Chassis gripper: its horn arm's far face 8.3 mm above the servo's case top, arm 5 x 13.5 x 2 mm in a 2 mm recess; horn, screws and lead 4 g. Pad with hook-and-loop 4 mm thick; cloth 3 g, pads 5 and 2.5 g; the soft duster is drawn as a placeholder block. TPU friction and the grasp numbers are the concept's and were not re-run.", "",
         "CHECKED by the script:",
         f"- every STEP re-imported: one valid solid, volume as exported ({nfiles} files): {'all good' if not bad_step else bad_step}",
         f"- whole robot in the drawn stance with chassis gripper (servo, lead, gripped brick apart), duster and leg mop on, every solid against every other (printed parts, servos, discs, boards, standoffs, screws, nuts), then scoop and chassis mop each in the gripper's place: {'no clash' if not stance else stance}",
         f"- driver path (30 mm straight behind every screw head) against the parts fitted before it: {'all clear' if not drv else drv}",
         "- insertion paths, solids moved along the path in steps:"]
    L += [f"  - {r[0]} ({r[1]}, {r[2]} mm): {'free' if not r[3] else 'BLOCKED: ' + str(r[3][:3])}" for r in ins]
    L += [f"- joint ranges above: 5 deg steps refined to 1 deg; the front leg's hip against the body, the basket, the nose tool and the neighbouring legs standing; stops: hip {hr[2][:1]} / {hr[3][:1]}, knee {kr[2][:1]} / {kr[3][:1]}, ankle {ar[2][:1]} / {ar[3][:1]}, finger {fr[3][:1]}",
          "- wall probe (2500 rays per part, straight in from the surface; a wall is where the ray leaves by a face within 35 deg of parallel; limit 1.6 mm, 1.2 for tools and TPU):"]
    L += [f"  - {n}: thinnest wall {w['wall']:.2f} mm at {w['at']}, {100 * (w['under16'] if lim == 1.6 else w['under12']):.1f} % of the surface under {lim}; wedge readings near sharp outside edges {100 * w['wedge']:.1f} %" for n, lim, w in wall]
    L += ["", "NOT checked: print warping and support removal; strength of anything (the nose tools hang from the rail on a 4.5 x 18 mm strut); whether the mop pads stay on the floor while the body bobs in a walk (the plates are rigid; only the pad gives); grip force and friction of the bare nylon jaws; any motion that pushes things into the scoop (a claw's reach across its mouth was not searched); the duster in use; the fit of real servos (all hole positions are assumed); lead lengths and whether the free loops snag; "
          "the pick-to-basket path, balance, lowest crouch and fold from the concept (not re-run with the changed claw shin); the 0.3 mm play between finger, servo tower and cheek; TPU fits.", ""]
    open(os.path.join(OUT, "PARTS.md"), "w").write("\n".join(L))


if __name__ == "__main__":
    main()
