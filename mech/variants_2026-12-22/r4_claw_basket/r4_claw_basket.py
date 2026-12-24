"""Round-4 design "r4_claw_basket" (2026-12-23): claw front legs and a lift-off basket. CONCEPT FOR REVIEW ONLY.
TOOLS ARE SWAPPED BY HAND ONLY in this design; the robot cannot change them by itself.

The simplest of the twenty and the reference for the others: the stock stacked-knee chassis (sprawl_stacked_knee, not
changed at all) and round 3's gripper legs (stack_leg_claw, not changed at all), plus
  basket   one printed piece that fills the pocket between the four hip stacks, scalloped round the circles they sweep,
           rim level with the knee servos' tops. A 2.7 mm spigot under its floor drops into the stock lid's window and
           locates it; gravity holds it. No screw, no lid change.
  handle   a bail on two M3 pivots. It folds flat inside the rim; up, it is the grip that lifts the basket off to be emptied.
  tools    the two claws (built in), and four clip-ons on the five stock rails, one M3 each, fitted by hand:
           sweep blade (nose), light pod (front claw rail), hook and magnet foot (rear shin rails). The rails are the storage.

ASSUMED: everything chassis_concept.py and stack_leg_claw.py assume (servo sizes, hole positions, TPU friction 0.5, 2 kg.cm micro
servo); boards 60 g (r4_common); 25 g screws, nuts and leads at the chassis centre. Pod, hook, magnet: PLACEHOLDER shapes.
Leads not drawn. Statics and geometry only: no dynamics, nothing about finding the brick.

Frames and angles: stack_leg_claw's (chassis X forward, Y left, z from the underside of the hip servos, floor at z = FLOOR).
Run: SHELL_TMP=<dir> uv run --with cadquery --with mitsuba --with numpy --with scipy --with pillow python r4_claw_basket.py [spp | check]"""
import sys, os, math, json, hashlib
import numpy as np
import cadquery as cq
from scipy.optimize import fsolve
from scipy.spatial import ConvexHull
HERE = os.path.dirname(os.path.abspath(__file__))
for p in ("..", "../stack_leg_claw"):
    sys.path.insert(0, os.path.join(HERE, p))
import stack_leg_claw as d           # round 3's gripper leg on the stock chassis
import r4_common as r4
sk, cc, lc = d.sk, d.cc, d.lc
from stack_leg_claw import box, rbox, zc, yc, xc, Tr, Rz, Ry_up, mv, tf, boxed, hits, FLOOR, XH, YH, NX, DZ1, TIB, ZF0, RZ0, RZ1, RAIL_D, SPLAY, A0, PSI0, WALK, FR_M, RL_M, RR_M, NYLON, TPU
TMP, SLUG, PRE = lc.TMP, "r4_claw_basket", "r4cb"

# ---- basket (chassis frame) ----
RSW = 33.5                           # scallop radius round each hip axis: the knee cradle sweeps 32.0
HX, HW = 56.0, 44.0                  # half length, half width: 11 mm over the lid's edge each side, still inside the hips' 106 mm
WT = 1.6                             # wall and floor
RIM = sk.KZ + sk.W / 2               # rim level with the knee servos' top faces: the robot gets no taller
SPIG = 2.7                           # spigot into the lid's window (the lid is 3 thick)
SX, SY = sk.WINX - 0.4, sk.WINY - 0.4
PIVZ = RIM - 3.5                     # handle pivots, at x = 0 in the side walls
BAILX = 42.0                         # handle reach = its height above the pivots when up
BT = 4.5
SLOTS = (-27.0, -20.3, -13.6, -6.9, 6.9, 13.6, 20.3, 27.0)
# ---- sweep blade ----
BLR, BLH, BLX = 75.0, 48.0, NX + 8.5 # arc radius, half width, its back at the centre line
MARGIN = 15.0                        # balance margin asked for (mm)
FIX_G = 25.0                         # ASSUMED screws, nuts, leads

def outline():
    o = box(-HX, HX, -HW, HW, 0, 1)
    for sx in (1, -1):
        for sy in (1, -1):
            o = o.cut(zc(sx * XH, sy * YH, RSW, -1, 2))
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
def poly_in(t):                      # the same outline as points, for quick tests
    vs, _ = plan(t, 0, 1).faces("<Z").val().tessellate(0.02, 0.05)
    w = plan(t, 0, 1).faces("<Z").val().outerWire()
    return np.array([[p.x, p.y] for p in (w.positionAt(u) for u in np.linspace(0, 1, 240, endpoint=False))])

def cavity():
    return plan(WT, DZ1 + WT, RIM).union(rbox(-SX + WT, SX - WT, -SY + WT, SY - WT, DZ1 - SPIG + WT, DZ1 + WT + 0.1, 3.0))
def basket():
    b = plan(0, DZ1 + 0.1, RIM).union(rbox(-SX, SX, -SY, SY, DZ1 - SPIG, DZ1 + 0.2, 4.6)).cut(cavity().union(plan(WT, RIM - 0.1, RIM + 1)))
    z0, z1 = DZ1 + 5.0, RIM - 8.0
    for x in SLOTS:
        b = b.cut(rbox(x - 2.2, x + 2.2, -HW - 1, HW + 1, z0, z1, 2.0, "|Y"))
    for y in (-5.0, 0.0, 5.0):
        b = b.cut(rbox(-HX - 1, HX + 1, y - 1.6, y + 1.6, z0, z1, 1.5, "|X"))
    return b.cut(yc(0, PIVZ, 1.7, -HW - 1, HW + 1))
def handle():                        # folded: lies inside the rim, over the rear half
    z0, z1 = RIM - 5.5, RIM - 0.5
    a = plan(WT + 0.4, z0, z1)
    ring = a.cut(plan(WT + 0.4 + BT, z0 - 1, z1 + 1)).intersect(box(-BAILX, 0, -HW, HW, z0 - 1, z1 + 1)).union(a.intersect(box(-BAILX, -BAILX + 6.5, -HW, HW, z0 - 1, z1 + 1)))
    y1 = HW - WT - 0.4
    for sy in (1, -1):
        ya, yb = sorted((sy * (y1 - BT), sy * y1))
        ring = ring.union(yc(0, PIVZ, 3.5, ya, yb))
    return ring.cut(yc(0, PIVZ, 1.6, -HW, HW))
def pivots():                        # M3 button heads outside, nuts in the handle's eyes
    p = None
    for sy in (1, -1):
        a, b = sorted((sy * (HW + 0.0), sy * (HW + 1.7)))
        c0, c1 = sorted((sy * (HW - WT - 0.4 - BT - 2.0), sy * HW))
        q = yc(0, PIVZ, 2.8, a, b).union(yc(0, PIVZ, 1.45, c0, c1)).union(cq.Workplane("XZ").polygon(6, 6.3).extrude(2.0).translate((0, 1.0, PIVZ)).translate((0, sy * (HW - WT - 0.4 - BT - 1.1), 0)))
        p = q if p is None else p.union(q)
    return p
def M_handle(deg):                   # 0 folded back, 90 upright
    return Tr(0, 0, PIVZ) @ Ry_up(-deg) @ Tr(0, 0, -PIVZ)

def arc(r0, r1, z0, z1, hw):
    c = BLX + BLR
    s = zc(c, 0, r1, z0, z1).cut(zc(c, 0, r0, z0 - 1, z1 + 1))
    return s.intersect(box(BLX - 5, c - 20, -hw, hw, z0 - 1, z1 + 1))
def blade():                         # chassis frame; slides down the nose rail onto its stop, one M3
    zl = cc.HC / 2 + 1
    b = arc(BLR - 3, BLR, FLOOR + 6, FLOOR + 24, BLH)
    b = b.union(rbox(NX + 0.2, NX + 11.5, -11, 11, 0.8, 30, 2.0)).union(box(NX + 7.0, NX + 11.5, -9, 9, FLOOR + 12, 2.0))
    b = b.cut(cc.slot_x(NX, 0, 0, 31))
    return b.cut(xc(0, zl, 1.7, NX, NX + 13)).cut(xc(0, zl, 3.2, NX + 9.0, NX + 13))
def lip():                           # TPU strip along the blade's lower edge
    return arc(BLR - 4.6, BLR - 3, FLOOR + 1.5, FLOOR + 14, BLH - 0.5)
def magnet():                        # rear shin frame; PLACEHOLDER magnet foot for clips, screws, pins
    x0 = cc.COL
    m = rbox(x0 + 0.2, x0 + 8, -10, 10, RZ0, RZ1, 1.5).cut(cc.slot_x(x0, 0, RZ0 - 1, RZ1 + 1))
    return m.union(box(x0 + 7.5, x0 + 21, -4, 4, RZ0, RZ0 + 5)).union(zc(x0 + 17, 0, 9.0, -TIB + 6.0, RZ0 + 5))

# ---- r4 test objects: turned so the claw pinches the short side (thumb and finger on the object's +-x faces)
OBJ = ("brick", "small brick", "o_cap",   # o_cap = the bottle cap ("cap" is the claw servo's cover plate)
       "wrapper", "capsule")
OB_G = dict({k: v for k, v in r4.MASS.items() if k != "cap"}, o_cap=r4.MASS["cap"], capsule=5.0)    # capsule: ASSUMED 5 g
def obj_solids():
    t = lambda s: s.rotate((0, 0, 0), (0, 0, 1), 90)
    return {"brick": t(r4.brick()), "small brick": r4.small_brick(), "o_cap": r4.cap(), "wrapper": t(r4.wrapper()), "capsule": d.capsule()}
d.OBJ2D = {"brick": d.rect(-7.9, 7.9, 0, 9.6), "small brick": d.rect(-7.9, 7.9, 0, 9.6), "o_cap": d.rect(-15, 15, 0, 12), "wrapper": d.rounded(35, 20, 6.0), "capsule": d.rounded(d.CAPS[0], d.CAPS[2], 8.0)}
d.OBJ_H = {"brick": 9.6, "small brick": 9.6, "o_cap": 12.0, "wrapper": 20.0, "capsule": d.CAPS[2]}

COL = dict(d.COLOURS, basket="#f7f3e8", handle="#2c3644", pivots="#8d9095", blade="#7fb2e5", lip="#141416", magnet="#7fb2e5", hook="#7fb2e5", brick="#d0170f", **{"small brick": "#f5b50f"},
           wrapper="#c9ced6", capsule="#e8e8ee", b_red="#d0170f", b_yellow="#f5b50f", b_blue="#0f45c4", o_cap="#f08a24", spot="#8b8f96")

def reg(files, info, pts, name, sol, tol=0.03):
    vs, ts = sol.val().tessellate(tol, 0.15)
    V, F = np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts)
    files[name] = os.path.join(TMP, f"{PRE}_{name.replace(' ', '_')}.ply")
    lc.write_flat(files[name], V, F)
    c = sol.val().Center()
    info[name] = (sol.val().Volume(), V.min(0), V.max(0), np.array([c.x, c.y, c.z]))
    pts[name] = V[ConvexHull(V).vertices]

# ---------------------------------------------------------------- stance legs with the body shifted, feet left where they stand
def foot_err(q, tgt, front, pts):
    M = Tr(XH, YH, 0) @ Rz(q[0]) @ d.M_shin(q[1], q[2])
    p = mv(M, np.array([[d.SOLE_X, 0, -TIB]] if front else [[0, 0, -TIB + 8.5]]))[0]
    return [p[0] - tgt[0], p[1] - tgt[1], mv(M, pts["shoe" if front else "boot"])[:, 2].min() - FLOOR]
MIRR = dict(FR=FR_M, RL=RL_M, RR=RR_M)
def stance(shift, pts):              # shift = body displacement in the world (x, y) -> {leg: (theta, alpha, psi)}, feet in the body frame
    q, feet = {}, {}
    for k, S in MIRR.items():
        front = k == "FR"
        home = np.array(foot_err((SPLAY, A0, PSI0), (0, 0), front, pts)[:2])
        world = home * np.diag(S)[:2]
        feet[k] = world - np.asarray(shift)
        sol, _, ok, msg = fsolve(foot_err, (SPLAY, A0, PSI0), args=(feet[k] * np.diag(S)[:2], front, pts), full_output=True, xtol=1e-6)
        assert ok == 1, (k, msg)
        q[k] = tuple(float(v) for v in sol)
    return q, feet

def leg_solids(s, k, q, S):          # stance leg k as placed solids, with the tool it wears
    m = d.leg_mats(*q, 0.0) if k == "FR" else sk.leg_mats(*q)
    if k == "FR":
        it = [(n, m[g]) for g in ("fixed", "coxa", "thigh") for n in d.GROUPS_C[g]] + [(n, m["shin"]) for n in d.CLAW_FIXED + d.CLAW_MOVING + ("pod",)]
    else:
        it = [(n, m[g]) for g, names in d.GROUPS_S.items() for n in names] + [({"RL": "hook", "RR": "magnet"}[k], m["shin"])]
    ax = {"FR": ["XZ"], "RL": ["YZ"], "RR": ["XZ", "YZ"]}[k]
    out = {}
    for n, M in it:
        w = tf(s[n], M)
        for a in ax:
            w = w.mirror(a)
        out[f"{k} {n}"] = w
    return out

def robot(q=None, fl=WALK, held=None, dx=0.0, dy=0.0, dz=-FLOOR, tools=("pod", "hook", "magnet", "blade"), basket_on=True, handle_deg=0.0, extra=()):
    """Everything as (name, matrix) for the pictures and the centre of mass."""
    q = q or dict(FR=WALK[:3], RL=(SPLAY, A0, PSI0), RR=(SPLAY, A0, PSI0))
    P = Tr(dx, dy, dz)
    it = [(n, P) for n in d.BODY] + [(n, P @ M) for n, M in extra]
    if basket_on:
        it += [("basket", P), ("pivots", P), ("handle", P @ M_handle(handle_deg))]
    if "blade" in tools:
        it += [("blade", P), ("lip", P)]
    it += d.claw_items(P, fl, False, held) + d.claw_items(P @ FR_M, tuple(q["FR"]) + (0.0,), "pod" in tools)
    it += d.stock_items(P @ RL_M, q["RL"], "hook" in tools) + d.stock_items(P @ RR_M, q["RR"])
    if "magnet" in tools:
        it.append(("magnet", P @ RR_M @ sk.leg_mats(*q["RR"])["shin"]))
    return it

def grams(n, info):
    if n in ("hip", "knee", "foot"):
        return r4.SERVO_G
    if n == "micro":
        return r4.MICRO_G
    if n in ("board", "board2"):
        return r4.BOARDS_G / 2
    if n.startswith("horn"):
        return 0.0
    if n in OB_G:
        return OB_G[n]
    rho = 7.85 if n in ("pillars", "pivots") else TPU if n in ("shoe", "fpad", "boot", "lip") else NYLON
    return info[n][0] / 1000 * rho

def centre(info, items, load=0.0):   # load: g of bricks in the basket
    L = [(grams(n, info), mv(M, info[n][3][None])[0]) for n, M in items] + [(FIX_G, (0, 0, 15.0))]
    if load:
        L.append((load, (0, 0, (DZ1 + RIM) / 2)))
    return r4.com(L)

# ---------------------------------------------------------------- bricks in the basket: random drops, boxes against boxes (separating axes)
CORN = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)], float)
HB = np.array([15.9, 7.9, 5.7])
def apart(c, R, q, Q, g=0.15):
    """Which of the boxes (c[k], R[k]) are clear of the box (q, Q), by separating axes."""
    A = [R[:, :, i] for i in range(3)] + [np.broadcast_to(Q[:, i], c.shape) for i in range(3)] + [np.cross(R[:, :, i], Q[:, j]) for i in range(3) for j in range(3)]
    A = np.stack(A, 1)                                                      # candidates x 15 axes x 3
    n = np.linalg.norm(A, axis=2)
    ra = np.abs(np.einsum("kax,kxi->kai", A, R)) @ HB + np.abs(A @ Q) @ HB
    dist = np.abs(np.einsum("kax,kx->ka", A, q - c))
    return ((dist > ra + g * n) & (n > 1e-6)).any(1)
def pack(nmax, seed=4, batch=5000):
    """Bricks dropped straight down at random places until they touch (no sliding, no settling); each time the lowest of the
    batch is kept (ties: the outermost). Whole brick inside the walls and under the rim, clear of the folded handle."""
    rng = np.random.default_rng(seed)
    P1, P2 = poly_in(WT + 0.2), poly_in(WT + BT + 1.0)
    out = []
    def free(c, R):
        K = c[:, None] + np.einsum("kij,nj->kni", R, CORN * HB)
        inn = lambda P: d.pip(K[:, :, :2].reshape(-1, 2), P).reshape(len(c), 8).all(1)
        zlo, zhi = K[:, :, 2].min(1), K[:, :, 2].max(1)
        sp = (np.abs(K[:, :, 0]).max(1) < SX - WT) & (np.abs(K[:, :, 1]).max(1) < SY - WT)
        ok = inn(P1) & (zhi <= RIM - 0.2) & (zlo >= np.where(sp, DZ1 - SPIG + WT, DZ1 + WT) + 0.05)
        xlo = K[:, :, 0].min(1)
        ok &= ~((zhi > RIM - 5.6) & (xlo < 4) & (~inn(P2) | (xlo < -BAILX + 7)))
        for q, Q in out:
            ok[ok] = apart(c[ok], R[ok], q, Q)
        return ok
    while len(out) < nmax:
        n = len(out)
        yaw = np.where(rng.random(batch) < 0.6, rng.choice([0, 90], batch) + rng.normal(0, 5, batch), rng.uniform(0, 360, batch))
        tilt = np.abs(rng.normal(0, 0.01 if n < 8 else 6, batch))
        R = np.array([(Rz(a) @ Ry_up(b_) @ Rz(y))[:3, :3] for a, b_, y in zip(rng.uniform(0, 360, batch), tilt, yaw)])
        c = np.column_stack([rng.uniform(-HX, HX, batch), rng.uniform(-HW, HW, batch), RIM - 0.25 - np.abs(R[:, 2]) @ HB])
        k = free(c, R)
        c, R = c[k], R[k]
        if not len(c):
            break
        for dz in (0.5, 0.1):
            live = np.ones(len(c), bool)
            while live.any():
                t = c[live] - [0, 0, dz]
                f = free(t, R[live])
                idx = np.nonzero(live)[0]
                c[idx[f]] = t[f]
                live[idx[~f]] = False
        b_ = np.argmin(np.round(c[:, 2]) - 0.02 * np.hypot(c[:, 0], c[:, 1]))
        out.append((c[b_].copy(), R[b_].copy()))
    M = []
    for c, R in out:
        m = np.eye(4)
        m[:3, :3], m[:3, 3] = R, c
        M.append(m @ Tr(0, 0, -5.7))
    return M

# ---------------------------------------------------------------- pick to basket
def drop_pose(s, pts, g, obj, body, others, R):
    Mo = d.obj_matrix(g)
    Pc = np.vstack([pts[n] for n in d.CLAW_FIXED] + [mv(d.Rd(g["phi"]), np.vstack([pts[n] for n in d.CLAW_MOVING]))])
    Po = mv(Mo, pts[obj])
    IN, IN2 = poly_in(WT + BT + 1.0), poly_in(WT + 0.5)
    cands = []
    for th in np.arange(R["hip"][0], R["hip"][1] + 0.01, 4.0):
        for al in np.append(np.arange(R["knee"][0], R["knee"][1], 4.0), R["knee"][1]):
            for ps in np.arange(R["ankle"][0], R["ankle"][1], 4.0):
                M = Tr(XH, YH, 0) @ Rz(th) @ d.M_shin(al, ps)
                po = mv(M, Po)
                if abs(po[:, 0].mean()) > 30 or abs(po[:, 1].mean()) > 22 or not d.pip(po[:, :2], IN2).all():
                    continue
                z = min(po[:, 2].min(), mv(M, Pc)[:, 2].min())
                if z < RIM + 1.5:
                    continue
                inside = d.pip(po[:, :2], IN).all()
                cands.append((not inside, round(po[:, 2].min() - RIM), abs(po[:, 0].mean()) + abs(po[:, 1].mean()), float(th), float(al), float(ps), float(po[:, 2].min() - RIM), po.mean(0).tolist()))
    cands.sort()
    for n, (out, _, _, th, al, ps, h, c) in enumerate(cands[:80]):
        if d.claw_hits(s, body, (th, al, ps, g["phi"]), others, held=(obj, Mo)):
            continue
        if [h_ for h_ in d.claw_hits(s, body, (th, al, ps, g["phi"] + 25.0), others) if "finger" in h_ or "fpad" in h_]:
            continue
        return dict(q=(th, al, ps), over=h, centre=c, n=len(cands), tried=n + 1, clear_handle=not out)
    return dict(q=None, n=len(cands))

def path_of(g, dp, n=13):
    a, b = np.array([SPLAY, g["alpha"], g["psi"]]), np.array(dp["q"])
    return [tuple(float(v) for v in a + (b - a) * t) + (g["phi"],) for t in np.linspace(0, 1, n)]

def analysis(s, info, pts, C, fullg):
    R = {}
    chassis = boxed({n: s[n] for n in d.BODY})
    bk = boxed({n: s[n] for n in ("basket", "handle", "pivots")})
    bl = boxed({n: s[n] for n in ("blade", "lip")})
    allb = dict(chassis, **bk)
    # basket and handle against the chassis, the handle's swing, lifting off, hip swing with the basket on
    R["basket_chassis"] = hits(bk, chassis) + hits(bl, chassis)
    legs0 = {k: leg_solids(s, k, (SPLAY, A0, PSI0), S) for k, S in MIRR.items()}
    others0 = boxed({n: v for L in legs0.values() for n, v in L.items()})
    R["stand"] = d.claw_hits(s, dict(allb, **bl), WALK, others0) + hits(others0, allb) + hits(others0, bl)
    flw = boxed({n: tf(s[n], M) for n, M in d.claw_items(np.eye(4), WALK, False)})
    legsall = dict(others0, **flw)
    hh = []
    for a in range(0, 91, 10):
        h = boxed({"handle": tf(s["handle"], M_handle(a))})
        hh += hits(h, {"basket": bk["basket"]}) + hits(h, legsall)
    R["handle"] = sorted(set(hh))
    lf = []
    for z in (1, 2, 3, 5, 10, 20, 30, 45, 60):
        up = boxed({n: tf(s[n], Tr(0, 0, z) @ (M_handle(90) if n == "handle" else np.eye(4))) for n in bk})
        lf += hits(up, legsall) + hits(up, chassis)
    R["liftoff"] = sorted(set(lf))
    R["hip_bk"] = d.sweep(lambda t: d.claw_hits(s, dict(allb, **bl), (t, A0, PSI0, 0.0), others0), SPLAY)
    R["hip_bk_up"] = d.sweep(lambda t: d.claw_hits(s, dict(allb, **bl), (t, A0 + 25, PSI0, 0.0), others0), SPLAY)
    R["knee_bk"] = d.sweep(lambda x: d.claw_hits(s, dict(allb, **bl), (SPLAY, x, PSI0, 0.0)), A0)
    R["hip_nobk"] = d.sweep(lambda t: d.claw_hits(s, chassis, (t, A0, PSI0, 0.0)), SPLAY)
    R["coxa_sweep"] = sorted({h for t in range(-10, 191, 10) for h in d.hits(d.placed(s, d.leg_mats(t, A0, PSI0)["coxa"], d.GROUPS_C["coxa"]), bk)})
    f = C["fold"][1]
    R["fold_bk"] = sorted(set(d.claw_hits(s, bk, (f["theta"], f["alpha"], f["psi"], 0.0))))
    R["crouch_bk"] = sorted(set(d.claw_hits(s, allb, (SPLAY, C["crouch"]["alpha"], C["crouch"]["psi"], 0.0))))
    print("basket checks", {k: v for k, v in R.items()}, flush=True)
    # grasps
    kr, ar = C["knee"][:2], C["ankle"][:2]
    G = {}
    for o in OBJ:
        g, n_ok = d.best_grasp(o, min(C["finger_own"][0], 150.0), kr, ar)
        if g:
            g["n_ok"] = n_ok
            g["alpha"], g["psi"], g["in_range"] = d.leg_for(g, kr, ar)
            g["drop"] = drop_pose(s, pts, g, o, dict(allb, **bl), others0, C) if g["in_range"] else dict(q=None, n=0)
        G[o] = g
        print("grasp", o, g and {k: g[k] for k in ("sig", "hz", "phi", "margin", "rubber", "alpha", "psi", "in_range", "drop")}, flush=True)
    # body shift: straight towards the rear right foot, square to the FR-RL diagonal; smallest that keeps MARGIN at every pose, basket empty or full, tools on
    _, F0 = stance((0, 0), pts)
    e = F0["RL"] - F0["FR"]
    nrm = np.array([e[1], -e[0]]) / np.hypot(*e)
    nrm *= np.sign(nrm @ (F0["RR"] - F0["FR"]))
    def margins(sh, only=None):
        q, F = stance(sh * nrm, pts)
        rows = {}
        for o, g in G.items():
            if g and g["drop"]["q"]:
                for load in (0.0, fullg):
                    rows[o, load] = [r4.balance_margin(centre(info, robot(q, fl, (o, d.obj_matrix(g)), dz=0.0), load)[1][:2], list(F.values())) for fl in path_of(g, g["drop"])]
        return rows
    lo = 0.0
    m0 = min(min(v) for v in margins(0.0).values())
    sh = max(0.0, MARGIN - m0)
    for _ in range(3):
        sh += MARGIN - min(min(v) for v in margins(sh).values())
    sh = math.ceil(sh)
    q, F = stance(sh * nrm, pts)
    mg = margins(sh)
    R["shift"], R["m0"], R["nrm"], R["q"], R["feet"] = sh, m0, nrm.tolist(), q, {k: v.tolist() for k, v in F.items()}
    R["margins"] = {f"{o}|{'full' if L else 'empty'}": v for (o, L), v in mg.items()}
    # solids: stance legs shifted, then every path pose
    st = {k: leg_solids(s, k, q[k], S) for k, S in MIRR.items()}
    others = boxed({n: v for L in st.values() for n, v in L.items()})
    R["stance_hits"] = hits(others, dict(allb, **bl)) + [h for a, b in (("FR", "RL"), ("FR", "RR"), ("RL", "RR")) for h in hits(boxed(st[a]), boxed(st[b]))]
    for k in MIRR:                                                             # each stance leg against itself (as front left leg)
        if k == "FR":
            R["stance_hits"] += d.claw_hits(s, allb, tuple(q[k]) + (0.0,))
        else:
            d.use(d.GROUPS_S)
            R["stance_hits"] += sk.pose_hits(s, allb, *q[k])
            d.use(d.GROUPS_C)
    print("shift", sh, "m0", m0, "stance", q, R["stance_hits"], flush=True)
    R["path"] = {}
    for o, g in G.items():
        if not (g and g["drop"]["q"]):
            continue
        Mo = d.obj_matrix(g)
        rows = []
        for i, fl in enumerate(path_of(g, g["drop"])):
            h = d.claw_hits(s, dict(allb, **bl), fl, others, held=(o, Mo))
            M = Tr(XH, YH, 0) @ Rz(fl[0]) @ d.M_shin(fl[1], fl[2])
            low = min(mv(M @ Mo, pts[o])[:, 2].min(), min(mv(M @ (d.Rd(fl[3]) if n in d.CLAW_MOVING else np.eye(4)), pts[n])[:, 2].min() for n in d.CLAW_FIXED + d.CLAW_MOVING)) - FLOOR
            rows.append(dict(pose=fl, hits=h, low=float(low)))
        R["path"][o] = rows
        g["open_hits"] = [h for h in d.claw_hits(s, dict(allb, **bl), rows[0]["pose"][:3] + (g["phi"] + 15.0,), others) if "finger" in h or "fpad" in h]
        print("path", o, [(r["hits"], round(r["low"], 1)) for r in rows], g["open_hits"], flush=True)
    g = G["brick"]
    if g and g["drop"]["q"]:
        R["return"] = sorted({h for fl in path_of(g, g["drop"]) for h in d.claw_hits(s, dict(allb, **bl), fl[:3] + (0.0,), others)})
        Mpod = lambda fl: boxed({"pod": tf(s["pod"], d.leg_mats(*fl)["shin"])})
        R["pod_on_picker"] = sorted({h for fl in path_of(g, g["drop"]) for h in hits(Mpod(fl), dict(allb, **bl)) + hits(Mpod(fl), others) + hits(Mpod(fl), {n: v for k, L in d.claw_groups(s, *fl).items() if k in ("coxa", "thigh", "fixed") for n, v in L.items()})})
    R["G"] = G
    return R

if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 48
    d.use(d.GROUPS_C)
    s, files, info, pts = d.build()
    new = dict(basket=basket(), handle=handle(), pivots=pivots(), blade=blade(), lip=lip(), magnet=magnet(), **obj_solids())
    s.update(new)
    for n, sol in new.items():
        reg(files, info, pts, n, sol)
    for n in ("b_red", "b_yellow", "b_blue"):
        reg(files, info, pts, n, r4.brick())
    P_ = poly_in(WT)
    ml = cavity().val().Volume() / 1000
    bn = r4.basket_numbers(0, 0, 0, ml)
    CP = os.path.join(TMP, "slc_analysis.json")
    ckey = hashlib.md5(open(d.__file__).read().split('if __name__ == "__main__":')[0].encode()).hexdigest()
    assert os.path.exists(CP) and json.load(open(CP)).get("key") == ckey, "run stack_leg_claw.py check with this SHELL_TMP first (it writes only there)"
    C = json.load(open(CP))                                                 # the claw leg's own ranges, crouch, fold: that leg and chassis are unchanged
    key = hashlib.md5((open(os.path.abspath(__file__)).read().split('if __name__ == "__main__":')[0] + ckey).encode()).hexdigest()
    cache = os.path.join(TMP, f"{PRE}_analysis.json")
    R = json.load(open(cache)) if os.path.exists(cache) else {}
    if R.get("key") != key:
        B = pack(60)
        R = analysis(s, info, pts, C, 2.3 * bn["bricks"])
        R["key"], R["pack"] = key, [m.tolist() for m in B]
        json.dump(R, open(cache, "w"), default=lambda o: o.tolist() if hasattr(o, "tolist") else float(o))
        R = json.load(open(cache))
    B = [np.array(m) for m in R["pack"]]
    G = R["G"]
    NAME = {"o_cap": "cap"}
    # --- numbers
    full = robot()
    ext = lambda it: d.extent(pts, it)
    lo, hi = ext(robot(tools=(), basket_on=False))
    lob, hib = ext(robot(tools=()))
    lot, hit = ext(full)
    blo, bhi = ext([(n, Tr(0, 0, -FLOOR)) for n in d.BODY])
    legtop = max(info[n][2][2] for n in d.GROUPS_C["coxa"]) - FLOOR
    rim = RIM - FLOOR
    W = lambda n: grams(n, info)
    PR = tuple(d.PRINTED) + (("basket", 1), ("handle", 1))
    rail = lambda n: info["rail_shin"][0] if n == "shin" else info["rail_nose"][0] if n == "tub" else 0.0
    gp = sum(k * (info[n][0] + rail(n)) / 1000 * NYLON for n, k in PR)
    np_ = sum(k for _, k in PR)
    tpu = sum(k * W(n) for n, k in d.RUBBER)
    tg = {n: W(n) for n in ("blade", "lip", "pod", "hook", "magnet")}
    M0, _ = centre(info, robot(tools=()))
    MT, _ = centre(info, full)
    front = sum(W(n) for n in ("coxa", "link", "cshin", "cap", "finger"))
    rear = W("coxa") + W("link") + (info["shin"][0] + info["rail_shin"][0]) / 1000 * NYLON
    KG = M0 / 1000
    sp = d.sole_pt(A0, PSI0)
    a = math.radians(SPLAY)
    fx, fy = XH + sp[0] * math.cos(a), YH + sp[0] * math.sin(a)
    rx, ry = XH + sk.XA0 * math.cos(a), YH + sk.XA0 * math.sin(a)
    cr, tl, fo = C["crouch"], C["tall"], C["fold"][1]
    ok = {o: bool(G[o] and G[o]["drop"]["q"] and G[o]["margin"] >= 0 and not any(r["hits"] for r in R["path"][o]) and min(r["low"] for r in R["path"][o]) >= -0.05) for o in OBJ}
    allm = [m for v in R["margins"].values() for m in v]
    print("TOOL SWAP IS BY HAND ONLY.")
    print(f"overall standing: {hib[0]-lob[0]:.0f} x {hib[1]-lob[1]:.0f} x {hib[2]:.1f} mm with the basket on, no clip-on tools (stock 279 x 229 x 102); with blade, pod, hook and magnet {hit[0]-lot[0]:.0f} x {hit[1]-lot[1]:.0f} x {hit[2]:.1f}")
    print(f"chassis: {bhi[0]-blo[0]:.0f} x {2*(YH+sk.OFF):.0f} x {DZ1-ZF0:.1f} mm, stock, unchanged")
    print(f"stance: {fx+rx:.0f} x {2*fy:.0f} mm at the claws ({2*ry:.0f} wide at the rear tips)")
    print(f"belly: {ZF0-FLOOR:.1f} mm")
    print(f"body top: {bhi[2]:.1f} mm lid; {rim:.1f} basket rim")
    print(f"leg top: {legtop:.1f} mm (knee servos; the rim is level with them)")
    print(f"leg height: {legtop:.1f} mm")
    print(f"lowest crouch: {cr['h']:.1f} mm (from the claw's own search, basket clash there: {R['crouch_bk'] or 'none'}); the sweep blade must come off first (its lip stands 1.5 mm up)")
    print(f"tallest stand: belly {tl['belly']:.1f} mm")
    print(f"folded: {fo['length']:.0f} x {fo['width']:.0f} x {fo['h']:.0f} mm; with the basket on: {'also clear' if not R['fold_bk'] else 'CLASHES with ' + ', '.join(R['fold_bk']) + ', so lift the basket off to fold'}")
    print(f"printed: {gp:.0f} g solid nylon in {np_} pieces including basket {W('basket'):.0f} g and handle {W('handle'):.0f} g (stock 309 g in 14); TPU / rubber {tpu:.0f} g in 6; clip-on tools extra " + ", ".join(f"{k} {v:.0f} g" for k, v in tg.items()))
    h0, h1 = R["hip_bk"][:2]
    print(f"hip swing: {SPLAY-h0:.0f} deg forward and {h1-SPLAY:.0f} backward with basket and blade on, thigh as drawn; stops {R['hip_bk'][2]} / {R['hip_bk'][3]}. Basket off, neighbours ignored: {SPLAY-R['hip_nobk'][0]:.0f} / {R['hip_nobk'][1]-SPLAY:.0f} (stock 51 / 115). "
          f"Leg lifted 25 deg, basket on: {SPLAY-R['hip_bk_up'][0]:.0f} / {R['hip_bk_up'][1]-SPLAY:.0f}, stops {R['hip_bk_up'][2]} / {R['hip_bk_up'][3]}. Hip stacks against the basket over a full turn of -10..190 deg: {R['coxa_sweep'] or 'clear'}")
    print(f"knee range: {R['knee_bk'][0]:+.0f} to {R['knee_bk'][1]:+.0f} deg, basket on")
    print(f"ankle range: {C['ankle'][0]:+.0f} to {C['ankle'][1]:+.0f} deg front (claw), -119 to +119 rear")
    print(f"knee torque: {d.torque(A0, PSI0, KG):.1f} kg.cm in a trot at {KG:.2f} kg, {d.torque(A0, PSI0, KG + 2.3*bn['bricks']/1000):.1f} with the basket full, of 17")
    print(f"reach: 148 mm from the hip axis; highest touch {C['high']['z']:.0f} mm (claw round's own check)")
    print("payload: 571 g at the sole, leg level, knee at half rating (claw round's own check); friction in the claw lifts about 400 g at stall")
    print("tool mount: 5 stock dovetail rails: nose 38 mm, one 22 mm on each shin (17.5-39.5 mm above the floor); one M3 and a captive nut each; one clip-on per rail")
    print(f"per leg: front {front:.0f} g nylon in 5 pieces + 2 TPU, 1 micro servo; rear {rear:.0f} g in 3 + tip (both unchanged)")
    print(f"gripper: the claws; the baseline finger gripper still fits the rear rails")
    print(f"lid space: used up by the basket (outside {2*HX:.0f} x {2*HW:.0f} mm, scalloped). Take it off and stock's 74 x 52 mm is back")
    ti = plan(WT, 0, 1).val().Volume() / 100
    print(f"basket: inside {2*(HX-WT):.0f} x {2*(HW-WT):.0f} mm at its widest, scalloped to {ti:.0f} cm2; {RIM-DZ1-WT:.1f} deep ({RIM-DZ1-WT+SPIG:.1f} over the lid's window); {ml:.0f} ml; {bn['bricks']} bricks loose (volume x 0.45 / 5.73 ml); "
          f"{len(B)} whole bricks went in by random straight drops under the rim and clear of the folded handle (no shaking down), drawn so; emptied by hand, lifted off by its handle; rim {rim:.1f} mm above the floor")
    print(f"basket checks: basket/handle/blade against chassis {R['basket_chassis'] or 'clear'}; standing with all tools {R['stand'] or 'clear'}; handle swung 0-90 deg {R['handle'] or 'clear'}; lifted straight up 0-60 mm between the legs {R['liftoff'] or 'clear'}; handle stands {BAILX - (RIM - PIVZ):.0f} mm over the rim")
    print(f"pick to basket: front left leg (front right is its mirror image); lifts into the basket: " + ", ".join(f"{NAME.get(o, o)} {'YES' if ok[o] else 'NO'}" for o in OBJ))
    print(f"    body shift {R['shift']} mm towards the rear right foot (world X {R['shift']*R['nrm'][0]:+.1f}, Y {R['shift']*R['nrm'][1]:+.1f}), feet left in place, stance legs re-solved: clashes {R['stance_hits'] or 'none'}; "
          f"balance margin on three feet {min(allm):.1f} mm at worst over every object, pose, basket empty or full of bricks ({R['m0']:+.1f} without the shift)")
    for o in OBJ:
        g = G[o]
        if not g:
            print(f"    {NAME.get(o, o)}: NO grasp found")
            continue
        r = f"    {NAME.get(o, o)}: friction margin {g['margin']:+.0f} deg, pinch {g['F']:.1f} N, finger {g['phi']:.0f} deg, thumb {g['hz']:.1f} mm up, both on rubber {g['rubber']}"
        dp = g["drop"]
        if dp["q"]:
            P = R["path"][o]
            r += (f"; floor hip/thigh/shin 45/{g['alpha']:.0f}/{g['psi']:.0f} to drop {dp['q'][0]:.0f}/{dp['q'][1]:.0f}/{dp['q'][2]:.0f}; {len(P)} poses, clashes {sorted({h for x in P for h in x['hits']}) or 'none'}, "
                  f"lowest point {min(x['low'] for x in P):.1f} mm; let go {dp['over']:.0f} mm over the rim, {'clear of' if dp['clear_handle'] else 'partly over'} the folded handle; finger 15 deg wider at the floor {g['open_hits'] or 'clear'}")
        else:
            r += f"; NO drop pose ({dp['n']} candidates)"
        print(r)
    E = [np.vstack([mv(M, pts[n]) for n, M in d.claw_items(Tr(0, 0, -FLOOR), fl, False, ("brick", d.obj_matrix(G["brick"])))]) for fl in path_of(G["brick"], G["brick"]["drop"], 40)]
    print(f"    room the swing needs: up to {max(e[:, 2].max() for e in E):.0f} mm above the floor and {max(e[:, 1].max() for e in E):.0f} mm out from the robot's centre line (standing half width {hib[1]:.0f}), {max(e[:, 0].max() for e in E):.0f} mm ahead of its centre (standing {hib[0]:.0f}), before the body shift")
    print(f"    claw going back shut along the brick's path: {R.get('return') or 'clear'}; with a light pod on the picking claw: {R.get('pod_on_picker') or 'clear'}")
    print("tool swap: by itself NO. By hand: one M3 screw, slide the tool off its rail, slide the next on. No docking, so no docking time and no insertion error to give")
    print("tools carried: 6: two claws (built in), sweep blade (nose rail), light pod (front right claw rail), hook (rear left rail), magnet foot (rear right rail). One front rail stays free")
    print("servos: 14: 12 Hiwonder bus servos + 2 micro servos (MG92B size), one per claw, each on its own 3-wire PWM lead to the main board")
    print(f"mass: {M0:.0f} g with an empty basket, no clip-ons; {MT:.0f} g with all four (12 servos {12*r4.SERVO_G:.0f}, 2 micro {2*r4.MICRO_G:.0f}, boards {r4.BOARDS_G:.0f} ASSUMED, prints {gp:.0f}, rubber {tpu:.0f}, fixings and leads {FIX_G:.0f} ASSUMED, pillars and pivots the rest; no battery)")
    print("against stock: better: carries a basket, two hands; same: chassis, height, belly, reach. Worse: hip backward swing with the basket on, lid taken, crouch 87.0 against 79.1, mass")
    if "check" in sys.argv:
        raise SystemExit
    # ---------------------------------------------------------------- pictures
    os.makedirs(os.path.join(HERE, "step"), exist_ok=True)
    for n in ("basket", "handle", "blade", "lip", "magnet"):
        cq.exporters.export(s[n], os.path.join(HERE, "step", f"{SLUG}_{n}.step"))
    from PIL import Image, ImageDraw
    at = d.at
    CK = ("b_red", "b_yellow", "b_blue")
    load = [(CK[i % 3], M) for i, M in enumerate(B)]
    lc.ROUGH.update({n: 0.16 for n in CK + ("brick", "small brick", "o_cap")}, basket=0.3, handle=0.3, blade=0.3, lip=0.5)
    def cam(t, v, dist):
        return dict(cam=at(t, v, dist), target=t, fov=24)
    def px(c, p, size):                  # world point -> pixel
        o, t = np.array(c["cam"], float), np.array(c["target"], float)
        f = (t - o) / np.linalg.norm(t - o)
        r = np.cross(f, [0, 0, 1])
        r /= np.linalg.norm(r)
        u = np.cross(r, f)
        v = np.asarray(p, float) - o
        k = size[0] / 2 / math.tan(math.radians(12))
        return size[0] / 2 + k * (v @ r) / (v @ f), size[1] / 2 - k * (v @ u) / (v @ f)
    def label(dr, xy, txt, size=17, bold=True, fill="#1a1a1a"):
        f = lc.font(size, bold)
        w = dr.textlength(txt, font=f)
        x, y = xy[0] - w / 2, xy[1]
        dr.rounded_rectangle((x - 6, y - 3, x + w + 6, y + size + 5), 5, fill="#ffffffe0")
        dr.text((x, y), txt, fill=fill, font=f)
    gb = G["brick"]
    Mob = d.obj_matrix(gb)
    pb = path_of(gb, gb["drop"])
    sv = R["shift"] * np.array(R["nrm"])
    q = {k: tuple(v) for k, v in R["q"].items()}
    T0 = Tr(0, 0, -FLOOR)
    TS = Tr(sv[0], sv[1], -FLOOR)
    ob = lambda fl, T: T @ Tr(XH, YH, 0) @ Rz(fl[0]) @ d.M_shin(fl[1], fl[2]) @ Mob
    floor_brick = ob(pb[0], TS)
    litter = [("b_yellow", Tr(150, 20, 0) @ Rz(25)), ("b_blue", Tr(160, 72, 0) @ Rz(-50)), ("small brick", Tr(120, -20, 0) @ Rz(10)), ("b_red", Tr(165, -42, 0) @ Rz(80))]
    # 1 hero
    t = (22, 4, 44)
    r1 = lc.shot(f"{PRE}_r1.png", files, robot(extra=load) + litter, **cam(t, (0.80, 0.46, 0.62), 960), colours=COL, floor=0.0, spp=spp)
    # 2 pick: big frame over the basket with the swing ghosted, three small frames
    gn = {}
    for n in d.CLAW_FIXED + d.CLAW_MOVING:
        gn[n] = "g_" + n
        files["g_" + n], COL["g_" + n] = files[n], COL[n]
    files["g_brick"], COL["g_brick"] = files["brick"], COL["brick"]
    ghosts = tuple(gn.values())
    trail = []
    for i in (0, 2, 5):
        fl = pb[i]
        trail += [(gn[n], M) for n, M in d.claw_items(TS, fl, False) if n in gn]
    S2 = (1040, 500)
    c2 = cam((25, 12, 98), (0.95, -0.55, 0.50), 1260)
    half = load[: len(load) * 2 // 3]
    main = robot(q, pb[-1], ("brick", Mob), dx=sv[0], dy=sv[1], extra=half) + trail + [("brick", ob(pb[i], TS)) for i in (0, 2, 5)]
    a1 = lc.shot(f"{PRE}_r2a.png", files, main, **c2, colours=COL, ghost=ghosts, floor=0.0, spp=spp, size=S2)
    S3 = (520, 420)
    c3 = [cam((0, 0, 40), (-0.02, 0.0, 1.0), 900), cam((80, 55, 38), (0.95, -0.30, 0.38), 420), cam((60, 35, 90), (0.95, -0.55, 0.45), 860)]
    f1 = robot(q, WALK, None, dx=sv[0], dy=sv[1], extra=half) + [("brick", floor_brick)]
    f2 = robot(q, pb[0], ("brick", Mob), dx=sv[0], dy=sv[1], extra=half)
    f3 = robot(q, pb[5], ("brick", Mob), dx=sv[0], dy=sv[1], extra=half)
    small = [lc.shot(f"{PRE}_r2{'bcd'[i]}.png", files, f, **c3[i], colours=COL, ghost=ghosts, floor=0.0, spp=spp, size=S3) for i, f in enumerate((f1, f2, f3))]
    big = Image.open(a1).convert("RGB")
    dr = ImageDraw.Draw(big, "RGBA")
    dr.line([px(c2, mv(ob(p, TS), np.array([[0, 0, 5]]))[0], S2) for p in path_of(gb, gb["drop"], 60)], fill="#d0170fc0", width=4)
    label(dr, (190, 464), "4  brick over the basket, claw opens", 17)
    im1 = Image.open(small[0]).convert("RGB")                               # frame 1: where the basket was before the shift, and the shift
    dr = ImageDraw.Draw(im1, "RGBA")
    old = [px(c3[0], (x, y, RIM - FLOOR), S3) for x, y in poly_in(0.0)]
    for i in range(0, len(old), 8):
        dr.line(old[i:i + 5], fill="#d0170f", width=4)
    A_, B_ = np.array(px(c3[0], (0, 0, RIM - FLOOR), S3)), np.array(px(c3[0], (3 * sv[0], 3 * sv[1], RIM - FLOOR), S3))
    u = (B_ - A_) / np.linalg.norm(B_ - A_)
    v = np.array([-u[1], u[0]])
    dr.line([tuple(A_), tuple(B_ - 14 * u)], fill="#d0170f", width=7)
    dr.polygon([tuple(B_), tuple(B_ - 20 * u + 12 * v), tuple(B_ - 20 * u - 12 * v)], fill="#d0170f")
    im1.save(small[0])
    im = Image.new("RGB", (1040, 780), "#f6f4f0")
    im.paste(big, (0, 0))
    for i, p in enumerate(small):
        im.paste(Image.open(p).convert("RGB").resize((342, 276), Image.LANCZOS), (i * 349, 504))
    dr = ImageDraw.Draw(im, "RGBA")
    for i, txt in enumerate((f"1  body shifts {R['shift']} mm, feet stay", "2  claw shuts on the brick", "3  leg lifts and folds back")):
        label(dr, (i * 349 + 171, 750), txt, 15)
    pa = os.path.join(TMP, f"{PRE}_r2.png")
    im.save(pa)
    # 3 tools laid out by hand in front of the robot
    lay = {"blade": (205, 40, "sweep blade (nose rail)"), "pod": (200, -56, "light pod (claw rail)"), "hook": (200, -112, "hook (shin rail)"), "magnet": (200, 112, "magnet foot (shin rail)")}
    items = robot(tools=(), extra=load)
    for n, (x, y, _) in lay.items():
        lo_ = info[n][1] if n != "blade" else np.minimum(info["blade"][1], info["lip"][1])
        hi_ = info[n][2]
        M = Tr(x, y, 0) @ Tr(-(lo_[0] + hi_[0]) / 2, -(lo_[1] + hi_[1]) / 2, -lo_[2])
        items.append((n, M))
        if n == "blade":
            items.append(("lip", M))
    t = (110, 0, 28)
    c4 = cam(t, (0.95, 0.12, 0.62), 900)
    r3 = lc.shot(f"{PRE}_r3.png", files, items, **c4, colours=COL, floor=0.0, spp=spp)
    im = Image.open(r3).convert("RGB")
    dr = ImageDraw.Draw(im, "RGBA")
    for n, (x, y, txt) in lay.items():
        u = px(c4, (x + 24, y, 0), (1040, 780))
        label(dr, (min(max(u[0], 110), 930), {"blade": 706, "magnet": 660, "pod": 700, "hook": 660}[n]), txt, 15)
    r3 = os.path.join(TMP, f"{PRE}_r3l.png")
    im.save(r3)
    # 4 pulled apart: chassis with three legs off, basket lifted with its load, front left leg apart
    H = Tr(XH, YH, 0) @ Rz(SPLAY)
    up = Tr(0, 0, 62)
    ap = [(n, T0) for n in d.BODY] + [("blade", T0 @ Tr(34, 0, 0)), ("lip", T0 @ Tr(34, 0, 0))]
    ap += [("basket", T0 @ up), ("pivots", T0 @ up), ("handle", T0 @ up @ M_handle(90))] + [(n, T0 @ up @ M) for n, M in load]
    ap += [(n, T0 @ H @ Tr(35, 0, 0) @ Rz(45)) for n in ("hip", "horn_hip")] + [("coxa", T0 @ H @ Tr(42, 0, 30))] + [(n, T0 @ H @ Tr(50, 0, 72)) for n in ("knee", "horn_knee")]
    Mt = T0 @ H @ Tr(100, 0, 38) @ d.M_thigh(A0)
    ap += [("link", Mt), ("foot", Mt @ Tr(0, 0, 38)), ("horn_foot", Mt @ Tr(0, 0, 38))]
    Mc = T0 @ H @ Tr(130, 0, 10) @ d.M_shin(A0, PSI0)
    ap += [(n, Mc) for n in ("cshin", "shoe")] + [("cap", Mc @ Tr(0, -40, 0)), ("micro", Mc @ Tr(0, -26, 0)), ("finger", Mc @ Tr(-14, 30, 0)), ("fpad", Mc @ Tr(-2, 30, 0)), ("pod", Mc @ Tr(28, 0, 0))]
    t = (92, 72, 62)
    r4_ = lc.shot(f"{PRE}_r4.png", files, ap, **cam(t, (0.80, -0.42, 0.42), 1130), colours=COL, floor=0.0, spp=spp)
    yes = [NAME.get(o, o) for o in OBJ if ok[o]]
    no = [NAME.get(o, o) for o in OBJ if not ok[o]]
    lc.sheet(os.path.join(HERE, f"{SLUG}.png"), "Two claw legs and a lift-off basket on the stock chassis, tools swapped by hand",
             [f"Basket: {ml:.0f} ml, {bn['bricks']} LEGO 2x4 by the volume rule, {len(B)} placed whole under the rim. Rim level with the hip tops (robot stays {hib[2]:.0f} mm high), lifts off by its handle. Mass {M0/1000:.2f} kg, 14 servos, {gp:.0f} g printed.",
              f"Pick to basket checked for: {', '.join(yes) or 'nothing'}{'; NOT: ' + ', '.join(no) if no else ''}. Body shifts {R['shift']} mm first; balance margin {min(allm):.0f} mm on three feet; {len(pb)} poses per object.",
              f"The robot cannot swap tools by itself. Basket on, hips swing {SPLAY-h0:.0f} deg forward and {h1-SPLAY:.0f} back (stock 51 / 115). Servo holes assumed, leads not drawn."],
             [(r1, f"Hero: basket with {len(B)} bricks, handle folded in the rim\nSweep blade on the nose, light pod on a claw, hook and magnet foot on the rear legs"),
              (pa, "Pick: floor to basket with the front left claw\nSee-through: the claw earlier on its way. Dashed: the basket before the shift (arrow drawn 3x)"),
              (r3, "Swap: by hand only. The tool set laid out\nEach slides onto a stock rail and takes one M3 screw; the claws are built in"),
              (r4_, "Pulled apart: stock chassis, basket lifted off with its load, sweep blade, one claw leg\nTool storage is the five rails: nose and four shins")],
             [("chassis", COL["tub"]), ("basket", COL["basket"]), ("handle", COL["handle"]), ("hip bracket", COL["coxa"]), ("thigh", COL["link"]), ("shin / claw", COL["cshin"]), ("finger", COL["finger"]),
              ("micro servo", COL["micro"]), ("rubber", COL["shoe"]), ("rails", COL["rail_nose"]), ("clip-on tools", COL["pod"]), ("leg servos", COL["hip"]), ("LEGO", COL["b_red"])], cols=2)
    print("sheet written")
