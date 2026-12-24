"""Round-4 variant "r4_four_claws" (2026-12-23): FOUR CLAWS. Every leg of the stacked-knee robot ends in the crab claw of
../stack_leg_claw, on a longer shin, so the leg nearest a brick picks it up and the robot does not turn round.
CONCEPT FOR REVIEW ONLY, nothing is ordered.

  claw leg   stack_leg_claw's claw unchanged; between the ankle fork and the claw a 20 mm neck (shin 100 mm, stock 80). The neck
             also frees the ankle: -120..+119 deg, the short claw shin had -111..+85. All four legs are the same leg.
  stance     thigh level, shin plumb, belly 38 mm. Knee and foot servos then stand at the same height (112 mm); a longer shin
             would make the robot taller, a shorter one only loses floor reach. Mode "trade" prints the numbers behind this.
  basket     on the lid between the four hip stacks, scalloped round them, rim just under the knee servos. Front and rear claws
             drop into the middle of it. Lifts out by its rim.
  tools      a rake (left flank, for the front left claw) and a brush (right flank, for the rear right claw), after
             ../r4_long_body. Changes: the handle lies in a fork that is open from below, so the claw comes up under it with the
             ANKLE ALONE and shuts its finger; the longer shin reaches steeper down, so a parked tool stands level with the knees.
             Before a swap the other leg of that side steps its foot forward (hip 65 deg), or its knee servo is in the tool's way.
Changed on the stock chassis: one side window per flank closed and drilled for the dock's foot; the lid's two side screws moved 14 mm.

ASSUMED: everything sprawl_stacked_knee and stack_leg_claw assume (servo case height, shaft offset, screw holes, micro servo
tower, friction 0.5 on TPU, 2 kg.cm micro servo); boards 60 g; 45 g of screws, nuts and leads at the chassis centre; no battery. A
magnet that keeps a parked tool in its fork is NOT drawn. Leads not drawn. Rake and brush ends: PLACEHOLDER shapes. Statics only.

Frames: as stack_leg_claw. "Claw frame" = its shin frame (sole at z = -80); the ankle axis is at z = +EXT in it. Tools are
modelled in the claw frame of the claw that holds them. A leg is always checked as the front left one in a mirrored robot.
Run: SHELL_TMP=<dir> uv run --with cadquery --with mitsuba --with numpy --with scipy --with pillow python r4_four_claws.py [spp | check | trade | reswap | fill] [p1 p2 p3 p4]
  trade first (writes trade.json), then check (slow, cached), then a number to render -> r4_four_claws.png, step/*.step"""
import sys, os, math, json, hashlib
import numpy as np
import cadquery as cq
from scipy.optimize import fsolve
from scipy.spatial import ConvexHull
HERE = os.path.dirname(os.path.abspath(__file__))
for p in ("..", "../stack_leg_claw", "../sprawl_stacked_knee"):
    sys.path.insert(0, os.path.join(HERE, p))
import r4_common as r4
import sprawl_stacked_knee as sk
# ---- the longer shin. All claw parts keep stack_leg_claw's coordinates ("claw frame"); only the ankle axis moves up by EXT.
EXT = 20.0                           # mm added between the ankle fork and the claw: chosen in the trade printed by check
BELLY = 38.0                         # belly above the floor in the drawn stance (stock 28.1)
def thigh_for(ext):                  # thigh angle that gives BELLY with the shin plumb
    return math.degrees(math.asin(max(-1.0, min(1.0, (sk.TIB + ext + sk.ZF0 - BELLY - sk.KZ) / sk.FEM))))
def M_shin(alpha, psi):              # claw frame -> leg frame
    return sk.M_thigh(alpha) @ sk.Tr(sk.FEM, 0, 0) @ sk.Ry_up(90.0 - psi) @ sk.Tr(0, 0, -EXT)
sk.M_shin = M_shin                   # before stack_leg_claw copies the names
sk.A0 = thigh_for(EXT)
sk.PSI0 = 90.0 + sk.A0
sk.FLOOR = sk.ZF0 - BELLY
import stack_leg_claw as sc
from stack_leg_claw import (cc, lc, box, rbox, zc, yc, xc, Rz, Ry_up, Tr, mv, tf, vol, boxed, hits, sweep, extent, M_thigh, XK, KZ, FEM, TIB, XH, YH, XE, XO, XI, NX, YW, YG,
                            ZF0, DZ0, DZ1, BZ, B2Z, SPLAY, RATED, NYLON, TPU, PX, PZ, XM, SOLE_X, Rd, leg_mats, claw_items, claw_hits, at, I4, FR_M, RL_M, RR_M, TMP,
                            GROUPS_C, CLAW_FIXED, CLAW_MOVING, NECK, BAR0, BAR1, PY0, PY1, HY1)
SLUG, PRE = "r4_four_claws", "r4fc"
sc.PRE = PRE
def set_ext(e):                      # used by the shin-length trade: everything that depends on the length
    global EXT, A0, PSI0, FLOOR, WALK
    EXT = e
    A0 = thigh_for(e); PSI0 = 90.0 + A0; FLOOR = ZF0 - BELLY; WALK = (SPLAY, A0, PSI0, 0.0)
    for m in (sk, sc):
        m.A0, m.PSI0, m.FLOOR = A0, PSI0, FLOOR
    sc.WALK = WALK
EXT_CHOSEN = EXT
set_ext(EXT)

# ---- basket (chassis frame) ----
RSW = 33.5                           # scallop radius round each hip axis (the knee cradle sweeps 32), as r4_claw_basket
HX, HW, WT = 80.0, 27.0, 1.6         # half length, half width, wall
RIM = KZ + sk.W / 2 - 0.5            # just under the knee servos' tops
SPIG = 2.7                           # spigot into the lid's window
SPX, SPY = sk.WINX - 0.4, sk.WINY - 0.4

# ---------------------------------------------------------------- the claw shin with a longer neck
def cshin(ext=None):
    e = EXT if ext is None else ext
    s = sc.cshin()
    if e < 1:
        return s
    keep = box(-60, 60, -60, 60, -200, -BAR0)                                         # the claw below its old cross bar stays; the old fork goes
    s = s.intersect(keep)
    s = s.union(box(-NECK, NECK, -PY1, PY1, e - BAR1, e - BAR0))                       # cross bar under the foot servo's end
    zk = min(e - BAR1, 6.0)                                                           # narrow down to here (ankle travel), then it widens to the finger's journal
    cheek = sc.hull2(sc.rect(-NECK, NECK, zk - 1.0, zk), sc.circ(PX, PZ, sc.HUB_R))
    p = sc.ext(cheek, PY0, PY1).union(yc(0, e, 11.0, PY0, PY1)).union(box(-NECK, NECK, PY0, PY1, zk - 1.0, e)).cut(yc(PX, PZ, sc.BOSS_R + 0.3, PY0 - 1, PY1 + 1))       # shaft side: one long plate, ring to the finger's journal
    s = s.union(p).union(yc(0, e, 11.0, -PY1, -PY0)).union(box(-NECK, NECK, -PY1, -PY0, -BAR1, e))
    web = box(-2.0, 2.0, -PY0 - 0.5, PY0 + 0.5, -BAR0 - 0.5, e - BAR1 + 0.5)              # neck web between the plates, one lightening window
    if e >= 14:
        r = min(5.0, (e - 6) / 2 - 1.5)
        web = web.cut(rbox(-3, 3, -10, 10, e / 2 - BAR0 - 2 - r, e / 2 - BAR0 - 2 + r, r * 0.95, "|X"))
    s = s.union(web)
    s = s.cut(yc(0, e, 4.0, -PY1 - 1, PY1 + 1))
    for j in range(4):
        a = math.radians(45 + 90 * j)
        s = s.cut(yc(7 * math.cos(a), e + 7 * math.sin(a), 1.15, -PY1 - 1, PY1 + 1))
    return s

# ---------------------------------------------------------------- basket
def plan(t, z0, z1):                 # the basket's outline inset by t, scalloped round the hips
    w = cq.Workplane("XY").box(2 * (HX - t), 2 * (HW - t), z1 - z0, centered=(True, True, False)).edges("|Z").fillet(3.5 if t < 3 else 1.0)
    for sx in (1, -1):
        for sy in (1, -1):
            w = w.cut(zc(sx * XH, sy * YH, RSW + t, -1, z1 - z0 + 1))
    return w.translate((0, 0, z0))
def cavity():
    return plan(WT, DZ1 + 0.1 + WT, RIM + 5).union(rbox(-SPX + WT, SPX - WT, -SPY + WT, SPY - WT, DZ1 - SPIG + WT, DZ1 + WT + 0.2, 3.0))
def basket_inside():
    return cavity().intersect(box(-100, 100, -100, 100, -50, RIM))
def basket():
    b = plan(0, DZ1 + 0.1, RIM).union(rbox(-SPX, SPX, -SPY, SPY, DZ1 - SPIG, DZ1 + 0.2, 4.6))
    b = b.union(plan(-1.0, RIM - 2.4, RIM)).cut(cavity())                               # rim lip
    for x in np.arange(-27.0, 27.1, 9.0):
        b = b.cut(rbox(x - 2.2, x + 2.2, -HW - 2, HW + 2, DZ1 + 6.0, RIM - 7.0, 2.0, "|Y"))
    for y in (-5.5, 0.0, 5.5):
        b = b.cut(rbox(-HX - 2, HX + 2, y - 1.6, y + 1.6, DZ1 + 6.0, RIM - 7.0, 1.5, "|X"))
    return b
def in_plan(P, t):                   # which plan points lie inside the outline inset by t
    P = np.atleast_2d(P)
    ok = (np.abs(P[:, 0]) <= HX - t) & (np.abs(P[:, 1]) <= HW - t)
    return ok & (np.hypot(np.abs(P[:, 0]) - XH, np.abs(P[:, 1]) - YH) >= RSW + t)

# ---------------------------------------------------------------- test objects
OBJ = ("brick", "brick lengthways", "small brick", "bcap", "wrapper")
O2 = {"brick": (15.8, 11.4), "brick lengthways": (31.8, 11.4), "small brick": (15.8, 11.4), "bcap": (30.0, 12.0), "wrapper": (35.0, 20.0)}       # across the pinch, height
for n_, (w_, h_) in O2.items():
    sc.OBJ2D[n_], sc.OBJ_H[n_] = (sc.rounded(w_, h_, 6.0) if n_ == "wrapper" else sc.rect(-w_ / 2, w_ / 2, 0, h_)), h_
def objects():
    turn = lambda s: s.rotate((0, 0, 0), (0, 0, 1), 90)
    return {"brick": turn(r4.brick()), "brick lengthways": r4.brick(), "small brick": r4.small_brick(), "bcap": r4.cap(), "wrapper": turn(r4.wrapper())}

def grasp_catalogue():               # every holding grasp in the claw's plane; does not depend on the shin length
    f = os.path.join(TMP, "grasps.json")
    if os.path.exists(f):
        return json.load(open(f))
    out = {}
    for o in OBJ:
        L_ = []
        big = o in ("bcap", "wrapper")
        for sig in np.arange(-32.0, 60.0, 2.0 if big else 4.0):
            for hz in (0.3, 1.0, 2.0, 3.5, 5.0, 7.0) + ((9.0, 12.0, 15.0) if o == "wrapper" else ()):
                g = sc.grasp(o, sig, hz, 125.0)
                if g and g["margin"] >= (0 if o == "wrapper" else 3) and (g["rubber"] or o == "wrapper"):
                    L_.append(g)
        out[o] = L_
        print(o, len(L_), sorted({g["sig"] for g in L_}), flush=True)
    json.dump(out, open(f, "w"))
    return out

def leg_for(g, floor=None):          # thigh, shin angle and the object's distance from the hip axis for a grasp, at the drawn body height
    fl = FLOOR if floor is None else floor
    s = math.radians(g["sig"])
    sa = (fl + g["AZ"] + EXT * math.cos(s) - KZ) / FEM
    if abs(sa) > 1:
        return None
    al = math.degrees(math.asin(sa))
    return al, al + 90.0 - g["sig"], XK + FEM * math.cos(math.radians(al)) - g["AX"] + EXT * math.sin(s)
def mesh(s, names, files, info, pts):
    for name in names:
        vs, ts = s[name].val().tessellate(0.04, 0.2)
        V, F = np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts)
        files[name] = os.path.join(TMP, f"{PRE}_{name.replace(' ', '_')}.ply")
        lc.write_flat(files[name], V, F)
        cen = s[name].val().Center()
        info[name] = (s[name].val().Volume(), V.min(0), V.max(0), np.array([cen.x, cen.y, cen.z]))
        pts[name] = V[ConvexHull(V).vertices]

BASE = ("tub", "rail_nose", "deck", "board", "board2", "pillars", "basket")
def solids():
    s = dict(hip=cc.servo_hip(), horn_hip=cc.horns()[0], coxa=sk.coxa(), knee=sk.servo_knee(), horn_knee=sk.discs_y(XK, KZ), link=sk.link(), foot=sk.servo_foot(),
             horn_foot=sk.discs_y(FEM, 0), cshin=cshin(), cap=sc.cap(), shoe=sc.shoe(), micro=sc.micro(), finger=sc.finger(), fpad=sc.fpad(),
             tub=sk.tub(), rail_nose=sk.rail_nose(), deck=sk.deck(), board=sk.board(BZ), board2=sk.board(B2Z), pillars=sk.pillars(), basket=basket())
    s.update(objects())
    return s

def ranges(s, body):
    k = sweep(lambda x: claw_hits(s, body, (SPLAY, x, PSI0, 0.0)), A0)
    j = sweep(lambda x: claw_hits(s, {}, (SPLAY, 20.0, x, 0.0), pairs=(("thigh", "shin"), ("thigh", "finger"))), PSI0, span=235)
    return k, [max(j[0], -120.0), min(j[1], 120.0), j[2], j[3]]

def drop_search(s, body, PTS, others, g, kr, ar, back=False, name="brick"):
    """Front left claw with a brick: poses that let it go inside the basket, thumb sloping 32 deg or more so that it slides off."""
    Mo = sc.obj_matrix(g)
    cb = np.array([[0, 0, 5.7]])
    Pc = np.vstack([PTS[n] for n in CLAW_FIXED if n != "cshin"] + [mv(Rd(g["phi"]), PTS[n]) for n in CLAW_MOVING] + [mv(Mo, PTS[name])])
    cands = []
    for th in np.arange(-4.0, 61.0, 4.0):
        for al in np.arange(76.0, kr[1] + 0.1, 4.0):
            for ps in np.arange(ar[0], -40.0, 4.0):
                M = Tr(XH, YH, 0) @ Rz(th) @ M_shin(al, ps)
                down = math.degrees(math.asin(M[2, 2]))
                ctr = mv(M @ Mo, cb)[0]
                if down < 32.0 or not in_plan(ctr[:2], 9.0)[0] or mv(M, Pc)[:, 2].min() < DZ1 + WT + 1:
                    continue
                cands.append((ctr[0] if back else abs(ctr[0] - 18.0) + 0.5 * abs(ctr[1]) + 0.3 * max(0.0, ctr[2] - 55), float(th), float(al), float(ps), ctr.tolist(), down))
    cands.sort()
    for n, (_, th, al, ps, ctr, down) in enumerate(cands[:80]):
        if held_ok(claw_hits(s, body, (th, al, ps, g["phi"]), others, held=(name, Mo)), name):
            continue
        if [h for h in claw_hits(s, body, (th, al, ps, g["phi"] + 30.0), others) if "finger" in h or "fpad" in h]:
            continue
        return dict(theta=th, alpha=al, psi=ps, centre=ctr, down=down, tried=n + 1, found=len(cands))
    return dict(found=len(cands), tried=min(80, len(cands)), theta=None)

def held_ok(h, held):                # clashes without the contacts that are meant: the object or tool on the pads
    return [x for x in h if not (held and held in x and ("shoe" in x or "fpad" in x))]

def fold_search(s, body, pts, kr, ar):
    """Smallest box (length x width x height) round the robot lying on its belly, all four legs posed alike, each inside its own
    quarter of the plan. Grid 5 deg hip x 5 deg knee x 5 deg ankle, best candidates checked with solids."""
    P = {g: np.vstack([pts[n] for n in GROUPS_C[g]]) for g in ("coxa", "thigh", "shin")}
    th = np.radians(np.arange(-30.0, 181.0, 5.0)); ct, st = np.cos(th)[:, None], np.sin(th)[:, None]
    cands = []
    for al in list(np.arange(math.ceil(kr[0] / 5) * 5, kr[1], 5.0)) + [kr[1]]:
        Qt = mv(M_thigh(al), P["thigh"])
        for ps in [ar[0]] + list(np.arange(math.ceil(ar[0] / 5) * 5, ar[1], 5.0)) + [ar[1]]:
            Q = np.vstack([P["coxa"], Qt, mv(M_shin(al, ps), P["shin"])])
            if Q[:, 2].min() < ZF0:
                continue
            h = max(Q[:, 2].max(), RIM) - ZF0
            X, Y = XH + ct * Q[:, 0] - st * Q[:, 1], YH + st * Q[:, 0] + ct * Q[:, 1]
            for i in np.nonzero((X.min(1) >= 1.0) & (Y.min(1) >= 1.0))[0]:
                xm, ym = X[i].max(), Y[i].max()
                ln, wd = max(NX + sc.RAIL_D, xm) + max(XE, xm), 2 * max(YH + cc.OFF, ym)
                cands.append((ln * wd * h, len(cands), dict(theta=float(np.degrees(th[i])), alpha=float(al), psi=float(ps), length=float(ln), width=float(wd), h=float(h))))
    cands.sort()
    for _, _, r in cands[:120]:
        if not claw_hits(s, body, (r["theta"], r["alpha"], r["psi"], 0.0)):
            return r
    return None

def trade():
    """Shin length: floor band, reach into the basket, torque, folded size, all with the same belly height."""
    rows = []
    cat = grasp_catalogue()["brick"]
    for e in (0.0, 10.0, 20.0, 30.0, 40.0):
        set_ext(e)
        s = solids()
        files, info, pts = {}, {}, {}
        mesh(s, s, files, info, pts)
        body = boxed({n: s[n] for n in BASE})
        stand = held_ok(claw_hits(s, body, WALK), None)
        r = dict(L=TIB + e, alpha=A0, stand=stand)
        if stand:
            print("standing clash", stand, flush=True)
        kr, ar = ranges(s, body) if not stand else ((-36, 112, [], []), (-111, 85, [], []))
        ok = []
        for g in cat:
            q = leg_for(g)
            if q and kr[0] <= q[0] <= kr[1] and ar[0] <= q[1] <= ar[1]:
                ok.append((q[2], q, g))
        ok.sort(key=lambda t: t[0])
        band = []
        for seq in (ok, ok[::-1]):
            for u, q, g in seq:
                if not held_ok(claw_hits(s, body, (SPLAY, q[0], q[1], g["phi"]), held=("brick", sc.obj_matrix(g))), "brick") and not \
                   [h for h in claw_hits(s, body, (SPLAY, q[0], q[1], min(125.0, g["phi"] + 15))) if "finger" in h or "fpad" in h]:
                    band.append((u, g["sig"], q[0], q[1]))
                    break
        g0 = min((g for u, q, g in ok), key=lambda g: abs(g["sig"] - 8)) if ok else None
        dr = drop_search(s, body, pts, None, g0, kr, ar, back=True)
        mo = sum(sc.grams(n, info) / 1000 * (mv(M, info[n][3][None])[0, 0] - XK) / 10 for n, M in [(n, M_thigh(0.0)) for n in ("link", "foot")] + [(n, M_shin(0.0, 0.0)) for n in CLAW_FIXED + CLAW_MOVING])
        lev = (FEM + TIB + e) / 10
        fo = fold_search(s, body, pts, kr, ar)
        top = extent(pts, [(n, Tr(0, 0, -FLOOR) @ M) for n, M in claw_items(I4, WALK, False)])[1][2]
        far = max(b[0] for b in band)
        r.update(knee=kr[:2], ankle=ar[:2], band=band, back=dr, pay=(RATED / 2 - mo) / lev * 1000, far_tq=1.25 / 2 * (far - XK) / 10, fold=[fo["length"], fo["width"], fo["h"]], top=top)
        rows.append(r)
        print(json.dumps(r, default=float), flush=True)
    set_ext(EXT_CHOSEN)
    return rows


# ---------------------------------------------------------------- tools (claw frame) and their docks
HOLD = 14.0                          # finger angle on a handle
OPEN = 48.0                          # finger angle while the claw comes to the handle
ZSTOP = -TIB - 1.2                   # the handle's stop plate, 1.2 mm under the sole
SX0, SX1, SY = -7.5, 1.5, 4.5        # shaft section
ZHEAD, ZTIP = -97.0, -107.0          # start and end of the working end
CKX = 5.0                            # the cheeks end here: the mouth, on the thumb's side
TROUGH = (-94.5, -88.5)             # trough's span along the shaft
DOCK = (-6.0, 111.0, -108.0)         # hip, thigh, shin with a parked tool in the claw
M_DOCK = Tr(XH, YH, 0) @ Rz(DOCK[0]) @ M_shin(DOCK[1], DOCK[2])
FOOTX = (-37.0, -13.0)               # dock bracket's foot on the tub's left flank (a window is closed there)

def hull_solid(P):                   # convex polyhedron round some points
    P = np.asarray(P, float)
    h = ConvexHull(P)
    mid, faces = P.mean(0), []
    for t in h.simplices:
        a, b, d = P[t]
        if np.dot(np.cross(b - a, d - a), a - mid) < 0:
            b, d = d, b
        faces.append(cq.Face.makeFromWires(cq.Wire.makePolygon([cq.Vector(*q) for q in (a, b, d)], close=True)))
    return cq.Workplane(obj=cq.Solid.makeSolid(cq.Shell.makeShell(faces)))

def handle():
    q = sc.rot2(np.array([[XM, -55.0], [XM, -76.5]]), -HOLD, (PX, PZ))                         # the finger pad's face when shut on the handle
    P = [(XM - 0.06, -57.0), (XM - 0.06, ZSTOP), (q[1][0] + 0.06, ZSTOP), (q[1][0] + 0.06, q[1][1]), (q[0][0] + 0.55, q[0][1] - 2.0)]
    h = sc.ext(np.array(P), -12.0, 12.0).union(box(-18.0, CKX, -17.5, 17.5, ZSTOP - 3.0, ZSTOP))      # wedge between the jaws, stop plate under the sole
    for sy in (1.0, -1.0):                                                                     # cheeks beside the thumb, flared at the mouth
        y0, y1 = sorted((sy * 14.5, sy * 17.5))
        ck = box(-18.0, CKX, y0, y1, ZSTOP - 0.1, -65.0)
        wedge = cq.Workplane("XY").workplane(offset=ZSTOP).polyline([(CKX + 0.1, sy * 14.4), (CKX + 0.1, sy * 16.1), (CKX - 8.0, sy * 14.4)]).close().extrude(30)
        h = h.union(ck.cut(wedge))
    return h.union(box(SX0, SX1, -SY, SY, ZHEAD - 0.5, ZSTOP - 2.0))

def rake():                          # PLACEHOLDER working end: a comb in line with the shaft; nothing stands below the shaft, so it slides out over the dock's shelf
    p = handle().union(box(-4.2, SX1, -15.0, 15.0, ZHEAD - 3.0, ZHEAD))
    for y in np.linspace(-13.2, 13.2, 5):
        p = p.union(box(-3.2, SX1, y - 1.8, y + 1.8, ZTIP, ZHEAD - 2.0))
    return p
def brush():
    return handle().union(box(-4.2, SX1, -14.0, 14.0, ZHEAD - 4.0, ZHEAD))
def bristles():                      # PLACEHOLDER
    return hull_solid([(x - 1.0, y * k, z) for z, k in ((ZHEAD - 4.0, 1.0), (ZTIP, 1.06)) for x in (-2.7, 2.5) for y in (-13, 13)])

def dock():                          # chassis frame, left flank
    z0, z1 = TROUGH
    t = box(-2.0, SX1 + 3.0, -SY - 2.6, SY + 2.6, z0, z1)
    slot = cq.Workplane("XY").workplane(offset=z0 - 1).polyline([(SX1 + 0.3, -SY - 0.3), (SX1 + 0.3, SY + 0.3), (-0.4, SY + 0.3), (-2.1, SY + 1.8), (-2.1, -SY - 1.8), (-0.4, -SY - 0.3)]).close().extrude(z1 - z0 + 2)
    t = t.union(box(SX1 + 0.4, 9.2, -18.2, 18.2, z1 - 4.0, z1))                                # yoke and two prongs that carry the cheeks: the claw comes up between them
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * 15.9, sy * 18.2))
        t = t.union(box(CKX + 0.3, 9.2, y0, y1, z1 - 1.0, -66.0))
    foot = box(FOOTX[0], FOOTX[1], YW + 0.1, YW + 3.1, -5.0, 22.0)
    P = mv(M_DOCK, np.array([(x, y, z) for x in (SX1 + 1.0, SX1 + 2.9) for y in (-SY - 2.5, SY + 2.5) for z in (z0 + 0.5, z1 - 0.5)]))
    arm = hull_solid([tuple(q) for q in P] + [(x, YW + 0.1 + d, z) for x in (FOOTX[0] + 6.5, FOOTX[1] - 6.5) for d in (0, 3) for z in (2.0, 15.0)])
    p = foot.union(arm).union(tf(t, M_DOCK)).cut(tf(slot, M_DOCK))
    p = p.cut(box(-80, 40, 0, YW + 0.1, -20, DZ1 + 0.3))
    for x in (FOOTX[0] + 3.4, FOOTX[1] - 3.4):
        p = p.cut(yc(x, 8.0, 1.7, YW - 1, YW + 4)).cut(yc(x, 8.0, 3.2, YW + 3.2, YW + 40))
    return p

BOSSX = 14.0                         # the lid's side screws move from the middle to here (left front, right rear): the claw comes down at the middle
def tub():                           # stock tub; one window per flank closed and drilled for the dock's foot (2 x M3, nuts inside), side bosses moved
    t = sk.tub()
    for S in (1.0, -1.0):
        b = lambda xa, xb, ya, yb, za, zb: box(*sorted((S * xa, S * xb)), *sorted((S * ya, S * yb)), za, zb)
        t = t.cut(b(-5, 5, YW, YW + 8, 10, DZ0 + 1))
        t = t.union(b(-45.0, -7.0, sk.YB, YW, 2.0, 22.0)).union(b(7.0, BOSSX + 6.5, sk.YB, YW, 2.0, 22.0)).union(b(BOSSX - 4.5, BOSSX + 4.5, YW - 0.5, YW + 7.0, 12.0, DZ0))
        t = t.cut(zc(S * BOSSX, S * (YW + 3.5), 1.7, 11.0, DZ0 + 1)).cut(b(BOSSX - 2.9, BOSSX + 2.9, YW + 0.6, YW + 8.5, 23.0, 25.7))
        for x in (FOOTX[0] + 3.4, FOOTX[1] - 3.4):
            t = t.cut(yc(S * x, 8.0, 1.7, *sorted((S * (sk.YB - 1), S * (YW + 1)))))
    return t
def deck():
    d = sk.deck()
    for S in (1.0, -1.0):
        d = d.cut(box(-6, 6, *sorted((S * YW, S * (YW + 9))), DZ0 - 1, DZ1 + 1))
        x0, x1 = sorted((S * (BOSSX - 4.5), S * (BOSSX + 4.5)))
        d = d.union(rbox(x0, x1, *sorted((S * (YW - 6), S * (YW + 7))), DZ0, DZ1, 2.0)).cut(zc(S * BOSSX, S * (YW + 3.5), 1.7, DZ0 - 1, DZ1 + 1))
        d = d.cut(cq.Workplane("XY").circle(3.2).workplane(offset=-1.6).circle(1.7).loft().translate((S * BOSSX, S * (YW + 3.5), DZ1 + 0.01)))
    return d

# ---------------------------------------------------------------- build
BODY = ("tub", "rail_nose", "deck", "board", "board2", "pillars", "basket", "dock", "dock_r")
sc.BODY = sk.BODY = BODY
sc.GROUPS_S = GROUPS_C
hexs = lambda c: "#%02x%02x%02x" % tuple(int(255 * v) for v in c)
CK = ("b_red", "b_yellow", "b_blue", "s_red", "s_yellow", "s_blue")
COL = dict(sc.COLOURS, basket="#f7f3e8", dock="#e3b63c", dock_r="#e3b63c", rake="#f0562e", brush="#f0562e", bristles="#2b2b2b", bcap="#f08a24", wrapper="#c9ced6")
for k_, v_ in dict(red=r4.RED, yellow=r4.YELLOW, blue=r4.BLUE).items():
    COL["b_" + k_] = COL["s_" + k_] = hexs(v_)
COL.update({"brick": COL["b_red"], "brick lengthways": COL["b_red"], "small brick": COL["b_yellow"]})
lc.ROUGH.update({n: 0.16 for n in CK + ("brick",)}, basket=0.3, rake=0.3, brush=0.3, dock=0.3, dock_r=0.3, bristles=0.6)
def build():
    s = solids()
    s.update(tub=tub(), deck=deck(), dock=dock(), rake=rake(), brush=brush(), bristles=bristles())
    s["dock_r"] = s["dock"].rotate((0, 0, 0), (0, 0, 1), 180)
    for k in ("red", "yellow", "blue"):
        s["b_" + k], s["s_" + k] = r4.brick(), r4.small_brick()
    files, info, pts = {}, {}, {}
    mesh(s, s, files, info, pts)
    return s, files, info, pts

# ---------------------------------------------------------------- stance: body moved by shift, feet stay
SIGN = dict(FL=(1, 1), FR=(1, -1), RL=(-1, 1), RR=(-1, -1))
MIR = {k: np.diag([a, b, 1.0, 1.0]) for k, (a, b) in SIGN.items()}
def foot_goal(hip=SPLAY):
    p, a = sc.sole_pt(A0, PSI0), math.radians(hip)
    return np.array([p[0] * math.cos(a), p[0] * math.sin(a), p[2]])
def leg_ik(k, shift, hip=SPLAY):
    sx, sy = SIGN[k]
    g = foot_goal(hip) - np.array([sx * shift[0], sy * shift[1], 0])
    r = math.hypot(g[0], g[1])
    f = lambda q: (lambda p: (p[0] - r, p[2] - g[2]))(sc.sole_pt(q[0], q[1]))
    q = fsolve(f, (A0, PSI0))
    assert max(abs(v) for v in f(q)) < 1e-6
    return math.degrees(math.atan2(g[1], g[0])), float(q[0]), float(q[1]), 0.0
STEP = 65.0                          # before a swap the other leg of that side steps to this hip angle, out of the tool's way
SWAP_SH = (-6.0, -10.0)              # body shift during a swap by the front left claw; the rear right claw's is the same turned half round
def swap_shift(k="FL"):
    return SWAP_SH if k == "FL" else (-SWAP_SH[0], -SWAP_SH[1])
def swap_poses(k="FL"):              # standing poses during a swap by leg k
    j = dict(FL="RL", RR="FR")[k]
    return {q: leg_ik(q, swap_shift(k), STEP if q == j else SPLAY) for q in SIGN}
def swap_feet(k="FL"):
    P = swap_poses(k)
    return [np.array(mv(MIR[q] @ leg_mats(*P[q])["shin"], np.array([[SOLE_X, 0, -TIB]]))[0][:2]) for q in SIGN if q != k]
def feet_xy(shift, lift=None):
    f = foot_goal()
    return [np.array([sx * (XH + f[0]), sy * (YH + f[1])]) - np.array(shift) for k, (sx, sy) in SIGN.items() if k != lift]
def scene(poses=None, shift=(0.0, 0.0), held=None, tools=("rake", "brush")):
    """Everything with matrices in the body frame. poses {leg: pose}; held {leg: [(solid, claw-frame matrix)]}; tools: the parked ones."""
    poses, held = poses or {}, held or {}
    it = [(n, I4) for n in BODY]
    for k in SIGN:
        p = tuple(poses.get(k) or leg_ik(k, shift))
        it += claw_items(MIR[k], p, False)
        it += [(n, MIR[k] @ leg_mats(*p)["shin"] @ M) for n, M in held.get(k, [])]
    if "rake" in tools:
        it.append(("rake", M_DOCK))
    if "brush" in tools:
        it += [(n, MIR["RR"] @ M_DOCK) for n in ("brush", "bristles")]
    return it
SCREWS_G = 45.0                      # ASSUMED: screws, nuts, leads at the chassis centre
def grams(n, info):
    if n in ("hip", "knee", "foot"):
        return r4.SERVO_G
    if n in ("board", "board2"):
        return r4.BOARDS_G / 2
    if n in r4.MASS or n in ("brick lengthways", "bcap"):
        return {"brick lengthways": 2.3, "bcap": r4.MASS["cap"]}.get(n) or r4.MASS[n]
    return {"micro": r4.MICRO_G, "pillars": 6.0, "bristles": 1.5}.get(n, 0.0 if n.startswith("horn") else info[n][0] / 1000 * (TPU if n in ("shoe", "fpad") else NYLON))
def com_of(info, items, load=0.0):
    it = [(grams(n, info), mv(M, info[n][3][None])[0]) for n, M in items]
    return r4.com(it + [(SCREWS_G, (0, 0, 12.0))] + ([(load, (0.0, 0.0, 48.0))] if load else []))

def mirrored(d, ax):                 # placed solids mirrored: a leg is always checked as the front left one in a mirrored robot
    if not ax:
        return d
    out = {}
    for n, v in d.items():
        q = v[0]
        for a in ax:
            q = q.mirror(a)
        out[n] = q
    return boxed(out)
AX = dict(FL=(), FR=("XZ",), RL=("YZ",), RR=("YZ", "XZ"))
def others_for(s, k, st):            # the three standing legs as seen from leg k, k turned into the front left one
    out = {}
    for j, p in st.items():
        if j == k:
            continue
        ax = [a for a in ("YZ", "XZ") if (a in AX[k]) != (a in AX[j])]
        g = sc.claw_groups(s, *p)
        out.update({f"leg {j} {n}": v for q in g for n, v in mirrored(g[q], ax).items()})
    return boxed({n: v[0] for n, v in out.items()})
def lerp(a, b, n):
    return [tuple(np.array(a) + (np.array(b) - np.array(a)) * t) for t in np.linspace(0, 1, n + 1)[1:]]
def pick_path(th, q, g, dr):
    ph = g["phi"]
    a, e = (th, q[0], q[1], ph), (dr["theta"], dr["alpha"], dr["psi"], ph)
    up, top, over = (th, 45.0, 62.0, ph), (th, 95.0, 25.0, ph), (dr["theta"], dr["alpha"], -60.0, ph)
    return [a] + lerp(a, up, 4) + lerp(up, top, 3) + lerp(top, over, 4) + lerp(over, e, 3)
def stance_search(s, body, pts, info, kr, ar, mode, kg):
    lowfix = min(info[n][1][2] for n in BODY + GROUPS_C["fixed"] + GROUPS_C["coxa"])
    topfix = max(info[n][2][2] for n in BODY + GROUPS_C["fixed"] + GROUPS_C["coxa"])
    Pt = np.vstack([pts[n] for n in GROUPS_C["thigh"]])
    Ps = np.vstack([pts[n] for n in ("cshin", "cap", "micro", "finger", "fpad")])
    c = []
    for al in np.arange(kr[0], kr[1] + 0.01, 1.0):
        zt = mv(M_thigh(al), Pt)[:, 2]
        for ps in np.arange(ar[0], ar[1] + 0.01, 1.0):
            Ms = M_shin(al, ps)
            fl, zs = mv(Ms, pts["shoe"])[:, 2].min(), mv(Ms, Ps)[:, 2]
            if min(lowfix, zt.min()) < fl + 5 or zs.min() < fl + 1.5:
                continue
            x = sc.sole_pt(al, ps)[0]; tq = kg / 2 * abs(x - XK) / 10
            r = dict(alpha=float(al), psi=float(ps), floor=float(fl), h=float(max(topfix, zt.max(), zs.max()) - fl), belly=float(lowfix - fl), tq=float(tq))
            if x > XK and tq <= (RATED if mode == "crouch" else RATED / 2):
                c.append((round(r["h"] * 2) if mode == "crouch" else -round(r["belly"] * 2), tq, len(c), r))
    c.sort()
    for n, (_, _, _, r) in enumerate(c[:60]):
        if not claw_hits(s, body, (SPLAY, r["alpha"], r["psi"], 0.0)):
            return dict(r, tried=n + 1)
    return None

if __name__ == "__main__" and "trade" in sys.argv:
    sc.use(GROUPS_C)
    json.dump(trade(), open(os.path.join(TMP, "trade.json"), "w"), default=float)
    raise SystemExit

# ---------------------------------------------------------------- the slow analysis
MARGIN = 12.0                        # least balance margin asked for
G_PAD = Tr(XM, 0, -68.0) @ np.array([[0, 0, -1, 0], [0, 1, 0, 0], [1, 0, 0, 0], [0, 0, 0, 1.0]])    # middle of the thumb pad, z = the direction the pad closes on the handle
def dock_path():                     # the ankle alone, 1 mm steps of the pad along its push axis, 16 mm to 0; last pose seated
    r = -mv(M_shin(0, 90) , np.array([[0, 0, -68.0]]))[0, 2] + mv(M_shin(0, 90), np.array([[0, 0, EXT]]))[0, 2]
    return [(DOCK[0], DOCK[1], DOCK[2] - math.degrees(math.asin(k / r))) for k in range(16, -1, -1)]

OUT_ = [(111, -108), (109, -108), (107, -108), (105, -110), (103, -112), (101, -114), (99, -114), (97, -112), (95, -110), (93, -108), (91, -106), (89, -104)]   # found by a 2 deg grid search with solids
def lift_path():                     # out of the dock with knee and ankle, then the whole leg over to the front
    a, b, c = (DOCK[0], 89.0, -60.0, HOLD), (DOCK[0], 95.0, -10.0, HOLD), (SPLAY, 92.0, 20.0, HOLD)
    out = [(DOCK[0], float(x), float(y), HOLD) for x, y in OUT_]
    return out + lerp(out[-1], a, 4) + lerp(a, b, 3) + lerp(b, c, 3) + lerp(c, (SPLAY, 20.0, 40.0, HOLD), 5)

def swap_part(s, body, PTS, info, R, kr, ar):
    parked = {"parked rake": tf(s["rake"], M_DOCK), "parked brush": tf(s["brush"], MIR["RR"] @ M_DOCK), "parked bristles": tf(s["bristles"], MIR["RR"] @ M_DOCK)}
    bodyT = boxed(dict({n: v[0] for n, v in body.items()}, **parked))
    bR = {k: mirrored(bodyT, AX[k]) for k in ("FL", "RL")}
    # --- tool swap first: it fixes the dock
    dk = dock_path()
    oth = others_for(s, "FL", swap_poses("FL"))
    R["step_hits"] = [h for t in np.arange(SPLAY, STEP + 1, 7.0) for h in claw_hits(s, bR["RL"], (float(t), A0, PSI0, 0.0))]
    R["step_hits"] += [h for j in ("FR", "RL", "RR") for h in claw_hits(s, mirrored(bodyT, AX[j]), swap_poses("FL")[j])]
    R["dock"] = dk
    R["dock_hits"] = [claw_hits(s, bR["FL"], p + (OPEN,), oth) for p in dk]
    R["dock_err"] = r4.insertion([leg_mats(*p)["shin"] @ G_PAD for p in dk], M_DOCK @ G_PAD)
    R["dock_ang"] = DOCK[2] - dk[1][2]
    nor = {k: v for k, v in bR["FL"].items() if k != "parked rake"}
    R["parked_bad"] = hits({"parked rake": bR["FL"]["parked rake"]}, nor)
    R["shut_hits"] = held_ok(claw_hits(s, nor, DOCK + (HOLD,), oth, held=("rake", I4)), "rake")
    print("dock", R["dock_err"], R["dock_hits"], "parked", R["parked_bad"], "shut", R["shut_hits"], flush=True)
    lift = lift_path()
    R["lift"] = lift
    R["lift_hits"] = [held_ok(claw_hits(s, nor, p, oth, held=("rake", I4)), "rake") for p in lift]
    # room: the open claw moved off its path at each step until it touches the handle or the dock
    R["room"] = []
    stat = [s["rake"], tf(s["dock"], np.linalg.inv(M_DOCK))]
    for i in (1, 6, 11, 15):
        P, row = np.linalg.inv(M_DOCK) @ leg_mats(*dk[i])["shin"], []
        for dy, dz in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            q = 0.0
            while q < 10 and not any(vol(tf(s[n], Tr(0, dy * (q + 0.5), dz * (q + 0.5)) @ P @ (Rd(OPEN) if n in CLAW_MOVING else I4)), o) > 0.5 for n in ("shoe", "cshin", "finger", "fpad") for o in stat):
                q += 0.5
            row.append(q)
        R["room"].append([R["dock_err"][i][0]] + row)
    # the rear right claw and the brush: the same solids turned half round; its body differs only by the nose
    bRR = {k: v for k, v in mirrored(bodyT, AX["RR"]).items()}
    oRR = others_for(s, "RR", swap_poses("RR"))
    R["rear_dock_hits"] = [claw_hits(s, bRR, dk[i] + (OPEN,), oRR) for i in (0, 9, 16)] + [held_ok(claw_hits(s, {k: v for k, v in bRR.items() if "br" not in k}, lift[i], oRR, held=("brush", I4)), "brush") for i in (0, 5, 12, 18, 24)]
    print("lift", R["lift_hits"], "room", R["room"], "rear", R["rear_dock_hits"], flush=True)
    # rake on the floor, farthest clear pose
    best = []
    for sig in np.arange(20.0, 76.0, 2.5):
        low = mv(Ry_up(sig), PTS["rake"])[:, 2].min()
        sa = (FLOOR + 0.3 - low + EXT * math.cos(math.radians(sig)) - KZ) / FEM
        if abs(sa) < 1:
            al = math.degrees(math.asin(sa)); p = (SPLAY, al, al + 90 - sig, HOLD)
            if kr[0] <= al <= kr[1] and ar[0] <= p[2] <= ar[1]:
                best.append((float(np.hypot(*(mv(leg_mats(*p)["shin"], PTS["rake"])[:, :2] - (XH, YH)).T).max()), p))
    R["rake_floor"] = next((b for b in sorted(best, reverse=True) if not held_ok(claw_hits(s, nor, b[1], oth, held=("rake", I4)), "rake")), None)
    print("rake floor", R["rake_floor"], flush=True)
    # swap balance: one foot has stepped, then the body shifts by SWAP_SH
    sp, sf = swap_poses("FL"), swap_feet("FL")
    R["swap_margin"] = min([r4.balance_margin(com_of(info, scene(dict(sp, FL=tuple(p) + (OPEN,))))[1], sf) for p in dk] +
                           [r4.balance_margin(com_of(info, scene(dict(sp, FL=p), (0, 0), {"FL": [("rake", I4)]}, ("brush",)))[1], sf) for p in lift + ([R["rake_floor"][1]] if R["rake_floor"] else [])])
    print("swap margin", R["swap_margin"], flush=True)
    return oth

def analysis(s, body, PTS, info):
    R = {}
    parked = {"parked rake": tf(s["rake"], M_DOCK), "parked brush": tf(s["brush"], MIR["RR"] @ M_DOCK), "parked bristles": tf(s["bristles"], MIR["RR"] @ M_DOCK)}
    bodyT = boxed(dict({n: v[0] for n, v in body.items()}, **parked))
    bR = {k: mirrored(bodyT, AX[k]) for k in ("FL", "RL")}
    st0 = {k: leg_ik(k, (0, 0)) for k in SIGN}
    R["hip"] = sweep(lambda t: claw_hits(s, bR["FL"], (t, A0, PSI0, 0.0), others_for(s, "FL", st0)), SPLAY)
    R["hip_rl"] = sweep(lambda t: claw_hits(s, bR["RL"], (t, A0, PSI0, 0.0), others_for(s, "RL", st0)), SPLAY)
    kr, ar = ranges(s, body)
    R["knee"], R["ankle"] = kr, ar
    R["finger"] = sc.finger_limit(s, {}, WALK, own=True)
    print("ranges", R["hip"], R["hip_rl"], kr, ar, R["finger"], flush=True)
    oth = swap_part(s, body, PTS, info, R, kr, ar)
    # --- grasps, picks, drops, for the front left and the rear left claw
    cat = grasp_catalogue()
    R["pick"] = {}
    for k in ("FL", "RL"):
        o0 = others_for(s, k, st0)
        gb = min((g for g in cat["brick"] if g["sig"] in (8.0, 12.0)), key=lambda g: -g["margin"])
        q = leg_for(gb)
        dr = drop_search(s, bR[k], PTS, o0, gb, kr, ar)
        bk = drop_search(s, bR[k], PTS, o0, gb, kr, ar, back=True)
        r = dict(g=gb, q=q, drop=dr, back=bk)
        print(k, "drop", dr, "back", bk, flush=True)
        path = pick_path(SPLAY, q, gb, dr)
        for d in np.arange(0.0, 45.0, 1.0):
            sh = (-0.55 * d * SIGN[k][0], -0.83 * d)
            ms = [r4.balance_margin(com_of(info, scene({k: p}, sh, {k: [("brick", sc.obj_matrix(gb))]}))[1], feet_xy(sh, k)) for p in path]
            if min(ms) >= MARGIN:
                break
        st = {j: leg_ik(j, sh) for j in SIGN}
        oth_ = others_for(s, k, st)
        full = 2.3 * R0["bricks"]
        r.update(path=path, shift=sh, margins=ms, full=min(r4.balance_margin(com_of(info, scene({k: p}, sh), full)[1], feet_xy(sh, k)) for p in path))
        r["hits"] = [held_ok(claw_hits(s, bR[k], p, oth_, held=("brick", sc.obj_matrix(gb))), "brick") for p in path]
        r["stance_hits"] = [h for j in SIGN if j != k for h in claw_hits(s, mirrored(bodyT, AX[j]), st[j], None)]
        r["foot_tq"] = max(1.3 * abs(sc.sole_pt(st[j][1], st[j][2])[0] - XK) / 10 * 0.6 for j in SIGN if j != k)
        print(k, "shift", sh, min(ms), r["hits"], r["stance_hits"], flush=True)
        r["obj"] = {}
        for o in OBJ:
            c = sorted(cat[o], key=lambda g: (-g["rubber"], -min(g["margin"], 8.0), abs(g["sig"] - 12)))
            res = None
            for g in c[:6]:
                qo = leg_for(g)
                if not qo:
                    continue
                pp = [(SPLAY, qo[0], qo[1], g["phi"])] + [tuple(p[:3]) + (g["phi"],) for p in path[1:]]
                h = [held_ok(claw_hits(s, bR[k], p, oth_, held=(o, sc.obj_matrix(g))), o) for p in pp]
                res = dict(margin=g["margin"], sig=g["sig"], phi=g["phi"], rubber=g["rubber"], bad=[x for x in h if x])
                if res["bad"]:                                                             # too big for the brick's drop pose: look for its own
                    do = drop_search(s, bR[k], PTS, oth_, g, kr, ar, name=o)
                    if do.get("theta") is not None:
                        pp = pick_path(SPLAY, qo, g, do)
                        h = [held_ok(claw_hits(s, bR[k], p, oth_, held=(o, sc.obj_matrix(g))), o) for p in pp]
                        res.update(bad=[x for x in h if x], own_drop=do["centre"])
                if not res["bad"]:
                    break
            r["obj"][o] = res
        print(k, "objects", r["obj"], flush=True)
        # --- the floor this claw can pick from without moving a foot
        bys = {}
        for g in cat["brick"]:
            if g["sig"] not in bys or g["margin"] > bys[g["sig"]]["margin"]:
                bys[g["sig"]] = g
        ths = np.arange(-12.0, 163.0, 7.0)
        tab = []
        for sig in sorted(bys):
            g = bys[sig]; q_ = leg_for(g)
            if not q_ or not (kr[0] <= q_[0] <= kr[1] and ar[0] <= q_[1] <= ar[1]):
                continue
            row = []
            for t in ths:
                p = (float(t), q_[0], q_[1], g["phi"])
                row.append(not held_ok(claw_hits(s, bR[k], p, oth_, held=("brick", sc.obj_matrix(g))), "brick") and
                           not [h for h in claw_hits(s, bR[k], p[:3] + (min(R["finger"][0], g["phi"] + 15),), oth_) if "finger" in h or "fpad" in h])
            tab.append((q_[2], sig, row))
        r["ths"], r["tab"] = ths, tab
        for u, sig, row in tab:
            print(f"   u {u:5.1f} lean {sig:+.0f} " + "".join("#" if v else "." for v in row), flush=True)
        R["pick"][k] = r
    KG = R0["mass"] / 1000
    R["crouch"], R["tall"] = stance_search(s, body, PTS, info, kr, ar, "crouch", KG), stance_search(s, body, PTS, info, kr, ar, "tall", KG)
    R["fold"] = fold_search(s, bodyT, PTS, kr, ar)
    c = sorted((-sc.sole_pt(al, ps)[2], float(al), float(ps)) for al in np.arange(kr[0], kr[1] + .01, 2.0) for ps in np.arange(ar[0], ar[1] + .01, 3.0))
    R["high"] = next(((-z - FLOOR, a, p) for z, a, p in c[:60] if not claw_hits(s, bodyT, (SPLAY, a, p, 0.0), oth)), None)
    R["lid"] = sc.lid_space(s, R["hip"][:2], R["hip_rl"][:2])
    print("crouch", R["crouch"], "tall", R["tall"], "fold", R["fold"], "high", R["high"], "lid", R["lid"], flush=True)
    return R
R0 = {}

# ---------------------------------------------------------------- floor area
AR = 1.0                             # mm per raster cell
def area_masks(R):                   # {leg: mask} on one world raster (robot centre before the shift at the middle)
    from PIL import Image, ImageDraw
    N = 520; out = {}
    for k in SIGN:
        src = R["pick"]["FL" if k in ("FL", "RR") else "RL"]                                  # RR is FL turned half round, FR is RL turned half round
        kk = "FL" if k in ("FL", "RR") else "RL"
        half = -1.0 if k in ("RR", "FR") else 1.0
        im = Image.new("1", (N, N)); d = ImageDraw.Draw(im)
        def P(u, t):
            a = math.radians(t)
            x, y = SIGN[kk][0] * (XH + u * math.cos(a)) + src["shift"][0], SIGN[kk][1] * (YH + u * math.sin(a)) + src["shift"][1]
            return (N / 2 + half * x / AR, N / 2 - half * y / AR)
        tab, ths = src["tab"], src["ths"]
        for (u0, _, r0), (u1, _, r1) in zip(tab, tab[1:]):
            for i in range(len(ths) - 1):
                if r0[i] and r0[i + 1] and r1[i] and r1[i + 1]:                                # a cell counts only if all four corners are clear
                    tt = np.linspace(ths[i], ths[i + 1], 5)
                    d.polygon([P(u0, t) for t in tt] + [P(u1, t) for t in tt[::-1]], fill=1)
        out[k] = np.array(im)
    return out
def bearings(m):                     # share of the directions round the robot's centre that hold a pickable spot
    y, x = np.nonzero(m)
    n = m.shape[0] / 2
    return len(set(np.floor(np.degrees(np.arctan2(n - y, x - n)) / 2).astype(int))) / 180.0

def bricks_in(count, seed=4):        # bricks for the pictures: random turns, each lowered to the lowest free place (no physics)
    rng = np.random.default_rng(seed)
    placed, out = [], []
    Rx = lambda a: np.array([[1, 0, 0, 0], [0, math.cos(math.radians(a)), -math.sin(math.radians(a)), 0], [0, math.sin(math.radians(a)), math.cos(math.radians(a)), 0], [0, 0, 0, 1.0]])
    def apart(A, B):
        d = B[0] - A[0]
        ax = [*A[1].T, *B[1].T] + [np.cross(u, v) for u in A[1].T for v in B[1].T]
        return any(abs(d @ n) > sum(abs(X[1][:, i] @ n) * X[2][i] for X in (A, B) for i in range(3)) for n in ax if n @ n > 1e-6)
    z0 = DZ1 + 0.1 + WT
    for i in range(count):
        small = i % 5 == 3
        h = np.array([8.0 if small else 16.0, 8.0, 5.8])
        best = None
        for _ in range(160):
            x, y = rng.uniform(-55, 55), rng.uniform(-24, 24)
            M = Rz(rng.uniform(0, 360)) @ Rx(rng.choice([0, 0, 90, 12, -10, 180 if i > 8 else 0]))
            cor = np.array([[a * h[0], b * h[1], c_ * h[2]] for a in (-1, 1) for b in (-1, 1) for c_ in (-1, 1)]) @ M[:3, :3].T
            if not in_plan(np.vstack([cor[:, :2] + (x, y)] + [(cor[a, :2] + cor[b, :2]) / 2 + (x, y) for a in range(8) for b in range(a)]), WT + 0.4).all():
                continue
            z = z0 + 0.2 - cor[:, 2].min()
            while not all(apart((np.array([x, y, z]), M[:3, :3], h), q) for q in placed):
                z += 1.0
            if best is None or z < best[0]:
                best = (z, x, y, M, (z + cor[:, 2]).max())
        if best is None:
            continue
        z, x, y, M, top = best
        placed.append((np.array([x, y, z]), M[:3, :3], h))
        out.append((("s_" if small else "b_") + ("red", "blue", "yellow")[i % 3], Tr(x, y, z) @ M @ Tr(0, 0, -5.7), top))
    return out

def fill_study(s, PTS, R):           # mode "fill": is there any drop pose that keeps the claw out of a full basket's bricks?
    g = R["pick"]["FL"]["g"]; Mo = sc.obj_matrix(g); kr, ar = R["knee"], R["ankle"]
    B=min((bricks_in(12,sd) for sd in range(12)),key=lambda b:(-len(b),max(q[2] for q in b)))
    B=sorted(B,key=lambda q:q[2]); print([round(q[2]-RIM,1) for q in B])
    pile=[boxed({f"pile{i}":tf(s[n],M)}) for i,(n,M,_) in enumerate(B)]
    body={k:v for k,v in boxed({n:s[n] for n in BODY}).items() if k in("basket","deck","tub")}
    Pc=np.vstack([PTS[n] for n in CLAW_FIXED if n!="cshin"]+[mv(Rd(g["phi"]),PTS[n]) for n in CLAW_MOVING]+[mv(Mo,PTS["brick"])])
    out=[]
    for th in np.arange(0.,61.,6.):
      for al in np.arange(64.,kr[1]+.1,6.):
        for ps in np.arange(ar[0],-40.,5.):
          M=Tr(XH,YH,0)@Rz(th)@M_shin(al,ps); down=math.degrees(math.asin(M[2,2])); c=mv(M@Mo,np.array([[0,0,5.7]]))[0]
          if down<32 or not in_plan(c[:2],9.0)[0] or mv(M,Pc)[:,2].min()<DZ1+WT+1: continue
          p=(th,al,ps,g["phi"])
          if held_ok(claw_hits(s,body,p,held=("brick",Mo)),"brick"): continue
          if [h for h in claw_hits(s,body,(th,al,ps,g["phi"]+30)) if "finger" in h or "fpad" in h]: continue
          G=sc.claw_groups(s,*p,held=("brick",Mo)); G2=sc.claw_groups(s,th,al,ps,g["phi"]+30)
          t=[i for i,b in enumerate(pile) if any(hits(b,G[w]) for w in("shin","finger","held")) or hits(b,G2["finger"])]
          out.append((min(t) if t else 12,-len(t),p,c.round(0).tolist(),round(down)))
    out.sort(key=lambda q:q[:2],reverse=True); print(len(out)); [print(o) for o in out[:6]]
    print("fewest touched",max(out,key=lambda q:q[1]))

PRINTED = (("tub", 1), ("deck", 1), ("basket", 1), ("dock", 2), ("coxa", 4), ("link", 4), ("cshin", 4), ("cap", 4), ("finger", 4), ("rake", 1), ("brush", 1))
if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 48
    sc.use(GROUPS_C)
    s, files, info, PTS = build()
    print("solids", {n: len(s[n].solids().vals()) for n in ("tub", "basket", "dock", "rake", "brush", "cshin")}, flush=True)
    body = boxed({n: s[n] for n in BODY})
    ml = basket_inside().val().Volume() / 1000
    bn = r4.basket_numbers(0, 0, 0, ml)
    items0 = scene()
    mass, com0 = com_of(info, items0)
    R0.update(mass=mass, bricks=bn["bricks"])
    key = hashlib.md5(open(os.path.abspath(__file__)).read().split("import sys, os")[1].split("R0 = {}")[0].encode()).hexdigest()
    cache = os.path.join(TMP, f"{PRE}_analysis.json")
    R = json.load(open(cache)) if os.path.exists(cache) else {}
    if "reswap" in sys.argv:         # only the swap again, on the saved rest
        swap_part(s, body, PTS, info, R, R["knee"][:2], R["ankle"][:2])
        R["key"] = key
        json.dump(R, open(cache, "w"), default=lambda v: v.tolist() if hasattr(v, "tolist") else float(v))
        R = json.load(open(cache))
    if R.get("key") != key and "draw" not in sys.argv:
        bad = hits({k: body[k] for k in ("basket", "dock", "dock_r")}, {k: v for k, v in body.items() if k not in ("basket", "dock", "dock_r")}) + hits({"basket": body["basket"]}, {"dock": body["dock"]})
        print("chassis, basket, docks against each other:", bad or "none", flush=True)
        R = analysis(s, body, PTS, info)
        R["body_bad"], R["key"] = bad, key
        json.dump(R, open(cache, "w"), default=lambda v: v.tolist() if hasattr(v, "tolist") else float(v))
        R = json.load(open(cache))
    if "fill" in sys.argv:
        fill_study(s, PTS, R)
        raise SystemExit
    TRD = json.load(open(os.path.join(TMP, "trade.json"))) if os.path.exists(os.path.join(TMP, "trade.json")) else []
    KG = mass / 1000
    h, hr, k, j = R["hip"], R["hip_rl"], R["knee"], R["ankle"]
    stand = [(n, Tr(0, 0, -FLOOR) @ M) for n, M in items0]
    legs_only = [q for q in stand if q[0] not in ("rake", "brush", "bristles", "dock", "dock_r")]
    lo, hi = extent(PTS, legs_only)
    lt, ht = extent(PTS, stand)
    blo, bhi = extent(PTS, [(n, Tr(0, 0, -FLOOR)) for n in BODY if not n.startswith("dock")])
    kneetop = info["knee"][2][2] - FLOOR
    legtop = extent(PTS, [(n, Tr(0, 0, -FLOOR) @ M) for n, M in claw_items(I4, WALK, False)])[1][2]
    park = extent(PTS, [q for q in stand if q[0] in ("rake", "brush", "bristles", "dock", "dock_r")])[1][2]
    f_ = foot_goal()
    L_ = TIB + EXT
    FLp, RLp = R["pick"]["FL"], R["pick"]["RL"]
    masks = area_masks(R)
    cm = lambda m: float(m.sum()) * AR * AR / 100
    m2, m4 = masks["FL"] | masks["FR"], masks["FL"] | masks["FR"] | masks["RL"] | masks["RR"]
    a2, a4 = cm(m2), cm(m4)
    b2, b4 = bearings(m2), bearings(m4)
    print(f"overall standing: {hi[0]-lo[0]:.0f} x {hi[1]-lo[1]:.0f} x {hi[2]:.0f} mm without tools; tools parked {ht[0]-lt[0]:.0f} x {ht[1]-lt[1]:.0f} x {ht[2]:.0f} (stock 279 x 229 x 102)")
    print(f"chassis: {bhi[0]-blo[0]:.0f} x {2*(YH+cc.OFF):.0f} x {DZ1-ZF0:.1f} mm, the stock chassis; changed: one side window per flank closed and drilled for a dock")
    print(f"stance: {2*(XH+f_[0]):.0f} x {2*(YH+f_[1]):.0f} mm")
    print(f"belly: {BELLY:.1f} mm")
    print(f"body top: basket rim {RIM-FLOOR:.1f} mm (lid {DZ1-FLOOR:.1f}); parked tools reach {park:.1f}, {park-kneetop:+.1f} mm against the knee servos' tops at {kneetop:.1f} (r4_long_body +28)")
    print(f"leg top: {legtop:.1f} mm")
    cr, tl, fo = R["crouch"], R["tall"], R["fold"]
    print(f"lowest crouch: {cr['h']:.1f} mm (thigh {cr['alpha']:+.0f}, shin {cr['psi']:.0f}, knee {cr['tq']:.1f} kg.cm), 1 deg grid, solid-checked")
    print(f"tallest stand: belly {tl['belly']:.1f} mm (thigh {tl['alpha']:+.0f}, shin {tl['psi']:.0f}, knee {tl['tq']:.1f} kg.cm)")
    tot = pcs = 0
    for n, q in PRINTED:
        v = info[n][0] + (info["rail_nose"][0] if n == "tub" else 0)
        tot, pcs = tot + q * v / 1000 * NYLON, pcs + q
        print(f"    {n:7s} {v/1000*NYLON:5.1f} g x{q}")
    tpu = 4 * (grams("shoe", info) + grams("fpad", info))
    legg = sum(grams(n, info) for n in ("coxa", "link", "cshin", "cap", "finger"))
    print(f"printed: {tot:.0f} g nylon in {pcs} pieces (basket, 2 docks, 2 tools included), TPU {tpu:.0f} g in 8; per leg {legg:.0f} g in 5")
    print(f"hip swing: front {SPLAY-h[0]:.0f} forward / {h[1]-SPLAY:.0f} backward (stops {h[2]} / {h[3]}); rear {SPLAY-hr[0]:.0f} / {hr[1]-SPLAY:.0f} (stops {hr[2]} / {hr[3]}); basket on, tools parked")
    print(f"knee range: {k[0]:+.0f} to {k[1]:+.0f} (stops {k[2]} / {k[3]})   ankle range: {j[0]:+.0f} to {j[1]:+.0f} (stops {j[2]} / {j[3]})")
    print(f"knee torque: {sc.torque(A0, PSI0, KG):.1f} kg.cm in a trot at {KG:.2f} kg, {sc.torque(A0, PSI0, KG + 2.3*bn['bricks']/1000):.1f} with the basket full, of {RATED:.0f} (stock 3.0)")
    print(f"leg height: {legtop:.1f} mm, floor to the highest of knee and foot servo")
    print(f"folded: {fo['length']:.0f} x {fo['width']:.0f} x {fo['h']:.0f} mm, smallest box, on the belly, tools parked (hips {fo['theta']:+.0f}, thighs {fo['alpha']:+.0f}, shins {fo['psi']:+.0f}; stock 185 x 133 x 128)")
    print(f"reach: {XK+FEM+L_:.0f} mm from the hip axis (stock 148); highest touch {R['high'][0]:.0f} mm; rake on the floor {R['rake_floor'][0]:.0f} mm from the hip axis" if R["high"] and R["rake_floor"] else f"reach: {XK+FEM+L_:.0f}; high {R['high']} rake {R['rake_floor']}")
    mo = sc.own_moment(info, [(n, M_thigh(0.0)) for n in ("link", "foot")] + [(n, M_shin(0.0, 0.0)) for n in CLAW_FIXED + CLAW_MOVING], XK)
    print(f"payload: {(RATED/2-mo)/((FEM+L_)/10)*1000:.0f} g at the tip, leg level, knee at half rating; the claw's friction grip is the lower limit, about {2*sc.MU*sc.TQ/50.4/9.81*1000:.0f} g")
    print("tool mount: the claw itself: cheeks, stop plate and wedge on the tool's handle, held by the finger; plus the stock 22 mm rail on every claw's outer face and the nose rail (one M3 each, by hand)")
    print(f"per leg: {legg:.0f} g nylon in 5 pieces + 2 TPU, 1 micro servo; all four legs identical (left and right are mirror images)")
    ld = R["lid"]
    print(f"lid space: {ld[1]-ld[0]:.0f} x {2*ld[2]:.0f} mm by the round-3 rule, {kneetop-DZ1+FLOOR:.1f} mm to the knee tops; the basket fills it")
    bbx = basket_inside().val().BoundingBox()
    print(f"basket: {bbx.xmax-bbx.xmin:.0f} long x {2*(HW-WT):.0f} wide at the middle x {RIM-DZ1-0.1-WT:.1f} deep mm (+{SPIG+0.1:.1f} in the lid window), {ml:.0f} ml, {bn['bricks']} bricks loose (volume x 0.45 / 5.73); lifts out by hand by its rim, no screw; its top {RIM-FLOOR:.0f} mm above the floor")
    npose = len(FLp["path"])
    for nm, p in (("front left", FLp), ("rear left", RLp)):
        d_, bk, sh = p["drop"], p["back"], p["shift"]
        print(f"pick to basket: {nm} claw: drop hip {d_['theta']:.0f}, thigh {d_['alpha']:.0f}, shin {d_['psi']:.0f}, brick {d_['centre'][2]-DZ1-WT:.0f} mm above the basket floor, thumb slopes {d_['down']:.0f} deg; body shift {math.hypot(*sh):.0f} mm ({sh[0]:+.0f}, {sh[1]:+.0f}); "
              f"least margin {min(p['margins']):.1f} mm in {len(p['path'])} poses, {p['full']:.1f} with the basket full; clashes {[x for x in p['hits'] if x] or 'none'}, standing legs {p['stance_hits'] or 'clear'}; farthest drop {abs(XH - SIGN['FL'][0]*bk['centre'][0]):.0f} mm in from the hip line (basket middle at {XH:.0f})")
        for o, v in p["obj"].items():
            print(f"    {o}: " + (f"lean {v['sig']:+.0f}, finger {v['phi']:.0f}, friction margin {v['margin']:+.0f} deg, {'both pads' if v['rubber'] else 'one contact OFF the pads'}, path {v['bad'] or 'clear'}" if v else "no grasp"))
    us = [t[0] for t in FLp["tab"]]
    print(f"floor area: brick centre between {min(us):.0f} and {max(us):.0f} mm from a hip axis (lean {FLp['tab'][0][1]:+.0f} to {FLp['tab'][-1][1]:+.0f}); per claw FL {cm(masks['FL']):.0f}, RL {cm(masks['RL']):.0f} cm2; front claws only {a2:.0f} cm2, four claws {a4:.0f} cm2 ({a4/a2:.2f} x); directions covered {100*b2:.0f} % against {100*b4:.0f} %. No foot moves, each claw with its own body shift; the brick must lie square to that leg")
    print("tool swap: by itself, " + ("yes" if not any(R["dock_hits"]) and not R["shut_hits"] and not any(R["lift_hits"]) and not R["parked_bad"] and not any(R["rear_dock_hits"]) else "NOT CLEAN") + f"; parked {R['parked_bad'] or 'clear'}, shut {R['shut_hits'] or 'clear'}, lift {[x for x in R['lift_hits'] if x] or 'clear'}, rear claw + brush {[x for x in R['rear_dock_hits'] if x] or 'clear'}")
    for e, hh in zip(R["dock_err"], R["dock_hits"]):
        print(f"    {e[0]:4.0f} mm to go: {e[1]:.2f} mm along the shin, tilt {e[2]:.1f}, twist {e[3]:.1f} deg, {hh or 'clear'}")
    print("    room before the open claw touches handle or dock [to go, +y, -y, up the shin, down the shin]:", R["room"], f"; least balance margin in the swap {R['swap_margin']:.1f} mm; before it the other leg of that side steps its foot to hip {STEP:.0f} deg and the body shifts {math.hypot(*SWAP_SH):.0f} mm ({R['step_hits'] or 'clear'})")
    zt = info["rake"][3]
    print(f"    rake {grams('rake', info):.0f} g, centre {zt[2]:.0f} along the shaft; the dock carries it from {TROUGH[0]:.0f} to -66: {'inside' if TROUGH[0] < zt[2] < -66 else 'OUTSIDE'}; brush {grams('brush', info)+1.5:.0f} g, centre {info['brush'][3][2]:.0f}")
    print("tools carried: 2, rake on the left flank (front left claw), brush on the right flank (rear right claw)")
    print("servos: 16 = 12 bus + 4 micro (MG90S / MG92B class), each micro servo on its own 3-wire PWM lead to the main board")
    print(f"mass: {mass:.0f} g with empty basket, rake and brush, no battery; centre of mass X {com0[0]:+.1f}, Y {com0[1]:+.1f}")
    print("shin trade (belly 38 in every row):")
    for r in TRD:
        bd = sorted(b[0] for b in r["band"]); bk = r["back"]
        print(f"    shin {r['L']:.0f}: thigh {r['alpha']:+.0f}, height {r['top']:.0f}; floor band {bd[0]:.0f}-{bd[-1]:.0f} mm from the hip axis; farthest drop " + (f"X {bk['centre'][0]:+.0f}" if bk.get("theta") is not None else "none clear") +
              f"; knee at the band's far edge {r['far_tq']:.1f} kg.cm; tip load {r['pay']:.0f} g; folded {r['fold'][0]:.0f} x {r['fold'][1]:.0f} x {r['fold'][2]:.0f} = {r['fold'][0]*r['fold'][1]*r['fold'][2]/1e6:.2f} l")
    B = min((bricks_in(bn["bricks"], sd) for sd in range(12)), key=lambda b: (-len(b), max(q[2] for q in b)))      # as many as the volume rule allows, the flattest of 12 random piles
    load = [(n, M) for n, M, _ in B]
    dg = [sc.claw_groups(s, *p["path"][-1], held=("brick", sc.obj_matrix(p["g"]))) for p in (FLp, RLp)]
    touch = [[q for q, (n, M) in enumerate(load) if any(hits(boxed({"b": tf(s[n], MIR[k_] @ M)}), g[w]) for w in ("shin", "finger", "held"))] for k_, g in zip(("FL", "RL"), dg)]
    clash = set(touch[0]) | set(touch[1])
    half = [q for i, q in enumerate(load) if i not in clash]
    dip = [min(mv(MIR[k_] @ leg_mats(*p["path"][-1])["shin"], PTS["shoe"])[:, 2].min() for _ in (0,)) - DZ1 - 0.1 - WT for k_, p in (("FL", FLp), ("RL", RLp))]
    print(f"filling: in the drop pose the thumb's tip is {min(dip):.0f} mm above the basket floor; against a full pile of {len(load)} bricks (highest {max(q[2] for q in B)-RIM:+.0f} mm over the rim) the front claw touches {len(touch[0])}, the rear claw {len(touch[1])}: the drop is clear in a near-empty basket only")
    if "check" in sys.argv:
        raise SystemExit
    # ---------------------------------------------------------------- pictures
    from PIL import Image, ImageDraw
    os.makedirs(os.path.join(HERE, "step"), exist_ok=True)
    for n in ("tub", "deck", "basket", "dock", "rake", "brush", "coxa", "link", "cshin", "cap", "finger", "shoe", "fpad"):
        cq.exporters.export(s[n], os.path.join(HERE, "step", f"{SLUG}_{n}.step"))
    want = [int(a[1:]) for a in sys.argv if a[0] == "p" and a[1:].isdigit()] or [1, 2, 3, 4]
    W = lambda it, sh=(0, 0): [(n, Tr(sh[0], sh[1], -FLOOR) @ M) for n, M in it]
    def cam(t, v, dist, fov=24):
        return dict(cam=at(t, v, dist), target=t, fov=fov)
    def px(c, p, size):
        o, t = np.array(c["cam"], float), np.array(c["target"], float)
        f = (t - o) / np.linalg.norm(t - o)
        r = np.cross(f, [0, 0, 1]); r /= np.linalg.norm(r); u = np.cross(r, f)
        v = np.asarray(p, float) - o
        k_ = size[0] / 2 / math.tan(math.radians(c["fov"] / 2))
        return size[0] / 2 + k_ * (v @ r) / (v @ f), size[1] / 2 - k_ * (v @ u) / (v @ f)
    def label(dr, xy, txt, size=17):
        f = lc.font(size, True); w = dr.textlength(txt, font=f)
        x, y = xy[0] - w / 2, xy[1]
        dr.rounded_rectangle((x - 7, y - 4, x + w + 7, y + size + 6), 5, fill="#fffffff0")
        dr.text((x, y), txt, fill="#1a1a1a", font=f)
    def frame(name, it, c, size, ghost=(), extra=None):
        return lc.shot(f"{PRE}_{name}.png", files, it, **c, colours=COL, ghost=ghost, floor=0.0, spp=spp, size=size, extra=extra)
    KEY = {"key": {"type": "rectangle", "to_world": lc.T().look_at(origin=[560, -660, 900], target=[0, 0, 0], up=[0, 0, 1]) @ lc.T().scale([420, 420, 1]),
                   "emitter": {"type": "area", "radiance": {"type": "rgb", "value": [4.2, 4.1, 3.9]}}}}          # for the views from above: the light stands clear of the picture
    gn = {n: "g_" + n for n in CLAW_FIXED + CLAW_MOVING}
    for n, g_ in gn.items():
        files[g_], COL[g_] = files[n], COL[n]
    ghosts = tuple(gn.values())
    def flat(name, legs, col):           # the pickable floor of some legs, as a thin mesh
        V, F = [], []
        for k_ in legs:
            kk = "FL" if k_ in ("FL", "RR") else "RL"
            src, hf = R["pick"][kk], -1.0 if k_ in ("RR", "FR") else 1.0
            for (u0, _, r0), (u1, _, r1) in zip(src["tab"], src["tab"][1:]):
                for i in range(len(src["ths"]) - 1):
                    if r0[i] and r0[i + 1] and r1[i] and r1[i + 1]:
                        n0 = len(V)
                        for u, t in ((u0, src["ths"][i]), (u1, src["ths"][i]), (u1, src["ths"][i + 1]), (u0, src["ths"][i + 1])):
                            a = math.radians(t)
                            V.append((hf * (SIGN[kk][0] * (XH + u * math.cos(a)) + src["shift"][0]), hf * (SIGN[kk][1] * (YH + u * math.sin(a)) + src["shift"][1]), 0.4 if k_ in ("FL", "FR") else 0.3))
                        F += [(n0, n0 + 1, n0 + 2), (n0, n0 + 2, n0 + 3)]
        files[name] = os.path.join(TMP, f"{PRE}_{name}.ply"); lc.write_flat(files[name], np.array(V), np.array(F)); COL[name] = col
    flat("a_front", ("FL", "FR"), "#5aa9e6"); flat("a_rear", ("RL", "RR"), "#f2a65a")
    litter = [("b_yellow", Tr(196, 40, 0) @ Rz(25)), ("b_blue", Tr(176, -34, 0) @ Rz(-50)), ("s_red", Tr(214, -6, 0) @ Rz(10)), ("b_red", Tr(40, 176, 0) @ Rz(70)), ("s_yellow", Tr(-20, 190, 0) @ Rz(20)), ("b_blue", Tr(-178, 120, 0) @ Rz(20))]
    sh = FLp["shift"]
    r1, r2, r3, r4_ = (os.path.join(TMP, f"{PRE}_s{q}.png") for q in (1, 2, 3, 4))
    if 1 in want:
        rf = tuple(R["rake_floor"][1])
        tip = mv(Tr(0, 0, -FLOOR) @ leg_mats(*rf)["shin"], np.array([[-1.0, 0, ZTIP]]))[0]
        t = (22, 14, 42)
        frame("s1", W(scene(dict(swap_poses("FL"), FL=rf), (0, 0), {"FL": [("rake", I4)]}, ("brush",)) + load, SWAP_SH) + litter + [("b_yellow", Tr(tip[0] + SWAP_SH[0] + 14, tip[1] + SWAP_SH[1] - 26, 0) @ Rz(-38))], cam(t, (0.86, 0.36, 0.62), 1120), (1040, 780))
    if 2 in want:
        S2, parts = (516, 440), []
        for q, (k_, p, v, tg) in enumerate((("FL", FLp, (0.95, -0.42, 0.50), (52, 34, 82)), ("RL", RLp, (-0.95, -0.42, 0.50), (-52, 34, 82)))):
            Mob = sc.obj_matrix(p["g"]); path = [tuple(x) for x in p["path"]]; T_ = Tr(p["shift"][0], p["shift"][1], -FLOOR)
            ob = lambda a: T_ @ MIR[k_] @ leg_mats(*a)["shin"] @ Mob
            tr = [(gn[n], M) for i in (0, 4, 7) for n, M in claw_items(T_ @ MIR[k_], path[i], False) if n in gn] + [("brick", ob(path[i])) for i in (0, 4, 7)]
            c = cam(tg, v, 1010, 26)
            f = frame(f"s2{q}", W(scene({k_: path[-1]}, p["shift"], {k_: [("brick", Mob)]}) + half, p["shift"]) + tr, c, S2, ghosts)
            im = Image.open(f).convert("RGB"); dr = ImageDraw.Draw(im, "RGBA")
            fine = [path[0]] + [x for a, b in zip(path, path[1:]) for x in lerp(a, b, 6)]
            dr.line([px(c, mv(ob(a), np.array([[0, 0, 5.0]]))[0], S2) for a in fine], fill="#d0170fd0", width=4)
            label(dr, (258, 412), ("front left claw" if k_ == "FL" else "rear left claw") + ": floor to basket", 16)
            parts.append(im)
        S3, c3 = (516, 332), cam((0, 0, 0), (0.0, -0.001, 1.0), 1130)
        top = [(n, M) for n, M in stand] + W(load)
        for q, (it, txt) in enumerate(((["a_front"], f"front claws only: {a2:.0f} cm²"), (["a_front", "a_rear"], f"four claws: {a4:.0f} cm²"))):
            im = Image.open(frame(f"s2m{q}", top + [(n, I4) for n in it], c3, S3, extra=KEY)).convert("RGB")
            label(ImageDraw.Draw(im, "RGBA"), (258, 304), txt, 16); parts.append(im)
        im = Image.new("RGB", (1040, 780), "#f6f4f0")
        for q, pos in zip(parts, ((0, 0), (524, 0), (0, 448), (524, 448))):
            im.paste(q, pos)
        im.save(r2)
    if 3 in want:
        lift = [tuple(x) for x in R["lift"]]
        it = [(1040, 444, scene(dict(swap_poses("FL"), FL=tuple(R["dock"][0]) + (OPEN,))) + half, cam((-2, 36, 92), (0.18, 0.93, 0.34), 760, 28), "1  open claw comes up under the parked rake: ankle joint only"),
              (516, 328, scene(dict(swap_poses("FL"), FL=lift[11]), (0, 0), {"FL": [("rake", I4)]}, ("brush",)) + half, cam((-4, 36, 98), (0.18, 0.93, 0.34), 760, 26), "2  finger shuts, the leg lifts it out"),
              (516, 328, scene(dict(swap_poses("RR"), RR=tuple(R["dock"][0]) + (OPEN,))) + half, cam((4, -36, 92), (-0.18, -0.93, 0.34), 760, 26), "3  the same move, rear right claw, brush")]
        im = Image.new("RGB", (1040, 780), "#f6f4f0")
        for q, (w_, h_, a, c, txt) in enumerate(it):
            g = Image.open(frame(f"s3{q}", W(a, swap_shift("FL" if q < 2 else "RR")), c, (w_, h_))).convert("RGB")
            label(ImageDraw.Draw(g, "RGBA"), (w_ / 2, h_ - 30), txt, 17 if q == 0 else 15)
            im.paste(g, ((0, 0), (0, 452), (524, 452))[q])
        im.save(r3)
    if 4 in want:
        P = lambda x, y, z: Tr(x, y, z - FLOOR)
        ap = [(n, P(0, 0, 0)) for n in ("tub", "rail_nose")] + [(n, P(0, 0, 40)) for n in ("board", "board2", "pillars")] + [("deck", P(0, 0, 74))] + [(n, P(0, 0, 104) @ M) for n, M in [("basket", I4)] + load]
        ap += [("dock", P(0, 24, 0)), ("rake", P(6, 58, 26) @ M_DOCK), ("dock_r", P(0, -24, 0)), ("brush", P(0, -56, 20) @ MIR["RR"] @ M_DOCK), ("bristles", P(0, -56, 20) @ MIR["RR"] @ M_DOCK)]
        Lm = leg_mats(*WALK)
        D = lambda x, y, z: P(95 + x, 5 + y, z) @ Tr(XH, YH, 0) @ Rz(-60) @ Tr(-XH, -YH, 0)
        ap += [(n, D(-10, 0, 0) @ Lm["fixed"]) for n in ("hip", "horn_hip")] + [("coxa", D(-10, 0, 40) @ Lm["coxa"])] + [(n, D(-10, 0, 72) @ Lm["coxa"]) for n in ("knee", "horn_knee")]
        ap += [("link", D(30, 30, 20) @ Lm["thigh"])] + [(n, D(30, 30, 54) @ Lm["thigh"]) for n in ("foot", "horn_foot")]
        C = D(58, 42, -8) @ Lm["shin"]
        ap += [("cshin", C), ("shoe", C @ Tr(0, 0, 0)), ("cap", C @ Tr(0, -20, 0)), ("micro", C @ Tr(0, -46, 0)), ("finger", C @ Tr(-34, 0, 0)), ("fpad", C @ Tr(-28, 0, 0))]
        t = (72, 10, 84)
        frame("s4", ap, cam(t, (0.42, 0.90, 0.42), 1180), (1040, 780))
    lc.sheet(os.path.join(HERE, f"{SLUG}.png"), "Four claws: whichever leg is nearest picks the brick up, front or rear",
             [f"Floor in reach without moving a foot: {a4:.0f} cm², against {a2:.0f} with front claws only ({a4/a2:.1f} x). Shins {L_:.0f} mm (stock 80). Basket {ml:.0f} ml, about {bn['bricks']} loose LEGO 2x4, rim below the knee servos.",
              f"Swaps two tools by itself: rake on the left side, brush on the right. Parked, they stand level with the knee tops ({park-kneetop:+.1f} mm). Standing {hi[0]-lo[0]:.0f} x {hi[1]-lo[1]:.0f} x {hi[2]:.0f} mm, {KG:.2f} kg.",
              f"16 servos: 12 bus, 4 micro. Body shifts {math.hypot(*sh):.0f} mm before a claw lifts; least balance margin {min(FLp['margins'] + RLp['margins']):.0f} mm. Servo holes assumed, leads not drawn, statics only."],
             [(r1, f"{len(B)} bricks in the basket, front left claw sweeping with the rake\nBrush parked on the right side; bricks placed by a script, not a drop test"),
              (r2, "Pick: front claw and rear claw reach the same basket\nDrop is clear in a near-empty basket; later the thumb dips into the pile. Below: where a brick can lie (front blue, rear orange)"),
              (r3, "Tool swap, by itself: one joint docks, one finger holds\nNo precision fit: an open wedge handle in a fork on the robot's side"),
              (r4_, "Pulled apart: tub, boards, lid, basket, docks with rake and brush, one claw leg\nAll four legs are the same leg")],
             [("tub", COL["tub"]), ("basket", COL["basket"]), ("tool docks, rails", COL["dock"]), ("tools", COL["rake"]), ("hip bracket", COL["coxa"]), ("thigh", COL["link"]), ("shin / claw", COL["cshin"]), ("finger", COL["finger"]),
              ("micro servo", COL["micro"]), ("rubber", COL["shoe"]), ("leg servos", COL["hip"])], cols=2)
    print("sheet written")
