"""Round-4 design "r4_boards_on_edge" (2026-12-23): both boards stand on edge in side pods and the basket sinks between them.
CONCEPT FOR REVIEW ONLY, nothing is fitted or ordered.

  boards   one 100 x 60 mm board upright in a pod along each side wall, parts facing outward, behind a screwed cover.
  basket   one lift-out liner that fills everything between the pods, from 3 mm above the belly pan to the hip tops. Its collar
           widens over the pods and is their roof, so falling bricks meet the collar, then the cover's roof, never a board.
  price    a board is 60 mm tall and the knee cradles sweep 32 mm round the hip axes from 36.5 mm up, so the boards have to pass
           BETWEEN those circles: the hips move from 67.35 to 86 mm fore and aft and the robot gets 37 mm longer. The pods top
           out 21.8 mm above the stock lid, still 8.7 mm under the hip tops.
  claws    round 3's gripper front legs, unchanged. Stock rear legs.
  dock     a claw-held tool (rake or magnet wand) parks in a slot over the left pod. The slot is an arc round the left front HIP axis,
           so the tool goes in and out by turning the hip servo alone, with knee and ankle standing still.
  nose     the stock rail, here with r4_claw_basket's sweep blade (by hand, one M3).

ASSUMED: everything chassis_concept.py and stack_leg_claw.py assume; 12 mm is enough for the tallest part or plug on either board's outer
face, 3 mm behind it; part and plug positions (PLACEHOLDERS); boards 60 g; 25 g of fixings and leads; a magnet pair holds the tool in the dock.
Leads not drawn. Statics and geometry only.
Run: SHELL_TMP=<dir> uv run --with cadquery --with mitsuba --with numpy --with scipy --with pillow python r4_boards_on_edge.py [spp | check]"""
import itertools, json, hashlib
from geo import *
from scipy.optimize import fsolve
SLUG, PRE = "r4_boards_on_edge", "r4be"
TMP = lc.TMP
MARGIN, I4 = 15.0, np.eye(4)
OBJ, OB_G = b.OBJ, b.OB_G
NAME = {"o_cap": "cap"}
JERR = 0.5                           # ASSUMED error of each joint, deg
COL = dict(b.COL, cover="#e2ded4", cover2="#e2ded4", cap_f="#b3aea3", cap_r="#b3aea3", parts="#e8e4d8", parts2="#e8e4d8", rake="#7fb2e5", wand="#7fb2e5", board="#1f7a45", board2="#1f7a45")

HASH = hashlib.md5(b"".join(open(f, "rb").read() for f in (os.path.join(HERE, "geo.py"), d.__file__, b.__file__, sk.__file__))).hexdigest()
def cached(name, fn):
    p = os.path.join(TMP, f"{PRE}_{name}.json")
    if os.path.exists(p):
        q = json.load(open(p))
        if q["key"] == HASH + hashlib.md5(fn.__code__.co_code).hexdigest():
            return q["v"]
    v = fn()
    json.dump(dict(key=HASH + hashlib.md5(fn.__code__.co_code).hexdigest(), v=v), open(p, "w"), default=lambda o: o.tolist() if hasattr(o, "tolist") else float(o))
    print("done", name, flush=True)
    return json.load(open(p))["v"]

def legs_items(P, q, fl, held=None, tool=None):
    it = d.claw_items(P, fl, False, held) + d.claw_items(P @ FR_M, tuple(q["FR"]) + (0.0,), False) + d.stock_items(P @ RL_M, q["RL"]) + d.stock_items(P @ RR_M, q["RR"])
    if tool:
        it.append((tool, P @ d.leg_mats(*fl)["shin"]))
    return it
STAND = dict(FR=WALK[:3], RL=WALK[:3], RR=WALK[:3])
def robot(q=None, fl=WALK, held=None, tool=None, docked="rake", dx=0.0, dy=0.0, dz=-FLOOR, blade=True, load=(), basket_on=True, handle=0.0):
    P = Tr(dx, dy, dz)
    it = [(n, P) for n in BODY] + ([("blade", P), ("lip", P)] if blade else []) + [(n, P @ M) for n, M in load]
    if basket_on:
        it += [("basket", P), ("pivots", P), ("handle", P @ b.M_handle(handle))]
    if docked:
        it.append((docked, P @ M_DOCK))
    return it + legs_items(P, q or STAND, fl, held, tool)

def pack(nmax, seed=4, batch=2500):
    """Bricks dropped straight down at random places until they touch (no sliding, no settling), each time the lowest of a batch. Whole brick
    inside the walls and under the rim; tested by points all over each brick's surface, below the collar against the well, above it against the mouth."""
    rng = np.random.default_rng(seed)
    PL, PH = poly_low(WT + 0.2), poly_in(WT + BHT + 0.6)
    g = [np.linspace(-1, 1, n) for n in (7, 5, 3)]
    S = np.array([p for p in itertools.product(*g) if max(abs(v) for v in p) == 1.0]) * b.HB
    out = []
    def free(c_, R):
        K = c_[:, None] + np.einsum("kij,nj->kni", R, S)
        z = K[:, :, 2]
        ok = (z.max(1) <= RIM - 0.2) & (z.min(1) >= ZB + WT + 0.05)
        i = np.nonzero(ok)[0]
        if len(i):
            Q = K[i][:, :, :2].reshape(-1, 2)
            y0, y1 = HYB - WT, HYC - WT
            lim = np.interp(K[i][:, :, 2], [ZC0 + WT, ZC1 + WT + 0.1], [y0, y1])
            wide = d.pip(Q, PH).reshape(len(i), -1) & (np.abs(K[i][:, :, 1]) < lim) & (K[i][:, :, 2] > ZC0 + WT)
            nt = (K[i][:, :, 0] > NOTCH[0] - 2) & (K[i][:, :, 0] < NOTCH[1] + 2) & (K[i][:, :, 1] > NOTCH[2] - 2)
            ok[i] = ((d.pip(Q, PL).reshape(len(i), -1) | wide) & ~nt).all(1)
        for q, Q in out:
            ok[ok] = b.apart(c_[ok], R[ok], q, Q)
        return ok
    while len(out) < nmax:
        n = len(out)
        yaw = np.where(rng.random(batch) < 0.6, rng.choice([0, 90], batch) + rng.normal(0, 5, batch), rng.uniform(0, 360, batch))
        tilt = np.abs(rng.normal(0, 0.01 if n < 7 else 9, batch))
        R = np.array([(Rz(a) @ Ry_up(t) @ Rz(y))[:3, :3] for a, t, y in zip(rng.uniform(0, 360, batch), tilt, yaw)])
        cc_ = np.column_stack([rng.uniform(-HXB, HXB, batch), rng.uniform(-HYC, HYC, batch), RIM - 0.25 - np.abs(R[:, 2]) @ b.HB])
        k = free(cc_, R)
        cc_, R = cc_[k], R[k]
        if not len(cc_):
            break
        for dz in (2.0, 0.4, 0.1):
            live = np.ones(len(cc_), bool)
            while live.any():
                t = cc_[live] - [0, 0, dz]
                f = free(t, R[live])
                idx = np.nonzero(live)[0]
                cc_[idx[f]] = t[f]
                live[idx[~f]] = False
        j = np.argmin(np.round(cc_[:, 2]) - 0.02 * np.hypot(cc_[:, 0], cc_[:, 1]))
        out.append((cc_[j].copy(), R[j].copy()))
    M = []
    for c_, R in out:
        m = np.eye(4)
        m[:3, :3], m[:3, 3] = R, c_
        M.append((m @ Tr(0, 0, -5.7)).tolist())
    return M

if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 0
    d.use(d.GROUPS_C)
    s, files, info, pts = solids(), {}, {}, {}
    for n, v in s.items():
        b.PRE = PRE
        b.TMP = TMP
        b.reg(files, info, pts, n, v)
    B = lambda names: boxed({n: s[n] for n in names})
    body, bk, bl = B(BODY), B(BASKET), B(("blade", "lip"))
    dk = boxed({"rake": tf(s["rake"], M_DOCK)})
    allb = dict(body, **bk, **bl)
    full = dict(allb, **dk)
    nb = d.neighbours(s)
    W = lambda n: b.grams(n, info)

    # ---------------------------------------------------------------- A: standing, ranges
    def ranges():
        R = {}
        R["self"] = [h for h in hits(body, body) if h.split("/")[0] < h.split("/")[1]] + hits(dict(bk, **bl), body) + hits(bk, bl) + hits(dk, allb) + hits(boxed({"handle": s["handle"]}), {"basket": bk["basket"]})
        R["wand_dock"] = hits(boxed({"wand": tf(s["wand"], M_DOCK)}), allb)
        R["stand"] = d.claw_hits(s, full, WALK, nb) + hits(nb, full)
        R["hip"] = d.sweep(lambda t: d.claw_hits(s, full, (t, A0, PSI0, 0.0), nb), SPLAY)
        R["hip_up"] = d.sweep(lambda t: d.claw_hits(s, full, (t, A0 + 25, 80.0, 0.0), nb), SPLAY)
        d.use(d.GROUPS_S)
        mir = boxed({n: v[0].mirror("YZ") for n, v in full.items()})
        R["hip_rear"] = d.sweep(lambda t: sk.pose_hits(s, mir, t, A0, PSI0), SPLAY)
        d.use(d.GROUPS_C)
        R["knee"] = d.sweep(lambda x: d.claw_hits(s, full, (SPLAY, x, PSI0, 0.0)), A0)
        R["ankle"] = d.sweep(lambda x: d.claw_hits(s, {}, (SPLAY, 20.0, x, 0.0), pairs=(("thigh", "shin"), ("thigh", "finger"))), PSI0, span=235)
        R["finger_own"] = d.finger_limit(s, {}, WALK, own=True)
        return R
    A = cached("ranges", ranges)
    print({k: v for k, v in A.items()}, flush=True)
    kr, ar = A["knee"][:2], (max(A["ankle"][0], -120.0), min(A["ankle"][1], 120.0))
    def handle_():
        h = []
        for a in range(0, 91, 15):
            h += hits(boxed({"handle": tf(s["handle"], b.M_handle(a))}), dict({"basket": bk["basket"]}, **dk, **nb))
        up = {}
        for nm, more in (("tool off", {}), ("rake docked", dk)):
            q = []
            for z in (1, 3, 6, 12, 25, 45, 65, 90):
                u = boxed({n: tf(s[n], Tr(0, 0, z) @ (b.M_handle(90) if n == "handle" else I4)) for n in BASKET})
                q += hits(u, dict(body, **nb, **more))
            up[nm] = sorted(set(q))
        # the left leg standing too: its mirror image is the front right one in nb
        return dict(swing=sorted(set(h)), up=up)
    H = cached("handle", handle_)
    print(H, flush=True)
    PR_KG = sum(W(n) for n, _ in robot(docked=None, blade=False)) + 25.0
    def stances():
        R = {"crouch": d.stance_search(s, dict(body, **bk), pts, info, kr, ar, "crouch", PR_KG / 1000)}
        R["tall"] = d.stance_search(s, dict(body, **bk), pts, info, kr, ar, "tall", PR_KG / 1000)
        d.use(d.GROUPS_C)
        R["fold"] = sk.fold_search(s, dict(body, **bk), pts, kr, ar)
        c_ = sorted((-mv(d.M_shin(al, ps), np.array([[SOLE_X, 0, -TIB]]))[0, 2], float(al), float(ps)) for al in np.arange(kr[0], kr[1] + .01, 2.0) for ps in np.arange(ar[0], ar[1], 3.0))
        for z, al, ps in c_[:40]:
            if not d.claw_hits(s, full, (SPLAY, al, ps, 0.0), nb):
                R["high"] = -z - FLOOR
                break
        return R
    C = cached("stances", stances)
    print(C, flush=True)

    # ---------------------------------------------------------------- B: grasp and drop, rake docked (the worse case)
    IN2 = poly_in(WT + 0.5)
    def drops():
        G = {}
        for o in OBJ:
            g, n = d.best_grasp(o, min(A["finger_own"][0], 150.0), kr, ar)
            if g:
                g["alpha"], g["psi"], g["in_range"] = d.leg_for(g, kr, ar)
                g["drop"] = b.drop_pose(s, pts, g, o, full, nb, dict(hip=A["hip"][:2], knee=kr, ankle=ar)) if g["in_range"] else dict(q=None, n=0)
            G[o] = g
            print("grasp", o, g and (g["phi"], g["margin"], g["alpha"], g["psi"], g["drop"]), flush=True)
        # how far back a brick can be let go
        g = G["brick"]
        Po = mv(d.obj_matrix(g), pts["brick"])
        Pc = np.vstack([pts[n] for n in d.CLAW_FIXED] + [mv(d.Rd(g["phi"]), np.vstack([pts[n] for n in d.CLAW_MOVING]))])
        c_ = []
        for th in np.arange(10.0, 60.1, 5.0):
            for al in np.append(np.arange(76, kr[1], 4.0), kr[1]):
                for ps in np.arange(ar[0], -50, 5.0):
                    M = Tr(XH, YH, 0) @ Rz(th) @ d.M_shin(al, ps)
                    po = mv(M, Po)
                    if d.pip(po[:, :2], IN2).all() and min(po[:, 2].min(), mv(M, Pc)[:, 2].min()) > RIM + 1.5:
                        c_.append((po[:, 0].mean(), th, al, ps, po[:, 1].mean()))
        c_.sort()
        back = None
        for x, th, al, ps, y in c_[:40]:
            if not d.claw_hits(s, full, (th, al, ps, g["phi"]), nb, held=("brick", d.obj_matrix(g))):
                back = [x, y]
                break
        return dict(G=G, back=back)
    D = cached("drops", drops)
    G = D["G"]
    path_of = lambda g, n=11: b.path_of(g, g["drop"], n)

    # ---------------------------------------------------------------- C: tool swap
    TT = np.linalg.inv(M_D)
    Y15 = math.degrees(15.0 / RC)
    # claw backed off 2.5 mm from the handle (thumb) and 0.8 mm off the shelf
    pt = np.array([[XM, 0, -66.0]])                                        # the thumb pad's middle moves off the handle, the sole off the shelf
    tgt = mv(M_D, pt + [[2.5, 0, 0.8]])[0]
    off = fsolve(lambda q: (mv(d.M_shin(q[0], q[1]), pt)[0] - tgt)[[0, 2]], (AD, PSID))
    OFF_ = (float(off[0]), float(off[1]))
    def use_pose():
        for sig in range(12, 40, 2):
            f = lambda a: mv(d.M_shin(a[0], a[0] + 90 - sig), pts["rake"])[:, 2].min() - FLOOR - 0.3
            a = float(fsolve(f, 12.0)[0])
            if abs(f([a])) < 0.01 and a + 90 - sig <= ar[1]:
                return a, a + 90 - sig, sig
    UA, UP, USIG = use_pose()
    OUT = THD + 26.0
    def swap():
        R = {}
        op = PHG + 14.0
        R["in_empty"] = {str(t): d.claw_hits(s, full, (t,) + OFF_ + (op,), nb) for t in np.append(np.arange(OUT, THD, -4.0), THD)}
        R["seated"] = d.claw_hits(s, allb, (THD, AD, PSID, PHG), nb, held=("rake", I4))
        fg = boxed({n: tf(s[n], d.Rd(PHG)) for n in d.CLAW_MOVING})
        R["grip_mm3"] = {"fixed": sum(d.vol(s["rake"], s[n]) for n in d.CLAW_FIXED), "finger": sum(d.vol(s["rake"], v[0]) for v in fg.values())}
        steps = []
        for mm in range(15, -1, -1):
            t = THD + math.degrees(mm / RC)
            Mt = Tr(XH, YH, 0) @ Rz(t) @ M_D
            v = d.vol(tf(s["rake"], Mt), s["cover"])
            errs = []
            F = np.eye(4)                                                  # tongue frame: z = push direction, origin at the tongue's nose
            a0 = math.pi - (WH + TLEN) / RC
            F[:3, 2] = [math.sin(a0) * -1 * -1, -math.cos(a0), 0]
            F[:3, 0] = [0, 0, 1.0]
            F[:3, 1] = np.cross(F[:3, 2], F[:3, 0])
            F[:3, 3] = [RC * math.cos(a0), RC * math.sin(a0), ZC_]
            nom = Tr(XH, YH, 0) @ Rz(t) @ F
            zero = r4.insertion([Tr(XH, YH, 0) @ Rz(t) @ d.M_shin(AD, PSID) @ TT @ F], nom)[0]
            for e in itertools.product((-JERR, JERR), repeat=3):
                P = Tr(XH, YH, 0) @ Rz(t + e[0]) @ d.M_shin(AD + e[1], PSID + e[2]) @ TT @ F
                errs.append(r4.insertion([P], nom)[0][1:])
            w = np.abs(np.array(errs)).max(0)
            steps.append(dict(mm=mm, clash=v, zero=zero, side=w[0], tilt=w[1], twist=w[2]))
        R["steps"] = steps
        R["out"] = {f"{t:.0f}": d.claw_hits(s, allb, (t, AD, PSID, PHG), nb, held=("rake", I4)) for t in (THD + Y15, 18, 26, OUT)}
        p0, p1 = np.array([OUT, AD, PSID]), np.array([SPLAY, UA, UP])
        R["down"] = []
        for u in np.linspace(0, 1, 9):
            q = p0 + (p1 - p0) * u
            M = d.M_shin(q[1], q[2])
            R["down"].append([d.claw_hits(s, allb, tuple(q) + (PHG,), nb, held=("rake", I4)), min(mv(M, pts[n])[:, 2].min() for n in ("rake",) + d.CLAW_FIXED) - FLOOR])
        R["wand"] = [d.claw_hits(s, allb, (t, AD, PSID, PHG), nb, held=("wand", I4)) for t in (THD, THD + Y15, OUT)]
        return R
    S = cached("swap", swap)
    print("off", OFF_, "use", UA, UP, USIG)
    print(S, flush=True)

    # ---------------------------------------------------------------- D: balance and the path with solids
    ml = cavity().val().Volume() / 1000
    bn = r4.basket_numbers(0, 0, 0, ml)
    fullg = 2.3 * bn["bricks"]
    TOOLP = [((THD, AD, PSID, PHG), "rake"), ((OUT, AD, PSID, PHG), "rake"), ((SPLAY, 0.5 * (AD + UA), 0.5 * (PSID + UP), PHG), "rake"), ((SPLAY, UA, UP, PHG), "rake")]
    def balance():
        _, F0 = b.stance((0, 0), pts)
        e = F0["RL"] - F0["FR"]
        nrm = np.array([e[1], -e[0]]) / np.hypot(*e)
        nrm *= np.sign(nrm @ (F0["RR"] - F0["FR"]))
        def margins(sh):
            q, F = b.stance(sh * nrm, pts)
            fe, out = list(F.values()), {}
            for load in (0.0, fullg):
                for o, g in G.items():
                    if g and g["drop"]["q"]:
                        out[f"{o}|{load:.0f}"] = [r4.balance_margin(b.centre(info, robot(q, fl, (o, d.obj_matrix(g)), dz=0.0), load)[1][:2], fe) for fl in path_of(g)]
                out[f"swap|{load:.0f}"] = [r4.balance_margin(b.centre(info, robot(q, fl, tool=t, docked=None, dz=0.0), load)[1][:2], fe) for fl, t in TOOLP]
            return out, q, F
        worst = lambda sh: min(min(v) for v in margins(sh)[0].values())
        m0 = worst(0.0)
        sh = max(0.0, MARGIN - m0)
        for _ in range(3):
            sh += MARGIN - worst(sh)
        sh = math.ceil(sh)
        m, q, F = margins(sh)
        return dict(shift=sh, m0=m0, nrm=nrm, q=q, feet=F, m=m)
    E = cached("balance", balance)
    print({k: E[k] for k in ("shift", "m0", "nrm", "q")}, {k: round(min(v), 1) for k, v in E["m"].items()}, flush=True)
    qs = {k: tuple(v) for k, v in E["q"].items()}
    def placed_leg(k):
        ax = {"FR": ["XZ"], "RL": ["YZ"], "RR": ["XZ", "YZ"]}[k]
        out = {}
        it = d.claw_items(I4, qs[k] + (0.0,), False) if k == "FR" else d.stock_items(I4, qs[k])
        for n, M in it:
            w = tf(s[n], M)
            for a in ax:
                w = w.mirror(a)
            out[f"{k} {n}"] = w
        return boxed(out)
    def path():
        st = {k: placed_leg(k) for k in ("FR", "RL", "RR")}
        oth = {n: v for L in st.values() for n, v in L.items()}
        R = {"stance": hits(oth, full) + [h for a, e in (("FR", "RL"), ("FR", "RR"), ("RL", "RR")) for h in hits(st[a], st[e])]}
        for o, g in G.items():
            if not (g and g["drop"]["q"]):
                continue
            Mo_, rows = d.obj_matrix(g), []
            for fl in path_of(g):
                M = d.M_shin(fl[1], fl[2])
                low = min([mv(M @ Mo_, pts[o])[:, 2].min()] + [mv(M @ (d.Rd(fl[3]) if n in d.CLAW_MOVING else I4), pts[n])[:, 2].min() for n in d.CLAW_FIXED + d.CLAW_MOVING]) - FLOOR
                rows.append([d.claw_hits(s, full, fl, oth, held=(o, Mo_)), low])
            R[o] = rows
        q = [d.claw_hits(s, full, (t,) + OFF_ + (PHG + 14.0,), oth) for t in (OUT, 21.0, THD)] + [d.claw_hits(s, allb, (t, AD, PSID, PHG), oth, held=("rake", I4)) for t in (THD, THD + Y15, OUT)]
        for u in np.linspace(0, 1, 9):
            v = np.array([OUT, AD, PSID]) + (np.array([SPLAY, UA, UP]) - np.array([OUT, AD, PSID])) * u
            q.append(d.claw_hits(s, allb, tuple(v) + (PHG,), oth, held=("rake", I4)))
        R["swap_shifted"] = sorted({h for x in q for h in x})
        return R
    T = cached("path", path)
    BR = [np.array(m) for m in cached("pack", lambda: pack(60))]

    # ---------------------------------------------------------------- numbers
    ext = lambda it: d.extent(pts, it)
    lo, hi = ext(robot(docked=None, blade=False))
    lot, hit = ext(robot())
    blo, bhi = ext([(n, Tr(0, 0, -FLOOR)) for n in BODY + BASKET if n != "cover"])
    legtop = max(info[n][2][2] for n in d.GROUPS_C["coxa"]) - FLOOR
    rail = lambda n: info["rail_shin"][0] if n == "shin" else info["rail_nose"][0] if n == "tub" else 0.0
    gp = sum(k * (info[n][0] + rail(n)) / 1000 * NYLON for n, k in PRINTED)
    np_ = sum(k for _, k in PRINTED)
    tpu = sum(k * W(n) for n, k in d.RUBBER)
    front, rear = sum(W(n) for n in ("coxa", "link", "cshin", "cap", "finger")), W("coxa") + W("link") + (info["shin"][0] + info["rail_shin"][0]) / 1000 * NYLON
    M0, _ = b.centre(info, robot(docked=None, blade=False))
    MT, _ = b.centre(info, robot())
    KG = M0 / 1000
    sp = d.sole_pt(A0, PSI0)
    a = math.radians(SPLAY)
    fx, fy, rx, ry = XH + sp[0] * math.cos(a), YH + sp[0] * math.sin(a), XH + sk.XA0 * math.cos(a), YH + sk.XA0 * math.sin(a)
    cr, tl, fo = C["crouch"], C["tall"], C["fold"][1]
    rim = RIM - FLOOR
    ok = {o: bool(G[o] and G[o]["drop"]["q"] and G[o]["margin"] >= 0 and not any(r[0] for r in T[o]) and min(r[1] for r in T[o]) >= -0.05) for o in OBJ}
    allm = [m for v in E["m"].values() for m in v]
    sml, sw, sxh = mouth_split()
    h0, h1 = A["hip"][:2]
    clear = lambda x: x or "clear"
    swbad = sorted({h for v in S["in_empty"].values() for h in v} | set(S["seated"]) | {h for v in S["out"].values() for h in v} | {h for v in S["down"] for h in v[0]})
    swbad = sorted(set(swbad) | set(T["swap_shifted"]))
    vmax = max(x["clash"] for x in S["steps"])
    smax, tmax = max(x["side"] for x in S["steps"]), max(x["tilt"] for x in S["steps"])
    swok = not swbad and vmax < 0.5 and smax < FIT + LEAD
    print("=" * 30)
    print(f"overall standing: {hi[0]-lo[0]:.0f} x {hi[1]-lo[1]:.0f} x {hi[2]:.1f} mm, basket on, no tools aboard (the dock's mast is {info['cover'][2][2]-FLOOR:.1f} high, legs {legtop:.1f}); with rake docked and nose blade {hit[0]-lot[0]:.0f} x {hit[1]-lot[1]:.0f} x {hit[2]:.1f} (stock 279 x 229 x 102)")
    print(f"chassis: {bhi[0]-blo[0]:.0f} x {2*(YH+sk.OFF):.0f} x {RT-ZF0:.1f} mm, basket collar to {RIM-ZF0:.1f} (stock 179 x 106 x 43.5); hips at +-{XH} (stock +-67.35)")
    print(f"stance: {fx+rx:.0f} x {2*fy:.0f} mm at the claws")
    print(f"belly: {ZF0-FLOOR:.1f} mm")
    print(f"body top: pods {RT-FLOOR:.1f}, basket rim {rim:.1f}; dock mast {info['cover'][2][2]-FLOOR:.1f} mm")
    print(f"leg top: {legtop:.1f} mm")
    print(f"leg height: {legtop:.1f} mm")
    print("lowest crouch: " + (f"{cr['h']-(info['cover'][2][2]-RIM):.1f} mm to the hip tops and rim, {cr['h']:.1f} to the top of the dock's mast, belly {cr['belly']:.1f}, thigh {cr['alpha']:.0f} ankle {cr['psi']:.0f}; blade and rake off" if cr else "NOT FOUND"))
    print("tallest stand: " + (f"belly {tl['belly']:.1f} mm" if tl else "NOT FOUND"))
    print(f"folded: {fo['length']:.0f} x {fo['width']:.0f} mm, {fo['h']:.0f} high (basket on, tools off; mast {info['cover'][2][2]-ZF0:.0f} above the belly)")
    print(f"printed: {gp:.0f} g solid nylon in {np_} pieces (tub {W('tub')+W('rail_nose'):.0f}, covers {W('cover')+W('cover2'):.0f}, basket {W('basket'):.0f}, handle {W('handle'):.0f}); TPU / rubber {tpu:.0f} g in 6; tools extra: rake {W('rake'):.0f}, wand {W('wand'):.0f} without its magnet, blade {W('blade')+W('lip'):.0f} g (stock 309 g in 14, r4_claw_basket 368 g)")
    print(f"hip swing: {SPLAY-h0:.0f} forward, {h1-SPLAY:.0f} backward, all tools aboard; stops {A['hip'][2]} / {A['hip'][3]}; leg lifted 25 deg {SPLAY-A['hip_up'][0]:.0f} / {A['hip_up'][1]-SPLAY:.0f}; rear leg {SPLAY-A['hip_rear'][0]:.0f} / {A['hip_rear'][1]-SPLAY:.0f} (stock 51 / 115, r4_claw_basket 51 / 88)")
    print(f"knee range: {kr[0]:+.0f} to {kr[1]:+.0f} deg")
    print(f"ankle range: {A['ankle'][0]:+.0f} to {A['ankle'][1]:+.0f} front, -119 to +119 rear")
    print(f"knee torque: {d.torque(A0, PSI0, KG):.1f} kg.cm in a trot at {KG:.2f} kg, {d.torque(A0, PSI0, (MT+fullg)/1000):.1f} with the basket full and tools aboard, of 17")
    print(f"reach: {math.hypot(sk.FEM, 0)+XK+TIB:.0f} mm from the hip axis; highest touch {C.get('high', float('nan')):.0f} mm")
    print("payload: 571 g at the sole, leg level (claw round's check, leg unchanged)")
    print("tool mount: claw grip on a wedge handle (14 mm between the jaws' pads at most, 15 deg); stock rails on nose (38 mm) and four shins (22 mm), M3 + nut, by hand; one tool per leg")
    print(f"per leg: front {front:.0f} g in 5 + 2 TPU, 1 micro servo; rear {rear:.0f} g in 3 + tip")
    print(f"lid space: none: the mouth of the basket is the top. Without the basket: a well {2*XI:.0f} x {2*YWI:.0f} x {DZ1-ZF0-5:.0f}+ mm")
    print("against stock: better: basket, claws, boards screened, boards out by 4 screws each without touching a leg; same: width, belly, hip tops, leg reach")
    print(f"  worse: {bhi[0]-blo[0]-179:.0f} mm longer, {gp-309:.0f} g more print, hip backward swing {h1-SPLAY:.0f} against 115, no flat lid, mast above the hip tops, boards 80 mm apart instead of 22 (their link becomes a cable under the basket)")
    print(f"basket: inside {2*(HXB-WT):.0f} x {2*(HYB-WT):.0f} mm at its widest (four scallops), collar {2*(HXC-WT):.0f} x {2*(HYC-WT):.0f}, {RIM-ZB-WT:.1f} deep; {ml:.0f} ml = {ml/212:.2f} x r4_claw_basket's 212; {bn['bricks']} bricks loose (volume x 0.45 / 5.73); "
          f"{len(BR)} placed whole by random straight drops, no settling; emptied by hand, lifted out by the bail; rim {rim:.1f} above the floor, hip tops {legtop:.1f}")
    print(f"  the other layout, boards back to back on the centre line, same height and width: {sml:.0f} ml in two halves {sw:.1f} mm wide, hips at +-{sxh:.1f}: a 35 x 50 wrapper or the {2*d.JW:.0f} mm claw with its finger does not go in, two drop points needed. Not drawn")
    print(f"  handle swing 0-90 {clear(H['swing'])}; lift out 0-90 mm, dock empty: {clear(H['up']['tool off'])}; rake docked: {clear(H['up']['rake docked'])}")
    print(f"  parts against parts {clear(A['self'])}; standing with all tools {clear(A['stand'])}")
    print("pick to basket: front left claw with the rake docked (the worse side; front right is the mirror image without a dock): " + ", ".join(f"{NAME.get(o, o)} {'YES' if ok[o] else 'NO'}" for o in OBJ))
    print(f"  body shift {E['shift']} mm (world X {E['shift']*E['nrm'][0]:+.1f}, Y {E['shift']*E['nrm'][1]:+.1f}); margin {min(allm):.1f} mm at worst over picks, swap, empty and full ({E['m0']:+.1f} unshifted); shifted stance clashes {clear(T['stance'])}")
    for o in OBJ:
        g = G[o]
        if g and g["drop"]["q"]:
            q = g["drop"]["q"]
            print(f"  {NAME.get(o, o)}: friction margin {g['margin']:+.0f} deg, floor 45/{g['alpha']:.0f}/{g['psi']:.0f}, drop {q[0]:.0f}/{q[1]:.0f}/{q[2]:.0f} at x {g['drop']['centre'][0]:.0f} y {g['drop']['centre'][1]:.0f}, {g['drop']['over']:.0f} over the rim, {len(T[o])} poses, clashes {clear(sorted({h for r in T[o] for h in r[0]}))}, lowest {min(r[1] for r in T[o]):.1f}")
        else:
            print(f"  {NAME.get(o, o)}: no grasp or no drop pose {g and g['drop']}")
    print(f"  furthest back a brick can be let go: {D['back'] and [round(v) for v in D['back']]} (basket runs from {-HXB:.0f} to {HXB:.0f}): what lies behind that fills only as the heap slides")
    print(f"tool swap: by itself {'YES in geometry' if swok else 'NO'} for the claw-held tools (rake, wand) in ONE dock; nose and rail tools by hand. Claw in {OFF_}, out by the hip alone at thigh {AD:.0f}, ankle {PSID:.0f}")
    print(f"  clashes along the whole swap, legs in the drawn stance and in the shifted one, {clear(swbad)}; tongue in slot, worst overlap over the last 15 mm {vmax:.2f} mm3; wand {clear([h for v in S['wand'] for h in v])}; grip overlaps {S['grip_mm3']} mm3; path down, lowest point {min(v[1] for v in S['down']):.1f} mm")
    print("  mm to go / error on the commanded path (sideways, tilt) / with every joint " + f"{JERR} deg off (ASSUMED): " + "; ".join(f"{x['mm']}: {x['zero'][1]:.2f}, {x['zero'][2]:.2f} / {x['side']:.1f} mm {x['tilt']:.1f} deg" for x in S["steps"][::3]))
    print(f"  lead-in takes {FIT+LEAD:.1f} mm sideways (then {FIT} mm per side): worst {smax:.1f} mm {'inside' if smax < FIT+LEAD else 'OUTSIDE'}")
    print(f"  steps: shift body, lift claw over basket, swing hip in 26 deg, shut claw, swing out, lower. About 6-8 s ESTIMATE. The rake must be off to lift the basket {'' if H['up']['rake docked'] else '(in fact clear)'}")
    print("tools carried: 4: two claws, rake (or wand) in the dock, sweep blade on the nose. The second claw-held tool stays home or is put in by hand")
    print("servos: 14: 12 Hiwonder bus servos + 2 micro servos (MG92B size) on their own PWM leads")
    print(f"mass: {M0:.0f} g empty basket, no tools; {MT:.0f} g with rake and blade; full basket adds {fullg:.0f} g")
    if not spp:
        raise SystemExit
    exec(open(os.path.join(HERE, "pictures.py")).read())
