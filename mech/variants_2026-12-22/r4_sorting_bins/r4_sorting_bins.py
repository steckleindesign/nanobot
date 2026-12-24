"""Round-4 design "r4_sorting_bins" (2026-12-23): LEGO in one bin, trash in the other, a flap between them does the sorting. CONCEPT FOR REVIEW ONLY.

  bins     two mirror-image lift-out bins side by side, left LEGO, right trash, 76 mm deep, rim level with the hip tops. Each has its own bail.
  flap     a blade hinged along the centre line over the front half of the bins, turned by one micro servo that lies under a hood between the front hips.
           Leaning over the LEFT bin it is a 40 deg slide into the RIGHT one, and the other way round. A claw therefore lets go on its own side
           in either case; no claw has to reach across the robot.
  chassis  r4_boards_on_edge's, 28 mm wider, so a bin is 37 to 40 mm wide at the bottom and 54 to 57 at the mouth. Boards stand on edge in side pods.
  legs     round 3's claw legs in front and stock legs behind, unchanged; thighs 20 deg down as in r4_boards_in_belly.
  dock     r4_boards_in_belly's nose block with two downward tapered sockets: magnet bar (left claw), brush bar (right claw), unchanged but wider.

ASSUMED: everything chassis_concept.py, stack_leg_claw.py, r4_boards_on_edge and r4_boards_in_belly assume (12 mm for the tallest part on a board, part and
plug positions, boards 60 g, screws, nuts and leads 25 g, dock magnets). Flap servo MG92B size, screw positions not drawn. No dynamics: how an object
tumbles off the flap is not simulated, only the slide along it is checked with solids. Leads not drawn.
Run: SHELL_TMP=<dir> uv run --with cadquery --with mitsuba --with numpy --with scipy --with pillow python r4_sorting_bins.py [spp | check]"""
import json, hashlib
from sb_geo import *
SLUG, PRE, TMP = "r4_sorting_bins", "sb", lc.TMP
MARGIN, I4 = 15.0, np.eye(4)
OBJ, NAME = b.OBJ, {"o_cap": "cap"}
LTOOL = ("wand", "magtip")
CL = lambda q: Tr(XH, YH, 0) @ Rz(q[0]) @ d.M_shin(q[1], q[2])        # front left shin -> chassis
MT = bm.MTOOL
OWN, FAR = "own", "other"                                              # which bin the left claw serves
FLAP = {OWN: -FLEAN, FAR: FLEAN}

HASH = hashlib.md5(b"".join(open(f, "rb").read() for f in (os.path.join(HERE, "sb_geo.py"), bg.__file__, bm.__file__, d.__file__, b.__file__, sk.__file__))).hexdigest()
def cached(name, fn, dep=""):
    p, key = os.path.join(TMP, f"{PRE}_{name}.json"), HASH + hashlib.md5(fn.__code__.co_code + repr(fn.__code__.co_consts).split("at 0x")[0].encode() + str(dep).encode()).hexdigest()
    if os.path.exists(p):
        q = json.load(open(p))
        if q["key"] == key:
            return q["v"]
    v = fn()
    json.dump(dict(key=key, v=v), open(p, "w"), default=lambda o: o.tolist() if hasattr(o, "tolist") else float(o))
    print("done", name, flush=True)
    return json.load(open(p))["v"]

def grams(n, info):
    if n.startswith("parts"): return 0.0                               # inside the 60 g for the boards
    if n == "fservo": return r4.MICRO_G
    if n == "magtip": return info[n][0] / 1000 * 7.5
    if n.startswith("piv"): return info[n][0] / 1000 * 7.85
    return b.grams(n, info)
def centre(info, items, loads=()):
    return r4.com([(grams(n, info), mv(M, info[n][3][None])[0]) for n, M in items] + [(b.FIX_G, (0, 0, 5.0))] + list(loads))
def robot(q=None, fl=WALK, held=None, T=Tr(0, 0, -FLOOR), out=(), extra=(), tool=False, lean=-FLEAN, dock=True, fr=None):
    q = q or dict(FR=WALK[:3], RL=WALK[:3], RR=WALK[:3])
    it = [(n, T) for n in BODY + BINS if n not in out] + [("flap", T @ M_flap(lean))] + [(n, T @ M) for n, M in extra]
    it += [(n, T @ M) for n, M in tool_items(LTOOL if tool else ())] if dock else []
    it += d.claw_items(T, fl, False, held) + d.claw_items(T @ FR_M, fr or tuple(q["FR"]) + (0.0,), False) + d.stock_items(T @ RL_M, q["RL"]) + d.stock_items(T @ RR_M, q["RR"])
    return it + ([(n, T @ CL(fl) @ MT) for n in LTOOL] if tool else [])

# ---------------------------------------------------------------- pretty test objects: the wrapper drawn crumpled, inside the same 50 x 35 x 20 box; tissue ball as decoration
def crumple(size, seed, n=46):
    from scipy.spatial import ConvexHull
    rng = np.random.default_rng(seed)
    k = np.arange(1800) + 0.5
    ph, th = np.arccos(1 - 2 * k / 1800), math.pi * (1 + 5 ** 0.5) * k
    D = np.column_stack([np.cos(th) * np.sin(ph), np.sin(th) * np.sin(ph), np.cos(ph)])
    F = ConvexHull(D).simplices
    fl = np.einsum("ij,ij->i", np.cross(D[F[:, 1]] - D[F[:, 0]], D[F[:, 2]] - D[F[:, 0]]), D[F].mean(1)) < 0
    F[fl] = F[fl][:, ::-1]
    N = rng.normal(size=(n, 3)); N /= np.linalg.norm(N, axis=1)[:, None]
    h = rng.uniform(0.62, 1.0, n)
    r = np.min(np.where(D @ N.T > 0.05, h / np.maximum(D @ N.T, 0.05), 9), axis=1)
    for _ in range(9):                                                 # folds: creases pressed in along random great circles
        a = rng.normal(size=3); a /= np.linalg.norm(a)
        r -= 0.13 * np.exp(-((D @ a - rng.uniform(-0.5, 0.5)) / 0.07) ** 2)
    V = D * np.clip(r, 0.35, 1.5)[:, None]
    lo, hi = V.min(0), V.max(0)
    V = (V - (lo + hi) / 2) / (hi - lo) * np.array(size)
    return V + [0, 0, size[2] / 2], F
PRETTY = {"w_silver": ((50, 35, 20), 3), "w_green": ((50, 35, 20), 8), "w_purple": ((50, 35, 20), 5), "tissue": ((36, 34, 30), 11)}
def surf(sol):                       # points all over a solid's surface, for the height-map packing
    vs, ts = sol.val().tessellate(0.1, 0.3)
    V, out = np.array([[v.x, v.y, v.z] for v in vs]), []
    for t in ts:
        a, e1, e2 = V[t[0]], V[t[1]] - V[t[0]], V[t[2]] - V[t[0]]
        n = max(1, int(max(np.linalg.norm(e1), np.linalg.norm(e2), np.linalg.norm(e1 - e2)) / 0.7))
        i, j = np.meshgrid(np.arange(n + 1), np.arange(n + 1))
        k = (i + j) <= n
        out.append(a + i[k][:, None] / n * e1 + j[k][:, None] / n * e2)
    return np.vstack(out)
def ceiling_floor():
    """1 mm maps of the LEFT bin: floor height, and the highest a load may stand (rim, folded bail, the flap's sweep)."""
    x, y = np.arange(-70, 70) + 0.5, np.arange(0, 66) + 0.5
    X, Y = np.meshgrid(x, y, indexing="ij")
    P = np.column_stack([X.ravel(), Y.ravel()])
    w = low_wire_solid(WT, 0, 1).faces("<Z").val().outerWire()
    pl = np.array([[p.x, p.y] for p in (w.positionAt(u) for u in np.linspace(0, 1, 500, endpoint=False))])
    inn = np.where(X > JX - WT, JY + WT, GAPY + WT)
    low = d.pip(P, pl).reshape(X.shape) & (Y > inn)
    col = (np.abs(X) < HXC - WT) & (Y < HYC - WT) & (Y > inn)
    F = np.where(low, ZB + WT, np.where(col, ZC1 + WT, 999.0))
    C = np.full(X.shape, RIM - 0.5)
    C = np.where((X < 5) & ((X < -HXB + 9) | (Y < 10) | (Y > HYC - 9)), RIM - 7.0, C)
    f = (X > FX0 - 1.5) & (Y < FL * math.sin(math.radians(FLEAN)) + 2)
    return F, np.where(f, np.minimum(C, ZPIV + Y * math.tan(math.radians(90 - FLEAN)) - 3.0), C)
def pack(items, seed, tilt=9.0, batch=1100, fails=16):
    """items: function k -> (name, surface points). Straight drops on a height map (no sliding, no settling); of each batch the lowest is kept."""
    rng = np.random.default_rng(seed)
    F, C = ceiling_floor()
    H, out, miss = F.copy(), [], 0
    while miss < fails:
        n, S = items(len(out) + miss)
        best = None
        for _ in range(batch):
            R = (Rz(rng.uniform(0, 360)) @ Ry_up(rng.normal(0, tilt if len(out) > 5 else 0.01)) @ Rz(rng.uniform(0, 360)))[:3, :3]
            c_ = np.array([rng.uniform(-66, 66), rng.uniform(4, 62)])
            Q = S @ R.T
            i, j = np.floor(Q[:, 0] + c_[0] + 70).astype(int), np.floor(Q[:, 1] + c_[1]).astype(int)
            if i.min() < 0 or j.min() < 0 or i.max() >= 140 or j.max() >= 66:
                continue
            z = (H[i, j] - Q[:, 2]).max() + 0.15
            if z > 300 or (z + Q[:, 2] > C[i, j]).any():
                continue
            if best is None or z < best[0] - 0.5:
                best = (z, R, c_, i, j, Q[:, 2])
        if best is None:
            miss += 1
            continue
        z, R, c_, i, j, q = best
        np.maximum.at(H, (i, j), z + q)
        M = np.eye(4); M[:3, :3], M[:3, 3] = R, [c_[0], c_[1], z]
        out.append((n, M.tolist()))
    return out

if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 0
    s, files, info, pts = solids(), {}, {}, {}
    b.PRE, b.TMP = PRE, TMP
    for n, v in s.items():
        b.reg(files, info, pts, n, v)
    for n in ("b_red", "b_yellow", "b_blue"):
        b.reg(files, info, pts, n, r4.brick())
    place = lambda items: boxed({n: tf(s[n], M) for n, M in items})
    body, bins = place([(n, I4) for n in BODY]), place([(n, I4) for n in BINS])
    dock = place(tool_items())
    fp = {a: place([("flap", M_flap(a))]) for a in (0.0, FLEAN, -FLEAN)}
    full = lambda lean, tools=True: dict(body, **bins, **fp[lean], **(dock if tools else {}))
    PARK = -FLEAN                                                      # walking: flap laid over the trash bin, below the rim
    sam = lambda L: sorted({"/".join(sorted(h.split("/"))) for h in L})
    st0 = bm.stance_solids(s, dict(FR=WALK[:3], RL=WALK[:3], RR=WALK[:3]))
    fl0 = place([(n, M) for n, M in d.claw_items(I4, WALK, False)])
    ml = cavity().val().Volume() / 1000
    bn = r4.basket_numbers(0, 0, 0, ml)
    FULLG = 2.3 * bn["bricks"]

    # ---------------------------------------------------------------- A: body, bins, flap, ranges
    def ranges():
        R = {}
        a = full(PARK)
        R["self"] = sam(hits(a, a, skip=tuple({n} for n in a)))
        R["flap"] = sam([h for t in range(-50, 51, 10) for h in hits(place([("flap", M_flap(t))]), dict(body, **bins, **st0, **fl0))])
        R["stand"] = sam(d.claw_hits(s, a, WALK, st0) + hits(st0, a))
        legs = dict(st0, **fl0)
        R["handle"] = sam([h for t in range(0, 91, 15) for h in hits(place([("hand_l", M_handle(t))]), dict(legs, bin_l=bins["bin_l"], **body, **fp[0.0]))])
        R["lift"] = {}
        for k, o in (("l", "r"), ("r", "l")):                          # one bin out, the other stays, flap upright
            rest = dict(legs, **body, **fp[0.0], **dock, **{n: bins[n] for n in BINS if n.endswith(o)})
            R["lift"][k] = sam([h for z in (1, 3, 6, 10, 15, 20, 30, 40, 55, 70, 90) for h in hits(place([("bin_" + k, Tr(0, 0, z)), ("piv_" + k, Tr(0, 0, z)), ("hand_" + k, Tr(0, 0, z) @ M_handle(90))]), rest)])
        R["hip"] = d.sweep(lambda t: d.claw_hits(s, a, (t, A0, PSI0, 0.0), st0), SPLAY)
        R["hip_nt"] = d.sweep(lambda t: d.claw_hits(s, full(PARK, False), (t, A0, PSI0, 0.0), st0), SPLAY)
        R["knee"] = d.sweep(lambda x: d.claw_hits(s, a, (SPLAY, x, PSI0, 0.0)), A0)
        R["ankle"] = d.sweep(lambda x: d.claw_hits(s, {}, (SPLAY, 20.0, x, 0.0), pairs=(("thigh", "shin"), ("thigh", "finger"))), 75.0, span=235)
        R["finger"] = float(d.finger_limit(s, {}, WALK, own=True)[0])
        d.use(d.GROUPS_S)
        mir = boxed({n: v[0].mirror("YZ") for n, v in full(PARK).items()})
        R["hip_rear"] = d.sweep(lambda t: sk.pose_hits(s, mir, t, A0, PSI0), SPLAY)
        d.use(d.GROUPS_C)
        R["mirror"] = {n: d.vol(s[n], mirror_y(s[n])) / info[n][0] for n in ("tub", "cap_f", "cap_r", "bar", "fservo", "flap")}
        return R
    A = cached("ranges", ranges)
    print(A, flush=True)
    kr, ar = A["knee"][:2], (max(A["ankle"][0], -120.0), min(A["ankle"][1], 120.0))
    KG = centre(info, robot())[0] / 1000
    def stances():
        R, nt = {}, full(PARK, False)
        d.BODY = sk.BODY = BODY + BINS + ("bin_l",)
        for m in ("crouch", "tall"):
            R[m] = d.stance_search(s, nt, pts, info, kr, ar, m, KG)
            d.use(d.GROUPS_C)
        keep, sk.DZ1 = sk.DZ1, RIM
        try:
            R["fold"] = sk.fold_search(s, nt, pts, kr, ar)[-1]
        except IndexError:
            R["fold"] = None
        sk.DZ1 = keep
        d.BODY = sk.BODY = BODY
        return R
    C = cached("stances", stances)
    d.use(d.GROUPS_C)
    print(C, flush=True)

    # ---------------------------------------------------------------- B: grasps and drops into either bin
    def mouth_pts(t):
        w = mouth_wire(t)
        return np.array([[p.x, p.y] for p in (w.positionAt(u) for u in np.linspace(0, 1, 400, endpoint=False))])
    def drops():
        G, IN = {}, mouth_pts(0.5)
        for o in OBJ:
            g, _ = d.best_grasp(o, min(A["finger"], 150.0), kr, ar)
            if not g:
                G[o] = None
                continue
            g["alpha"], g["psi"], g["in_range"] = d.leg_for(g, kr, ar)
            g["drop"] = {OWN: None, FAR: None}
            Mo = d.obj_matrix(g)
            Pc = np.vstack([pts[n] for n in d.CLAW_FIXED] + [mv(d.Rd(g["phi"]), np.vstack([pts[n] for n in d.CLAW_MOVING]))])
            Po, cen = mv(Mo, pts[o]), mv(Mo, info[o][3][None])
            cand, cross = {OWN: [], FAR: []}, []
            for th in np.arange(-5.0, 75.1, 4.0):
                for al in np.append(np.arange(80.0, kr[1], 4.0), kr[1]):
                    for ps in np.arange(-116.0, -40.0, 4.0):
                        M = CL((th, al, ps))
                        po, c0 = mv(M, Po), mv(M, cen)[0]
                        if min(po[:, 2].min(), mv(M, Pc)[:, 2].min()) < RIM + 1.5:
                            continue
                        q, over = [float(th), float(al), float(ps)], float(po[:, 2].min() - RIM)
                        cross.append((c0[1], c0[0], q))
                        r = dict(q=q, over=over, centre=c0.tolist(), x=[float(po[:, 0].min()), float(po[:, 0].max())], y=[float(po[:, 1].min()), float(po[:, 1].max())])
                        if c0[1] > 9 and po[:, 1].min() > 2.0 and d.pip(po[:, :2], IN).all():
                            cand[OWN].append((round(over / 3), abs(c0[1] - 30), r))
                        top = FL * math.sin(math.radians(FLEAN))
                        if 6 < c0[1] < top - 7 and FX0 < c0[0] < 62 and po[:, 0].max() < 67 and po[:, 1].min() > -45:
                            out = max(0, FX0 - po[:, 0].min()) + max(0, po[:, 0].max() - 60)
                            cand[FAR].append((round(out / 3) + round(over / 4), abs(c0[1] - 15), r))
            for k in (OWN, FAR):
                g["n_" + k] = len(cand[k])
                for _, _, r in sorted(cand[k], key=lambda v: v[:2])[:60]:
                    a = full(FLAP[k])
                    if d.claw_hits(s, a, tuple(r["q"]) + (g["phi"],), st0, held=(o, Mo)) or [h for h in d.claw_hits(s, a, tuple(r["q"]) + (g["phi"] + 25.0,), st0) if "finger" in h or "fpad" in h]:
                        continue
                    g["drop"][k] = r
                    break
            if o in ("brick", "wrapper"):                              # how far across the claw gets with no flap to help: clear pose with the lowest y of the object's centre, over the bins
                g["cross"] = None
                for y, x, q in [v for v in sorted(cross) if v[1] < HXB - 12][:60]:
                    if not d.claw_hits(s, full(-FLEAN), tuple(q) + (g["phi"],), st0, held=(o, Mo)):
                        g["cross"] = [float(x), float(y)]
                        break
            G[o] = g
            print("grasp", o, round(g["margin"], 1), g["drop"], g.get("cross"), flush=True)
        return G
    G = cached("drops", drops)

    def path_of(g, k, n=13):
        a, e = np.array([SPLAY, g["alpha"], g["psi"]]), np.array(g["drop"][k]["q"])
        return [tuple(float(v) for v in a + (e - a) * t) + (g["phi"],) for t in np.linspace(0, 1, n)]

    # ---------------------------------------------------------------- C: the slide over the flap
    def chute():
        """The object lies flat on the leaning blade (2.2 mm off it, clear of the hinge tube), turned as the claw let it go, and slides down to 12 mm past the hinge in 3 mm steps."""
        R, u = {}, np.array([0, math.sin(math.radians(FLEAN)), math.cos(math.radians(FLEAN))])
        n = np.array([0, -u[2], u[1]])
        room = dict({k: v for k, v in body.items()}, **bins, **fp[FLEAN])
        for o, g in G.items():
            if not (g and g["drop"][FAR]):
                continue
            q = g["drop"][FAR]
            X = (CL(q["q"]) @ d.obj_matrix(g))[:3, 0]
            e1 = X - (X @ n) * n; e1 /= np.linalg.norm(e1)
            rows, h0 = [], q["centre"][1] / u[1]
            for h in np.append(np.arange(h0, -12.0, -3.0), -12.0):
                M = np.eye(4)
                M[:3, :3] = np.column_stack([e1, np.cross(n, e1), n])
                M[:3, 3] = np.array([q["centre"][0], 0, ZPIV]) + h * u + (FT / 2 + 2.2) * n
                rows.append([float(h), M.tolist(), sam(hits(place([(o, M)]), room))])
            R[o] = rows
        return R
    H = cached("chute", chute, G)
    print("chute", {o: [(round(r[0]), r[2]) for r in v if r[2]] for o, v in H.items()}, flush=True)

    # ---------------------------------------------------------------- D: tool path (r4_boards_in_belly's, on this chassis)
    dk = bm.dock_path(range(0, 16))
    lo2 = [bm.dock_path([i])[0] for i in (18, 21)]
    swing = [(t,) + tuple(lo2[-1][1:]) for t in (6.0, 16.0, 26.0, 36.0, 45.0)]
    work = [bm.floor_pose(t, 0.3) for t in (20.0, 30.0, 40.0, 50.0, 60.0, 70.0)]
    # ---------------------------------------------------------------- E: one body shift for everything
    cg = cavity().val().Center()
    TRG = 3.0 * ml * 0.45 / 35.0                                       # trash bin full of wrappers, by the same 0.45 rule
    LOADS = {"empty": [], "LEGO left": [(FULLG, (cg.x, cg.y, cg.z))], "LEGO right": [(FULLG, (cg.x, -cg.y, cg.z))], "both": [(FULLG, (cg.x, cg.y, cg.z)), (TRG, (cg.x, -cg.y, cg.z))]}
    def balance():
        _, F0 = b.stance((0, 0), pts)
        e = F0["RL"] - F0["FR"]
        nrm = np.array([e[1], -e[0]]) / np.hypot(*e)
        nrm *= np.sign(nrm @ (F0["RR"] - F0["FR"]))
        def margins(sh):
            q, F = b.stance(sh * nrm, pts)
            fe, out = list(F.values()), {}
            for ln, L in LOADS.items():
                for o, g in G.items():
                    for k in (OWN, FAR):
                        if g and g["drop"][k]:
                            out[f"{o}|{k}|{ln}"] = min(r4.balance_margin(centre(info, robot(q, fl, (o, d.obj_matrix(g)), T=I4, lean=FLAP[k]), L)[1][:2], fe) for fl in path_of(g, k))
                out[f"tool|{ln}"] = min(r4.balance_margin(centre(info, robot(q, fl, T=I4, tool=True), L)[1][:2], fe) for fl in dk + lo2 + swing + work)
            return out, q, F
        m0 = min(margins(0.0)[0].values())
        sh = max(0.0, MARGIN - m0)
        for _ in range(3):
            sh += MARGIN - min(margins(sh)[0].values())
        sh = math.ceil(sh)
        m, q, F = margins(sh)
        return dict(shift=sh, m0=m0, nrm=nrm, q=q, feet=F, m=m)
    E = cached("balance", balance, G)
    qs = {k: tuple(v) for k, v in E["q"].items()}
    print({k: E[k] for k in ("shift", "m0", "nrm", "q")}, min(E["m"], key=E["m"].get), flush=True)
    st = bm.stance_solids(s, qs)
    def paths():
        R = dict(stance=sam(hits(st, full(PARK)) + d.claw_hits(s, full(PARK), qs["FR"] + (0.0,)) + [h for a, e in (("FR", "RL"), ("FR", "RR"), ("RL", "RR")) for h in hits({n: v for n, v in st.items() if n[:2] == a}, {n: v for n, v in st.items() if n[:2] == e})]))
        for o, g in G.items():
            for k in (OWN, FAR):
                if not (g and g["drop"][k]):
                    continue
                Mo, rows = d.obj_matrix(g), []
                for fl in path_of(g, k):
                    M = CL(fl)
                    low = min([mv(M @ Mo, pts[o])[:, 2].min()] + [mv(M @ (d.Rd(fl[3]) if n in d.CLAW_MOVING else I4), pts[n])[:, 2].min() for n in d.CLAW_FIXED + d.CLAW_MOVING]) - FLOOR
                    rows.append([sam(d.claw_hits(s, full(FLAP[k]), fl, st, held=(o, Mo))), low])
                R[f"{o}|{k}"] = rows
                print("path", o, k, [(r[0], round(r[1], 1)) for r in rows], flush=True)
        return R
    T = cached("paths", paths, E["q"])
    def direct():
        """Could the left claw reach straight over the centre line, with no flap at all? Whole object inside the OTHER bin's mouth, flap taken off;
        drop pose, then 13 poses from the floor with solids, legs in the shifted stance."""
        R, IN = {}, mouth_pts(0.5) * [1, -1]
        a, fe = dict(body, **bins, **dock), list(E["feet"].values())
        for o, g in G.items():
            Mo, c_ = d.obj_matrix(g), []
            Pc = np.vstack([pts[n] for n in d.CLAW_FIXED] + [mv(d.Rd(g["phi"]), np.vstack([pts[n] for n in d.CLAW_MOVING]))])
            for th in np.arange(30.0, 86.0, 3.0):
                for al in np.append(np.arange(72.0, kr[1], 4.0), kr[1]):
                    for ps in np.arange(-116.0, -40.0, 4.0):
                        M = CL((th, al, ps))
                        po = mv(M, mv(Mo, pts[o]))
                        if min(po[:, 2].min(), mv(M, Pc)[:, 2].min()) > RIM + 1.5 and d.pip(po[:, :2], IN).all():
                            c_.append((round(po[:, 2].min() / 4), abs(po[:, 1].mean() + 25), [float(th), float(al), float(ps)], po.mean(0).tolist()))
            R[o] = dict(n=len(c_), q=None)
            for _, _, q, cen in sorted(c_, key=lambda v: v[:2])[:50]:
                if d.claw_hits(s, a, tuple(q) + (g["phi"],), st, held=(o, Mo)) or [h for h in d.claw_hits(s, a, tuple(q) + (g["phi"] + 25.0,), st) if "finger" in h or "fpad" in h]:
                    continue
                q0, q1 = np.array([SPLAY, g["alpha"], g["psi"]]), np.array(q)
                P = [tuple(float(v) for v in q0 + (q1 - q0) * u) + (g["phi"],) for u in np.linspace(0, 1, 13)]
                R[o] = dict(n=len(c_), q=q, centre=cen, over=cen[2] - RIM, hits=sam([h for fl in P for h in d.claw_hits(s, a, fl, st, held=(o, Mo))]),
                            margin=min(r4.balance_margin(centre(info, robot(qs, fl, (o, Mo), T=I4), L)[1][:2], fe) for fl in P for L in LOADS.values()))
                break
            print("direct", o, R[o], flush=True)
        return R
    X = cached("direct", direct, E["q"])
    def swap():
        R, allb = {}, full(PARK)
        B0 = {n: v for n, v in allb.items() if n not in LTOOL}
        def th(fl):
            Tl = place([(n, CL(fl) @ MT) for n in LTOOL])
            h = hits(Tl, B0) + hits(Tl, st) + d.claw_hits(s, B0, fl, st)
            for v in d.claw_groups(s, *fl).values():
                h += hits(Tl, v)
            return sam(h)
        R["dock"] = [th(fl) for fl in dk]
        R["move"] = sam([h for fl in lo2 + swing + work for h in th(fl)])
        R["open"] = sam([h for x in (4.0, 8.0, 15.0, 25.0) for h in d.claw_hits(s, allb, dk[0][:3] + (dk[0][3] + x,), st)])
        R["err"] = bm.dock_errors(dk)
        R.update(bm.approach(s, allb, st, dk[0]))
        return R
    S = cached("swap", swap, E["q"])
    print({k: S[k] for k in ("dock", "move", "open", "approach_hits", "approach_ankle")}, flush=True)

    # ---------------------------------------------------------------- loads for the pictures
    CK = ("b_red", "b_yellow", "b_blue")
    PV = {n: crumple(*v) for n, v in PRETTY.items()}
    for n, (V, F) in PV.items():
        files[n] = os.path.join(TMP, f"{PRE}_{n}.ply")
        lc.write_flat(files[n], V, F)
    SB, SC = surf(r4.brick()), surf(r4.cap())
    files["cap_o"] = files["cap_g"] = files["o_cap"]
    TR = ("w_silver", "cap_o", "tissue", "w_green", "cap_g", "w_purple", "cap_o", "tissue", "w_silver", "cap_g")
    lego = [(n, np.array(M)) for n, M in cached("lego", lambda: pack(lambda k: (CK[k % 3], SB), 4))]
    trash = [(n, FR_M @ np.array(M) @ FR_M) for n, M in cached("trash", lambda: pack(lambda k: (TR[k % 10], SC if "cap" in TR[k % 10] else PV[TR[k % 10]][0]), 7, tilt=16, batch=1100))]
    files.update({n + "_m": files[n] for n in ()})

    # ---------------------------------------------------------------- numbers
    ext = lambda it: d.extent(pts, it)
    lo, hi = ext(robot(dock=False))
    lot, hit = ext(robot())
    Wt = lambda n: grams(n, info)
    legtop = max(info[n][2][2] for n in d.GROUPS_C["coxa"]) - FLOOR
    rail = lambda n: info["rail_shin"][0] if n == "shin" else info["rail_nose"][0] if n == "tub" else 0.0
    gp, np_ = sum(k * (info[n][0] + rail(n)) / 1000 * NYLON for n, k in PRINTED), sum(k for _, k in PRINTED)
    tpu = sum(k * Wt(n) for n, k in d.RUBBER)
    front, rear = sum(Wt(n) for n in ("coxa", "link", "cshin", "cap", "finger")), Wt("coxa") + Wt("link") + (info["shin"][0] + info["rail_shin"][0]) / 1000 * NYLON
    M0, M1 = centre(info, robot(dock=False))[0], centre(info, robot())[0]
    a, sp, xa = math.radians(SPLAY), d.sole_pt(A0, PSI0), XK + FEM * math.cos(math.radians(A0))
    fx, fy, rx = XH + sp[0] * math.cos(a), YH + sp[0] * math.sin(a), XH + xa * math.cos(a)
    cr, tl, fo = C["crouch"], C["tall"], C["fold"]
    rim, clear = RIM - FLOOR, lambda x: x or "clear"
    okp = lambda o, k: bool(G[o] and G[o]["drop"][k] and G[o]["margin"] >= 0 and not any(r[0] for r in T[f"{o}|{k}"]) and min(r[1] for r in T[f"{o}|{k}"]) >= -0.05 and (k == OWN or not any(r[2] for r in H[o])))
    ok = {k: {o: okp(o, k) for o in OBJ} for k in (OWN, FAR)}
    mp, mt = min(v for k, v in E["m"].items() if not k.startswith("tool")), min(v for k, v in E["m"].items() if k.startswith("tool"))
    fe = list(b.stance(E["shift"] * np.array(E["nrm"]), pts)[1].values())
    mt = min([mt] + [r4.balance_margin(centre(info, robot(qs, tuple(fl), T=I4), L)[1][:2], fe) for fl in S["approach"] for L in LOADS.values()])
    swok = not any(S["dock"]) and not S["move"] and not S["open"] and not any(S["approach_hits"]) and all(r[4] <= r[5] for r in S["err"]) and S["approach_ankle"] <= A["ankle"][1]
    F_, C_ = ceiling_floor()
    mlf = np.where(F_ < 900, np.maximum(C_ - F_, 0), 0).sum() / 1000
    h0, h1 = A["hip"][:2]
    nm = lambda v: ", ".join(f"{NAME.get(o, o)} {'YES' if y else 'NO'}" for o, y in v.items())
    print("=" * 30)
    print(f"overall standing: {hi[0]-lo[0]:.0f} x {hi[1]-lo[1]:.0f} x {hi[2]:.1f} mm, bins on, flap laid over, no dock; with dock and both tools {hit[0]-lot[0]:.0f} long; flap upright {info['flap'][2][2]-FLOOR:.1f} high (stock 279 x 229 x 102.1)")
    print(f"chassis: {XE+NX+RAIL_D:.0f} x {2*(YH+sk.OFF):.0f} x {RT-ZF0:.1f} mm to the pod roofs, {RIM-ZF0:.1f} to the bins' rim (stock 179 x 106 x 43.5); pods {2*HWO:.0f} wide; hip axes at +-{XH}, +-{YH:.0f}")
    print(f"stance: {fx+rx:.0f} x {2*fy:.0f} mm at the claws (stock 229 x 179)")
    print(f"belly: {ZF0-FLOOR:.1f} mm (stock 28.1)")
    print(f"body top: bins' rim {rim:.1f}, pods {RT-FLOOR:.1f}, flap servo hood {info['cap_f'][2][2]-FLOOR:.1f} mm")
    print(f"leg top: {legtop:.1f} mm (stock 102.1)")
    print(f"leg height: {legtop:.1f} mm")
    print("lowest crouch: " + (f"{cr['h']:.1f} mm, belly {cr['belly']:.1f}, thigh {cr['alpha']:+.0f}, ankle {cr['psi']:.1f}; dock off (stock 79.1)" if cr else "NOT FOUND"))
    print("tallest stand: " + (f"belly {tl['belly']:.1f} mm, knee {tl['tq']:.1f} kg.cm (stock 51.3)" if tl else "NOT FOUND"))
    print("folded: " + (f"{fo['length']:.0f} x {fo['width']:.0f} x {fo['h']:.0f} mm, bins on, dock off" if fo else "NOT FOUND with the bins on"))
    print(f"printed: {gp:.0f} g solid nylon in {np_} pieces (stock 309 in 14, r4_boards_on_edge 451): tub {Wt('tub')+Wt('rail_nose'):.0f}, covers {2*Wt('cover'):.0f}, hip caps {Wt('cap_f')+Wt('cap_r'):.0f}, bins {2*Wt('bin_l'):.0f}, bails {2*Wt('hand_l'):.0f}, flap {Wt('flap'):.0f}; rubber {tpu:.0f} g; dock {Wt('bar'):.0f} + tools {Wt('wand')+Wt('magtip'):.0f} + {Wt('brush')+Wt('bristle'):.0f} g extra")
    print(f"hip swing: {SPLAY-h0:.0f} forward / {h1-SPLAY:.0f} back with dock and tools; stops {A['hip'][2]} / {A['hip'][3]}; dock off {SPLAY-A['hip_nt'][0]:.0f} / {A['hip_nt'][1]-SPLAY:.0f}; rear {SPLAY-A['hip_rear'][0]:.0f} / {A['hip_rear'][1]-SPLAY:.0f} (stock 51 / 115)")
    print(f"knee range: {kr[0]:+.0f} to {kr[1]:+.0f} deg")
    print(f"ankle range: {A['ankle'][0]:+.0f} to {A['ankle'][1]:+.0f} front, -119 to +119 rear")
    print(f"knee torque: {d.torque(A0, PSI0, M1/1000):.1f} kg.cm in a trot at {M1/1000:.2f} kg, {d.torque(A0, PSI0, (M1+FULLG+TRG)/1000):.1f} with both bins full, of 17")
    print("reach: 148 mm from the hip axis (claw round's figure, same leg)")
    print("payload: 571 g at the sole, leg level (claw round's figure, same leg)")
    print("tool mount: nose dock with 2 downward tapered sockets; 4 stock shin rails (22 mm, one M3) by hand; the claws grip loose tools")
    print(f"per leg: front {front:.0f} g in 5 + 2 TPU + 1 micro servo; rear {rear:.0f} g in 3 (unchanged)")
    print("lid space: none: the two mouths are the top")
    print(f"basket: TWO bins, each inside {2*(HXB-WT):.0f} long at its widest (scalloped round the hips), {HYB-WT-JY-WT:.1f} (flap half) to {HYB-2*WT-GAPY:.1f} wide below, {HYC-WT-JY-WT:.1f} to {HYC-2*WT-GAPY:.1f} at the mouth, {RIM-ZB-WT:.1f} deep; {ml:.0f} ml each, {2*ml:.0f} together (r4_boards_on_edge 526, r4_claw_basket 212); "
          f"{bn['bricks']} bricks loose in the LEGO bin (volume x 0.45 / 5.73 ml); below the flap's sweep only {mlf:.0f} ml each = {int(mlf*0.45/5.73)} bricks; placed whole in the drawing by straight random drops: {len(lego)} bricks, {len(trash)} pieces of trash; each lifts out by its own bail, emptied by hand; rim {rim:.1f} above the floor")
    print(f"  lift out 0-90 mm with the other bin, dock and legs in place, flap upright: LEGO {clear(A['lift']['l'])}, trash {clear(A['lift']['r'])}; bail swing {clear(A['handle'])}; flap swing -50..+50 {clear(A['flap'])}; body parts {clear(A['self'])}; standing {clear(A['stand'])}")
    print(f"pick to basket: left claw into its OWN bin: {nm(ok[OWN])}; left claw into the OTHER bin over the flap: {nm(ok[FAR])}. Right claw: the mirror image (body parts coincide with their mirror images to {100*min(A['mirror'].values()):.1f} %), not run again")
    print(f"  body shift {E['shift']} mm towards the rear foot of the other side (X {E['shift']*E['nrm'][0]:+.1f}, Y {E['shift']*E['nrm'][1]:+.1f}); margin {mp:.1f} mm at worst over {len(E['m'])} cases (bins empty, LEGO full left, right, both), {E['m0']:+.1f} unshifted; shifted stance {clear(T['stance'])}")
    for o in OBJ:
        for k in (OWN, FAR):
            q = G[o] and G[o]["drop"][k]
            if not q:
                print(f"  {NAME.get(o, o)} -> {k} bin: NO drop pose ({G[o] and G[o]['n_' + k]} candidates)")
                continue
            P = T[f"{o}|{k}"]
            print(f"  {NAME.get(o, o)} -> {k} bin: friction margin {G[o]['margin']:+.0f} deg; let go {q['over']:.0f} over the rim at x {q['centre'][0]:.0f} (object {q['x'][0]:.0f}..{q['x'][1]:.0f}), y {q['centre'][1]:.0f} ({q['y'][0]:.0f}..{q['y'][1]:.0f}); {len(P)} poses {clear(sorted({h for r in P for h in r[0]}))}, lowest {min(r[1] for r in P):.1f}" + (f"; slide {len(H[o])} steps {clear(sorted({h for r in H[o] for h in r[2]}))}" if k == FAR else ""))
    print("  with NO flap, left claw straight into the other bin: " + "; ".join(f"{NAME.get(o, o)} " + (f"{'YES' if not v['hits'] and v['margin'] > 0 else 'NO'} at x {v['centre'][0]:.0f} y {v['centre'][1]:.0f}, clashes {clear(v['hits'])}, margin {v['margin']:.1f}" if v["q"] else f"NO clear pose ({v['n']} candidates)") for o, v in X.items()))
    print(f"tool swap: by itself {'YES' if swok else 'PARTLY'} for the claw-held tools in the nose dock (geometry only): shift, open claw swings in from the front, shuts, pulls 15 mm down, swings out. About 10 s to take, 20 s to change (ASSUMED 1 s a move)")
    print("  mm to go: sideways / tilt / twist | error of the taper against its free play: " + "; ".join(f"{r[0]:.0f}: {r[1]:.2f} / {r[2]:.2f} / {r[3]:.2f} | {r[4]:.2f} of {r[5]:.2f}" for r in S["err"][::3]))
    print(f"  every 1 mm step inside free play: {all(r[4] <= r[5] for r in S['err'])}; clashes on the path {clear(sorted({h for x in S['dock'] for h in x}))}, moves {clear(S['move'])}, opening {clear(S['open'])}, arriving {clear(sorted({h for x in S['approach_hits'] for h in x}))} (ankle up to {S['approach_ankle']:.1f} of {A['ankle'][1]:.0f}); margin {mt:.1f} mm")
    Fr, ez = Tr(bg.SR, bg.ST, bg.ARM1_), []                             # every joint of the claw leg 0.5 deg off (ASSUMED), all eight sign combinations
    for i in (10, 5, 1):
        rw = [r4.insertion([CL((dk[i][0] + x, dk[i][1] + y, dk[i][2] + z)) @ MT @ Fr], CL(dk[i]) @ MT @ Fr)[0] for x in (-.5, .5) for y in (-.5, .5) for z in (-.5, .5)]
        ez.append(f"{i} mm to go: {max(v[1] for v in rw):.1f} mm sideways, {max(v[2] for v in rw):.1f} deg, taper free play {bg.SLK + i * bg.TAN:.1f}")
    print("  with every joint 0.5 deg off (ASSUMED): " + "; ".join(ez))
    print("tools carried: 2 in the nose dock (magnet bar left, brush bar right) plus the two built-in claws; it cannot walk on a leg that holds a tool")
    print("servos: 15: 12 Hiwonder bus servos + 3 micro servos (MG92B size: one in each claw, one for the flap), each on its own PWM lead")
    print(f"mass: {M0:.0f} g empty, {M1:.0f} with dock and tools; LEGO bin full adds {FULLG:.0f}, trash bin about {TRG:.0f}; no battery")
    print("against stock: better: two bins, sorting, claws, dock, boards reached from the sides. Worse: longer, 28 mm wider, 9 mm taller, heavier, hip swing back, no lid")
    if spp:
        exec(open(os.path.join(HERE, "pictures.py")).read())
