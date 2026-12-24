"""Round-4 design "r4_boards_in_belly" (2026-12-23): both boards flat in a slim pan under the belly, one deep basket over them. CONCEPT FOR REVIEW ONLY.

  pan      bolts on from below with both boards on it. It hangs 9 mm lower than the stock belly; the thighs stand at -20 deg instead of -10,
           which lifts the body by the same 9.4 mm, so the ground clearance stays the stock 28 mm. No leg part changes.
  basket   one lift-out tub, 55 mm deep, rim level with the knee servos' tops. It hangs by a shoulder on the ring that clamps the hip servos.
  dock     a block on the nose rail with two tapered sockets that open DOWNWARDS. A front claw grips a tool's block, pushes its taper up into
           the socket and a magnet holds it. Downwards because the claw's ankle stops near 85 deg: with the thigh passing through level the claw
           moves straight up and down without leaning, which it cannot do higher up.
  legs     round 3's claw legs in front and stock legs behind, unchanged.

ASSUMED: everything chassis_concept.py and stack_leg_claw.py assume. New: 12 mm between the boards (10 mm capacitors on the real rev E board; its upright
servo plugs, about 14 mm, must become right-angle ones; board-to-board connector 12 mm tall); nothing over 6 mm on the upper board, so NO Raspberry Pi and NO
lidar there; boards 60 g; screws, nuts, leads 25 g; dock magnets hold about 1.5 N; leads not drawn; board parts are placeholders.
Geometry in geo.py. Run: SHELL_TMP=<dir> uv run --with cadquery --with mitsuba --with numpy --with scipy --with pillow python r4_boards_in_belly.py [spp | check]"""
import sys, os, math, json, hashlib
import numpy as np
import cadquery as cq
from scipy.optimize import least_squares
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import geo as g
from geo import b, d, sk, cc, lc, r4, box, zc, Tr, Rz, Ry_up, mv, tf, boxed, hits, XH, YH, SPLAY, A0, PSI0, WALK, FLOOR, RIM, FR_M, RL_M, RR_M, NYLON, TPU
TMP, SLUG, PRE = lc.TMP, "r4_boards_in_belly", "bib"
MARGIN = 15.0
I4 = np.eye(4)
LTOOL = ("wand", "magtip")
CL = lambda q: Tr(XH, YH, 0) @ Rz(q[0]) @ d.M_shin(q[1], q[2])        # front left shin -> chassis
MTOOL = d.obj_matrix(g.GR) @ Tr(-g.GRIP_U, 0, 0)                       # tool frame -> shin, tool held in the claw

def robot(q=None, fl=WALK, held=None, T=Tr(0, 0, -FLOOR), out=(), extra=(), tool=False):
    q = q or dict(FR=WALK[:3], RL=WALK[:3], RR=WALK[:3])
    it = [(n, T @ M) for n, M in g.body_items(tuple(out) + (LTOOL if tool else ()))] + [(n, T @ M) for n, M in extra]
    it += d.claw_items(T, fl, False, held) + d.claw_items(T @ FR_M, tuple(q["FR"]) + (0.0,), False) + d.stock_items(T @ RL_M, q["RL"]) + d.stock_items(T @ RR_M, q["RR"])
    if tool:
        it += [(n, T @ CL(fl) @ MTOOL) for n in LTOOL]
    return it

def grams(n, info):
    if n in ("parts", "parts2"):
        return 0.0                                                      # inside the 60 g for the boards
    if n == "magtip":
        return info[n][0] / 1000 * 7.5
    return b.grams(n, info)

def centre(info, items, load=0.0, T=I4):
    L = [(grams(n, info), mv(M, info[n][3][None])[0]) for n, M in items] + [(b.FIX_G, mv(T, np.array([[0, 0, 5.0]]))[0])]
    if load:
        L.append((load, mv(T, np.array([[0, 0, (g.ZIN + RIM) / 2]]))[0]))
    return r4.com(L)

def stance_solids(s, q):
    out = {}
    for k, S in b.MIRR.items():
        it = d.claw_items(I4, tuple(q[k]) + (0.0,), False) if k == "FR" else d.stock_items(I4, q[k])
        for n, M in it:
            w = tf(s[n], M)
            for a in {"FR": ["XZ"], "RL": ["YZ"], "RR": ["XZ", "YZ"]}[k]:
                w = w.mirror(a)
            out[f"{k} {n}"] = w
    return boxed(out)

# ---------------------------------------------------------------- bricks in the two-level basket: straight random drops, lowest of each batch kept (as r4_claw_basket)
EDG = np.array([p for p in np.array(np.meshgrid(*[np.linspace(-1, 1, 5)] * 3)).reshape(3, -1).T if (np.abs(p) > 0.99).sum() >= 2])
def pack(nmax=60, seed=4, batch=4000):
    rng = np.random.default_rng(seed)
    UP, LO, HD = g.poly("up", g.WT + 0.2), g.poly("low", g.WT + 0.2), b.poly_in(g.WT + b.BT + 1.0)
    ledge, out = g.SH + g.WT + 0.1, []
    def free(c, R):
        K = c[:, None] + np.einsum("kij,nj->kni", R, EDG * b.HB)
        inn = lambda P: d.pip(K[:, :, :2].reshape(-1, 2), P).reshape(len(c), -1)
        z = K[:, :, 2]
        ok = inn(UP).all(1) & (z.max(1) <= RIM - 0.2) & (z.min(1) >= g.ZIN + 0.05) & (inn(LO) | (z > ledge)).all(1)
        xlo = K[:, :, 0].min(1)
        ok &= ~((z.max(1) > RIM - 7.2) & (xlo < 4) & (~inn(HD).all(1) | (xlo < -b.BAILX + 7)))
        for q, Q in out:
            if ok.any():
                ok[ok] = b.apart(c[ok], R[ok], q, Q)
        return ok
    miss = 0
    while len(out) < nmax and miss < 8:
        n = len(out)
        yaw = np.where(rng.random(batch) < 0.6, rng.choice([0, 90], batch) + rng.normal(0, 6, batch), rng.uniform(0, 360, batch))
        tilt = np.abs(rng.normal(0, 0.01 if n < 7 else 8 + 6 * miss, batch))
        R = np.array([(Rz(a) @ Ry_up(t) @ Rz(y))[:3, :3] for a, t, y in zip(rng.uniform(0, 360, batch), tilt, yaw)])
        c = np.column_stack([rng.uniform(-55, 55, batch), rng.uniform(-44, 44, batch), RIM - 0.25 - np.abs(R[:, 2]) @ b.HB])
        k = free(c, R)
        c, R = c[k], R[k]
        if not len(c):
            miss += 1
            continue
        for dz in (1.0, 0.1):
            live = np.ones(len(c), bool)
            while live.any():
                t = c[live] - [0, 0, dz]
                f = free(t, R[live])
                i = np.nonzero(live)[0]
                c[i[f]] = t[f]
                live[i[~f]] = False
        j = np.argmin(np.round(c[:, 2]) - 0.02 * np.hypot(c[:, 0], c[:, 1]))
        out.append((c[j].copy(), R[j].copy()))
    res = []
    for c, R in out:
        m = np.eye(4)
        m[:3, :3], m[:3, 3] = R, c
        res.append((m @ Tr(0, 0, -5.7)).tolist())
    return res

# ---------------------------------------------------------------- tool path
def dock_path(lifts):                # claw poses with the tool `i` mm below its seat; the taper's middle stays on the socket's axis
    q, out = np.array([g.GAL, g.GAL + 90 - g.GSIG]), []
    p = np.array([g.SR, 0, g.ARM1_ + g.CONE / 2, 1.0])
    for i in lifts:
        q = least_squares(lambda x: (d.M_shin(*x) @ MTOOL @ p)[[0, 2]] - [g.SR, g.ZG + p[2] - i], q, xtol=1e-12).x
        out.append((g.TH_D, float(q[0]), float(q[1]), g.GR["phi"]))
    return out
def dock_errors(path):               # per step: mm to go, sideways mm, tilt, twist (r4_common), worst sideways error of the engaged taper, free play there
    F = Tr(g.SR, g.ST, g.ARM1_)
    rows = r4.insertion([CL(q) @ MTOOL @ F for q in path], g.M_TOOL() @ F)
    T, out = np.linalg.inv(g.M_TOOL() @ F), []
    for i, (q, r) in enumerate(zip(path, rows)):
        M = T @ CL(q) @ MTOOL @ F
        e = 0.0
        for h in np.linspace(0, g.CONE, 12):
            for y in (-g.CT, g.CT):
                p = M @ np.array([0, y, h, 1.0])
                if p[2] >= 0:
                    e = max(e, math.hypot(p[0], p[1] - y))
        out.append(list(r) + [e, g.SLK + r[0] * g.TAN])
    return out
def floor_pose(theta, h):            # tool held upright, its underside h above the floor
    al = math.degrees(math.asin((FLOOR + h + g.GR["AZ"] - g.KZ) / g.FEM))
    return (theta, al, al + 90 - g.GSIG, g.GR["phi"])

def approach(s, allb, st, p0):
    """The claw arrives EMPTY from the front: hip swung in with the leg lifted, shin leaned out and lowered in front of the grip, then swung in with the
    finger passing over the grip, and the finger shuts behind it. (Straight down from above is impossible: the ankle would have to pass its stop.)
    Search over thumb distance x finger opening for a connected clear way (every cell and every step a solid check)."""
    from collections import deque
    tip = np.array([d.SOLE_X, 0, -d.TIB, 1.0])
    home = (d.M_shin(*p0[1:3]) @ tip)[[0, 2]]
    ik = lambda dx, dz, x: least_squares(lambda v: (d.M_shin(*v) @ tip)[[0, 2]] - home - [dx, dz], x).x
    DX = (0.0, 2.0, 5.0, 8.0, 12.0, 16.0, 20.0, 25.0, 30.0, 35.0, 40.0, 45.0)
    x, leg = np.array(p0[1:3]), []
    for dx in DX:
        x = ik(dx, 0.0, x)
        leg.append(x)
    PH = [p0[3] + o for o in (4.0, 12.0, 20.0, 28.0, 36.0, 44.0, 52.0, 60.0, 68.0, 76.0, 84.0, 92.0, 100.0, 108.0)]
    memo = {}
    def clear(i, j):
        if (i, j) not in memo:
            memo[i, j] = not d.claw_hits(s, allb, (g.TH_D, *leg[i], PH[j]), st)
        return memo[i, j]
    def way_in(i, j):                    # hip swing with the leg lifted, then straight down to this cell
        x, down = leg[i], []
        for dz in (8.0, 16.0, 24.0, 32.0):
            x = ik(DX[i], dz, x)
            down.append((g.TH_D, float(x[0]), float(x[1]), PH[j]))
        down = down[::-1]
        w = [(th,) + down[0][1:] for th in (45.0, 35.0, 25.0, 15.0, 5.0)] + down
        for q in w[::-1]:
            if d.claw_hits(s, allb, q, st):
                return None
        return w
    prev, dq = {(0, 0): None}, deque([(0, 0)] if clear(0, 0) else [])
    goal = None
    while dq:
        i, j = dq.popleft()
        if i >= 5:
            sw = way_in(i, j)
            if sw:
                goal = (i, j)
                break
        for u in ((i + 1, j), (i, j + 1), (i, j - 1), (i - 1, j)):
            if 0 <= u[0] < len(DX) and 0 <= u[1] < len(PH) and u not in prev and clear(*u):
                prev[u] = (i, j)
                dq.append(u)
    if goal is None:
        far = max(prev) if prev else None
        return dict(approach=[[g.TH_D, *leg[0], PH[0]]], approach_hits=[["no connected way found, farthest cell %s" % (far,)]], approach_open=0.0, approach_ankle=float(p0[2]), approach_dx=[0.0])
    way, u = [], goal
    while u is not None:
        way.append(u)
        u = prev[u]
    poses = sw + [(g.TH_D, float(leg[i][0]), float(leg[i][1]), PH[j]) for i, j in way]
    return dict(approach=[list(q) for q in poses], approach_hits=[sorted(set(d.claw_hits(s, allb, q, st))) for q in poses], approach_open=max(q[3] for q in poses) - p0[3],
                approach_ankle=max(q[2] for q in poses), approach_dx=[None] * len(sw) + [DX[i] for i, _ in way])

# ---------------------------------------------------------------- everything slow
def analysis(s, info, pts, fullg):
    R = {}
    allb = boxed({n: tf(s[n], M) for n, M in g.body_items()})
    A = lambda *out: {n: v for n, v in allb.items() if n not in out}
    sam = lambda L: sorted({"/".join(sorted(h.split("/"))) for h in L})
    R["body"] = sam(hits(allb, allb, skip=tuple({n} for n in allb)))
    st0 = stance_solids(s, dict(FR=WALK[:3], RL=WALK[:3], RR=WALK[:3]))
    R["stand"] = d.claw_hits(s, allb, WALK, st0) + hits(st0, allb)
    fl0 = boxed({n: tf(s[n], M) for n, M in d.claw_items(I4, WALK, False)})
    legs, bk = dict(st0, **fl0), ("basket", "handle", "pivots")
    R["handle"] = sam([h for a in range(0, 91, 10) for h in hits(boxed({"handle": tf(s["handle"], b.M_handle(a))}), dict(legs, basket=allb["basket"]))])
    R["lift"] = sam([h for z in (1, 2, 4, 7, 10, 15, 20, 25, 30, 40, 50, 60, 80) for n in bk
                     for h in hits(boxed({n: tf(s[n], Tr(0, 0, z) @ (b.M_handle(90) if n == "handle" else I4))}), dict(legs, **A(*bk)))])
    R["pan_off"] = sam([h for z in (1, 3, 6, 10, 15, 20, 30) for n in ("pan", "board", "board2", "parts", "parts2", "pillars")
                        for h in hits(boxed({n: tf(s[n], Tr(0, 0, -z))}), {k: allb[k] for k in ("tub", "deck", "basket", "bar", "rail_nose")})])
    R["hip"] = d.sweep(lambda t: d.claw_hits(s, allb, (t, A0, PSI0, 0.0), st0), SPLAY)
    R["hip_nt"] = d.sweep(lambda t: d.claw_hits(s, A("wand", "magtip", "brush", "bristle", "bar"), (t, A0, PSI0, 0.0), st0), SPLAY)
    R["hip_up"] = d.sweep(lambda t: d.claw_hits(s, allb, (t, A0 + 30, PSI0, 0.0), st0), SPLAY)
    R["knee"] = d.sweep(lambda x: d.claw_hits(s, allb, (SPLAY, x, PSI0, 0.0)), A0)
    R["ankle"] = d.sweep(lambda x: d.claw_hits(s, {}, (SPLAY, 20.0, x, 0.0), pairs=(("thigh", "shin"), ("thigh", "finger"))), 75.0, span=235)
    R["finger"] = float(d.finger_limit(s, {}, WALK, own=True)[0])
    print({k: v for k, v in R.items()}, flush=True)
    kr, ar = R["knee"][:2], R["ankle"][:2]
    KG = centre(info, robot(T=I4))[0] / 1000
    notools = dict(sk=("wand", "magtip", "brush", "bristle", "bar"))
    for key, body_names in (("crouch_tools", g.BODY), ("crouch", tuple(n for n in g.BODY if n not in notools["sk"]))):
        d.BODY = sk.BODY = body_names
        R[key] = d.stance_search(s, {n: allb[n] for n in body_names}, pts, info, kr, ar, "crouch", KG)
    R["tall"] = d.stance_search(s, A(*notools["sk"]), pts, info, kr, ar, "tall", KG)
    d.use(d.GROUPS_C)
    print("crouch", R["crouch"], R["crouch_tools"], R["tall"], flush=True)
    keep = sk.DZ1
    sk.DZ1 = RIM
    R["fold"] = None
    try:
        f = sk.fold_search(s, A(*notools["sk"]), pts, kr, ar)
        R["fold"] = f[-1]
    except IndexError:
        pass
    sk.DZ1 = keep
    d.BODY = sk.BODY = g.BODY
    print("fold", R["fold"], flush=True)
    # --- grasps and drop poses
    G = {}
    for o in b.OBJ:
        q, n_ok = d.best_grasp(o, min(R["finger"], 150.0), kr, ar)
        if q:
            q["alpha"], q["psi"], q["in_range"] = d.leg_for(q, kr, ar)
            q["drop"] = b.drop_pose(s, pts, q, o, allb, st0, R) if q["in_range"] else dict(q=None, n=0)
        G[o] = q
        print("grasp", o, q and {k: q[k] for k in ("sig", "phi", "margin", "alpha", "psi", "in_range", "drop")}, flush=True)
    # --- tool: dock path, swing out, floor work
    R["dock"] = dock_path(range(0, 16))
    out = [dock_path([i])[0] for i in (18, 21)]
    swing = [(t,) + tuple(out[-1][1:]) for t in (6.0, 16.0, 26.0, 36.0, 45.0)]
    work = [floor_pose(t, 0.3) for t in (20.0, 30.0, 40.0, 50.0, 60.0, 70.0)]
    R["tool_poses"] = dict(out=out, swing=swing, work=work)
    # --- body shift: one shift that serves every pick and the tool work
    _, F0 = b.stance((0, 0), pts)
    e = F0["RL"] - F0["FR"]
    nrm = np.array([e[1], -e[0]]) / np.hypot(*e)
    nrm *= np.sign(nrm @ (F0["RR"] - F0["FR"]))
    def margins(sh):
        q, F = b.stance(sh * nrm, pts)
        f, rows = list(F.values()), {}
        for load in (0.0, fullg):
            for o, G_ in G.items():
                if G_ and G_["drop"]["q"]:
                    rows[f"{o}|{load:.0f}"] = [r4.balance_margin(centre(info, robot(q, fl, (o, d.obj_matrix(G_)), T=I4), load)[1][:2], f) for fl in b.path_of(G_, G_["drop"])]
            rows[f"tool|{load:.0f}"] = [r4.balance_margin(centre(info, robot(q, fl, T=I4, tool=True), load)[1][:2], f) for fl in [tuple(p) for p in R["dock"]] + out + swing + work]
        return rows
    R["m0"] = min(min(v) for v in margins(0.0).values())
    sh = max(0.0, MARGIN - R["m0"])
    for _ in range(3):
        sh += MARGIN - min(min(v) for v in margins(sh).values())
    sh = math.ceil(sh)
    q, F = b.stance(sh * nrm, pts)
    R["shift"], R["nrm"], R["q"], R["margins"] = sh, nrm.tolist(), q, margins(sh)
    st = stance_solids(s, q)
    R["stance_hits"] = hits(st, allb) + d.claw_hits(s, allb, tuple(q["FR"]) + (0.0,))
    for a, c_ in (("FR", "RL"), ("FR", "RR"), ("RL", "RR")):
        R["stance_hits"] += hits({n: v for n, v in st.items() if n[:2] == a}, {n: v for n, v in st.items() if n[:2] == c_})
    print("shift", sh, R["m0"], q, R["stance_hits"], flush=True)
    R["path"] = {}
    for o, G_ in G.items():
        if not (G_ and G_["drop"]["q"]):
            continue
        Mo, rows = d.obj_matrix(G_), []
        for fl in b.path_of(G_, G_["drop"]):
            M = CL(fl)
            lo = min([mv(M @ Mo, pts[o])[:, 2].min()] + [mv(M @ (d.Rd(fl[3]) if n in d.CLAW_MOVING else I4), pts[n])[:, 2].min() for n in d.CLAW_FIXED + d.CLAW_MOVING]) - FLOOR
            rows.append(dict(pose=fl, hits=d.claw_hits(s, allb, fl, st, held=(o, Mo)), low=float(lo)))
        R["path"][o] = rows
        print("path", o, [(r["hits"], round(r["low"], 1)) for r in rows], flush=True)
    # --- tool solids: seated, along the path, swung out, on the floor; claw opening round the seated grip and leaving empty
    B0 = A(*LTOOL)
    def tool_hits(fl):
        M = CL(fl)
        T = boxed({n: tf(s[n], M @ MTOOL) for n in LTOOL})
        own = d.claw_groups(s, *fl)
        h = hits(T, B0) + hits(T, st) + d.claw_hits(s, B0, fl, st)
        for k, v in own.items():
            h += hits(T, v)
        return sam(h)
    R["dock_hits"] = [tool_hits(fl) for fl in R["dock"]]
    R["move_hits"] = {k: sam([h for fl in v for h in tool_hits(fl)]) for k, v in R["tool_poses"].items()}
    p0 = R["dock"][0]
    R["open_hits"] = sam([h for x in (4.0, 8.0, 15.0, 25.0) for h in d.claw_hits(s, allb, p0[:3] + (p0[3] + x,), st)])
    R["leave_hits"] = sam([h for fl in dock_path([15, 25, 35][:1]) for x in (25.0,) for h in d.claw_hits(s, allb, tuple(fl[:3]) + (p0[3] + x,), st) if "/wand" not in h])
    R["dock_err"] = dock_errors([tuple(p) for p in R["dock"]])
    R.update(approach(s, allb, st, p0))
    print("tool", R["dock_hits"], R["move_hits"], R["open_hits"], R["approach_hits"], R["approach_ankle"], flush=True)
    R["G"] = G
    return R

if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 32
    s, files, info, pts = g.build()
    ml = g.cavity().val().Volume() / 1000
    bn = r4.basket_numbers(0, 0, 0, ml)
    cut = lambda p: open(p).read().split('if __name__ == "__main__":')[0]
    key = hashlib.md5((cut(os.path.abspath(__file__)) + cut(g.__file__)).encode()).hexdigest()
    cache = os.path.join(TMP, "bib_analysis.json")
    R = json.load(open(cache)) if os.path.exists(cache) else {}
    if R.get("key") != key:
        R = analysis(s, info, pts, 2.3 * bn["bricks"])
        R["pack"], R["key"] = pack(), key
        json.dump(R, open(cache, "w"), default=lambda o: o.tolist() if hasattr(o, "tolist") else float(o))
        R = json.load(open(cache))
    B, G = [np.array(m) for m in R["pack"]], R["G"]
    NAME = {"o_cap": "cap"}
    ext = lambda it: d.extent(pts, it)
    TB = ("bar", "wand", "magtip", "brush", "bristle")
    lo, hi = ext(robot(out=TB))
    lot, hit = ext(robot())
    W = lambda n: grams(n, info)
    legtop = max(info[n][2][2] for n in d.GROUPS_C["coxa"]) - FLOOR
    a = math.radians(SPLAY)
    sp, st_ = d.sole_pt(A0, PSI0), g.XK + g.FEM * math.cos(math.radians(A0))
    fx, fy, rx, ry = XH + sp[0] * math.cos(a), YH + sp[0] * math.sin(a), XH + st_ * math.cos(a), YH + st_ * math.sin(a)
    rail = lambda n: info["rail_shin"][0] if n == "shin" else info["rail_nose"][0] if n == "tub" else 0.0
    PR = (("tub", 1), ("pan", 1), ("deck", 1), ("basket", 1), ("handle", 1), ("coxa", 4), ("link", 4), ("shin", 2), ("cshin", 2), ("cap", 2), ("finger", 2))
    gp, np_ = sum(k * (info[n][0] + rail(n)) / 1000 * NYLON for n, k in PR), sum(k for _, k in PR)
    tpu = sum(k * W(n) for n, k in d.RUBBER)
    front = sum(W(n) for n in ("coxa", "link", "cshin", "cap", "finger"))
    rear = W("coxa") + W("link") + (info["shin"][0] + info["rail_shin"][0]) / 1000 * NYLON
    M0, _ = centre(info, robot(out=TB))
    MT, _ = centre(info, robot())
    KG = MT / 1000
    A_low, A_up = g.low(-g.WT, 0, 1).val().Volume() / 100, g.up(-g.WT, 0, 1).val().Volume() / 100
    vol = lambda depth: (A_up * min(depth, RIM - g.SH - g.WT) + A_low * max(0.0, depth - (RIM - g.SH - g.WT))) / 10
    ok = {o: bool(G[o] and G[o]["drop"]["q"] and G[o]["margin"] >= 0 and not any(r["hits"] for r in R["path"][o]) and min(r["low"] for r in R["path"][o]) >= -0.05) for o in b.OBJ}
    mg = R["margins"]
    mp, mt = min(min(v) for k, v in mg.items() if not k.startswith("tool")), min(min(v) for k, v in mg.items() if k.startswith("tool"))
    qs = {k: tuple(v) for k, v in R["q"].items()}
    ft = list(b.stance(R["shift"] * np.array(R["nrm"]), pts)[1].values())
    mt = min([mt] + [r4.balance_margin(centre(info, robot(qs, tuple(fl), T=I4), L_)[1][:2], ft) for fl in R["approach"] for L_ in (0.0, 2.3 * bn["bricks"])])
    E = R["dock_err"]
    swap_ok = not any(R["dock_hits"]) and not any(R["move_hits"].values()) and not R["open_hits"] and not any(R["approach_hits"]) and all(r[4] <= r[5] for r in E) and R["approach_ankle"] <= R["ankle"][1]
    cr, ct, tl, fo = R["crouch"], R["crouch_tools"], R["tall"], R["fold"]
    h0, h1 = R["hip"][:2]
    pc = lambda v: v or "none"
    print(f"overall standing: {hi[0]-lo[0]:.0f} x {hi[1]-lo[1]:.0f} x {hi[2]:.1f} mm, basket on, no dock (stock 279 x 229 x 102.1); with dock and both tools {hit[0]-lot[0]:.0f} long")
    print(f"chassis: {g.XE*2+7+4:.0f} x {2*(YH+sk.OFF+.5):.0f} x {g.DZ1-g.ZP:.1f} mm to the hip clamps, {RIM-g.ZP:.1f} to the basket's rim (stock 179 x 106 x 43.5); dock adds {info['bar'][2][0]-g.NX-g.RAIL_D:.0f} in front, docked tools {info['wand'][2][0]-g.NX-g.RAIL_D:.0f}")
    print(f"stance: {fx+rx:.0f} x {2*fy:.0f} mm at the claws, {2*ry:.0f} wide at the rear tips (stock 229 x 179)")
    print(f"belly: {g.ZP-FLOOR:.1f} mm under the pan (stock 28.1); {g.sk.ZB0-FLOOR:.1f} under the hip brackets; {g.ZG-FLOOR:.1f} under the docked tools in front")
    print(f"body top: {RIM-FLOOR:.1f} mm basket rim, {g.DZ1-FLOOR:.1f} hip clamps")
    print(f"leg top: {legtop:.1f} mm (knee servos), level with the rim (stock 102.1)")
    print(f"leg height: {legtop:.1f} mm")
    print(f"lowest crouch: {cr['h']:.1f} mm without the dock, thigh {cr['alpha']:+.0f}, ankle {cr['psi']:.1f}, 5 mm under the pan; with docked tools {ct['h']:.1f} (stock 79.1, r4_claw_basket 87.0)")
    print(f"tallest stand: belly {tl['belly']:.1f} mm, {tl['h']:.0f} overall, knee {tl['tq']:.1f} kg.cm (stock 51.3)")
    print("folded: " + (f"{fo['length']:.0f} x {fo['width']:.0f} x {fo['h']:.0f} mm, basket on, dock off, rear legs assumed as the claw legs" if fo else "NO clear folded pose found with the basket on"))
    print(f"printed: {gp:.0f} g solid nylon in {np_} pieces (stock 309 in 14, r4_claw_basket 368): tub {W('tub'):.0f}, pan {W('pan'):.0f}, clamp ring {W('deck'):.0f}, basket {W('basket'):.0f}, handle {W('handle'):.0f}; rubber {tpu:.0f} g; dock {W('bar'):.0f} g and tools {W('wand')+W('magtip'):.0f} + {W('brush')+W('bristle'):.0f} g extra")
    print(f"hip swing: {SPLAY-h0:.0f} deg forward / {h1-SPLAY:.0f} back with basket, dock and both tools; stops {R['hip'][2]} / {R['hip'][3]}. Dock off: {SPLAY-R['hip_nt'][0]:.0f} / {R['hip_nt'][1]-SPLAY:.0f}. Leg lifted 30 deg, dock on: {SPLAY-R['hip_up'][0]:.0f} / {R['hip_up'][1]-SPLAY:.0f} (stock 51 / 115)")
    print(f"knee range: {R['knee'][0]:+.0f} to {R['knee'][1]:+.0f} deg, front claw, basket on; stops {R['knee'][2]} / {R['knee'][3]}")
    print(f"ankle range: {R['ankle'][0]:+.0f} to {R['ankle'][1]:+.0f} deg front (claw), -119 to +119 rear (stock)")
    print(f"knee torque: {d.torque(A0, PSI0, KG):.1f} kg.cm in a trot at {KG:.2f} kg, {d.torque(A0, PSI0, KG+2.3*bn['bricks']/1000):.1f} with the basket full, of 17")
    print("reach: 148 mm from the hip axis (claw round's figure, same leg)")
    print("payload: 571 g at the sole, leg level, knee at half rating (claw round's figure, same leg)")
    print("tool mount: dock on the nose rail with 2 downward tapered sockets (11 mm deep, 10 deg per side, magnet); 4 stock shin rails (22 mm, one M3) for hand-fitted tools; the claws grip loose tools")
    print(f"per leg: front {front:.0f} g nylon in 5 pieces + 2 TPU + 1 micro servo; rear {rear:.0f} g in 3 (both unchanged)")
    print(f"gripper: the two claws")
    print(f"lid space: no lid; the well takes all of it. Basket out, the opening is {2*g.LX+.6:.0f} x {2*b.HW+.6:.0f} mm at its widest, over the boards")
    print(f"basket: inside {2*(b.HX-g.WT):.0f} x {2*(b.HW-g.WT):.0f} mm at its widest above the clamps, {2*(g.LX-g.WT):.0f} x {2*(b.HW-g.WT):.0f} below ({A_up:.0f} / {A_low:.0f} cm2, scalloped round the hips); {g.DEPTH:.1f} deep; {ml:.0f} ml against 212 = x{ml/212:.2f}; "
          f"{bn['bricks']} bricks loose (volume x 0.45 / 5.73 ml), {len(B)} whole bricks placed by random straight drops under the rim; lifts out by its handle and is emptied by hand; rim {RIM-FLOOR:.1f} mm above the floor")
    print(f"basket checks: body parts {pc(R['body'])}; standing {pc(R['stand'])}; handle swing {pc(R['handle'])}; lifted straight out 0-80 mm {pc(R['lift'])}; pan with boards dropped 0-30 mm {pc(R['pan_off'])}")
    print("what sets the depth, from the pan's underside: " + " + ".join(f"{v} {n}" for n, v in (("pan floor", g.PANF), ("pin tails", g.UNDER), ("board", g.PCB), ("gap", g.GAP), ("board", g.PCB), ("parts on top", g.OVER), ("air", g.AIR), ("basket floor", g.WT))) + f" = {g.ZIN-g.ZP:.1f}")
    print(f"    options at the same outline: boards 22 mm apart {vol(g.DEPTH-10):.0f} ml; 12 mm apart with the pan at the stock level (stock stance, 9 mm lower robot) {vol(g.DEPTH-9):.0f} ml; drawn {vol(g.DEPTH):.0f} ml; "
          f"side by side (needs a cable, a 125 mm wide pan and about {50+27.9-XH:.0f} mm more chassis at EACH end so its corners clear the hip brackets) {vol(g.DEPTH+g.PCB+g.OVER):.0f} ml before the longer body")
    print(f"pick to basket: front left claw (right one mirrored): " + ", ".join(f"{NAME.get(o,o)} {'YES' if ok[o] else 'NO'}" for o in b.OBJ) + f"; dropped from above the rim, the claw does not reach the basket's floor; body shift {R['shift']} mm towards the rear right foot (X {R['shift']*R['nrm'][0]:+.1f}, Y {R['shift']*R['nrm'][1]:+.1f}), "
          f"margin {mp:.1f} mm at worst, basket empty or full ({R['m0']:+.1f} unshifted); stance clashes {pc(R['stance_hits'])}")
    for o in b.OBJ:
        q = G[o]
        if not q or not q["drop"]["q"]:
            print(f"    {NAME.get(o,o)}: {'no grasp' if not q else 'no drop pose, %d candidates' % q['drop']['n']}")
            continue
        P = R["path"][o]
        print(f"    {NAME.get(o,o)}: friction margin {q['margin']:+.0f} deg, pinch {q['F']:.1f} N; {len(P)} poses, clashes {pc(sorted({h for r in P for h in r['hits']}))}, lowest point {min(r['low'] for r in P):.1f} mm; let go {q['drop']['over']:.0f} mm over the rim (falls up to {q['drop']['over']+g.DEPTH:.0f} mm)")
    print(f"tool swap: by itself {'YES' if swap_ok else 'PARTLY'} (tools the claw holds; geometry only). Steps: stop, shift {R['shift']} mm, claw wide open, swing the shin in from the front, shut it behind the grip, pull 15 mm down, swing out, use; back in reverse. About 10 s to take one, 20 s to change (ASSUMED 1 s a move)")
    print("    insertion, mm to go: sideways / tilt / twist | error of the engaged taper against its free play: " + "; ".join(f"{r[0]:.0f}: {r[1]:.2f} / {r[2]:.2f} / {r[3]:.2f} | {r[4]:.2f} of {r[5]:.2f}" for r in E))
    print(f"    catches {g.CONE*g.TAN+g.SLK:.1f} mm sideways at the mouth. Clashes on the 1 mm path {pc([h for x in R['dock_hits'] for h in x])}; further moves {R['move_hits']}; claw opening 4-25 deg at the seat {pc(R['open_hits'])}; empty claw arriving, {len(R['approach'])} poses from the walking hip angle to shut, finger opened {R['approach_open']:.0f} deg further: {pc([h for x in R['approach_hits'] for h in x])} (ankle up to {R['approach_ankle']:.1f} of {R['ankle'][1]:.0f}); margin on three feet {mt:.1f} mm")
    print("tools carried: 2 in the nose dock: magnet bar (left), brush bar (right), each worked by the claw on its side; plus the two built-in claws. The robot cannot WALK on a leg that holds a tool")
    print("servos: 14: 12 Hiwonder bus servos + 2 micro servos (MG92B size) in the claws, each on its own 3-wire PWM lead")
    print(f"mass: {M0:.0f} g with an empty basket, {MT:.0f} with dock and tools (12 servos 636, 2 micro 27, boards 60 ASSUMED, prints {gp:.0f}, rubber {tpu:.0f}, fixings and leads 25 ASSUMED; no battery)")
    print("against stock: better: carries a deep basket, claws, tool dock, same belly. Worse: 9 mm taller standing, crouch, hip swing, mass, no lid, boards reached only from below or with the basket out")
    if "check" in sys.argv:
        raise SystemExit
    # ---------------------------------------------------------------- pictures
    from PIL import Image, ImageDraw
    os.makedirs(os.path.join(HERE, "step"), exist_ok=True)
    for n in ("tub", "pan", "deck", "basket", "handle", "bar", "wand", "brush", "coxa", "link", "shin", "cshin", "cap", "finger", "shoe", "fpad"):
        cq.exporters.export(s[n], os.path.join(HERE, "step", f"{SLUG}_{n}.step"))
    SKY = "#7fb2e5"
    COL = dict(b.COL, pan="#8f9aa6", deck="#b3aea3", parts="#5b6470", parts2="#5b6470", board="#1d6a3f", board2="#2f9a5e", bar="#f0b429", wand=SKY, brush=SKY, magtip="#c9ced6", bristle="#3b2f2a", screw="#8d9095")
    CK = ("b_red", "b_yellow", "b_blue")
    lc.ROUGH.update({n: 0.16 for n in CK + ("brick", "small brick")}, basket=0.3, handle=0.3, pan=0.3, bar=0.3, wand=0.3, brush=0.3)
    b.reg(files, info, pts, "screw", cq.Workplane("XY").circle(1.5).extrude(9).union(cq.Workplane("XY").circle(3).extrude(2)).rotate((0, 0, 0), (0, 1, 0), 90).translate((0, 0, 3)))
    load = [(CK[i % 3], M) for i, M in enumerate(B)]
    half = load[: len(load) - 3]
    cam = lambda t, v, dist, fov=24: dict(cam=d.at(t, v, dist), target=t, fov=fov)
    def px(c, p, size):
        o, t = np.array(c["cam"], float), np.array(c["target"], float)
        f = (t - o) / np.linalg.norm(t - o)
        r = np.cross(f, [0, 0, 1])
        r /= np.linalg.norm(r)
        v, k = np.asarray(p, float) - o, size[0] / 2 / math.tan(math.radians(c["fov"] / 2))
        return size[0] / 2 + k * (v @ r) / (v @ f), size[1] / 2 - k * (v @ np.cross(r, f)) / (v @ f)
    def label(dr, xy, txt, size=17, line=None):
        f = lc.font(size, True)
        w = dr.textlength(txt, font=f)
        x, y = xy[0] - w / 2, xy[1]
        if line:
            dr.line([(xy[0], y + size / 2), tuple(line)], fill="#1a1a1a", width=2)
            dr.ellipse((line[0] - 4, line[1] - 4, line[0] + 4, line[1] + 4), fill="#1a1a1a")
        dr.rounded_rectangle((x - 6, y - 3, x + w + 6, y + size + 5), 5, fill="#ffffff")
        dr.text((x, y), txt, fill="#1a1a1a", font=f)
    sv = R["shift"] * np.array(R["nrm"])
    TS, T0 = Tr(sv[0], sv[1], -FLOOR), Tr(0, 0, -FLOOR)
    q = {k: tuple(v) for k, v in R["q"].items()}
    gb = G["brick"]
    Mob, pb = d.obj_matrix(gb), b.path_of(gb, gb["drop"])
    ob = lambda fl, T: T @ CL(fl) @ Mob
    S1, S2, S3 = (1040, 780), (1040, 500), (520, 420)
    shot = lambda n, it, c_, size=S1, ghost=(): lc.shot(f"bib_{n}.png", files, it, colours=COL, floor=0.0, spp=spp, size=size, ghost=ghost, **c_)
    def stack(big, small, texts, out):
        im = Image.new("RGB", (1040, 780), "#f6f4f0")
        im.paste(big, (0, 0))
        for i, p in enumerate(small):
            im.paste(Image.open(p).convert("RGB").resize((342, 276), Image.LANCZOS), (i * 349, 504))
        dr = ImageDraw.Draw(im, "RGBA")
        for i, txt in enumerate(texts):
            label(dr, (i * 349 + 171, 752), txt, 15)
        p = os.path.join(TMP, out)
        im.save(p)
        return p
    # 1 hero: right claw holds nothing, both tools docked, basket full
    litter = [("b_yellow", Tr(172, 58, 0) @ Rz(25)), ("b_blue", Tr(180, 6, 0) @ Rz(-50)), ("small brick", Tr(172, -28, 0) @ Rz(10)), ("b_red", Tr(172, -66, 0) @ Rz(80))]
    r1 = shot("r1", robot(extra=load) + litter, cam((34, 4, 42), (0.70, 0.46, 0.74), 1010))
    # 2 pick
    gn = {}
    for n in d.CLAW_FIXED + d.CLAW_MOVING + ("brick",):
        gn[n] = "g_" + n
        files["g_" + n], COL["g_" + n] = files[n], COL[n]
    trail = [(gn[n], M) for i in (0, 2, 5) for n, M in d.claw_items(TS, pb[i], False) if n in gn]
    c2 = cam((25, 12, 104), (0.95, -0.55, 0.50), 1290)
    big = Image.open(shot("r2a", robot(q, pb[-1], ("brick", Mob), T=TS, extra=half) + trail + [("brick", ob(pb[i], TS)) for i in (0, 2, 5)], c2, S2, tuple(gn.values()))).convert("RGB")
    dr = ImageDraw.Draw(big, "RGBA")
    dr.line([px(c2, mv(ob(p, TS), np.array([[0, 0, 5]]))[0], S2) for p in b.path_of(gb, gb["drop"], 60)], fill="#d0170fc0", width=4)
    label(dr, (190, 466), "4  brick over the basket, claw opens")
    c3 = [cam((0, 0, 40), (-0.02, 0.0, 1.0), 960), cam((80, 55, 38), (0.95, -0.30, 0.38), 430), cam((60, 35, 95), (0.95, -0.55, 0.45), 900)]
    sm = [shot("r2b", robot(q, WALK, T=TS, extra=half) + [("brick", ob(pb[0], TS))], c3[0], S3),
          shot("r2c", robot(q, pb[0], ("brick", Mob), T=TS, extra=half), c3[1], S3), shot("r2d", robot(q, pb[5], ("brick", Mob), T=TS, extra=half), c3[2], S3)]
    im1 = Image.open(sm[0]).convert("RGB")
    dr = ImageDraw.Draw(im1, "RGBA")
    old = [px(c3[0], (x, y, RIM - FLOOR), S3) for x, y in g.poly("up", 0.0)]
    for i in range(0, len(old), 10):
        dr.line(old[i:i + 6], fill="#d0170f", width=4)
    P0, P1 = np.array(px(c3[0], (0, 0, RIM - FLOOR), S3)), np.array(px(c3[0], (3 * sv[0], 3 * sv[1], RIM - FLOOR), S3))
    u = (P1 - P0) / np.linalg.norm(P1 - P0)
    v = np.array([-u[1], u[0]])
    dr.line([tuple(P0), tuple(P1 - 14 * u)], fill="#d0170f", width=7)
    dr.polygon([tuple(P1), tuple(P1 - 20 * u + 12 * v), tuple(P1 - 20 * u - 12 * v)], fill="#d0170f")
    im1.save(sm[0])
    r2 = stack(big, sm, (f"1  body shifts {R['shift']} mm, feet stay", "2  claw shuts on the brick", "3  leg lifts and folds back"), "bib_r2.png")
    # 3 swap: the claw pulls the magnet bar down out of the dock
    dk = [tuple(p) for p in R["dock"]]
    ap = R["approach"]
    wk = tuple(R["tool_poses"]["work"][2])
    c4 = cam((122, 26, 36), (0.92, -0.50, 0.10), 470)
    big = Image.open(shot("r3a", robot(q, dk[14], T=TS, extra=half, tool=True), c4, S2)).convert("RGB")
    dr = ImageDraw.Draw(big, "RGBA")
    tw = lambda p, i=0: mv(TS @ CL(dk[i]) @ MTOOL, np.array([p], float))[0]
    label(dr, (150, 60), "socket opens downwards", 16, px(c4, mv(TS @ g.M_TOOL(), np.array([[g.SR + 9, g.ST, g.ARM1_ + 6]]))[0], S2))
    label(dr, (130, 410), "taper and magnet", 16, px(c4, tw((g.SR + 6, g.ST, g.ARM1_ + 5), 14), S2))
    label(dr, (180, 466), "2  claw pulls the tool down 15 mm")
    Mw = TS @ CL(wk) @ MTOOL
    w0 = mv(Mw, np.array([[60.0, -20.0, 0.0]]))[0]
    scr = [("screw", Tr(w0[0] + x, w0[1] + y, 0) @ Rz(r)) for x, y, r in ((26, -22, 20), (34, -2, 80), (18, -36, 130), (44, -20, 50), (38, 18, 0), (50, 4, 100))]
    sm = [shot("r3b", robot(q, tuple(ap[min((i for i, x in enumerate(R['approach_dx']) if x is not None), key=lambda i: abs(R['approach_dx'][i] - 16))]), T=TS, extra=half), cam((112, 34, 44), (0.80, -0.70, 0.22), 440), S3), shot("r3c", robot(q, wk, T=TS, extra=half, tool=True) + scr, cam((112, 58, 30), (0.86, -0.42, 0.50), 480), S3),
          shot("r3d", robot(q, (g.TH_D, dk[0][1], dk[0][2], dk[0][3] + 15), T=TS, extra=half), cam((112, 16, 44), (0.98, -0.28, 0.14), 500), S3)]
    r3 = stack(big, sm, ("1  open claw swings in", "3  magnet bar sweeps up screws", "4  pushed back up, claw lets go"), "bib_r3.png")
    # 4 cut away along the robot, and pulled apart
    YC = -6.0
    def cutname(n, M):
        w = tf(s[n], M).intersect(box(-300, 300, YC, 300, -200, 300))
        nn = f"c{len(files)}_{n}"
        if w.val().Volume() < 1:
            return None
        b.reg(files, info, pts, nn, w)
        COL[nn] = COL[n]
        lc.ROUGH[nn] = lc.ROUGH.get(n, 0.3)
        return nn
    it = []
    for n, M in g.body_items(("brush", "bristle")) + load:
        nn = cutname(n, M)
        if nn:
            it.append((nn, T0))
    it += d.claw_items(T0, WALK, False) + d.stock_items(T0 @ RL_M, WALK[:3])
    S4 = (1040, 400)
    c5 = cam((8, 0, 53), (0.05, -1.0, 0.20), 830)
    top = Image.open(shot("r4a", it, c5, S4)).convert("RGB")
    dr = ImageDraw.Draw(top, "RGBA")
    P = lambda x, z: px(c5, (x, YC, z - FLOOR), S4)
    x0 = P(-3, 0)[0]
    dr.line([P(-3, g.ZIN), P(-3, RIM)], fill="#ffffff", width=9)
    dr.line([P(-3, g.ZIN), P(-3, RIM)], fill="#d0170f", width=5)
    label(dr, (x0 + 66, P(0, 52)[1]), f"{g.DEPTH:.0f} mm deep", 17)
    label(dr, (110, 296), "upper board", 15, P(-46, g.B2Z + 0.8))
    label(dr, (120, 340), "main board", 15, P(-46, g.BZ + 0.8))
    label(dr, (940, 340), "pan", 15, P(48, g.ZP + 1))
    dr.line([P(20, g.ZP), P(20, FLOOR)], fill="#1a1a1a", width=3)
    label(dr, (P(20, 0)[0] + 80, P(0, (g.ZP + FLOOR) / 2)[1] - 8), f"{g.ZP-FLOOR:.0f} mm belly", 15)
    H = Tr(XH, YH, 0) @ Rz(SPLAY)
    T1 = Tr(0, 0, -FLOOR + 40)
    bx = Tr(-160, 0, 0)
    ax = [("tub", T1), ("deck", T1 @ Tr(0, 0, 22)), ("rail_nose", T1)] + [(n, T1 @ Tr(0, 0, -24)) for n in ("pan", "board", "board2", "parts", "parts2", "pillars")]
    ax += [(n, T1 @ Tr(24, -10, 0) @ M) for n, M in g.body_items() if n in ("bar",)] + [(n, T1 @ Tr(26, -10, -30) @ M) for n, M in g.body_items() if n in TB[1:]]
    ax += [("basket", T1 @ bx), ("pivots", T1 @ bx), ("handle", T1 @ bx @ b.M_handle(90))] + [(n, T1 @ bx @ M) for n, M in load]
    H = Tr(168, 40, -FLOOR + 6)
    ax += [(n, H) for n in ("hip", "horn_hip")] + [("coxa", H @ Tr(26, 0, 20))] + [(n, H @ Tr(26, 0, 56)) for n in ("knee", "horn_knee")]
    Mt = H @ Tr(72, 0, 22) @ d.M_thigh(A0)
    Mc = H @ Tr(100, 0, 10) @ d.M_shin(A0, PSI0)
    ax += [("link", Mt), ("foot", Mt @ Tr(0, 0, 34)), ("horn_foot", Mt @ Tr(0, 0, 34))] + [(n, Mc) for n in ("cshin", "shoe", "micro", "cap")] + [(n, Mc @ Tr(-30, 0, 0)) for n in ("finger", "fpad")]
    bot = Image.open(shot("r4b", ax, cam((42, 0, 92), (0.35, -1.0, 0.46), 1560), (1040, 376))).convert("RGB")
    im = Image.new("RGB", (1040, 780), "#f6f4f0")
    im.paste(top, (0, 0))
    im.paste(bot, (0, 404))
    r4_ = os.path.join(TMP, "bib_r4.png")
    im.save(r4_)
    yes, no = [NAME.get(o, o) for o in b.OBJ if ok[o]], [NAME.get(o, o) for o in b.OBJ if not ok[o]]
    lc.sheet(os.path.join(HERE, f"{SLUG}.png"), "Boards flat in the belly, one deep basket between the hips",
             [f"Basket {ml:.0f} ml against 212 on the stock chassis (x{ml/212:.1f}): {g.DEPTH:.0f} mm deep, {bn['bricks']} LEGO 2x4 by the volume rule, {len(B)} drawn. Rim level with the hips, {RIM-FLOOR:.0f} mm up; belly {g.ZP-FLOOR:.0f} mm. Mass {M0/1000:.2f} kg empty.",
              f"Pick to basket checked for: {', '.join(yes) or 'nothing'}{'; NOT: ' + ', '.join(no) if no else ''}. Body shifts {R['shift']} mm, margin {min(mp, mt):.0f} mm on three feet. Tool swap by the claw itself: {'checked, geometry only' if swap_ok else 'only partly'}.",
              "Needs: boards 12 mm apart instead of 22, sideways servo plugs, no Raspberry Pi or lidar on the upper board. Servo holes assumed, leads not drawn, board parts are placeholders."],
             [(r1, f"Hero: {len(B)} bricks in the basket, two tools docked under the nose\nClaw legs in front, stock legs behind; the basket lifts out by its handle"),
              (r2, "Pick: floor to basket with the front left claw\nSee-through: the claw earlier on its way. Dashed: the basket before the shift (arrow drawn 3x)"),
              (r3, "Swap: the claw takes a tool from the dock by itself\nMagnet bar (left claw), brush bar (right claw). It cannot walk while a claw holds a tool"),
              (r4_, "Cut away and pulled apart: the basket sits over both boards\nThe pan drops off downwards with the boards on it")],
             [("tub", COL["tub"]), ("pan", COL["pan"]), ("basket", COL["basket"]), ("boards", COL["board2"]), ("hip bracket", COL["coxa"]), ("thigh", COL["link"]), ("shin / claw", COL["cshin"]), ("finger", COL["finger"]), ("rubber", COL["shoe"]),
              ("tool dock", COL["bar"]), ("tools", SKY), ("leg servos", COL["hip"]), ("LEGO", COL["b_red"])], cols=2)
    print("sheet written")
