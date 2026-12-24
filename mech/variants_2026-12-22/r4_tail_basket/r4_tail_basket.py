"""Round-4 design "r4_tail_basket" (2026-12-23): THE TAIL BASKET. CONCEPT FOR REVIEW ONLY, nothing is ordered.

The basket hangs on a tool rail at the robot's TAIL, past the rear hips. Front claws cannot get there (worked out in `check`), so the claws are on
the REAR legs: the robot backs up to a brick, a rear claw takes it, folds up, turns inwards past straight-back and lets it fall into the basket.
  basket   slides down onto the tail rail, lifts off by hand. Its floor slopes down towards the body.
  lid      stays free of the basket: a rack with two small tools for the rear claws, and a camera mast that looks back over the basket.
  chassis  stock sprawl_stacked_knee plus a second rail block, minus two pocket corners at the tail so the rear hips turn 12 deg further inwards.
  legs     rear = ../stack_leg_claw, front = stock ../sprawl_stacked_knee, both unchanged.

ASSUMED: everything chassis_concept.py, sprawl_stacked_knee.py and stack_leg_claw.py assume (servo case height, shaft offset, screw holes, friction 0.5);
boards 60 g, screws + nuts + leads 45 g at the chassis centre, camera 4 g, no battery. Camera, rake tines and bristles are PLACEHOLDERS. Leads not drawn.
Frames: see geo.py. CODE FRAME +X = TAIL. Bricks in the pictures are placed by a script (../r4_front_loader/heap_boxes.py), not a drop test.
Run: SHELL_TMP=<dir> uv run --with cadquery --with mitsuba --with numpy --with scipy --with pillow --with shapely python r4_tail_basket.py [spp | check]"""
import json, hashlib, itertools
from geo import *
import geo as g
CAPACITY = {}

def lerp(a, b, n):
    return [tuple(np.array(a) + (np.array(b) - np.array(a)) * t) for t in np.linspace(0, 1, n + 1)[1:]]
def no_pads(h, held):                # contacts that are meant: the held thing on the two pads
    return [x for x in h if not (held in x and ("shoe" in x or "fpad" in x))]
def others(s, st):                   # the three other legs as placed solids
    q = sc.claw_groups(s, *st["FR"])
    out = {f"other claw {n}": v[0].mirror("XZ") for k in q for n, v in q[k].items()}
    sc.use(GROUPS_S)
    for nm, ax in (("RL", ("YZ",)), ("RR", ("YZ", "XZ"))):
        for k, d in sk.leg_placed(s, *st[nm]).items():
            for n, v in d.items():
                w = v[0]
                for a in ax: w = w.mirror(a)
                out[f"nose leg {nm} {n}"] = w
    sc.use(GROUPS_C)
    return boxed(out)

def drop_search(s, body, PTS, oth, gb):
    Mo = sc.obj_matrix(gb)
    poly = np.array(inset(PLAN, BW + 1.0))
    cands = []
    for th in np.arange(-16.0, 20.1, 4.0):
        for al in np.arange(15.0, 90.1, 5.0):
            for ps in np.arange(60.0, 84.1, 4.0):
                M = Tr(XH, YH, 0) @ Rz(th) @ M_shin(al, ps)
                B = mv(M, mv(Mo, PTS["brick"]))
                if not sc.pip(B[:, :2], poly).all():
                    continue
                ctr = B.mean(0)
                fall = B[:, 2].min() - floor_z(ctr[0], 1)
                if fall < 25.0:                                  # room for a layer of bricks under it
                    continue
                cands.append((fall, float(th), float(al), float(ps), ctr.tolist(), float(B[:, 2].min())))
    cands.sort()
    for n, (_, th, al, ps, ctr, low) in enumerate(cands[:150]):
        if no_pads(claw_hits(s, body, (th, al, ps, gb["phi"]), oth, held=("brick", Mo)), "brick"):
            continue
        if [h for h in claw_hits(s, body, (th, al, ps, gb["phi"] + 25.0), oth) if "finger" in h or "fpad" in h]:
            continue
        out = dict(theta=th, alpha=al, psi=ps, centre=ctr, low=low, tried=n + 1, found=len(cands))
        out["high"] = [max(c[0] for c in cands), next(c[1:4] for c in cands if c[0] == max(q[0] for q in cands))]
        return out
    return dict(found=len(cands), theta=None)

def pick_path(gb, dr):
    a = (SPLAY, gb["alpha"], gb["psi"], gb["phi"])
    up, over, e = (SPLAY, 68.0, 78.0, gb["phi"]), (dr["theta"], 68.0, 78.0, gb["phi"]), (dr["theta"], dr["alpha"], dr["psi"], gb["phi"])
    return [a] + lerp(a, up, 5) + lerp(up, over, 5) + lerp(over, e, 4)

def dock_path():                     # as r4_long_body: open claw slides onto the parked handle, 1 mm steps from 18 mm
    ank = lambda al: max(al - DOCK[1] + DOCK[2], -111.0)
    seat = mv(M_shin(DOCK[1], DOCK[2]), np.array([[XM, 0, -60.0]]))[0]
    d = M_shin(DOCK[1], DOCK[2])[:3, :3] @ np.array([0, 0, -1.0])
    out = []
    for k in range(18, -1, -1):
        f = lambda q: float(np.dot(mv(M_shin(q[0], ank(q[0])), np.array([[XM, 0, -60.0]]))[0] - seat, d) + k)
        al = float(fsolve(f, DOCK[1] - k)[0])
        out.append((DOCK[0], al, ank(al)))
    return out

RAISE = dict(claw=(SPLAY, 15.0, 90.0, 0.0), stock=(SPLAY, 15.0, 90.0))                          # a leg simply lifted, for the balance table
def shift_for(info, lifted, poses, load, need, qmax=60):
    """Smallest straight body shift away from the lifted leg, in the direction square to the line through the two feet beside it. -> (shift, margin)"""
    front, sx, sy = LEG[lifted]
    f = feet((0, 0), ())
    nm = list(LEG)
    a, b = [f[nm.index(n)] for n in LEG if (LEG[n][1] == sx) != (LEG[n][2] == sy)]
    e = (b - a) / np.linalg.norm(b - a)
    d = np.array([e[1], -e[0]])
    d = d if d @ np.array([sx, sy]) < 0 else -d
    for q in np.arange(0.0, qmax, 1.0):
        sh = d * q
        st = stance(sh)
        m = min(margin(info, st, sh, lifted, p, load) for p in poses)
        if m >= need:
            break
    return [float(v) for v in sh], float(m)
def margin(info, st, sh, lifted, pose, load, **kw):
    c = centre(info, scene(st, **{lifted: pose}, **kw), load, LOAD_AT)[1]
    return r4.balance_margin(c, feet(sh, (lifted,) if lifted else ()))
def tip_load(info, st, sh, lifted, pose, top=20000.0):    # grams in the basket at which the margin reaches zero
    f = lambda w: margin(info, st, sh, lifted, pose, w)
    if f(0) <= 0: return 0.0
    if f(top) > 0: return None
    lo, hi = 0.0, top
    for _ in range(30):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if f(mid) > 0 else (lo, mid)
    return lo

def analysis(s, body, PTS, info):
    R = {}
    st0 = stance((0, 0))
    parked = boxed({"parked rake": tf(s["rake"], M_DOCK), "parked brush": tf(s["brush"], M_DOCK).mirror("XZ"), "parked bristles": tf(s["bristles"], M_DOCK).mirror("XZ")})
    bodyT = dict(body, **parked)
    names = list(BODY)
    R["body_bad"] = sum([hits({a: body[a]}, {b: body[b] for b in names[i + 1:]}) for i, a in enumerate(names)], []) + hits(parked, body) + hits({"rake": parked["parked rake"]}, {k: v for k, v in parked.items() if k != "parked rake"})
    print("body", R["body_bad"], flush=True)
    oth = others(s, st0)
    neigh = lambda *k: {n: v for n, v in oth.items() if n.startswith(k)}
    R["hip"] = sweep(lambda t: claw_hits(s, bodyT, (t, A0, PSI0, 0.0), oth), SPLAY)
    R["hip_up"] = sweep(lambda t: claw_hits(s, bodyT, (t, 68.0, 78.0, 0.0), oth), SPLAY)
    sc.use(GROUPS_S)
    rb = boxed({n: v[0].mirror("YZ") for n, v in bodyT.items()})
    R["hip_nose"] = sweep(lambda t: sk.pose_hits(s, rb, t, A0, PSI0), SPLAY)
    sc.use(GROUPS_C)
    R["knee"] = sweep(lambda x: claw_hits(s, bodyT, (SPLAY, x, PSI0, 0.0)), A0)
    R["ankle"] = sweep(lambda x: claw_hits(s, {}, (SPLAY, 20.0, x, 0.0), pairs=(("thigh", "shin"), ("thigh", "finger"))), PSI0, span=235)
    kr, ar = R["knee"][:2], R["ankle"][:2]
    print("ranges", R["hip"], R["hip_up"], R["hip_nose"], kr, ar, flush=True)
    R["grasp"] = {}
    for o in OBJ:
        q, _ = sc.best_grasp(o, 125.0, kr, ar)
        if q:
            q["alpha"], q["psi"], ok = sc.leg_for(q, kr, ar)
            q["hits"] = no_pads(claw_hits(s, bodyT, (SPLAY, q["alpha"], q["psi"], q["phi"]), oth, held=(SOL.get(o, o), sc.obj_matrix(q))), SOL.get(o, o)) if ok else ["out of range"]
        R["grasp"][o] = q
        print(o, {k: q[k] for k in ("sig", "phi", "margin", "alpha", "psi", "hits")} if q else None, flush=True)
    gb = R["grasp"]["brick"]
    R["drop"] = dr = drop_search(s, bodyT, PTS, oth, gb)
    print("drop", dr, flush=True)
    if dr["theta"] is None:
        return R
    path = pick_path(gb, dr)
    R["path"] = [list(p) for p in path]
    full = CAPACITY["g"]
    # --- balance: the pick, at the shift that gives 12 mm with an EMPTY and with a FULL basket
    pp = path[::2] + [path[-1]]
    R["shift_empty"], R["m_empty"] = shift_for(info, "FL", pp, 0.0, 12.0)
    R["shift"], R["m_full"] = shift_for(info, "FL", pp, full, 12.0)
    sh = R["shift"]
    st = stance(sh)
    R["m_path"] = [[margin(info, st, sh, "FL", p, w) for p in path] for w in (0.0, full)]
    R["tip_pick"] = min(tip_load(info, st, sh, "FL", p) or 1e9 for p in path)
    print("shift", R["shift_empty"], sh, R["m_path"], R["tip_pick"], flush=True)
    # --- balance table: all feet down, each leg lifted
    T = {}
    T["all"] = dict(m0=margin(info, st0, (0, 0), None, None, 0.0) if 0 else r4.balance_margin(centre(info, scene(st0))[1], feet((0, 0))), mf=r4.balance_margin(centre(info, scene(st0), full, LOAD_AT)[1], feet((0, 0))))
    lo, hi = 0.0, 1e6
    for _ in range(50):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if r4.balance_margin(centre(info, scene(st0), mid, LOAD_AT)[1], feet((0, 0))) > 0 else (lo, mid)
    T["all"]["tip"] = lo
    for n in LEG:
        p = RAISE["claw" if LEG[n][0] else "stock"]
        q = dict(m0=margin(info, st0, (0, 0), n, p, 0.0), mf=margin(info, st0, (0, 0), n, p, full))
        q["s0"], q["ms0"] = shift_for(info, n, [p], 0.0, 12.0)
        q["sf"], q["msf"] = shift_for(info, n, [p], full, 12.0)
        q["tip"] = tip_load(info, stance(q["sf"]), q["sf"], n, p)
        T[n] = q
    R["table"] = T
    print("table", json.dumps(T, default=float), flush=True)
    # --- clashes along the pick, legs standing in the shifted stance
    ot = others(s, st)
    R["path_hits"] = [no_pads(claw_hits(s, bodyT, p, ot, held=("brick", sc.obj_matrix(gb))), "brick") for p in path]
    mid = [tuple((np.array(a) + np.array(b)) / 2) for a, b in zip(path, path[1:])]
    R["mid_hits"] = [no_pads(claw_hits(s, bodyT, p, ot, held=("brick", sc.obj_matrix(gb))), "brick") for p in mid]
    sc.use(GROUPS_S)
    R["stance_hits"] = sk.pose_hits(s, rb, *st["RL"]) + sk.pose_hits(s, boxed({n: v[0].mirror("XZ") for n, v in rb.items()}), *st["RR"])
    sc.use(GROUPS_C)
    R["stance_hits"] += claw_hits(s, boxed({n: v[0].mirror("XZ") for n, v in bodyT.items()}), st["FR"])
    R["obj_drop"] = {}
    for o in OBJ:
        q = R["grasp"][o]
        if q and o != "brick":
            R["obj_drop"][o] = [no_pads(claw_hits(s, bodyT, (p[0], p[1], p[2], q["phi"]), ot, held=(SOL.get(o, o), sc.obj_matrix(q))), SOL.get(o, o)) for p in path[1:]]
    print("hits", R["path_hits"], R["mid_hits"], R["stance_hits"], R["obj_drop"], flush=True)
    # --- tool swap
    dk = dock_path()
    R["dock"] = [list(p) for p in dk]
    R["dock_hits"] = [claw_hits(s, bodyT, p + (OPEN,), ot) for p in dk]
    G = Tr(XM, 0, -60.0)
    R["dock_err"] = r4.insertion([leg_mats(*p)["shin"] @ G for p in dk], M_DOCK @ G)
    R["dock_side"] = [float((np.linalg.inv(M_DOCK) @ leg_mats(*p)["shin"] @ G)[0, 3] - XM) for p in dk]
    R["room"] = []
    for i in (3, 6, 9, 12, 15, 17):  # how far off the open claw may be at each step before it touches the handle
        P, row = np.linalg.inv(M_DOCK) @ leg_mats(*dk[i])["shin"], []
        for dx, dy in ((0, 1), (0, -1), (-1, 0), (1, 0)):
            q = 0.0
            while q < 10 and not any(vol(tf(s[n], Tr(dx * (q + 0.5), dy * (q + 0.5), 0) @ P @ (Rd(OPEN) if n in CLAW_MOVING else I4)), s["rake"]) > 0.5 for n in ("shoe", "cshin", "finger", "fpad")):
                q += 0.5
            row.append(q)
        R["room"].append([R["dock_err"][i][0]] + row)
    nor = {k: v for k, v in bodyT.items() if k != "parked rake"}
    way = [(SPLAY, 68.0, 60.0, OPEN), (SPLAY, 95.0, 20.0, OPEN), (TD, 95.0, -20.0, OPEN)]
    R["approach"] = [list(p) for p in [way[0]] + lerp(way[0], way[1], 3) + lerp(way[1], way[2], 4) + lerp(way[2], dk[0] + (OPEN,), 5)]
    R["approach_hits"] = [claw_hits(s, bodyT, tuple(p), ot) for p in R["approach"]]
    R["shut_hits"] = no_pads(claw_hits(s, nor, DOCK + (HOLD,), ot, held=("rake", I4)), "rake")
    lift = [(TD, DOCK[1], DOCK[2] + k, HOLD) for k in range(0, 45, 3)]
    lift += lerp(lift[-1], (TD, 104.0, -20.0, HOLD), 3) + lerp((TD, 104.0, -20.0, HOLD), (SPLAY, 95.0, 20.0, HOLD), 3) + lerp((SPLAY, 95.0, 20.0, HOLD), (SPLAY, 25.0, 45.0, HOLD), 5)
    R["lift"] = [list(p) for p in lift]
    R["lift_hits"] = [no_pads(claw_hits(s, nor, p, ot, held=("rake", I4)), "rake") for p in lift]
    print("dock", R["dock_hits"], R["room"], R["approach_hits"], "shut", R["shut_hits"], "lift", R["lift_hits"], flush=True)
    R["rake_floor"] = None
    best = []
    for sig in np.arange(20.0, 76.0, 2.5):
        low = mv(Ry_up(sig), PTS["rake"])[:, 2].min()
        sa = (FLOOR + 0.3 - low - KZ) / FEM
        if abs(sa) < 1:
            al = math.degrees(math.asin(sa)); pose = (SPLAY, al, al + 90 - sig, HOLD)
            tip = mv(leg_mats(*pose)["shin"], PTS["rake"])
            if kr[0] <= al <= kr[1] and ar[0] <= pose[2] <= ar[1]:
                best.append((float(np.hypot(tip[:, 0] - XH, tip[:, 1] - YH).max()), pose))
    for far, pose in sorted(best, reverse=True):
        if not no_pads(claw_hits(s, nor, pose, ot, held=("rake", I4)), "rake"):
            R["rake_floor"] = [far, list(pose)]; break
    R["swap_margin"] = min([margin(info, st, sh, "FL", tuple(p) + (OPEN,), w) for p in dk for w in (0.0, full)] + [margin(info, st, sh, "FL", tuple(p), w, tool_l="held") for p in lift + ([R["rake_floor"][1]] if R["rake_floor"] else []) for w in (0.0, full)])
    print("rake floor", R["rake_floor"], "swap margin", R["swap_margin"], flush=True)
    # --- what the mast camera sees: straight lines from the lens to nine points of the brick at pick, against every part's triangles
    R["view"] = view(s, stance((0, 0)), gb)
    print("view", R["view"], flush=True)
    KG = CAPACITY["mass"] / 1000
    for k in ("crouch", "tall"):
        sc.BODY = tuple(n for n in BODY if n not in ("rack", "mast", "camera"))                  # heights without the things that stand on the lid
        R[k] = sc.stance_search(s, body, PTS, info, kr, ar, k, KG)
        sc.BODY = BODY
    sk.NX, nx0 = PLAN[-1][0] + 1.4 - sk.RAIL_D, sk.NX                                              # the fold rectangle must include the basket
    R["fold"] = sk.fold_search(s, bodyT, PTS, kr, ar)
    sk.NX = nx0
    sc.use(GROUPS_S); R["fold_nose"] = [sk.pose_hits(s, rb, f["theta"], f["alpha"], f["psi"]) for f in R["fold"]]; sc.use(GROUPS_C)
    print("stances", R["crouch"], R["tall"], R["fold"], R["fold_nose"], flush=True)
    hi_ = sorted((-mv(M_shin(al, ps), np.array([[SOLE_X, 0, -TIB]]))[0, 2], float(al), float(ps)) for al in np.arange(kr[0], kr[1] + 0.01, 2.0) for ps in np.arange(ar[0], ar[1] + 0.01, 3.0))
    R["high"] = next(((-z - FLOOR, a, p) for z, a, p in hi_[:60] if not claw_hits(s, bodyT, (SPLAY, a, p, 0.0), oth)), None)
    sc.STOCK["hip"] = (SPLAY - R["hip_nose"][0], R["hip_nose"][1] - SPLAY)
    R["lid"] = sc.lid_space(s, R["hip_up"][:2], R["hip_nose"][:2])
    return R

def lens():
    a = math.radians(TILT)
    return np.array([MX + 9 + 9.5 * math.cos(a), 0.0, MZ - 9.5 * math.sin(a)]), np.array([math.cos(a), 0.0, -math.sin(a)])
def view(s, st, gb):                 # share of the brick's points the lens sees: brick on the floor beside the open claw's foot, then 40, 80 mm further out
    o, axis = lens()
    tri = []
    for n, M in scene(st):
        if n in ("camera", "mast"): continue
        vs, ts = s[n].val().tessellate(0.1, 0.3)
        V = mv(M, np.array([[v.x, v.y, v.z] for v in vs]))
        tri.append(V[np.array(ts)])
    T = np.vstack(tri)
    A, E1, E2 = T[:, 0], T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]
    def blocked(p):
        d = p - o
        h = np.cross(d, E2); det = (E1 * h).sum(1); ok = np.abs(det) > 1e-9
        f = np.where(ok, 1 / np.where(ok, det, 1), 0); q = o - A
        u = f * (q * h).sum(1); c = np.cross(q, E1); v = f * (c @ d); t = f * (E2 * c).sum(1)
        return bool((ok & (u >= 0) & (v >= 0) & (u + v <= 1) & (t > 1e-4) & (t < 0.999)).any())
    out = {}
    u0 = XK + FEM * math.cos(math.radians(gb["alpha"])) - gb["AX"]
    c = mv(Tr(XH, YH, 0) @ Rz(SPLAY), np.array([[u0, 0, 0]]))[0]
    right = np.array([0, 1.0, 0]); up = np.cross(axis, right)
    def seen(x, y):                  # 5 points of a brick there, inside a wide lens' field (ASSUMED 102 x 67 deg)
        k = 0
        for dx, dy in ((0, 0), (7, 0), (-7, 0), (0, 7), (0, -7)):
            v = np.array([x + dx, y + dy, FLOOR + 8.0]) - o
            f = v @ axis
            if f > 0 and abs(math.degrees(math.atan2(v @ right, f))) < 51 and abs(math.degrees(math.atan2(v @ up, f))) < 33.5 and not blocked(np.array([x + dx, y + dy, FLOOR + 8.0])):
                k += 1
        return k
    out["grip"] = seen(c[0], c[1])
    out["straight out from the grip"] = next((d for d in range(0, 500, 10) if all(seen(c[0] + (d + e) * 0.7071, c[1] + (d + e) * 0.7071) == 5 for e in (0, 10, 20))), None)
    out["straight back from the grip"] = next((d for d in range(0, 500, 10) if all(seen(c[0] + d + e, c[1]) == 5 for e in (0, 10, 20))), None)
    out["behind the basket, middle"] = next((d for d in range(0, 500, 10) if all(seen(PLAN[-1][0] + d + e, 0.0) == 5 for e in (0, 10, 20))), None)
    return out

if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 64
    sc.use(GROUPS_C)
    s, files, info, PTS = build()
    print("solids", {n: s[n].solids().size() for n in ("tub", "deck", "basket", "rack", "mast", "rake", "brush")}, flush=True)
    cav = cavity().val()
    ml, LOAD_AT = cav.Volume() / 1000, tuple(cav.Center().toTuple())
    bn = r4.basket_numbers(0, 0, 0, ml)
    mass, com0 = centre(info, scene())
    CAPACITY.update(g=r4.MASS["brick"] * bn["bricks"], mass=mass)
    body = boxed({n: s[n] for n in BODY})
    key = hashlib.md5((open(os.path.join(HERE, "geo.py")).read() + open(os.path.abspath(__file__)).read().split('if __name__ ==')[0]).encode()).hexdigest()
    cache = os.path.join(TMP, f"{PRE}_analysis.json")
    R = json.load(open(cache)) if os.path.exists(cache) else {}
    if R.get("key") != key:
        R = analysis(s, body, PTS, info)
        R["key"] = key
        json.dump(R, open(cache, "w"), default=float)
    import report
    N = report.numbers(globals())
    if "check" not in sys.argv:
        import pictures
        pictures.draw(globals(), N, spp)
