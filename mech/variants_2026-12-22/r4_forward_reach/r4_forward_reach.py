"""Round-4 design "r4_forward_reach" (2026-12-23): the front hips sit at the nose corners and point FORWARD, the front shins are 25 mm longer, the front
thighs 14 mm, so both claws work together on the floor ahead of a low, level nose camera, like two arms at a table. CONCEPT FOR REVIEW ONLY, nothing is ordered.

  front hips  the hip servo lies along the body behind its shaft (stock: across the body). The leg then swings about evenly to both sides of straight
              ahead, so the claws cross the centre line; with the stock hips they stop 6 deg inward of straight ahead and never meet.
  front shins stack_leg_claw's claw hung 25 mm further below the ankle on a windowed neck: 105 mm instead of 80. A pick needs a nearly plumb shin, so on the
              floor the longer shin alone adds little reach; the front thigh is therefore 14 mm longer too (70 instead of 56).
  camera      set back between the hips, in a housing on a short piece of the standard nose rail, between the two hip brackets, axis level (owner's rule). PLACEHOLDER size.
  sitting     with both front feet off the floor nothing but the belly can carry the robot: it sits down on eight rubber pads, then has two free arms.
  basket      r4_boards_on_edge's: boards upright in side pods, basket sunk between them. The longer shins let go near its MIDDLE.
  tools       a dock on each pod, slot curved round the front hip's axis; rake left, magnet wand right, each claw takes its own.

ASSUMED: everything chassis_concept, stack_leg_claw and r4_boards_on_edge assume; camera 66.3 x 52.3 deg field (catalogue class of the Raspberry Pi AI
Camera), 25 x 24 x 12 mm; boards 60 g, 25 g fixings, camera 6 g; friction 0.5. Leads not drawn. Statics and geometry only.
Run: SHELL_TMP=<dir> uv run --with cadquery --with mitsuba --with numpy --with scipy --with pillow --with shapely python r4_forward_reach.py [spp | check]"""
import itertools, json, hashlib
from geo_forward import *
SLUG, PRE = "r4_forward_reach", "r4fr"
TMP = lc.TMP
MARGIN, I4, MU, JERR = 15.0, np.eye(4), d.MU, 0.5
OBJ, NAME = b.OBJ, {"o_cap": "cap"}
BALL_G, BAG_G, CAM_G = 58.0, 8.0, 6.0                                      # ASSUMED
FIT, LEAD, WH, TLEN = g0.FIT, g0.LEAD, g0.WH, g0.TLEN
TH_PICK = -12.0                      # hip angle for a pick on the floor: inside the camera's picture
SIT = PADZ                           # floor height in the chassis frame when the robot sits on its pads
COL = dict(b.COL, cover="#e2ded4", cover2="#e2ded4", cap_f="#b3aea3", cap_r="#b3aea3", parts="#e8e4d8", parts2="#e8e4d8", rake="#7fb2e5", wand="#7fb2e5", board="#1f7a45",
           board2="#1f7a45", link_f=b.COL["link"], foot_f=b.COL["foot"], horn_foot_f=b.COL["horn_foot"], campod="#f2b632", camera="#101014", pads="#141416", spad="#141416", ball="#7ac943", bag="#c9ced6")

def leg_for(g, kr, ar, zf=WORK, ext=EXT, fem=FEF):                                 # d.leg_for for the longer shin and any body height
    sa = (zf + g["AZ"] + ext * math.cos(math.radians(g["sig"])) - KZ) / fem
    if abs(sa) > 1:
        return None, None, False
    al = math.degrees(math.asin(sa))
    ps = al + 90.0 - g["sig"]
    return al, ps, bool(kr[0] <= al <= kr[1] and ar[0] <= ps <= ar[1])
d.leg_for = leg_for

SRC = open(os.path.join(HERE, "geo_forward.py"), "rb").read() + b"".join(open(m.__file__, "rb").read() for m in (g0, d, b, sk))
def cached(name, fn):
    key = hashlib.md5(SRC + fn.__code__.co_code + repr(fn.__code__.co_consts).split(" at 0x")[0].encode()).hexdigest()
    p = os.path.join(TMP, f"{PRE}_{name}.json")
    if not (os.path.exists(p) and json.load(open(p))["key"] == key) or name in sys.argv:
        v = fn()
        json.dump(dict(key=key, v=v), open(p, "w"), default=lambda o: o.tolist() if hasattr(o, "tolist") else float(o))
        print("done", name, flush=True)
    return json.load(open(p))["v"]

def grams(n, info):
    return {"foot_f": r4.SERVO_G, "ball": BALL_G, "bag": BAG_G, "camera": CAM_G}.get(n) or (info[n][0] / 1000 * TPU if n in ("pads", "spad") else b.grams(n, info))
STAND = dict(FL=WALKF, FR=WALKF, RL=WALKR, RR=WALKR)
def robot(q=None, held=None, held_r=None, tool=None, tool_r=None, docked=("rake", "wand"), P=I4, load=(), basket_on=True, handle=0.0):
    """Everything as (name, matrix) in the body frame moved by P. held: (object, claw matrix)."""
    q = dict(STAND, **(q or {}))
    it = [(n, P) for n in BODY] + [(n, P @ M) for n, M in load]
    if basket_on:
        it += [("basket", P), ("pivots", P), ("handle", P @ b.M_handle(handle))]
    if docked and docked[0]:
        it.append((docked[0], P @ M_DOCK))
    if docked and docked[1]:
        it.append((docked[1], P @ FR_M @ M_DOCK))
    it += d.claw_items(P, tuple(q["FL"]), False, held) + d.claw_items(P @ FR_M, tuple(q["FR"]), False, held_r)
    it += d.stock_items(P @ RL_M, tuple(q["RL"])) + d.stock_items(P @ RR_M, tuple(q["RR"]))
    for t, S, k in ((tool, I4, "FL"), (tool_r, FR_M, "FR")):
        if t:
            it.append((t, P @ S @ leg_mats(*q[k])["shin"]))
    return it
def centre(info, items, load=0.0):
    A = [(grams(n, info), mv(M, info[n][3][None])[0]) for n, M in items] + [(b.FIX_G, (0, 0, 15.0))]
    return r4.com(A + ([(load, (0, 0, 32.0))] if load else []))

# ---------------------------------------------------------------- stance legs for a moved body: feet stay on their spots
def foot_home():
    a, f = math.radians(SPF), contact(AF, PF)[0]
    ar_, r = math.radians(SPR), sk.XA0
    return dict(FL=np.array([XHF + f * math.cos(a), YH + f * math.sin(a)]), RL=np.array([-(XHR + r * math.cos(ar_)), YH + r * math.sin(ar_)]))
def rear_ik(r, zf):                  # boot's lowest point under the ball centre 8.5 above the stick's end
    f = lambda q: np.subtract((lambda p: (p[0], p[2] - 8.5))(mv(M_ankle(q[0], q[1]), np.array([[0, 0, -TIB + 8.5]]))[0]), (r, zf))
    q, _, ok, _ = fsolve(f, (AR, PR), full_output=True)
    return (float(q[0]), float(q[1])) if np.abs(f(q)).max() < 1e-4 else None
def stance(shift, zf=FLOOR):         # shift: body moved by (dx, dy) in the world; -> leg angles, feet in the body frame
    h, q, F = foot_home(), {}, {}
    home = dict(FL=h["FL"], FR=h["FL"] * [1, -1], RL=h["RL"], RR=h["RL"] * [1, -1])
    for k, p in home.items():
        f = F[k] = p - np.asarray(shift, float)
        sx, sy, hx = (1, 1 if k == "FL" else -1, XHF) if k[0] == "F" else (-1, 1 if k == "RL" else -1, XHR)
        u, v = sx * f[0] - hx, sy * f[1] - YH
        r, th = math.hypot(u, v), math.degrees(math.atan2(v, u))
        a = front_ik(r, zf) if k[0] == "F" else rear_ik(r, zf)
        assert a, ("no stance", k, shift, zf)
        q[k] = (th,) + a + ((0.0,) if k[0] == "F" else ())
    return q, F

def lens_in(P):
    return mv(P, LENS[None])[0]
def in_picture(P3, lens):            # points -> inside the level camera's field
    v = np.asarray(P3, float) - lens
    x = np.maximum(v[:, 0], 1e-6)
    return (v[:, 0] > 5) & (np.abs(v[:, 1]) / x <= math.tan(math.radians(HFOV / 2))) & (np.abs(v[:, 2]) / x <= math.tan(math.radians(VFOV / 2)))

if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 0
    d.use(d.GROUPS_C)
    s, files, info, pts = solids(), {}, {}, {}
    b.PRE, b.TMP = PRE, TMP
    for n, v in s.items():
        b.reg(files, info, pts, n, v)
    B = lambda names: boxed({n: s[n] for n in names})
    body, bk = B(BODY), B(BASKET)
    dl, dr_ = boxed({"rake": tf(s["rake"], M_DOCK)}), boxed({"wand": mirror_y(tf(s["wand"], M_DOCK))})
    allb = dict(body, **bk)
    full = dict(allb, **dl, **dr_)
    gone = lambda *n: {k: v for k, v in full.items() if k not in n}
    def placed_leg(k, q):
        it = d.claw_items(I4, tuple(q), False) if k[0] == "F" else d.stock_items(I4, tuple(q))
        out = {}
        for n, M in it:
            w = tf(s[n], M)
            for a in {"FL": [], "FR": ["XZ"], "RL": ["YZ"], "RR": ["XZ", "YZ"]}[k]:
                w = w.mirror(a)
            out[f"{k} {n}"] = w
        return boxed(out)
    def legs(q, keys):
        return {n: v for k in keys for n, v in placed_leg(k, q[k]).items()}
    nb = legs(STAND, ("FR", "RL"))
    mirX = boxed({n: v[0].mirror("YZ") for n, v in full.items()})           # a rear left leg = the stock leg in a mirrored chassis
    def rear_hits(q, others=None):
        d.use(d.GROUPS_S)
        h = sk.pose_hits(s, mirX, *q)
        d.use(d.GROUPS_C)
        return h

    # ---------------------------------------------------------------- A: parts, ranges
    def ranges():
        R = {}
        R["self"] = [h for h in hits(body, body) if h.split("/")[0] < h.split("/")[1]] + hits(bk, body) + hits(dict(dl, **dr_), allb) + hits(boxed({"handle": s["handle"]}), {"basket": bk["basket"]})
        R["stand"] = d.claw_hits(s, full, WALKF, nb) + hits(nb, full) + rear_hits(WALKR)
        R["hip"] = d.sweep(lambda t: d.claw_hits(s, full, (t, AF, PF, 0.0), nb), SPF)
        R["hip_up"] = d.sweep(lambda t: d.claw_hits(s, full, (t, AF + 30, 80.0, 0.0), nb), SPF)
        d.use(d.GROUPS_S)
        R["hip_rear"] = d.sweep(lambda t: sk.pose_hits(s, mirX, t, AR, PR), SPR)
        R["knee_rear"] = d.sweep(lambda x: sk.pose_hits(s, mirX, SPR, x, PR), AR)
        d.use(d.GROUPS_C)
        R["knee"] = d.sweep(lambda x: d.claw_hits(s, full, (SPF, x, PF, 0.0)), AF)
        R["ankle"] = d.sweep(lambda x: d.claw_hits(s, {}, (SPF, 20.0, x, 0.0), pairs=(("thigh", "shin"), ("thigh", "finger"))), PF, span=235)
        R["finger_own"] = d.finger_limit(s, {}, WALKF, own=True)
        up = []
        for z in (1, 3, 6, 12, 25, 45, 65, 90):                             # lift the basket out: tools must be off?
            u = boxed({n: tf(s[n], Tr(0, 0, z) @ (b.M_handle(90) if n == "handle" else I4)) for n in BASKET})
            up.append((hits(u, dict(body, **nb)), hits(u, dict(dl, **dr_))))
        R["lift_off"], R["lift_tools"] = sorted({h for x in up for h in x[0]}), sorted({h for x in up for h in x[1]})
        R["handle"] = sorted({h for a in range(0, 91, 15) for h in hits(boxed({"handle": tf(s["handle"], b.M_handle(a))}), dict({"basket": bk["basket"]}, **body, **dl, **dr_))})
        return R
    A = cached("ranges", ranges)
    print(A, flush=True)
    kr, ar = A["knee"][:2], (max(A["ankle"][0], -120.0), min(A["ankle"][1], 120.0))
    phmax = min(A["finger_own"][0], 150.0)

    # ---------------------------------------------------------------- B: crouch, tall, folded, high touch
    PR_KG = centre(info, robot(docked=None))[0] / 1000
    TOPB = max(info[n][2][2] for n in ("basket", "knee", "coxa", "cover"))
    def stances():
        R = {}
        Pt = np.vstack([pts[n] for n in d.GROUPS_C["thigh"]])
        Pr = np.vstack([pts[n] for n in ("cshin", "cap", "micro", "finger", "fpad")])
        Ptr = np.vstack([pts[n] for n in d.GROUPS_S["thigh"]])
        Ps = np.vstack([pts[n] for n in ("shin", "rail_shin")])
        def fronts(zf, lim):
            out = []
            for sig in np.arange(0.0, 60.1, 1.0):
                f = lambda a: contact(a[0], a[0] + 90 - sig)[1] - zf
                a = float(fsolve(f, 5.0)[0])
                if abs(f([a])) > 1e-3 or not (kr[0] <= a <= kr[1] and ar[0] <= a + 90 - sig <= ar[1]):
                    continue
                M, T = d.M_shin(a, a + 90 - sig), d.M_thigh(a)
                if mv(M, Pr)[:, 2].min() < zf + 1.0 or mv(T, Pt)[:, 2].min() < zf + 5:
                    continue
                r = contact(a, a + 90 - sig)[0]
                tq = PR_KG / 2 * abs(r - XK) / 10
                if tq <= lim:
                    out.append((max(mv(T, Pt)[:, 2].max(), mv(M, Pr)[:, 2].max()), a, a + 90 - sig, tq, sig))
            return sorted(out)
        def rears(zf, lim):
            out = []
            for a in np.arange(*A["knee_rear"][:2], 1.0):
                f = lambda p: mv(M_ankle(a, p[0]), pts["boot"])[:, 2].min() - zf
                p = float(fsolve(f, 90 + a - 5)[0])
                if abs(f([p])) > 0.05 or not -119 <= p <= 119 or not -5 <= a + 90 - p <= 50:
                    continue
                M, T = M_ankle(a, p), d.M_thigh(a)
                if mv(M, Ps)[:, 2].min() < zf + 1.0 or mv(T, Ptr)[:, 2].min() < zf + 5:
                    continue
                r = mv(M, np.array([[0, 0, -TIB + 8.5]]))[0, 0]
                tq = PR_KG / 2 * abs(r - XK) / 10
                if tq <= lim:
                    out.append((max(mv(T, Ptr)[:, 2].max(), mv(M, Ps)[:, 2].max()), a, p, tq))
            return sorted(out)
        def first(c_, ok):
            return next((x for x in c_[:25] if ok(x)), None)
        def pair(zf, lim):
            f = first(fronts(zf, lim), lambda x: not d.claw_hits(s, full, (SPF, x[1], x[2], 0.0)))
            r = f and first(rears(zf, lim), lambda x: not rear_hits((SPR, x[1], x[2])))
            return f and r and dict(zf=zf, front=f, rear=r, legs=max(f[0], r[0]) - zf, h=max(f[0], r[0], info["cover"][2][2]) - zf, belly=PADZ - zf)
        c_ = [p for p in (pair(z, d.RATED) for z in np.arange(PADZ - 5, PADZ - 20, -3.0)) if p]
        R["crouch"] = min(c_, key=lambda p: (round(p["legs"]), -p["zf"])) if c_ else None
        R["tall"] = None
        for z in np.arange(-100.0, FLOOR, 2.0):
            p = pair(z, d.RATED / 2)
            if p:
                R["tall"] = p
                break
        # folded: front and rear legs each in their own quarter, robot resting on its pads, tools off, basket on
        PF_, PR_ = np.vstack([pts[n] for n in d.CLAW_FIXED + d.CLAW_MOVING]), np.vstack([pts[n] for n in d.GROUPS_S["shin"]])
        Pc = np.vstack([pts[n] for n in ("coxa", "knee")])
        def fold(front):
            hx, lim, PS, ms = (XHF, kr, PF_, d.M_shin) if front else (XHR, A["knee_rear"][:2], PR_, M_ankle)
            out = []
            for al in np.append(np.arange(math.ceil(lim[0] / 6) * 6, lim[1], 6.0), lim[1]):
                for ps in np.arange(-118.0, 118.1, 4.0):
                    Q = np.vstack([Pc, mv(d.M_thigh(al), Pt if front else Ptr), mv(ms(al, ps), PS)])
                    if Q[:, 2].min() < PADZ:
                        continue
                    for th in np.arange(-80.0 if front else 0.0, 100.0 if front else 160.0, 5.0):
                        q = mv(Rz(th), Q)
                        if q[:, 1].min() < 1 - YH:
                            continue
                        out.append((hx + q[:, 0].max(), YH + q[:, 1].max(), Q[:, 2].max(), th, al, ps, hx + q[:, 0].min()))
            return out
        ff, rr = fold(True), fold(False)
        best = None
        xf0, xr0 = CAMX, XE
        for w in np.arange(56.0, 96.0, 4.0):
            a = sorted((max(x[0], xf0), x[2], x) for x in ff if x[1] <= w and x[6] > 0 and x[2] < 105)[:6]
            e = sorted((max(x[0], xr0), x[2], x) for x in rr if x[1] <= w and x[6] > 0 and x[2] < 105)[:6]
            a = next((x for x in a if not d.claw_hits(s, allb, tuple(x[2][3:6]) + (0.0,))), None)
            e = next((x for x in e if not [h for h in rear_hits(tuple(x[2][3:6])) if "rake" not in h and "wand" not in h]), None)
            if a and e and (best is None or (a[0] + e[0]) * w < best["area"]):
                best = dict(area=(a[0] + e[0]) * w, length=a[0] + e[0], width=2 * w, h=max(a[1], e[1], info["cover"][2][2]) - PADZ, front=a[2][3:6], rear=e[2][3:6])
        R["fold"] = best
        c_ = sorted((-contact(al, ps)[1], float(al), float(ps)) for al in np.arange(kr[0], kr[1] + .01, 2.0) for ps in np.arange(ar[0], ar[1], 3.0))
        R["high"] = next((-mv(d.M_shin(a, p), np.array([[d.SOLE_X, 0, -TIB]]))[0, 2] * -1 - FLOOR for z, a, p in c_[:60] if not d.claw_hits(s, full, (SPF, a, p, 0.0), nb)), None)
        return R
    C = cached("stances", stances)
    print(C, flush=True)

    # ---------------------------------------------------------------- C: the claws' shared floor area, against the stock hips and shins
    def reach():
        G_ = [g for sig in np.arange(-20.0, 66.0, 3.0) for h in (0.2, 1.0, 2.0, 3.5, 5.0) for g in (d.grasp("brick", sig, h, phmax),) if g and g["margin"] >= 0]
        R = {}
        def radius(g, zf, ext, fem):
            al, ps, ok = leg_for(g, kr, ar, zf, ext, fem)
            if not ok or al < -30:
                return None
            return XK + fem * math.cos(math.radians(al)) + ext * math.sin(math.radians(g["sig"])) - g["AX"], al, ps, g["phi"], g
        for nm, zf, ext, fem in (("stand", FLOOR, EXT, FEF), ("work", WORK, EXT, FEF), ("sit", SIT, EXT, FEF), ("stock", FLOOR, 0.0, FEM), ("stock_work", WORK, 0.0, FEM), ("shin_only", WORK, EXT, FEM)):
            rs = sorted((x for x in (radius(g, zf, ext, fem) for g in G_) if x), key=lambda x: x[0])
            if fem == FEF:                                                  # ends checked with solids, other claw out of the way
                rs = [x for x in rs if not d.claw_hits(s, full, (0.0,) + x[1:4], None, held=("brick", d.obj_matrix(x[4])))]
            R[nm] = [rs[0][0], rs[-1][0], len(rs), rs[0][4]["sig"], rs[-1][4]["sig"]] if rs else None
        return R
    RC_ = cached("reach", reach)
    print(RC_, flush=True)
    H0, H1 = A["hip"][:2]
    def area(rng, t0, t1, step=2.0):     # floor points both claws reach, body frame
        X, Y = np.meshgrid(np.arange(-60, 330, step), np.arange(-250, 250.1, step))
        def one(y):
            r, t = np.hypot(X - XHF, y - YH), np.degrees(np.arctan2(y - YH, X - XHF))
            return (r >= rng[0]) & (r <= rng[1]) & (t >= t0) & (t <= t1)
        m = one(Y) & one(-Y) & (X > CAMX + 5)
        return np.column_stack([X[m], Y[m]]), m.sum() * step * step / 100
    AREA = {k: area(RC_[k], H0, H1) for k in RC_}
    AREA.update({k + "_stockhip": area(RC_[k], -6.0, H1) for k in ("work", "stock", "stock_work")})
    BODYZ = dict(stand=FLOOR, work=WORK, sit=SIT)
    seen = {}
    for k, zf in BODYZ.items():
        P2, a_ = AREA[k]
        seen[k] = 100 * in_picture(np.column_stack([P2, np.full(len(P2), zf)]), LENS).mean() if len(P2) else 0.0
    near = {k: (CAMZ - zf) / math.tan(math.radians(VFOV / 2)) for k, zf in BODYZ.items()}
    print("area cm2", {k: round(v[1], 1) for k, v in AREA.items()}, "seen %", seen, "nearest floor", near, flush=True)

    # ---------------------------------------------------------------- D: grasp and drop, both tools parked
    IN2 = g0.poly_in(WT + 0.5)
    DIP = 25.0
    def dips_inside(Q):                                                     # the claw may reach into the basket, not deeper than DIP and not through the rim
        low = Q[Q[:, 2] < RIM + 1.5]
        return not len(low) or (low[:, 2].min() > RIM - DIP and d.pip(low[:, :2], IN2).all())
    def drop_pose(g, obj, body_, others, th_only=None, slope=32.0, box2=None):
        Mo = d.obj_matrix(g)
        Pc = np.vstack([pts[n] for n in d.CLAW_FIXED] + [mv(d.Rd(g["phi"]), np.vstack([pts[n] for n in d.CLAW_MOVING]))])
        Po = mv(Mo, pts[obj])
        cands = []
        for th in (th_only or np.arange(0.0, 60.1, 4.0)):
            for al in np.arange(56.0, min(kr[1], 128.1), 4.0):
                for ps in np.arange(ar[0], -30.0, 4.0):
                    M = H_F @ Rz(th) @ d.M_shin(al, ps)
                    if math.degrees(math.asin(np.clip(M[2, 2], -1, 1))) < slope:      # the thumb lies underneath: friction 0.5 slides at 27 deg
                        continue
                    po = mv(M, Po)
                    if not d.pip(po[:, :2], IN2).all() or not dips_inside(np.vstack([mv(M, Pc), po])):
                        continue
                    m = po.mean(0)
                    cands.append((abs(m[0]) + abs(m[1]) + 0.7 * max(0.0, RIM - min(po[:, 2].min(), mv(M, Pc)[:, 2].min())) + 0.3 * max(0.0, po[:, 2].min() - RIM), float(th), float(al), float(ps), float(po[:, 2].min() - RIM), m.tolist(), float(min(po[:, 2].min(), mv(M, Pc)[:, 2].min()) - RIM)))
        cands.sort()
        for n, (_, th, al, ps, h, m, dip) in enumerate(cands[:120]):
            if d.claw_hits(s, body_, (th, al, ps, g["phi"]), others, held=(obj, Mo)) or [x for x in d.claw_hits(s, body_, (th, al, ps, g["phi"] + 25.0), others) if "finger" in x or "fpad" in x]:
                continue
            return dict(q=(th, al, ps), over=h, dip=dip, centre=m, n=len(cands), tried=n + 1)
        return dict(q=None, n=len(cands))
    def far_grasp(o):                                                       # the farthest-out grasp that still has 3 deg of friction margin and rubber on both sides
        found = []
        for sig in np.arange(-11.0, 62.0, 3.0):
            for h in (x for x in (0.2, 1.0, 2.0, 3.5, 5.0, 8.0, 12.0) if x < max(0.6, 0.75 * d.OBJ_H[o])):
                g = d.grasp(o, sig, h, phmax)
                if g and leg_for(g, kr, ar)[2] and leg_for(g, kr, ar, SIT)[2]:
                    al = math.radians(leg_for(g, kr, ar)[0])
                    g["r"] = XK + FEF * math.cos(al) + EXT * math.sin(math.radians(g["sig"])) - g["AX"]
                    found.append(g)
        return max(found, key=lambda g: (g["margin"] >= 0, g["rubber"] and g["margin"] >= 3, g["rubber"], g["r"] if g["margin"] >= 3 else g["margin"])) if found else None
    def picks():
        G = {}
        for o in OBJ:
            g = far_grasp(o)
            if g:
                g["alpha"], g["psi"], g["in_range"] = leg_for(g, kr, ar)
                g["sit"] = leg_for(g, kr, ar, SIT)
                g["drop"] = drop_pose(g, o, full, nb) if g["in_range"] else dict(q=None, n=0)
                if not g["drop"]["q"]:
                    g["drop_empty"] = drop_pose(g, o, allb, nb)              # would it go in with both docks empty?
            G[o] = g
            print("grasp", o, g and (g["sig"], g["phi"], g["margin"], g["alpha"], g["psi"], g["sit"], g["drop"]), flush=True)
        G["ball_alone"] = d.best_grasp("ball", phmax, kr, ar)[0]
        return G
    d.OBJ2D["ball"], d.OBJ_H["ball"] = d.circ(0, BALL_R, BALL_R, 120), 2 * BALL_R
    G = cached("picks", picks)
    ball_alone = G.pop("ball_alone")
    print("one claw on the ball:", ball_alone and (ball_alone["margin"], ball_alone["reach"], ball_alone["rubber"]), flush=True)
    def path_of(g, sit=False, n=13):
        a = np.array([TH_PICK] + list(g["sit"][:2] if sit else (g["alpha"], g["psi"])))
        return [tuple(float(v) for v in a + (np.array(g["drop"]["q"]) - a) * t) + (g["phi"],) for t in np.linspace(0, 1, n)]
    def back():                                                             # furthest back a brick can be let go, tools parked / docks empty
        g, R = G["brick"], {}
        Mo = d.obj_matrix(g)
        Pc = np.vstack([pts[n] for n in d.CLAW_FIXED] + [mv(d.Rd(g["phi"]), np.vstack([pts[n] for n in d.CLAW_MOVING]))])
        cs = []
        for th in np.arange(0.0, 60.1, 6.0):
            for al in np.arange(80.0, 128.1, 6.0):
                for ps in np.arange(ar[0], -50.0, 6.0):
                    M = H_F @ Rz(th) @ d.M_shin(al, ps)
                    po = mv(M, mv(Mo, pts["brick"]))
                    if math.degrees(math.asin(np.clip(M[2, 2], -1, 1))) >= 32 and d.pip(po[:, :2], IN2).all() and dips_inside(np.vstack([mv(M, Pc), po])):
                        cs.append((float(po[:, 0].mean()), float(po[:, 1].mean()), th, al, ps))
        for tag, bd in (("docks empty", allb), ("tools parked", full)):
            R[tag] = next((c_[:2] for c_ in sorted(cs)[:60] if not d.claw_hits(s, bd, c_[2:] + (g["phi"],), nb, held=("brick", Mo))), None)
        return R
    BK = cached("back", back) if G["brick"] and G["brick"]["drop"]["q"] else {}
    print("furthest back", BK, flush=True)
    good = [o for o in OBJ if G[o] and G[o]["drop"]["q"]]

    # ---------------------------------------------------------------- E: tool swap (left dock; the right one is its mirror image)
    TT = np.linalg.inv(M_D)
    pt = np.array([[d.XM, 0, -66.0]])
    tgt = mv(M_D, pt + [[2.5, 0, 0.8]])[0]
    off = fsolve(lambda q: (mv(d.M_shin(q[0], q[1]), pt)[0] - tgt)[[0, 2]], (AD, PSID))
    OFF_ = (float(off[0]), float(off[1]))
    def use_pose(tool, zf, sigs):
        for sig in sigs:
            f = lambda a: mv(d.M_shin(a[0], a[0] + 90 - sig), pts[tool])[:, 2].min() - zf - 0.3
            a = float(fsolve(f, 20.0)[0])
            if abs(f([a])) < 0.01 and kr[0] <= a <= kr[1] and a + 90 - sig <= ar[1]:
                return a, a + 90 - sig, sig
    UA, UP, USIG = use_pose("rake", WORK, range(30, 60, 2))
    WA, WP, WSIG = use_pose("wand", WORK, range(14, 60, 2))
    OUT, TH_USE = THD + 11.0, 10.0      # 14 mm of travel: the tongue is out; 3 deg more and the rake would touch the wand in the other dock
    def swap_path(ua, up, n=9):
        return [tuple(float(v) for v in np.array([OUT, AD, PSID]) + (np.array([TH_USE, ua, up]) - np.array([OUT, AD, PSID])) * u) for u in np.linspace(0, 1, n)]
    Y15 = math.degrees(15.0 / RC)
    def swap():
        R, op = {}, PHG + 14.0
        no = gone("rake")
        R["in_empty"] = {f"{t:.0f}": d.claw_hits(s, full, (t,) + OFF_ + (op,), nb) for t in np.append(np.arange(OUT, THD, -3.0), THD)}
        R["seated"] = d.claw_hits(s, no, (THD, AD, PSID, PHG), nb, held=("rake", I4))
        R["steps"] = []
        F = np.eye(4)                                                       # tongue frame: z = push direction, origin at its nose
        a0 = math.pi - (WH + TLEN) / RC
        F[:3, 2], F[:3, 0] = [math.sin(a0), -math.cos(a0), 0], [0, 0, 1.0]
        F[:3, 1] = np.cross(F[:3, 2], F[:3, 0])
        F[:3, 3] = [RC * math.cos(a0), RC * math.sin(a0), ZC_]
        for mm in range(15, -1, -1):
            t = THD + math.degrees(mm / RC)
            nom = H_F @ Rz(t) @ F
            v = d.vol(tf(s["rake"], H_F @ Rz(t) @ M_D), s["cover"])
            zero = r4.insertion([H_F @ Rz(t) @ d.M_shin(AD, PSID) @ TT @ F], nom)[0]
            e = np.abs(np.array([r4.insertion([H_F @ Rz(t + e[0]) @ d.M_shin(AD + e[1], PSID + e[2]) @ TT @ F], nom)[0][1:] for e in itertools.product((-JERR, JERR), repeat=3)])).max(0)
            R["steps"].append(dict(mm=mm, clash=v, zero=zero, side=e[0], tilt=e[1], twist=e[2]))
        R["out"] = {f"{t:.0f}": d.claw_hits(s, no, (t, AD, PSID, PHG), nb, held=("rake", I4)) for t in (THD + Y15, OUT)}
        for tl, (ua, up) in (("rake", (UA, UP)), ("wand", (WA, WP))):
            rows = []
            for q in swap_path(ua, up):
                M = d.M_shin(q[1], q[2])
                rows.append([d.claw_hits(s, no, q + (PHG,), nb, held=(tl, I4)), min(mv(M, pts[n])[:, 2].min() for n in (tl,) + d.CLAW_FIXED) - WORK])
            R["down_" + tl] = rows
        R["wand"] = [d.claw_hits(s, no, (t, AD, PSID, PHG), nb, held=("wand", I4)) for t in (THD, THD + Y15, OUT)]
        return R
    S = cached("swap", swap)
    print("off", OFF_, "use", UA, UP, USIG, WA, WP, WSIG, S, flush=True)

    # ---------------------------------------------------------------- F: standing pick on three feet
    ml = cavity().val().Volume() / 1000
    bn = r4.basket_numbers(0, 0, 0, ml)
    fullg = 2.3 * bn["bricks"]
    def balance():
        _, F0 = stance((0, 0), WORK)
        e = F0["RL"] - F0["FR"]
        nrm = np.array([e[1], -e[0]]) / np.hypot(*e)
        nrm *= np.sign(nrm @ (F0["RR"] - F0["FR"]))
        def margins(sh):
            q, F = stance(sh * nrm, WORK)
            fe, out = [F[k] for k in ("FR", "RL", "RR")], {}
            for load in (0.0, fullg):
                for o in good:
                    out[f"{o}|{load:.0f}"] = [r4.balance_margin(centre(info, robot(dict(q, FL=fl), (o, d.obj_matrix(G[o]))), load)[1][:2], fe) for fl in path_of(G[o])]
                for tl, (ua, up) in (("rake", (UA, UP)), ("wand", (WA, WP))):
                    out[f"swap {tl}|{load:.0f}"] = [r4.balance_margin(centre(info, robot(dict(q, FL=p + (PHG,)), tool=tl, docked=(None, "wand")), load)[1][:2], fe) for p in swap_path(ua, up, 5) + [(THD, AD, PSID)]]
            return out, q, F
        worst = lambda sh: min(min(v) for v in margins(sh)[0].values())
        m0 = worst(0.0)
        sh = max(0.0, MARGIN - m0)
        for _ in range(4):
            try:
                sh += MARGIN - worst(sh)
            except AssertionError as e:
                print("stance fails at shift", sh, e)
                sh *= 0.9
        sh = math.ceil(sh)
        m, q, F = margins(sh)
        return dict(shift=sh, m0=m0, nrm=nrm, q=q, feet=F, m=m)
    E = cached("balance", balance)
    print({k: E[k] for k in ("shift", "m0", "nrm", "q")}, {k: round(min(v), 1) for k, v in E["m"].items()}, flush=True)
    qs = {k: tuple(v) for k, v in E["q"].items()}
    lowest = lambda fl, o, Mo, zf: min([mv(d.M_shin(fl[1], fl[2]) @ Mo, pts[o])[:, 2].min()] + [mv(d.M_shin(fl[1], fl[2]) @ (d.Rd(fl[3]) if n in d.CLAW_MOVING else I4), pts[n])[:, 2].min() for n in d.CLAW_FIXED + d.CLAW_MOVING]) - zf
    def stance_ok(q, front=True):
        st = {k: placed_leg(k, q[k]) for k in (("FR",) if front else ()) + ("RL", "RR")}
        h = hits({n: v for L in st.values() for n, v in L.items()}, full) + [x for a, e in itertools.combinations(st, 2) for x in hits(st[a], st[e])]
        if front:
            h += d.claw_hits(s, full, tuple(q["FR"]))
        for k in ("RL", "RR"):
            h += rear_hits(tuple(q[k]))
        rng = [k for k in q if k[0] == "R" and not (A["knee_rear"][0] <= q[k][1] <= A["knee_rear"][1] and abs(q[k][2]) <= 119 and A["hip_rear"][0] <= q[k][0] <= A["hip_rear"][1])]
        return h + [f"{k} out of range" for k in rng], {n: v for L in st.values() for n, v in L.items()}
    def path():
        R = {}
        R["stance"], oth = stance_ok(qs)
        for o in good:
            Mo = d.obj_matrix(G[o])
            R[o] = [[d.claw_hits(s, full, fl, oth, held=(o, Mo)), lowest(fl, o, Mo, WORK)] for fl in path_of(G[o])]
        no = gone("rake")
        q = [d.claw_hits(s, full, (t,) + OFF_ + (PHG + 14.0,), oth) for t in (OUT, 15.0, THD)]
        for tl, (ua, up) in (("rake", (UA, UP)), ("wand", (WA, WP))):
            q += [d.claw_hits(s, no, p + (PHG,), oth, held=(tl, I4)) for p in swap_path(ua, up)]
        R["swap"] = sorted({h for x in q for h in x})
        return R
    T = cached("path", path)
    print(T, flush=True)

    # ---------------------------------------------------------------- G: sitting on the pads, both front feet free
    qsit, Fsit = stance((0, 0), SIT)
    from scipy.spatial import ConvexHull
    SUP = np.array([p for p in PADS] + [tuple(Fsit["RL"]), tuple(Fsit["RR"])], float)
    SUP = SUP[ConvexHull(SUP).vertices]                                     # r4.balance_margin wants a convex set
    SIGB = 22.0                                                             # lean of the shut claws beside the ball
    BL = {}
    def ball_grip(up):                                                      # shut claws pressing on the ball from both sides, `up` mm off the floor
        low = mv(Ry_up(SIGB), pts["shoe"])[:, 2].min()                      # up: degrees the thigh has lifted from the floor pose; the ankle stands still, so ball and claws turn together
        sa = (SIT + 2.0 - low + EXT * math.cos(math.radians(SIGB)) - KZ) / FEF
        al = math.degrees(math.asin(sa)); ps = al + 90 - SIGB
        if up == 0:
            M = d.M_shin(al, ps)
            BL["t"] = (M[2, 3] + 4.0 * M[2, 0] - SIT - BALL_R) / M[2, 2]     # point of the thumb (claw x = 4) at the ball's middle height
        al += up
        M = d.M_shin(al, ps)
        rc, _, zb = (M @ np.array([4.0, 0, -BL["t"], 1]))[:3]
        xb = XHF + rc
        ball = boxed({"ball": tf(s["ball"], Tr(xb, 0, zb))})
        claw = lambda th: d.placed(s, leg_mats(th, al, ps)["shin"], d.CLAW_FIXED + d.CLAW_MOVING)
        lo, hi = -10.0, 40.0                                                # lo touches, hi clear
        for _ in range(12):
            m = (lo + hi) / 2
            if sum(d.vol(v[0], ball["ball"][0]) for v in claw(m).values()) > 0.02:
                lo = m
            else:
                hi = m
        touch = {n: round(d.vol(v[0], ball["ball"][0]), 2) for n, v in claw(hi - 0.4).items() if d.vol(v[0], ball["ball"][0]) > 0.01}
        return dict(lift=zb - SIT - BALL_R, th=hi, al=al, ps=ps, xb=xb, zb=zb, rc=rc, touch=touch)
    def sitting():
        R = {}
        R["stance"], rear = stance_ok(qsit, front=False)
        frs = dict(rear, **placed_leg("FR", (60.0, 60.0, 60.0, 0.0)))        # the idle right arm held up beside the body
        R["idle"] = d.claw_hits(s, full, (60.0, 60.0, 60.0, 0.0), rear)
        # single picks sitting down, no body shift
        for o in good:
            g, Mo = G[o], d.obj_matrix(G[o])
            if not g["sit"][2]:
                R["pick " + o] = None
                continue
            R["pick " + o] = [[d.claw_hits(s, full, fl, frs, held=(o, Mo)), lowest(fl, o, Mo, SIT)] for fl in path_of(g, True)]
        R["pick_m"] = min(r4.balance_margin(centre(info, robot(dict(qsit, FL=fl, FR=(60.0, 60.0, 60.0, 0.0)), (o, d.obj_matrix(G[o]))), ld)[1][:2], SUP) for o in good if G[o]["sit"][2] for fl in path_of(G[o], True) for ld in (0.0, fullg))
        # both claws on the ball
        R["ball"] = []
        for up in (0.0, 10.0, 20.0, 30.0, 40.0):
            g = ball_grip(up)
            if g:
                q = (g["th"], g["al"], g["ps"], 0.0)
                ob = boxed({"ball": tf(s["ball"], Tr(g["xb"], 0, g["zb"]))})
                other = dict(rear, **placed_leg("FR", q))
                g["hits"] = d.claw_hits(s, dict(full, **ob), q, other) + hits(ob, full)
                g["low"] = min(mv(d.M_shin(q[1], q[2]), pts[n])[:, 2].min() for n in d.CLAW_FIXED + d.CLAW_MOVING) - SIT
                it = robot(dict(qsit, FL=q, FR=q)) + [("ball", Tr(g["xb"], 0, g["zb"]))]
                g["margin"] = r4.balance_margin(centre(info, it, 0.0)[1][:2], SUP)
                g["force"] = d.RATED / 2 * 9.81 / (g["rc"] / 10)              # N a claw pushes with the hip at half rating
            R["ball"].append(dict(up=up, g=g))
            print("ball", up, g, flush=True)
        # a long soft bag held at both ends: both arms make the same move, hips dead ahead
        g = G["wrapper"]
        R["bag"] = None
        if g and g["sit"][2]:
            Mb = Tr(0, 0, 0) @ d.obj_matrix(g)
            Mbag = np.linalg.inv(leg_mats(0, *g["sit"][:2])["shin"]) @ Tr(0, -YH, 0) @ leg_mats(0, *g["sit"][:2])["shin"] @ Mb      # bag's middle on the centre line
            for tag, bd in (("tools parked", full), ("tools off", allb)):
                Po, best = mv(Mbag, pts["bag"]), None
                Pc = np.vstack([pts[n] for n in d.CLAW_FIXED] + [mv(d.Rd(g["phi"]), np.vstack([pts[n] for n in d.CLAW_MOVING]))])
                cs = []
                for al in np.arange(56.0, min(kr[1], 128.1), 3.0):
                    for ps in np.arange(ar[0], -30.0, 3.0):
                        M = leg_mats(0, al, ps)["shin"]
                        po = mv(M, Po)
                        if math.degrees(math.asin(np.clip(M[2, 2], -1, 1))) >= 32 and d.pip(po[:, :2], IN2).all() and dips_inside(np.vstack([mv(M, Pc), po])):
                            cs.append((abs(po[:, 0].mean()) + 0.5 * po[:, 2].min(), al, ps, po.mean(0).tolist()))
                for _, al, ps, m in sorted(cs)[:40]:
                    q = (0.0, al, ps, g["phi"])
                    if not d.claw_hits(s, bd, q, dict(rear, **placed_leg("FR", q)), held=("bag", Mbag)):
                        best = (q, m)
                        break
                if best:
                    a0 = np.array([0.0] + list(g["sit"][:2]))
                    pth = [tuple(a0 + (np.array(best[0][:3]) - a0) * t) + (g["phi"],) for t in np.linspace(0, 1, 13)]
                    rows = [d.claw_hits(s, bd, q, dict(rear, **placed_leg("FR", q)), held=("bag", Mbag)) for q in pth]
                    mg = min(r4.balance_margin(centre(info, robot(dict(qsit, FL=q, FR=q), ("bag", Mbag)))[1][:2], SUP) for q in pth)
                    R["bag"] = dict(tag=tag, M=Mbag, path=pth, hits=rows, centre=best[1], margin=mg, found=len(cs))
                    break
                print("bag", tag, len(cs), "no clear drop", flush=True)
        # standing, both front feet up: how far outside the line between the rear feet and nothing else
        cst = centre(info, robot(dict(FL=(0.0, 30.0, 60.0, 0.0), FR=(0.0, 30.0, 60.0, 0.0))))[1]
        R["stand_two_up"] = float(cst[0] - foot_home()["RL"][0])
        R["com_sit"] = r4.balance_margin(centre(info, robot(qsit))[1][:2], SUP)
        return R
    U = cached("sitting", sitting)
    print(U, flush=True)

    # ---------------------------------------------------------------- H: what the claws hide from the camera
    def camera_view():
        mi = lc.mi
        R = {}
        def scene_of(items):
            sc_ = {"type": "scene"}
            for i, (n, M) in enumerate(items):
                sc_[f"p{i}"] = {"type": "ply", "filename": files[n], "to_world": lc.T(np.asarray(M, float)), "face_normals": True}
            return mi.load_dict(sc_)
        def clear(sc_, P3, lens, stop=0.5):
            out = []
            for p in P3:
                v = p - lens
                L_ = float(np.linalg.norm(v))
                r = mi.Ray3f(mi.Point3f(*map(float, lens)), mi.Vector3f(*map(float, v / L_)))
                h = sc_.ray_intersect(r)
                out.append(not (bool(h.is_valid()) and float(h.t) < L_ - stop))
            return np.array(out)
        up = lambda q: d.claw_items(I4, q, False)
        fr = lambda q: d.claw_items(FR_M, q, False)
        gb = G["brick"]
        op = lambda q, a: q[:3] + (min(q[3] + a, phmax),)
        pst, psi_ = path_of(gb), path_of(gb, True)
        bl = U["ball"][0]["g"]
        qb = (bl["th"], bl["al"], bl["ps"], 0.0)
        qo = (qb[0] + 14.0,) + qb[1:]
        g_ = next(g for h in (1.0, 2.0, 0.2, 3.5) for g in (d.grasp("brick", 10.0, h, phmax),) if g)      # a claw at work on the centre line, nearer in
        gm_ = leg_for(g_, kr, ar)
        thm = -math.degrees(math.asin(YH / (XK + FEF * math.cos(math.radians(gm_[0])) + EXT * math.sin(math.radians(10.0)) - g_["AX"])))
        wf = lambda k: tuple(stance((0, 0), WORK)[0][k])
        cases = dict(work_feet=("work", up(wf("FL")) + fr(wf("FR"))), work_pick=("work", up(op(pst[0], 20)) + fr(wf("FR"))), work_middle=("work", up((thm, gm_[0], gm_[1], 40.0)) + fr(wf("FR"))), sit_pick=("sit", up(op(psi_[0], 20)) + fr((60.0, 60.0, 60.0, 0.0))),
                     sit_both_open=("sit", up(qo) + fr(qo)), sit_both_on_ball=("sit", up(qb) + fr(qb) + [("ball", Tr(bl["xb"], 0, bl["zb"]))]))
        rng = np.random.default_rng(1)
        for k, (bz, it) in cases.items():
            P2, zf = AREA[bz][0], BODYZ[bz]
            P3 = np.column_stack([P2, np.full(len(P2), zf + 0.2)])
            inn = in_picture(P3, LENS)
            Q = P3[inn]
            Q = Q[rng.permutation(len(Q))[:3000]]
            vis = clear(scene_of(it), Q, LENS)
            X, Y = np.meshgrid(np.arange(LENS[0], LENS[0] + 250, 4.0), np.arange(-170, 170.1, 4.0))
            W3 = np.column_stack([X.ravel(), Y.ravel(), np.full(X.size, zf + 0.2)])
            W3 = W3[in_picture(W3, LENS)]
            R[k] = dict(area=AREA[bz][1], seen=float(inn.mean()), hidden=float(1 - vis.mean()), wide=float(1 - clear(scene_of(it), W3, LENS).mean()))
        # the object itself: share of its lens-facing surface that is in the picture and not covered
        for k, obj, M, it in (("brick at the pick, body lowered, claw open", "brick", H_F @ Rz(TH_PICK) @ d.M_shin(pst[0][1], pst[0][2]) @ d.obj_matrix(gb), up(op(pst[0], 20)) + fr(wf("FR"))),
                              ("brick at the sitting pick, claw open", "brick", H_F @ Rz(TH_PICK) @ d.M_shin(psi_[0][1], psi_[0][2]) @ d.obj_matrix(gb), up(op(psi_[0], 20))),
                              ("ball between both claws", "ball", Tr(bl["xb"], 0, bl["zb"]), up(qb) + fr(qb))):
            vs, ts = s[obj].val().tessellate(0.3, 0.2)
            V = mv(M, np.array([[v.x, v.y, v.z] for v in vs]))
            t = V[np.array(ts)]
            n, c_ = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]), t.mean(1)
            v = LENS - c_
            w = np.maximum((n * v).sum(1), 0) / np.linalg.norm(v, axis=1) ** 3       # projected solid angle
            i = np.nonzero(w > 1e-9)[0]
            if len(i) > 4000:
                i = i[:: len(i) // 3000]
            free_own = clear(scene_of([(obj, M)]), c_[i], LENS)
            ok = clear(scene_of(it + [(obj, M)]), c_[i], LENS)
            inn = in_picture(c_[i], LENS)
            R["object: " + k] = dict(visible=float((w[i] * (ok & inn)).sum() / (w[i] * free_own).sum()), in_picture=float((w[i] * (inn & free_own)).sum() / (w[i] * free_own).sum()), dist=float(np.linalg.norm(c_.mean(0) - LENS)))
        return R
    V = cached("camera", camera_view)
    print(json.dumps(V, indent=0), flush=True)
    exec(open(os.path.join(HERE, "report.py")).read())
