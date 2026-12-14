"""Body shell for the rev E robot, second round: shapes WITH EDGES, in tan. LOOK CONCEPTS ONLY, not for printing.
Every shape is a set of flat or single-curved faces (an intersection of half-spaces) with a small edge radius,
checked against the same nominal board stack as shell_concepts.py (rev E, deck, Pi, camera boards on the rev B
bracket, 2.5 mm for wall and air gap). Two-colour designs are drawn as a second piece lying 0.15 mm over the first.
Run: uv run --with mitsuba --with numpy --with scipy --with pillow python shell_edges.py [spp] [name ...]
  -> shell_<name>_34.png / _front.png / _top.png and the sheet shell_edges_tan.png
Axes as in shell_concepts.py: x forward (0 = board front edge), y left, z up from the floor."""
import sys, os, math
import numpy as np
from scipy.spatial import ConvexHull, HalfspaceIntersection
import shell_concepts as sc
from shell_concepts import ZB, plastic, tube, disk, ball, write_ply, TMP

SAND, OAT, CAMEL, CARAMEL, CREAM, ESPRESSO, BROWN = "#dcc8a6", "#e8dcc6", "#c49b68", "#b58450", "#f2eadb", "#3e2f24", "#5a4332"
MARGIN = 2.5                       # wall 1.0 + air 1.5
EYE_Y, EYE_Z = sc.EYE_Y, sc.EYE_Z
Z0 = ZB - 3.0                      # shell's bottom edge
ZL = Z0 - 10.0                     # solids are built this much too deep, then cut off at Z0 (a straight, open rim)
INSIDE = np.array([-45.0, 0.0, ZB + 20.0])

def Zr(z):
    return ZB + z

class Poly:
    """Convex solid: every (unit normal n, d) keeps the side n.p <= d."""
    def __init__(s, interior=INSIDE):
        s.A, s.D, s.inside = [], [], np.asarray(interior, float)
    def cut(s, n, point):
        n = np.asarray(n, float) / np.linalg.norm(n)
        s.A.append(n); s.D.append(float(n @ np.asarray(point, float)))
        return s
    def box(s, x0, x1, hy, z0, z1):
        return (s.cut([1, 0, 0], [x1, 0, 0]).cut([-1, 0, 0], [x0, 0, 0]).cut([0, 1, 0], [0, hy, 0])
                 .cut([0, -1, 0], [0, -hy, 0]).cut([0, 0, 1], [0, 0, z1]).cut([0, 0, -1], [0, 0, z0]))
    def through(s, p1, p2, p3):    # plane through three points, keeping the interior point
        n = np.cross(np.subtract(p2, p1), np.subtract(p3, p1))
        if n @ (s.inside - np.asarray(p1, float)) > 0:
            n = -n
        return s.cut(n, p1)
    def copy(s, interior=None):
        q = Poly(s.inside if interior is None else interior)
        q.A, q.D = list(s.A), list(s.D)
        return q
    def arrays(s):
        return np.array(s.A), np.array(s.D)
    def verts(s, inset):
        A, D = s.arrays()
        return HalfspaceIntersection(np.hstack([A, -(D - inset)[:, None]]), s.inside).intersections
    def enter(s, origin, direction):   # where a ray first meets the solid, and that face's normal
        A, D = s.arrays()
        den = A @ direction
        t = np.where(den < -1e-9, (D - A @ origin) / np.where(den < -1e-9, den, 1.0), -1e9)
        k = int(np.argmax(t))
        return np.asarray(origin, float) + t[k] * np.asarray(direction, float), A[k]

def fib(n):
    i = np.arange(n) + 0.5
    ph, th = np.arccos(1 - 2 * i / n), math.pi * (1 + 5 ** 0.5) * i
    return np.stack([np.cos(th) * np.sin(ph), np.sin(th) * np.sin(ph), np.cos(ph)], -1)

def solid(poly, r, extra=0.0):
    """The solid with every edge rounded to radius r (+ extra to float a cover piece just over another)."""
    core = poly.verts(r)
    core = np.unique(np.round(core, 5), axis=0)
    dirs = np.unique(np.round(np.vstack([fib(260 if r < 2 else 700), poly.arrays()[0]]), 9), axis=0)
    V = (core[:, None, :] + (r + extra) * dirs[None, :, :]).reshape(-1, 3)
    N = np.tile(dirs, (len(core), 1))
    h = ConvexHull(V)
    F = h.simplices.copy()
    cr = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
    flip = (cr * h.equations[:, :3]).sum(1) < 0
    F[flip] = F[flip][:, ::-1]
    F = F[(V[F][:, :, 2] > Z0 + 1e-6).any(axis=1)]          # open underside: drop what is below the rim,
    V[:, 2] = np.maximum(V[:, 2], Z0)                       # and bring the wall's last row up to it
    cr = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
    return V, N, F, float(np.linalg.norm(cr, axis=1).sum() / 200)

def fits(envelopes, verbose=""):
    """Every sample point of the board stack must be inside one of the solids by MARGIN."""
    tests = []
    for poly, r in envelopes:
        if r > MARGIN + 0.2:
            core = np.unique(np.round(poly.verts(r), 5), axis=0)
            pts = (core[:, None, :] + (r - MARGIN) * fib(500)[None, :, :]).reshape(-1, 3)
            eq = ConvexHull(pts).equations
            tests.append(lambda p, eq=eq: float((eq[:, :3] @ p + eq[:, 3]).max()))
        else:
            A, D = poly.arrays()
            tests.append(lambda p, A=A, D=D: float((A @ p - D).max() + MARGIN))
    worst, bad = -1e9, 0
    for x0, x1, hy, z0, z1 in sc.contents(36.0, False):
        for x in np.linspace(x0, x1, 9):
            for y in (-hy, 0.0, hy):
                p = np.array([x, y, ZB + z1])
                v = min(t(p) for t in tests)
                if v > 0.05:
                    bad += 1
                    if v > worst:
                        worst, wp = v, p
    if bad:
        print(f"  {verbose}: {bad} points too close, worst {worst:.1f} mm at x {wp[0]:.0f} y {wp[1]:.0f} z {wp[2] - ZB:.0f}")
    return bad == 0

def eye(scene, p0, n, tag, ring=None, r_hole=6.4, lens_r=4.6):
    p0, n = np.asarray(p0, float), np.asarray(n, float)
    if ring:
        rr, col = ring
        scene[f"ringw{tag}"] = tube(p0 + 1.2 * n, p0 - 3.0 * n, rr, plastic(col, 0.25))
        scene[f"ringc{tag}"] = disk(p0 + 1.2 * n, n, rr, plastic(col, 0.25))
        top = 1.23
    else:
        top = 0.25
    scene[f"well{tag}"] = disk(p0 + top * n, n, r_hole + (0.0 if ring else 1.0), plastic(sc.BLACK, 0.4))
    scene[f"lens{tag}"] = ball(p0 + (top + 0.85 - lens_r) * n, lens_r, plastic(sc.BLACK, gloss=True))

def arch_cuts(poly, b, zs, h, n, steps=64):
    """Barrel roof along x: superellipse arch of half-width b and rise h, springing from height zs."""
    for psi in np.linspace(0.0, math.pi, steps):
        c, s_ = math.cos(psi), math.sin(psi)
        y, z = b * np.sign(c) * abs(c) ** (2 / n), zs + h * abs(s_) ** (2 / n)
        ny, nz = np.sign(c) * abs(c) ** (2 - 2 / n) / b, abs(s_) ** (2 - 2 / n) / h
        poly.cut([0, ny, nz], [0, y, z])
    return poly

def arc_cuts(poly, cx, cz, R, a0, a1, step=4.0):
    """Side-profile arc (in x-z) of radius R about (cx, cz) from angle a0 to a1 degrees, extruded along y."""
    for a in np.arange(a0, a1 + 0.01, step):
        ca, sa = math.cos(math.radians(a)), math.sin(math.radians(a))
        poly.cut([ca, 0, sa], [cx + R * ca, 0, cz + R * sa])
    return poly

BROW = [math.cos(math.radians(10)), 0, -math.sin(math.radians(10))]   # front face square to the cameras (10 deg down)

def design(name):
    """-> title, note, pieces [(Poly, r, extra, colour)], envelopes [(Poly, r)], eye face Poly, ring"""
    if name == "crate":
        base = Poly().box(-104, 20.5, 36.5, ZL, Zr(57.5))
        tub = base.copy([-45.0, 0, ZB + 8.0]).cut([0, 0, 1], [0, 0, Zr(24)])
        return ("Crate", "soft-edged box, split at the deck line", [(base, 7.0, 0, CREAM), (tub, 7.0, 0.15, CAMEL)],
                [(base, 7.0)], base, (9.4, BROWN))
    if name == "wedge":
        base = Poly().box(-104, 60, 60, ZL, Zr(57.5))
        base.cut(BROW, [19.5, 0, Zr(EYE_Z)])
        base.cut([-14.5, 0, 106.0], [2.0, 0, Zr(57.5)])                    # roof falling to the back
        for sd in (1, -1):
            base.cut([0, sd * math.cos(math.radians(5)), math.sin(math.radians(5))], [0, sd * 39.5, Z0])   # sides lean in
            base.cut([1, sd, 0], [47.0, 0, 0])                                                              # front corners
            base.through([2, sd * 31.5, Zr(57.5)], [-104, sd * 27, Zr(43)], [-104, sd * 38.5, Zr(33)])      # roof facets
        base.cut([1, 0, 1], [20.5 - 6.0, 0, Zr(57.5)])
        head = base.copy([6.0, 0, ZB + 30.0]).cut([-1, 0, 0.30], [-12.0, 0, Zr(30)])
        return ("Wedge", "faceted: sloping roof, leaning sides, cut corners", [(base, 1.2, 0, OAT), (head, 1.2, 0.15, CARAMEL)],
                [(base, 1.2)], base, (9.4, OAT))
    if name == "cab":
        body = Poly().box(-104, 7, 36.5, ZL, Zr(43))
        hin = np.array([2.0, 0.0, ZB + 40.0])
        head = Poly(hin).box(-16, 60, 31.5, Zr(22), Zr(58)).cut(BROW, [19.5, 0, Zr(EYE_Z)]).cut([-1, 0, 1], [-16 + 9.0, 0, Zr(58)])
        return ("Cab", "low body with a separate head for the cameras", [(body, 2.0, 0, SAND), (head, 2.0, 0, ESPRESSO)],
                [(body, 2.0), (head, 2.0)], head, (9.4, SAND))
    if name == "arch":
        base = arch_cuts(Poly().box(-104, 20.0, 60, ZL, Zr(90)), 38.5, Zr(18), 42.5, 4.5)
        fin = np.array([17.0, 0.0, ZB + 30.0])
        face = arch_cuts(Poly(fin).box(14, 21.0, 60, Zr(1.5), Zr(90)), 33.5, Zr(18), 37.5, 4.5)
        return ("Arch", "barrel roof, flat ends, inset face plate", [(base, 2.5, 0, CARAMEL), (face, 1.2, 0, CREAM)],
                [(base, 2.5)], face, (8.8, ESPRESSO))
    if name == "van":
        base = Poly().box(-104, 22, 36.5, ZL, Zr(62))
        arc_cuts(base, 22 - 18, Zr(62 - 18), 18, 0, 90)
        arc_cuts(base, -104 + 34, Zr(62 - 34), 34, 90, 180)
        band = base.copy().cut([0, 1, 0], [0, 27, 0]).cut([0, -1, 0], [0, -27, 0])
        return ("Van", "curved side profile, flat sides, centre band", [(base, 1.5, 0, CAMEL), (band, 1.5, 0.15, CREAM)],
                [(base, 1.5)], base, (9.4, BROWN))
    if name in LOAVES:
        return loaf(name)
    if name in CABS:
        return cab(name)
    raise SystemExit("unknown design " + name)

CABS = ("cab_classic", "cab_radio", "cab_stripe", "cab_wide", "cab_tv")
ORANGE = "#c8643c"

def cab_blocks(body_col, head_col, hy=31.5, slope=9.0, back=-16.0):
    body = Poly().box(-104, 7, 36.5, ZL, Zr(43))
    head = (Poly([2.0, 0.0, ZB + 40.0]).box(back, 60, hy, Zr(22), Zr(58)).cut(BROW, [19.5, 0, Zr(EYE_Z)])
            .cut([-1, 0, 1], [back + slope, 0, Zr(58)]))
    return body, head, [(body, 2.0, 0, body_col), (head, 2.0, 0, head_col)], [(body, 2.0), (head, 2.0)]

def side_strips(tag, x0, x1, bands, extra):       # thin raised strips on both side faces: (z0, z1, colour)
    for k, (z0, z1, col) in enumerate(bands):
        for sd in (1, -1):
            extra[f"{tag}{k}{sd}"] = sc.block([(x0 + x1) / 2, sd * 36.6, Zr((z0 + z1) / 2)],
                                              [(x1 - x0) / 2, 0.35, (z1 - z0) / 2], 0, plastic(col, 0.28))

def cab(name):
    extra = {}
    if name == "cab_classic":
        body, head, pieces, env = cab_blocks(SAND, ESPRESSO)
        return ("Classic", "as before: sand body, espresso head, sand eye rings", pieces, env, head, (9.4, SAND), extra)
    if name == "cab_radio":
        body, head, pieces, env = cab_blocks(OAT, ESPRESSO)
        side_strips("slat", -96, -30, [(z, z + 1.7, ESPRESSO) for z in (8, 13, 18, 23, 28, 33)], extra)
        for k, x in enumerate((-90, -80, -70, -60, -50, -40)):      # the same slots across the roof (Pi cooling)
            extra[f"roof{k}"] = sc.block([x, 0, Zr(43.05)], [0.85, 24.0, 0.35], 0, plastic(ESPRESSO, 0.28))
        return ("Radio", "grille slots on the sides and roof (they would be the Pi's vents)", pieces, env, head, (9.4, OAT), extra)
    if name == "cab_stripe":
        body, head, pieces, env = cab_blocks(CREAM, CARAMEL)
        side_strips("stripe", -102, 5, [(12.0, 17.0, CARAMEL), (18.5, 20.5, ORANGE), (22.0, 23.5, ESPRESSO)], extra)
        return ("Stripe", "cream body, caramel head, three side stripes with one orange accent", pieces, env, head, (9.4, CREAM), extra)
    if name == "cab_wide":
        body, head, pieces, env = cab_blocks(CAMEL, CREAM, hy=36.9, slope=15.0, back=-22.0)
        return ("Wide head", "head as wide as the body with a long sloped back; camel and cream", pieces, env, head, (9.4, BROWN), extra)
    if name == "cab_tv":
        body, head, pieces, env = cab_blocks(SAND, ESPRESSO)
        screen = Poly([15.0, 0.0, ZB + 41.0]).box(10, 60, 26.5, Zr(27.0), Zr(54.5)).cut(BROW, [20.2, 0, Zr(EYE_Z)])
        pieces.append((screen, 1.2, 0, CREAM))
        for sd in (1, -1):                                          # a dial on each side of the head
            p0, p1 = np.array([2.0, sd * 31.0, Zr(40)]), np.array([2.0, sd * 35.0, Zr(40)])
            extra[f"dial{sd}"] = tube(p0, p1, 6.5, plastic(CREAM, 0.25))
            extra[f"dialc{sd}"] = disk(p1, [0, sd, 0], 6.5, plastic(CREAM, 0.25))
            extra[f"diall{sd}"] = sc.block(p1 + [0, sd * 0.2, 2.5], [0.7, 0.3, 3.0], 0, plastic(ESPRESSO, 0.28))
        return ("TV head", "cream screen set in the espresso head, a dial on each side", pieces, env, screen, (8.6, ESPRESSO), extra)

LOAVES = ("loaf", "slice", "retro", "tin")
CB, CZS, CH, CN = 40.5, 30.0, 31.0, 3.2          # bread crown: half-width, spring height, rise, squareness

def crown_z(y, b=CB, zs=CZS, h=CH):
    return Zr(zs) + h * max(1.0 - abs(y / b) ** CN, 0.0) ** (1.0 / CN)

def scores(xs, b=CB, zs=CZS, h=CH, col=OAT):      # the baker's slashes across the crust
    out = {}
    for k, x0 in enumerate(xs):
        ys = np.linspace(-23, 23, 40)
        pts = np.array([[x0 + 0.45 * y, y, crown_z(y, b, zs, h) + 2.5 - 0.5] for y in ys])
        for i in range(len(pts) - 1):
            out[f"score{k}_{i}"] = tube(pts[i], pts[i + 1], 1.1, plastic(col, 0.3))
            out[f"scorej{k}_{i}"] = ball(pts[i], 1.1, plastic(col, 0.3))
        out[f"scoree{k}"] = ball(pts[-1], 1.1, plastic(col, 0.3))
    return out

def loaf_parts(x0, x1, crust, crumb=None, r=2.5):
    """A tin loaf from x0 to x1: straight-sided lower part and a crown that hangs over it; optional cut face in front."""
    tin = Poly([(x0 + x1) / 2, 0, ZB + 10.0]).box(x0, x1, 36.5, ZL, Zr(31))
    top = arch_cuts(Poly([(x0 + x1) / 2, 0, ZB + 40.0]).box(x0, x1, 60, Zr(27), Zr(95)), CB, Zr(CZS), CH, CN)
    pieces, face = [(tin, r, 0, crust), (top, r, 0, crust)], top
    if crumb:
        f1 = Poly([x1 - 3, 0, ZB + 15.0]).box(x1 - 6, x1 + 1.0, 33.0, Zr(1.5), Zr(31.5))
        face = arch_cuts(Poly([x1 - 3, 0, ZB + 40.0]).box(x1 - 6, x1 + 1.0, 60, Zr(30.5), Zr(95)), CB - 3.5, Zr(CZS), CH - 3.5, CN)
        pieces += [(f1, 1.2, 0, crumb), (face, 1.2, 0, crumb)]
    return pieces, [(tin, r), (top, r)], face

def loaf(name):
    if name == "loaf":
        pieces, env, face = loaf_parts(-104, 20.0, CARAMEL, CREAM)
        return ("Loaf", "tin loaf: crown hangs over the sides, cut face in front, slashes on top",
                pieces, env, face, (8.8, ESPRESSO), scores((-28, -53, -78)))
    if name == "slice":
        pieces, env, face = loaf_parts(-12, 20.0, CARAMEL, CREAM)
        b2, zs2, h2 = 39.5, 25.0, 25.0
        tin = Poly().box(-104, -8, 36.5, ZL, Zr(27.5))
        top = arch_cuts(Poly([-55.0, 0, ZB + 35.0]).box(-104, -8, 60, Zr(22.5), Zr(95)), b2, Zr(zs2), h2, CN)
        return ("Slice", "Cab crossed with Loaf: low loaf body, taller first slice as the head",
                [(tin, 2.5, 0, CAMEL), (top, 2.5, 0, CAMEL)] + pieces, env + [(tin, 2.5), (top, 2.5)], face,
                (8.8, ESPRESSO), scores((-42, -72), b2, zs2, h2))
    if name == "retro":
        base = arch_cuts(Poly().box(-104, 20.0, 60, ZL, Zr(90)), 38.5, Zr(18), 42.5, 4.5)
        face = arch_cuts(Poly([17.0, 0.0, ZB + 30.0]).box(14, 21.0, 60, Zr(1.5), Zr(90)), 33.5, Zr(18), 37.5, 4.5)
        return ("Retro loaf", "the Arch in Cab's colours: sand body, espresso face, sand eye rings",
                [(base, 2.5, 0, SAND), (face, 1.2, 0, ESPRESSO)], [(base, 2.5)], face, (9.4, SAND), {})
    if name == "tin":
        pieces, env, face = loaf_parts(-104, 20.0, CARAMEL)
        pieces[0] = (pieces[0][0], 2.5, 0, OAT)
        return ("Two-tone loaf", "oat sides, caramel crown, eyes on the crown, no face plate",
                pieces, env, face, (9.4, CREAM), scores((-28, -53, -78), col=CAMEL))

def build(name):
    title, note, pieces, envelopes, facep, ring, *more = design(name)
    ok = fits(envelopes, name)
    parts, area, allv = {}, 0.0, []
    for i, (poly, r, extra, col) in enumerate(pieces):
        V, N, F, a = solid(poly, r, extra)
        if any(poly is e for e, _ in envelopes):   # outer skin only: leave out what is buried in another piece
            c = V[F].mean(axis=1)
            buried = np.zeros(len(F), bool)
            for other, _ in envelopes:
                if other is not poly:
                    A, D = other.arrays()
                    buried |= ((c @ A.T - D) < -0.3).all(axis=1)
            cr = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
            area += float(np.linalg.norm(cr[~buried], axis=1).sum() / 200)
            allv.append(V)
        path = os.path.join(TMP, f"edge_{name}_{i}.ply")
        write_ply(path, V, N, F)
        parts[f"piece{i}"] = {"type": "ply", "filename": path, "bsdf": plastic(col, 0.24)}
    for i, sd in enumerate((1, -1)):
        p0, n = facep.enter(np.array([300.0, sd * EYE_Y, Zr(EYE_Z)]), np.array([-1.0, 0, 0]))
        eye(parts, p0, n, i, ring)
    for m in more:
        parts.update(m)
    allv = np.vstack(allv)
    ext = allv.max(0) - allv.min(0)
    ext[2] = allv[:, 2].max() - Z0
    g = area * 1.0 / 10 * 1.24
    return parts, dict(title=title, sub=note, L=ext[0], W=ext[1], H=ext[2], area=area, g_pla=g, g_nylon=g / 1.24 * 1.01, ok=ok)

if __name__ == "__main__":
    args = sys.argv[1:]
    spp = int(args.pop(0)) if args and args[0].isdigit() else 96
    dims = "dims" in args
    views = [a[2:] for a in args if a.startswith("v=")] or ["34", "front", "top"]
    names = [a for a in args if not a.startswith("v=") and a != "dims"] or ["crate", "wedge", "cab", "arch", "van"]
    results = {}
    for n in names:
        parts, info = build(n)
        print(f"{n}: {info['L']:.0f} x {info['W']:.0f} x {info['H']:.0f} mm, {info['area']:.0f} cm2, "
              f"{info['g_pla']:.0f} g PLA / {info['g_nylon']:.0f} g nylon, fit {'ok' if info['ok'] else 'FAILS'}", flush=True)
        if not dims:
            results[n] = (sc.render_parts(n, parts, spp, views), info)
    if len(results) > 1:
        sc.sheet(results, "shell_loaf_tan.png" if all(n in LOAVES for n in results) else
                 "shell_cab_tan.png" if all(n in CABS for n in results) else "shell_edges_tan.png", cw=560, ch=420)
