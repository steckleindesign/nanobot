"""Shared helpers for the printable LX-16A sets (2026-12-23): screws with their holes, nut pockets and driver paths,
clash and insertion checks with solids, a wall-thickness probe, STEP export with re-import check, the layout picture.
The same file is copied into each lx16a script folder; it builds nothing when imported. Units mm, g."""
import os, math
import numpy as np
import cadquery as cq
from OCP.gp import gp_Trsf

# ---- fasteners (house rules: clearance holes 2.4 / 2.9 / 3.4, captive nuts) ----
FAST = {2.0: dict(clear=2.4, head=3.8, hh=1.6, af=4.0, nt=1.6, csk=4.0),
        2.5: dict(clear=2.9, head=4.7, hh=2.0, af=5.0, nt=2.0, csk=5.0),
        3.0: dict(clear=3.4, head=5.7, hh=2.4, af=5.5, nt=2.4, csk=6.3)}
NUT_GAP = 0.25                       # added to a nut's across-flats and thickness in a pocket or slot
NYLON, TPU, STEEL = 1.01, 1.21, 7.85


def unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def frame(p, d, u=None):
    """4 x 4 matrix whose z axis is d and x axis is u (made square to d), origin p."""
    d = unit(d)
    if u is None:
        u = (1, 0, 0) if abs(d[0]) < 0.9 else (0, 1, 0)
    u = np.asarray(u, float)
    u = unit(u - d * np.dot(u, d))
    M = np.eye(4)
    M[:3, 0], M[:3, 1], M[:3, 2], M[:3, 3] = u, np.cross(d, u), d, np.asarray(p, float)
    return M


def tf(sol, M):
    t = gp_Trsf()
    t.SetValues(*[float(v) for v in np.asarray(M, float)[:3].ravel()])
    return cq.Workplane(obj=sol.val().moved(cq.Location(t)))


def cyl(p, d, r, h):
    d = unit(d)
    return cq.Workplane(obj=cq.Solid.makeCylinder(float(r), float(h), cq.Vector(*map(float, p)), cq.Vector(*map(float, d))))


def cone(p, d, r0, r1, h):
    d = unit(d)
    return cq.Workplane(obj=cq.Solid.makeCone(float(r0), float(r1), float(h), cq.Vector(*map(float, p)), cq.Vector(*map(float, d))))


def hexp(p, d, af, h, u=None):
    """Hex prism from p along d; a pair of flats is square to u (so the corners point across u)."""
    s = cq.Workplane("XY").polygon(6, af / math.cos(math.pi / 6)).extrude(h).rotate((0, 0, 0), (0, 0, 1), 30)
    return tf(s, frame(p, d, u))


def boxf(p, d, u, x0, x1, y0, y1, z0, z1):
    """Box given in the frame (u, d x u, d) at p."""
    s = cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))
    return tf(s, frame(p, d, u))


class Scr:
    """One screw. p = where the underside of its head sits, d = the way it goes in.
    nut: None (threads into a servo or a metal part, named in `into`), or
         ("pocket", t0, open): hex pocket whose near face is t0 from p, open along +d for `open` mm past the nut,
         ("slot", t0, u, reach): slot for a nut slid in sideways from the direction u, `reach` mm from the axis,
         ("free", t0): a loose (nyloc) nut, nothing cut.
    cb = depth of a counterbore above the seat; csk = countersunk head, p is then on the surface.
    hole = length of the clearance hole (default the screw length + 0.6); shown = shank length drawn as a solid
    (shorter than `length` when the rest is inside a servo or a metal part)."""

    def __init__(s, name, size, p, d, length, parts, nut=None, nut_in=None, cb=0.0, csk=False, hole=None, shown=None, into=None,
                 drv=30.0, later=(), relief=0.0, kind="pan"):
        s.name, s.size, s.p, s.d, s.length = name, float(size), np.asarray(p, float), unit(d), float(length)
        s.parts, s.nut, s.nut_in, s.cb, s.csk = tuple(parts), nut, nut_in, cb, csk
        s.hole = hole if hole is not None else length + 0.6
        s.shown = shown if shown is not None else length
        s.into, s.drv, s.later, s.relief, s.kind = into, drv, tuple(later), relief, kind
        s.f = FAST[s.size]

    def at(s, t):
        return s.p + s.d * t

    def hole_cut(s):
        f = s.f
        c = cyl(s.at(-0.02), s.d, f["clear"] / 2, s.hole + 0.02)
        if s.csk:
            k = (f["csk"] - f["clear"]) / 2
            c = c.union(cone(s.at(-0.02), s.d, f["csk"] / 2 + 0.15, f["clear"] / 2, k + 0.15))
        elif s.cb:
            c = c.union(cyl(s.at(-s.cb - 0.02), s.d, f["head"] / 2 + 0.3, s.cb + 0.02))
        if s.relief:                                                       # room for the head and the driver on the way in
            c = c.union(cyl(s.at(-s.relief), s.d, f["head"] / 2 + 0.3, s.relief))
        return c

    def nut_cut(s):
        if not s.nut or s.nut[0] == "free":
            return None
        f = s.f
        af, nt = f["af"] + NUT_GAP, f["nt"] + NUT_GAP
        if s.nut[0] == "pocket":
            _, t0, op = s.nut
            return hexp(s.at(t0), s.d, af, nt + op)
        _, t0, u, reach = s.nut
        return boxf(s.at(t0), s.d, u, -(af / math.sqrt(3) + 0.1), reach, -af / 2, af / 2, 0, nt)   # the closed end clears the nut's corner

    def solid(s):
        f = s.f
        b = cyl(s.p, s.d, s.size / 2, s.shown)
        if s.csk:
            k = (f["csk"] - s.size) / 2
            b = b.union(cone(s.p, s.d, f["csk"] / 2, s.size / 2, k))
        else:
            b = b.union(cyl(s.at(-f["hh"]), s.d, f["head"] / 2, f["hh"]))
        if s.nut:
            b = b.union(hexp(s.at(s.nut[1] + NUT_GAP / 2), s.d, f["af"], f["nt"], np.cross(s.d, unit(s.nut[2])) if s.nut[0] == "slot" else None))
        return b

    def driver(s):
        f = s.f
        t = 0.3 if s.csk else f["hh"] + 0.3
        return cyl(s.at(-t - s.drv), s.d, max(f["head"] / 2 - 0.2, 1.5), s.drv)

    def label(s):
        return f"M{s.size:g} x {s.length:g}"


def apply_screws(G, screws):
    """Cut every screw's hole, counterbore and nut pocket into the parts it names. G: name -> solid (same frame as the screw)."""
    for s in screws:
        for n in s.parts:
            G[n] = G[n].cut(s.hole_cut())
        nc = s.nut_cut()
        if nc is not None and s.nut_in:
            G[s.nut_in] = G[s.nut_in].cut(nc)
    return G


def screw_solid(screws):
    out = None
    for s in screws:
        out = s.solid() if out is None else out.union(s.solid())
    return out


def screw_list(groups):
    """groups: [(screws, how many times this set is used)] -> {label: count} for screws, nuts and what they thread into."""
    scr, nut = {}, {}
    for screws, k in groups:
        for s in screws:
            key = s.label() + (" countersunk" if s.csk else "") + (f" into {s.into}" if s.into else "")
            scr[key] = scr.get(key, 0) + k
            if s.nut:
                key = f"M{s.size:g} nut" + (" (nyloc)" if s.nut[0] == "free" else "")
                nut[key] = nut.get(key, 0) + k
    return scr, nut


# ---------------------------------------------------------------- clash checks
def vol(a, b):
    try:
        return a.intersect(b).val().Volume()
    except Exception:
        return 0.0


def bb(sol):
    b = sol.val().BoundingBox()
    return np.array([b.xmin, b.ymin, b.zmin]), np.array([b.xmax, b.ymax, b.zmax])


def boxed(d):
    return {n: (sol,) + bb(sol) for n, sol in d.items()}


def hits(A, B, allow=(), tol=0.3):
    """Pairs of solids (A x B, boxed) whose common volume is over tol mm3. allow: pairs (frozenset of two base names) left out.
    A base name is the name without a leg prefix ("FL:", "RR:" ...)."""
    out = []
    for a, (sa, alo, ahi) in A.items():
        for b, (sb, blo, bhi) in B.items():
            if a == b or not (np.all(alo < bhi) and np.all(blo < ahi)):
                continue
            if frozenset((a.split(":")[-1], b.split(":")[-1])) in allow and a.rpartition(":")[0] == b.rpartition(":")[0]:
                continue
            v = vol(sa, sb)
            if v > tol:
                out.append((a, b, round(v, 1)))
    return out


def self_hits(A, allow=(), tol=0.3):
    seen, out = set(), []
    for a, b, v in hits(A, A, allow, tol):
        k = frozenset((a, b))
        if k not in seen:
            seen.add(k)
            out.append((a, b, v))
    return out


def insertion(part, against, direction, travel, steps=8, tol=0.3, start=0.0):
    """Move `part` back along -direction from its seat by start..travel and report what it passes through on the way.
    against: name -> solid. Returns [] when the path is free."""
    A = boxed(against)
    bad = []
    d = unit(direction)
    for k in range(1, steps + 1):
        t = start + (travel - start) * k / steps
        m = part.translate(tuple(float(v) for v in -d * t))
        for a, b, v in hits(boxed({"moving": m}), A, tol=tol):
            bad.append((b, round(t, 1), v))
    return bad


# ---------------------------------------------------------------- wall probe
def wall_probe(sol, n=2500, seed=1, tol=0.08):
    """Thickness seen from n random points on the surface, straight in along the normal, to where the ray leaves the solid.
    A reading counts as a WALL when the face it leaves by is within 35 deg of parallel to the one it entered; the others are
    wedges near an outside edge (dovetail flanks, chamfers). Returns dict(wall = thinnest wall, at = where, under16 / under12 =
    share of the surface whose wall reads under 1.58 / 1.18, wedge = share of readings under 1.2 that are wedges)."""
    vs, ts = sol.val().tessellate(tol, 0.25)
    V, F = np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts)
    A, B, C = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
    N = np.cross(B - A, C - A)
    area = np.linalg.norm(N, axis=1)
    ok = area > 1e-9
    A, B, C, N, area = A[ok], B[ok], C[ok], N[ok], area[ok]
    N = N / area[:, None]
    rng = np.random.default_rng(seed)
    idx = rng.choice(len(A), n, p=area / area.sum())
    r1, r2 = np.sqrt(rng.random(n))[:, None], rng.random(n)[:, None]
    P = (1 - r1) * A[idx] + r1 * (1 - r2) * B[idx] + r1 * r2 * C[idx]
    D = -N[idx]
    O = P + D * 1e-4
    E1, E2 = B - A, C - A
    best, par = np.full(n, np.inf), np.zeros(n, bool)
    for i0 in range(0, n, 200):
        o, dd = O[i0:i0 + 200, None, :], D[i0:i0 + 200, None, :]
        h = np.cross(dd, E2[None])
        a = (E1[None] * h).sum(2)
        a = np.where(np.abs(a) < 1e-12, 1e-12, a)
        f = 1.0 / a
        s = o - A[None]
        u = f * (s * h).sum(2)
        q = np.cross(s, E1[None])
        v = f * (dd * q).sum(2)
        t = f * (E2[None] * q).sum(2)
        hit = (u >= -1e-6) & (v >= -1e-6) & (u + v <= 1 + 1e-6) & (t > 1e-3)
        tt = np.where(hit, t, np.inf)
        j = tt.argmin(1)
        best[i0:i0 + 200] = tt[np.arange(len(j)), j]
        par[i0:i0 + 200] = (N[j] * D[i0:i0 + 200]).sum(1) > math.cos(math.radians(35))
    best = np.where(np.isfinite(best), best, 99.0)
    w = np.where(par, best, 99.0)
    i = int(np.argmin(w))
    return dict(wall=float(w[i]), at=P[i].round(1).tolist(), under16=float((w < 1.58).mean()), under12=float((w < 1.18).mean()), wedge=float(((best < 1.2) & ~par).mean()))


# ---------------------------------------------------------------- STEP
def export_step(folder, name, sol):
    """Write one STEP, read it back and check it: one valid solid of the same volume. Returns (path, ok, volume, size)."""
    os.makedirs(folder, exist_ok=True)
    path = os.path.join(folder, name + ".step")
    sol = sol.clean() if hasattr(sol, "clean") else sol
    cq.exporters.export(sol, path)
    r = cq.importers.importStep(path)
    solids = r.solids().vals()
    v0 = sol.val().Volume()
    v1 = sum(x.Volume() for x in solids)
    ok = len(solids) == 1 and all(x.isValid() for x in solids) and v1 > 0 and abs(v1 - v0) < 1e-3 * max(v0, 1.0)
    lo, hi = bb(r)
    return path, bool(ok), float(v1), (hi - lo).round(1).tolist(), len(solids)


# ---------------------------------------------------------------- pictures
def mesh(lc, path, sol, tol=0.05):
    vs, ts = sol.val().tessellate(tol, 0.2)
    V, F = np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts)
    lc.write_flat(path, V, F)
    return V


def lay_flat(parts, gap=14.0, row=420.0):
    """parts: [(name, solid already turned to its print orientation)] -> [(name, solid moved onto z = 0 in rows)], (width, depth).
    Largest first, rows filled left to right."""
    sized = []
    for n, s in parts:
        lo, hi = bb(s)
        sized.append((n, s, lo, hi))
    sized.sort(key=lambda k: (k[3][2] - k[2][2]))                           # flat parts in the front rows, tall ones behind: nothing hides its neighbour
    out, x, y, rowh, w = [], 0.0, 0.0, 0.0, 0.0
    for n, s, lo, hi in sized:
        dx, dy = hi[0] - lo[0], hi[1] - lo[1]
        if x + dx > row and x > 0:
            x, y, rowh = 0.0, y + rowh + gap, 0.0
        out.append((n, s.translate((x - lo[0], y - lo[1], -lo[2]))))
        x += dx + gap
        rowh = max(rowh, dy)
        w = max(w, x)
    return out, (w, y + rowh)


def at(target, d, dist):
    d = np.asarray(d, float)
    return tuple(np.asarray(target, float) + dist * d / np.linalg.norm(d))


def render_set(lc, tmp, out_png, placed, colour, flat, title, lines, spp=24, pre="set", cam_dir=(0.80, 0.42, 0.52), rough=None):
    """One picture: the whole robot from above-front (placed: name -> solid, z up from the floor at 0) over the parts laid flat
    (flat: [(name, solid in print orientation)]). colour(name) -> '#rrggbb'."""
    from PIL import Image, ImageDraw
    files, cols = {}, {}
    lo, hi = np.full(3, 1e9), np.full(3, -1e9)
    for i, (n, s) in enumerate(placed.items()):
        files[n] = os.path.join(tmp, f"{pre}_a{i}.ply")
        Vx = mesh(lc, files[n], s)
        lo, hi = np.minimum(lo, Vx.min(0)), np.maximum(hi, Vx.max(0))
        cols[n] = colour(n)
        if rough and n.split(":")[-1] in rough:
            lc.ROUGH[n] = rough[n.split(":")[-1]]
    t = (lo + hi) / 2
    t[2] = hi[2] * 0.42
    span = float(np.linalg.norm((hi - lo)[:2]))
    a = lc.shot(f"{pre}_hero.png", files, [(n, None) for n in placed], cam=at(t, cam_dir, span * 3.3), target=tuple(t), fov=24, colours=cols, floor=0.0, spp=spp, size=(1400, 820))
    laid, (w, dpt) = lay_flat(flat)
    need = max(w * 1.08, dpt * 1.75)
    if need > 490.0:                                                       # the camera must stay under the light panel: a big layout is drawn smaller instead
        k_ = 490.0 / need
        laid = [(n, cq.Workplane("XY").newObject([s.val().scale(k_)])) for n, s in laid]
        w, dpt = w * k_, dpt * k_
    f2, c2 = {}, {}
    for i, (n, s) in enumerate(laid):
        k = f"flat{i}"
        f2[k] = os.path.join(tmp, f"{pre}_f{i}.ply")
        mesh(lc, f2[k], s)
        c2[k] = colour(n)
    t2 = (w / 2, dpt / 2, 0.0)
    b = lc.shot(f"{pre}_flat.png", f2, [(k, None) for k in f2], cam=at(t2, (0.0, -0.30, 1.0), min(max(w * 1.08, dpt * 1.75), 490.0)), target=t2, fov=55, colours=c2, floor=0.0, spp=spp, size=(1400, 900))
    import textwrap
    lines = [q for ln in lines for q in textwrap.wrap(ln, 150)]
    H = 70 + 22 * len(lines)
    im = Image.new("RGB", (1400, H + 820 + 900 + 40), "#ffffff")
    dr = ImageDraw.Draw(im)
    dr.text((20, 14), title, font=lc.font(30, True), fill="#111111")
    for i, ln in enumerate(lines):
        dr.text((20, 58 + 22 * i), ln, font=lc.font(17), fill="#333333")
    im.paste(Image.open(a).convert("RGB").resize((1400, 820)), (0, H))
    im.paste(Image.open(b).convert("RGB").resize((1400, 900)), (0, H + 820))
    dr.text((20, H + 820 + 900 + 8), "Below: every different printed part once, in its print orientation (quantities are in PARTS.md). Dark parts are TPU.", font=lc.font(17), fill="#333333")
    im.save(out_png)
    return out_png


def turn(sol, rot):
    for ax, deg in rot:
        sol = sol.rotate((0, 0, 0), {"x": (1, 0, 0), "y": (0, 1, 0), "z": (0, 0, 1)}[ax], deg)
    return sol


def md_table(head, rows):
    out = ["| " + " | ".join(head) + " |", "|" + "---|" * len(head)]
    out += ["| " + " | ".join(str(c) for c in r) + " |" for r in rows]
    return "\n".join(out)
