"""Small helpers shared by the two print sets built on base_xl330 (boards_in_belly_xl330, side_holsters_xl330)."""
import math
import numpy as np
import cadquery as cq


def wall_probe(sol, n=3000, seed=1, tol=0.08):
    """Thickness seen from n random points on the surface, straight in along the normal, to where the ray leaves the solid.
    A reading counts as a WALL when the face it leaves by is within 35 deg of parallel to the one it entered (the others are
    wedges near an outside edge: dovetail flanks, chamfers, round holes close to a face). -> (thinnest wall, where, share under 1.58)"""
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
    step = max(1, int(4e6 // max(len(A), 1)))
    for i0 in range(0, n, step):
        o, dd = O[i0:i0 + step, None, :], D[i0:i0 + step, None, :]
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
        best[i0:i0 + step] = tt[np.arange(len(j)), j]
        par[i0:i0 + step] = (N[j] * D[i0:i0 + step]).sum(1) > math.cos(math.radians(35))
    w = np.where(par & np.isfinite(best), best, 99.0)
    i = int(np.argmin(w))
    return float(w[i]), P[i].round(1).tolist(), float((w < 1.58).mean())


def rod(p, d, length=45.0, r=1.6):
    """A driver shaft standing on a screw head at p, pointing along d."""
    return cq.Workplane(cq.Plane(origin=tuple(float(v) for v in p), normal=tuple(float(v) for v in d))).circle(r).extrude(length)


def frust(h0, h1, z0, z1):
    """Square frustum on the z axis: half width h0 at z0, h1 at z1."""
    return cq.Workplane("XY").workplane(offset=z0).rect(2 * h0, 2 * h0).workplane(offset=z1 - z0).rect(2 * h1, 2 * h1).loft()


class Layout:
    """Lays parts flat on the floor for the picture: put(name, x, y, R) centres the part's box at (x, y), underside on the floor."""
    def __init__(self, info, mv):
        self.info, self.mv, self.items = info, mv, []

    def put(self, n, x, y, R=None):
        R = np.eye(4) if R is None else R
        lo, hi = self.info[n][1], self.info[n][2]
        Q = self.mv(R, np.array([[a, b_, c] for a in (lo[0], hi[0]) for b_ in (lo[1], hi[1]) for c in (lo[2], hi[2])]))
        lo, hi = Q.min(0), Q.max(0)
        T = np.eye(4)
        T[:3, 3] = (x - (lo[0] + hi[0]) / 2, y - (lo[1] + hi[1]) / 2, -lo[2])
        self.items.append((n, T @ R))


def patch_base(b, s):
    """Four thin spots of the base's leg parts, found with wall_probe on 2026-12-24 and thickened HERE (the base file is not edited).
    1 idler bosses were the idler's own 16 mm: 0.8 mm outside the four screw holes -> ring to 18.6 mm (2.1 mm).
    2 hip bracket: 0.3 mm between the lower idler-side knee case screw hole and the lead notch -> notch 2 mm wide instead of 4.
    3 thigh: the foot servo's screw-head counterbores broke out of the plate's edge (0.8 mm outside the hole) -> a 7.6 mm lug round each.
    4 claw shin: 0.55 mm between the thumb's window and the rail lock's nut slot -> window 1.6 mm lower."""
    box, yc, zc = b.box, b.yc, b.zc
    R1, R0 = 9.3, b.HR - 0.1
    ring_y = yc(0, 0, R1, -b.PI0, -b.HY - b.HT).cut(yc(0, 0, R0, -b.PI0 - 1, -b.HY - b.HT + 1))
    cx = s["coxa"].union(zc(0, 0, R1, b.ZB1, -b.HT).cut(zc(0, 0, R0, b.ZB1 - 1, 1)))
    s["coxa"] = cx.union(box(b.CRI - 4.0, b.CRI - 2.0, -b.PW, -b.HY - b.c, b.ZT1, b.KZ - b.W / 2 + 4.5))
    k = s["link"].union(ring_y)
    u, RL = b.FEM + b.CASE_H1, 3.8
    for sv in (1.0, -1.0):
        v = sv * b.CASE_HX
        k = k.union(yc(u, v, RL, b.HY + b.c, b.PY1).cut(yc(u, v, b.M2, b.HY, b.PY1 + 1)).cut(yc(u, v, b.M2H, b.HY + b.c + 3.0, b.PY1 + 1)))
        k = k.union(yc(u, v, RL, -b.PI1, -b.HY - b.c).cut(yc(u, v, b.M2, -b.PI1 - 1, -b.HY)).cut(yc(u, v, b.M2H, -b.PI1 - 1, -b.HY - b.c - 3.0)))
    s["link"] = k
    s["shin"] = s["shin"].union(ring_y)
    s["cshin"] = s["cshin"].union(ring_y).union(box(1.2, 5.3, -b.JW, b.JW, -b.TIB + 22.4, -b.TIB + 24.0))
    # ---- added 2026-12-24 after the STEP wall probe (print_sets/WALLS.md); outer envelopes unchanged except 5
    # 5 hip bracket: 1.3 mm outside the four hip-horn screw holes in the 17 mm boss on the horn -> boss 18.6 mm (2.1 mm)
    ring = zc(0, 0, R1, b.ZTB, b.ZT0).cut(zc(0, 0, b.HORN_BORE, b.ZTB - 1, b.ZT0 + 1))
    for k_ in range(4):
        a = math.radians(90 * k_)
        ring = ring.cut(zc(b.PCD_R * math.cos(a), b.PCD_R * math.sin(a), b.M2, b.ZTB - 1, b.ZT0 + 1))
    s["coxa"] = s["coxa"].union(ring)
    # 6 claw shin: 0.35 mm web between the inner ear-screw hole and the tower channel -> web removed (the hole opens into the channel as a 2.4 mm slot)
    xe = (b.XS0 + b.XS1) / 2 - b.mHOLE / 2
    s["cshin"] = s["cshin"].cut(box(xe, b.PX - 6.0, b.YT - b.mED - b.mET - 1, b.HY1 + 1, b.PZ - b.M2, b.PZ + b.M2))
    # 6b claw shin: 1.25 mm web between the servo pocket's outer end and the outer ear-screw hole -> removed where the pocket is (keyhole, as on the nose tools' shelves)
    s["cshin"] = s["cshin"].cut(box(b.XS1 + 0.2, (b.XS0 + b.XS1) / 2 + b.mHOLE / 2, b.YT - b.mED - b.mET - 1, b.YT + 0.3, b.PZ - b.M2, b.PZ + b.M2))
    # (the housing's wall over the servo pocket stays 1.3 mm: a 0.3 mm plate on it was tried and blocks the finger's way in, which needs 2.6 of the 2.7 mm there)
    # 7 finger: the lip under the pad was 1.0 mm running out to a knife edge -> pad recess starts 1.6 mm higher (lip 1.6 to 2.6 mm, blunt); the pad is that much shorter
    zl = b.ZTD + 2.6
    s["finger"] = s["finger"].union(box(b.XM - b.RP, b.XM, -b.JW, b.JW, b.ZTD + 1.0, zl))
    s["fpad"] = s["fpad"].cut(box(b.XM - b.RP - 1, b.XM + 1, -b.JW - 1, b.JW + 1, b.ZTD, zl))
    # 8 TPU shoe: 1.5 mm skin on the thumb's two faces -> 2.0 mm, taken out of the printed thumb inside the shoe (8.5 mm core instead of 9.5; outside unchanged)
    zc0 = -b.TIB + 6.0
    core = b.clean([(b.XFJ + 0.5, b.HZ0), (b.XFJ + 0.5, zc0)] + b.arcpts(b.XFJ + 4.5, zc0, 4.0, 180, 270) + b.arcpts(b.XT1 - 4.5, zc0, 4.0, 270, 360) + [(b.XT1 - 0.5, b.HZ0)])
    xm = (b.XFJ + b.XT1) / 2
    zone = box(b.XFJ - 1, xm, -b.JW, b.JW, -b.TIB - 1, b.ZPT).union(box(xm, b.XT1 + 1, -b.JW, b.JW, -b.TIB - 1, b.ZSH))
    strip = b.ext(b.poly_core(), -b.JW, b.JW).intersect(zone).cut(b.ext(core, -b.JW - 1, b.JW + 1))
    s["cshin"] = s["cshin"].cut(strip)
    s["shoe"] = s["shoe"].union(strip)
    return s
