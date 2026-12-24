"""Small helpers shared by the two XL330 sets written on 2026-12-24 (claw_basket_xl330, boards_on_edge_xl330; the second
keeps its own copy): wall-thickness measurement on the mesh, whole-robot placement and clash check, flat lay-out, PARTS.md table."""
import math
import numpy as np
import cadquery as cq
from scipy.spatial import cKDTree


def surface_samples(sol, per_mm2=3.5, cap=420000, seed=1):
    """Random points on the solid's surface with outward normals (area weighted)."""
    vs, ts = sol.val().tessellate(0.02, 0.1)
    V, F = np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts)
    P = V[F]
    n = np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0])
    a = np.linalg.norm(n, axis=1)
    keep = a > 1e-9
    P, n, a = P[keep], n[keep] / a[keep, None], a[keep] / 2
    N = int(min(cap, max(2000, a.sum() * per_mm2)))
    rng = np.random.default_rng(seed)
    k = rng.choice(len(a), N, p=a / a.sum())
    u, v = rng.random(N), rng.random(N)
    f = u + v > 1
    u[f], v[f] = 1 - u[f], 1 - v[f]
    pts = P[k, 0] + u[:, None] * (P[k, 1] - P[k, 0]) + v[:, None] * (P[k, 2] - P[k, 0])
    return pts, n[k], a.sum()


def thinnest(sol, limit=2.6, lateral=0.45):
    """Thinnest section of plastic between two opposite faces (normals within 25 deg of opposite), measured through the
    material between surface samples. Wedges (chamfers, fillets running out) are not sections and are not counted.
    -> (mm, (x, y, z)); (limit, None) if nothing thinner than `limit` was found. Sampling error about +0.1 / -0."""
    p, n, _ = surface_samples(sol)
    tree = cKDTree(p)
    best, where = limit, None
    pairs = tree.query_pairs(limit, output_type="ndarray")
    if len(pairs):
        i, j = pairs[:, 0], pairs[:, 1]
        d = p[j] - p[i]
        t = -(d * n[i]).sum(1)                        # depth of j below i's face, through the material
        t2 = (d * n[j]).sum(1)
        dist = np.linalg.norm(d, axis=1)
        lat = np.sqrt(np.maximum(dist ** 2 - t ** 2, 0))
        ok = ((n[i] * n[j]).sum(1) < -0.906) & (t > 0.05) & (t2 > 0.05) & (lat < lateral)
        if ok.any():
            k = np.argmin(np.where(ok, t, 1e9))
            best, where = float(t[k]), tuple(np.round((p[i[k]] + p[j[k]]) / 2, 1))
    return best, where


def bbdims(sol):
    b = sol.val().BoundingBox()
    return (b.xlen, b.ylen, b.zlen)


def all_hits(P, skip, tol=0.5):
    """P: name -> placed solid. Every pair with more than `tol` mm3 in common, except pairs in `skip` (a function)."""
    names = list(P)
    B = {}
    for n in names:
        b = P[n].val().BoundingBox()
        B[n] = (np.array([b.xmin, b.ymin, b.zmin]), np.array([b.xmax, b.ymax, b.zmax]))
    out = []
    for a in range(len(names)):
        for c in range(a + 1, len(names)):
            na, nb = names[a], names[c]
            if skip(na, nb) or not (np.all(B[na][0] < B[nb][1]) and np.all(B[nb][0] < B[na][1])):
                continue
            try:
                v = P[na].intersect(P[nb]).val().Volume()
            except Exception:
                v = 0.0
            if v > tol:
                out.append(f"{na} / {nb} ({v:.1f} mm3)")
    return out


def shelf(sizes, width, gap=10.0):
    """Rows of boxes: sizes name -> (dx, dy). -> name -> (cx, cy), total depth."""
    x = y = rowh = 0.0
    out = {}
    for n, (dx, dy) in sizes.items():
        if x and x + dx > width:
            x, y, rowh = 0.0, y + rowh + gap, 0.0
        out[n] = (x + dx / 2, y + dy / 2)
        x += dx + gap
        rowh = max(rowh, dy)
    return out, y + rowh


def md_table(head, rows):
    L = ["| " + " | ".join(head) + " |", "|" + "---|" * len(head)]
    L += ["| " + " | ".join(str(c) for c in r) + " |" for r in rows]
    return "\n".join(L)
