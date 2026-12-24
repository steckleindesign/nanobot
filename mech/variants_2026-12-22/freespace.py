"""Free top space of a chassis: the part of its top surface that no leg part ever passes over, through the legs'
FULL joint ranges. One shared method for every design on the comparison page, so the numbers compare directly.

What counts:
  - the TOP SURFACE is a plan outline at height TOP_Z (the lid, the top plate or the top board: the adapter says
    which and why);
  - a leg part PASSES OVER a spot of that surface if, in any pose inside the joint ranges, any of the part's solid
    lies above TOP_Z + 0.5 mm directly over that spot. Parts that pass below the surface level (beside the body) do
    not count;
  - two levels, because a lifted leg can usually reach over the whole top (that is what lets a leg drop things in a
    tray): the HIP STACKS are the parts that move with the first joint only (dep 0 or 1: hip servo, hip bracket and
    whatever rides on it, e.g. a stacked knee servo); the LIMB is everything further out (dep 2 or 3). The headline
    number is the area the hip stacks never pass over. The area no part at all ever passes over is reported too;
  - poses: every combination of the three joint angles on a grid over the clear ranges the design's own check found.
    Combinations are not clash-checked, so the blocked area is the conservative (largest) one;
  - each part is replaced by its convex hull before it is cut at the surface level: also conservative.
  - holes in the top surface (a window in a lid) count as surface: a tray can bridge them;
  - the free rectangle is the largest axis-aligned rectangle inside the free area, on a 0.5 mm raster.
  - the height budget is up to a reference height the adapter names (normally the top of the hip stacks in the
    drawn stance), because the owner wants things on top to stay under the hips.

Use from a design's own adapter script (see `run`):
    import freespace as fs
    fs.run(slug=..., title=..., body=[(name, V, F), ...],           # chassis solids, chassis frame, for the plan drawing
           drawn=[(V, F), ...],                                      # all four legs in the drawn pose, for the drawing
           legs=[dict(name=..., mats=f(h, k, a) -> {group: 4x4}, parts={group: [(V, F), ...]}, dep={group: 0..3}), ...],
           ranges=[(lo, hi, step), (lo, hi, step), (lo, hi, step)],  # joint 1, 2, 3 in the design's own convention
           joint_names=("hip", "knee", "ankle"), top_z=..., top=[(x, y), ...] or [(V, F), ...], top_label="lid",
           ref_z=..., ref_label="top of the hip stacks, drawn stance", out=".../<slug>_freespace.png", notes=[...])
Group transforms map the group's local vertices into the chassis frame (x forward, y left, z up). `dep` says how
many of the joint angles (in order) a group's transform depends on: 0 = fixed to the body, 1 = joint 1 only, etc.

It prints one line with the label `free top` and writes a plan drawing and a JSON file next to the picture.
"""
import json, math, os
import numpy as np
from scipy.spatial import ConvexHull
from PIL import Image, ImageDraw

RES = 0.5          # mm per raster cell
CLEAR = 0.5        # a part must rise this far above the surface to count

def mesh_of(sol, tol=0.05, ang=0.2):
    """cadquery Workplane or Shape -> (V, F) numpy arrays."""
    shape = sol.val() if hasattr(sol, "val") else sol
    vs, ts = shape.tessellate(tol, ang)
    return np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts)

def hull_of(V):
    """Convex hull of a point set -> (vertices, edges) for fast plane cuts."""
    V = np.asarray(V, float)
    try:
        h = ConvexHull(V)
    except Exception:
        return V, np.zeros((0, 2), int)
    idx = h.vertices
    remap = {int(v): i for i, v in enumerate(idx)}
    E = set()
    for s in h.simplices:
        for a, b in ((s[0], s[1]), (s[1], s[2]), (s[2], s[0])):
            a, b = remap[int(a)], remap[int(b)]
            E.add((min(a, b), max(a, b)))
    return V[idx], np.array(sorted(E), int)

def cut_above(P, E, z0):
    """Plan points of the part of a convex solid above z = z0 (hull vertices + edge crossings)."""
    up = P[:, 2] > z0
    if not up.any():
        return None
    pts = [P[up, :2]]
    if len(E):
        a, b = P[E[:, 0]], P[E[:, 1]]
        cross = (a[:, 2] > z0) != (b[:, 2] > z0)
        if cross.any():
            a, b = a[cross], b[cross]
            t = ((z0 - a[:, 2]) / (b[:, 2] - a[:, 2]))[:, None]
            pts.append((a + t * (b - a))[:, :2])
    Q = np.vstack(pts)
    if len(Q) < 3:
        return Q
    try:
        return Q[ConvexHull(Q).vertices]
    except Exception:
        return Q

def mv(M, P):
    return P @ M[:3, :3].T + M[:3, 3]

class Raster:
    def __init__(s, x0, x1, y0, y1):
        s.x0, s.y0 = x0, y0
        s.nx, s.ny = int(math.ceil((x1 - x0) / RES)) + 1, int(math.ceil((y1 - y0) / RES)) + 1
    def img(s):
        return Image.new("1", (s.nx, s.ny), 0)
    def px(s, Q):
        return [((x - s.x0) / RES, (y - s.y0) / RES) for x, y in Q]
    def fill(s, im, Q):
        if Q is not None and len(Q) >= 3:
            ImageDraw.Draw(im).polygon(s.px(Q), fill=1, outline=1)
    def arr(s, im):
        return np.array(im, bool)

def largest_rect(free):
    """Largest axis-aligned all-True rectangle in a boolean raster -> (area_cells, row0, col0, rows, cols)."""
    ny, nx = free.shape
    h = np.zeros(nx, int)
    best = (0, 0, 0, 0, 0)
    for r in range(ny):
        h = np.where(free[r], h + 1, 0)
        stack = []
        for c in range(nx + 1):
            cur = h[c] if c < nx else 0
            start = c
            while stack and stack[-1][1] >= cur:
                s0, hh = stack.pop()
                area = hh * (c - s0)
                if area > best[0]:
                    best = (area, r - hh + 1, s0, hh, c - s0)
                start = s0
            stack.append((start, cur))
    return best

def run(slug, title, body, drawn, legs, ranges, top_z, top, top_label, ref_z, ref_label, out,
        joint_names=("hip", "knee", "ankle"), notes=()):
    import itertools
    allb = np.vstack([V for _, V, _ in body] + [V for V, _ in drawn])
    x0, y0 = allb[:, :2].min(0) - 8
    x1, y1 = allb[:, :2].max(0) + 8
    R = Raster(x0, x1, y0, y1)
    z0 = top_z + CLEAR
    stack, limb = R.img(), R.img()
    grids = [np.arange(lo, hi + 1e-9, st) for lo, hi, st in ranges]
    poses = 0
    for leg in legs:
        hulls = {g: [hull_of(V) for V, _ in plist] for g, plist in leg["parts"].items()}
        dep = leg["dep"]
        for g, hl in hulls.items():
            d = dep[g]
            im = stack if d <= 1 else limb
            for ang in itertools.product(*grids[:max(d, 1)]) if d else [()]:
                a = list(ang) + [grids[i][0] for i in range(len(ang), 3)]
                M = leg["mats"](*a)[g]
                poses += 1
                for P, E in hl:
                    R.fill(im, cut_above(mv(M, P), E, z0))
    surf = R.img()
    if isinstance(top, (list, tuple)) and len(top) and isinstance(top[0], tuple) and len(top[0]) == 2 and hasattr(top[0][0], "shape"):
        d = ImageDraw.Draw(surf)                 # top given as meshes: their plan shadow is the surface (holes stay holes)
        for V, F in top:
            P = (V[:, :2] - [R.x0, R.y0]) / RES
            for t in F:
                d.polygon([tuple(P[i]) for i in t], fill=1)
    else:
        R.fill(surf, np.asarray(top, float))
    from scipy.ndimage import binary_fill_holes
    S = binary_fill_holes(R.arr(surf))      # windows and holes in the top count: a tray can bridge them
    BS, BL = R.arr(stack), R.arr(limb)
    free_s = S & ~BS
    free_a = free_s & ~BL
    cm2 = lambda m: round(float(m.sum()) * RES * RES / 100, 1)
    def rect_of(m):
        area, r0, c0, nr, nc = largest_rect(m)
        return [round(nc * RES, 1), round(nr * RES, 1)], dict(x=(R.x0 + c0 * RES, R.x0 + (c0 + nc) * RES), y=(R.y0 + r0 * RES, R.y0 + (r0 + nr) * RES))
    rs, ats = rect_of(free_s)
    ra, ata = rect_of(free_a)
    res = dict(slug=slug, top_label=top_label, top_z=round(float(top_z), 1), surface_cm2=cm2(S),
               clear_of_stacks_cm2=cm2(free_s), clear_of_stacks_pct=round(100 * free_s.sum() / max(S.sum(), 1)),
               rect_clear_of_stacks_mm=rs, rect_clear_of_stacks_at=ats,
               never_reached_cm2=cm2(free_a), never_reached_pct=round(100 * free_a.sum() / max(S.sum(), 1)),
               rect_never_reached_mm=ra, rect_never_reached_at=ata,
               height_mm=round(float(ref_z - top_z), 1), ref_label=ref_label,
               ranges={n: [float(lo), float(hi), float(st)] for n, (lo, hi, st) in zip(joint_names, ranges)}, poses=poses)
    print(f"free top: {res['clear_of_stacks_cm2']} cm2 of the {res['surface_cm2']} cm2 {top_label} ({res['clear_of_stacks_pct']} %) "
          f"is never passed over by the hip stacks, largest rectangle {rs[0]} x {rs[1]} mm (length x width); "
          f"{res['never_reached_cm2']} cm2 ({res['never_reached_pct']} %) is never passed over by any leg part, largest rectangle {ra[0]} x {ra[1]} mm; "
          f"{res['height_mm']} mm of height up to the {ref_label}")
    draw(R, body, drawn, S, free_s, free_a, res, title, out, notes)
    with open(os.path.splitext(out)[0] + ".json", "w") as f:
        json.dump(res, f, indent=1)
    return res

def draw(R, body, drawn, S, free_s, free_a, res, title, out, notes):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle, Patch
    def shade(meshes):
        im = R.img()
        d = ImageDraw.Draw(im)
        for V, F in meshes:
            P = (V[:, :2] - [R.x0, R.y0]) / RES
            for t in F:
                d.polygon([tuple(P[i]) for i in t], fill=1)
        return R.arr(im)
    Bd = shade([(V, F) for _, V, F in body])
    On = shade([(V, F) for _, V, F in body if V[:, 2].max() > res["top_z"] + 3.0])   # trays, racks and the like standing on the top
    Ld = shade(drawn)
    C_BG, C_BODY, C_RED, C_LT, C_DK, C_LEG = [0.965, 0.955, 0.94], [0.80, 0.78, 0.74], [0.92, 0.58, 0.52], [0.74, 0.88, 0.70], [0.33, 0.66, 0.38], [0.36, 0.36, 0.38]
    rgb = np.ones(S.shape + (3,)) * np.array(C_BG)
    rgb[Bd] = C_BODY
    rgb[S] = C_RED
    rgb[free_s] = C_LT
    rgb[free_a] = C_DK
    rgb[On & ~Ld] = rgb[On & ~Ld] * 0.45 + np.array([0.35, 0.55, 0.80]) * 0.55
    rgb[Ld] = rgb[Ld] * 0.35 + np.array(C_LEG) * 0.65   # legs drawn see-through, so the colours under them show
    ext = [R.x0, R.x0 + R.nx * RES, R.y0, R.y0 + R.ny * RES]
    W, H = ext[3] - ext[2], ext[1] - ext[0]
    NB = 2.4 + 0.13 * sum(1 + len(n) // 150 for n in notes)     # footer grows with the notes
    AW = 7.0; AH = AW * H / W; FH = AH + NB + 0.5
    fig = plt.figure(figsize=(8.0, FH), dpi=130)
    ax = fig.add_axes([0.09, NB / FH, AW / 8.0, AH / FH])
    # x forward = up the page; y left = left on the page
    ax.imshow(np.transpose(rgb, (1, 0, 2))[::-1, ::-1], extent=[ext[3], ext[2], ext[0], ext[1]], interpolation="nearest")
    for key, col in (("rect_clear_of_stacks", "#1d5e2c"),):
        mm, at = res[key + "_mm"], res[key + "_at"]
        if mm[0] * mm[1] <= 0:
            continue
        (rx0, rx1), (ry0, ry1) = at["x"], at["y"]
        ax.add_patch(Rectangle((ry1, rx0), ry0 - ry1, rx1 - rx0, fill=False, ls="--", lw=1.6, ec=col))
        hh = res['height_mm']
        htxt = f"{hh:.0f} mm high" if hh >= 0.5 else ("level with the hips" if hh > -0.5 else f"already {-hh:.0f} mm\nabove the hips")
        ax.text((ry0 + ry1) / 2, (rx0 + rx1) / 2, f"{mm[0]:.0f} x {mm[1]:.0f} mm\n{htxt}",
                ha="center", va="center", fontsize=10, color="#0f3a19", weight="bold")
    ax.set_xlim(ext[3], ext[2]); ax.set_ylim(ext[0], ext[1]); ax.set_aspect("equal")
    ax.set_xlabel("mm, left to right"); ax.set_ylabel("mm, nose at the top")
    ax.set_title(title, fontsize=12, loc="left", weight="bold")
    ax.legend(handles=[Patch(color=C_DK, label="no leg part ever passes over it"),
                       Patch(color=C_LT, label="hip stacks never pass over it; a lifted leg can reach it"),
                       Patch(color=C_RED, label="the hip stacks pass over it"),
                       Patch(color=C_BODY, label="rest of the chassis, below the top surface"),
                       Patch(color=(0.55, 0.66, 0.79), label="parts fixed on top (tray, rack, posts), drawn see-through"),
                       Patch(color=C_LEG, label="legs in the drawn stance")],
              loc="upper left", bbox_to_anchor=(0.0, -0.06), ncol=2, fontsize=8, frameon=False)
    txt = (f"Top surface: {res['top_label']}, {res['surface_cm2']} cm². Clear of the hip stacks: {res['clear_of_stacks_cm2']} cm² ({res['clear_of_stacks_pct']} %), "
           f"largest rectangle {res['rect_clear_of_stacks_mm'][0]:.0f} x {res['rect_clear_of_stacks_mm'][1]:.0f} mm (dashed). "
           f"Never reached by any leg part: {res['never_reached_cm2']} cm² ({res['never_reached_pct']} %).\n"
           f"Height up to the {res['ref_label']}: {res['height_mm']} mm. "
           "Every combination of the joint ranges below; parts as convex hulls; combinations not clash-checked (free areas err on the small side).\n"
           + ", ".join(f"{n} {lo:+.0f} to {hi:+.0f} deg" for n, (lo, hi, st) in res["ranges"].items())
           + ("\n" + "\n".join(notes) if notes else ""))
    fig.text(0.02, 0.008, txt, fontsize=7, va="bottom", color="#333", wrap=True)
    fig.savefig(out)
    plt.close(fig)
